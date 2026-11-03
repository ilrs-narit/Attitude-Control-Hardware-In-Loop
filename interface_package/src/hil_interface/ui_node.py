"""UI node of the hardware-in-the-loop rig: one Qt window (PySide6, graphs by
pyqtgraph), runs on any machine that reaches the rig over the network. Needs
requirements-ui.txt only, none of the hardware libraries. From interface_package/:

    hil-ui --host 192.168.68.65                            # after pip install -e .

    python -m hil_interface.ui_node                        # nodes on this machine
    python -m hil_interface.ui_node --host 192.168.68.65   # nodes on the rig
    python -m hil_interface.ui_node --host 192.168.68.65 --hw-port 50051 --rw-port 50052 --amb-port 50053

The bar on top of the window changes the rig IP and the ports without
restarting: Connect (or Enter) switches to the new address.

The lines of the system diagram:
    #9  Telemetry              SubscribeAttitude, SubscribeRWTele, SubscribeMassDist (hardware node)
    #10 Manual mass position   SetMassPosition, SetMassRelative, MassGoHome, MassStop (hardware node)
    #5  RW config              SetPDGains (RW control node)
    #6  RW status              the Execute stream of the running goal, Stop (RW control node)
        Manual torque          an RW_MANUAL goal, the 4 wheel torques (RW control node)
        AMB status             the Execute stream of the Balance goal, Stop (AMB control node)

The UI owns Idle and the mode selection (state machine slide). RW and AMB
switch on and off on their own and can run together, Hover holding the attitude
while AMB moves the masses. Switching one off sends its Stop, Idle stops both. Only the RW control node sets wheel torques and
only the AMB node moves the masses on its own, the UI never does. STOP ALL
(Esc) stops the masses, the wheels and AMB. Closing the window cancels the
goal streams, which stops the wheels and the masses.
"""

import argparse
import collections
import math
import pathlib
import queue
import threading
import time

import grpc

from .grpc_gen import (
    amb_control_pb2,
    amb_control_pb2_grpc,
    hardware_pb2,
    hardware_pb2_grpc,
    rw_control_pb2,
    rw_control_pb2_grpc,
)

# the node ports and limits, not imported: hardware_node imports the hardware
# libraries and rw_control_node the control libraries, this machine has neither
HW_PORT = 50051  # hardware_node.GRPC_PORT
RW_PORT = 50052  # rw_control_node.GRPC_PORT
AMB_PORT = 50053  # amb_control_node.GRPC_PORT
DEFAULT_SPEED = 3000  # mass rpm, hardware_node.DEFAULT_SPEED
MAX_TORQUE_NM = 0.05  # per wheel, rw_control_node.MAX_TORQUE_NM
MANUAL_TORQUE_NM = 0.05  # default of each wheel in the Manual torque box
COMMAND_TIMEOUT = 2.0  # s for one unary command
STATUS_STALE = 0.5  # s without a goal status while a goal runs before the window says so
# deg, the VN-100 roll, pitch with the platform balanced by hand on the rig
# (2026-11-02): the default AMB setpoint, the sensor is not mounted exactly level
AMB_LEVEL_DEG = (0.41, 0.30)

# per topic: the stub method name and its request message
TOPICS = {
    "attitude": ("SubscribeAttitude", hardware_pb2.AttitudeSubscribeRequest),
    "massdist": ("SubscribeMassDist", hardware_pb2.MassDistSubscribeRequest),
    "rwtele": ("SubscribeRWTele", hardware_pb2.RWTeleSubscribeRequest),
}


class GoalClient:
    """The UI side of a control node (RW or AMB), no Qt: one goal stream at
    a time, its newest status. The window reads snapshot() every refresh.
    """

    NAME = ""  # for the status line
    STOPPED = ""  # what Stop did, for the status line

    def __init__(self, host, stub_class, stop_request):
        """
        Args:
            host (str): address of the control node
            stub_class: its gRPC stub class
            stop_request: its Stop request message
        """
        self.channel = grpc.insecure_channel(host)
        self.stub = stub_class(self.channel)
        self.stop_request = stop_request
        self.lock = threading.Lock()
        self.stream = None  # the goal stream the window follows
        self.status = None  # newest status
        self.arrival = None  # time.monotonic of self.status
        self.error = None  # why the last goal was refused or its stream broke

    def execute(self, goal):
        """Starts goal, it replaces the running one. Returns at once, the
        statuses and a refusal come in snapshot()

        Args:
            goal: the goal message of the node
        """
        # the old stream is not cancelled: the node ends it when the new goal
        # takes over, cancelling it first would stop the wheels in between
        stream = self.stub.Execute(goal)
        with self.lock:
            self.stream, self.error = stream, None
        threading.Thread(target=self._read, args=(stream,), daemon=True).start()

    def _read(self, stream):
        """Reader thread of one goal stream"""
        try:
            for status in stream:
                with self.lock:
                    if stream is self.stream:
                        self.status, self.arrival = status, time.monotonic()
        except grpc.RpcError as error:
            with self.lock:
                if stream is self.stream and error.code() != grpc.StatusCode.CANCELLED:
                    self.error = f"{error.code().name}: {error.details()}"

    def stop(self):
        """Stop command, blocks up to COMMAND_TIMEOUT. If the node does not
        answer, the goal stream is cancelled, which stops it too.

        Returns:
            str: what happened, for the status line
        """
        try:
            status = self.stub.Stop(self.stop_request, timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            self.cancel()
            return f"{self.NAME} Stop: {error.code().name}, goal stream cancelled"
        with self.lock:
            self.status, self.arrival = status, time.monotonic()
        return f"{self.NAME} Stop: {self.STOPPED}"

    def snapshot(self):
        """
        Returns:
            tuple: (newest status or None, s since it came or None, error or None)
        """
        with self.lock:
            age = None if self.arrival is None else time.monotonic() - self.arrival
            return self.status, age, self.error

    def cancel(self):
        """Cancels the goal stream, the node stops"""
        with self.lock:
            stream, self.stream = self.stream, None
        if stream is not None:
            stream.cancel()

    def close(self):
        self.cancel()
        self.channel.close()


class RWClient(GoalClient):
    """The UI side of the RW control node"""

    NAME, STOPPED = "RW", "wheel torques 0"

    def __init__(self, host):
        """
        Args:
            host (str): address of the RW control node
        """
        super().__init__(host, rw_control_pb2_grpc.RWControlServiceStub, rw_control_pb2.RWStopRequest())

    def set_gains(self, gains):
        """SetPDGains, blocks up to COMMAND_TIMEOUT

        Args:
            gains (rw_control_pb2.PDGains): the node checks them

        Returns:
            str: what happened, for the status line
        """
        try:
            self.stub.SetPDGains(gains, timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            return f"PD gains refused, {error.code().name}: {error.details()}"
        return "PD gains set"


class AMBClient(GoalClient):
    """The UI side of the AMB control node"""

    NAME, STOPPED = "AMB", "masses stopped"

    def __init__(self, host):
        """
        Args:
            host (str): address of the AMB control node
        """
        super().__init__(host, amb_control_pb2_grpc.AMBControlServiceStub, amb_control_pb2.AMBStopRequest())


# Glass-cockpit color code (ARINC 661 style), each color means one thing:
# white measured values, magenta targets and setpoints, green an engaged mode,
# cyan what the operator types in, amber caution, red fault. The navy base is
# the one of the team's mass-balance app
BG, PANEL, FIELD, BORDER = "#0e1a2e", "#15253f", "#0b1626", "#26406a"
TEXT, MUTED = "#e9eef6", "#8da2c2"
ACCENT = "#5cc8e6"  # cyan: operator input and commands
TARGET = "#e35bd6"  # magenta: setpoints
GREEN, RED, ORANGE, GRAY = "#39c48b", "#ef5b5b", "#f4b740", "#6f82a3"
SKY, GROUND = "#2f6fae", "#7a5232"  # attitude indicator
SERIES = ("#ff8f70", "#6fb7ff", "#b79cff", "#4cc3b5")  # x/roll/RW1, y/pitch/RW2, z/yaw/RW3, RW4
STATE_COLORS = {"STOP": GRAY, "HOVER": GREEN, "MOVETO": GREEN, "MANUAL": ORANGE, "BALANCE": GREEN}
FONT, FONT_NARROW = "Barlow", "Barlow Condensed"  # bundled in fonts/, OFL

STYLE = f"""
QWidget {{ font-family: "{FONT}"; font-size: 13px; color: {TEXT}; }}
QMainWindow, QWidget#central {{ background: {BG}; }}
QFrame#topbar {{ background: {PANEL}; border-bottom: 1px solid {BORDER}; }}
QLabel#appTitle {{ font-family: "{FONT_NARROW}"; font-size: 21px; font-weight: 600; }}
QLabel#appSub {{ color: {MUTED}; font-size: 12px; }}
QGroupBox {{ background: {PANEL}; border: 1px solid #1d3255; border-radius: 4px;
            margin-top: 22px; padding: 12px 10px 10px 10px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 2px; padding: 0 2px; color: {MUTED};
                   font-family: "{FONT_NARROW}"; font-size: 14px; font-weight: 600; }}
QPushButton {{ background: #1c3050; border: 1px solid #2e4a78; border-radius: 4px; padding: 7px 12px;
              font-weight: 500; }}
QPushButton:hover {{ background: #233b62; }}
QPushButton:pressed {{ background: #2a4672; }}
QPushButton:disabled {{ color: #4f6386; background: #132239; border-color: #1d3255; }}
QPushButton#primary {{ background: transparent; border: 1px solid {ACCENT}; color: {ACCENT}; font-weight: 600; }}
QPushButton#primary:hover {{ background: #12364a; }}
QPushButton#primary:disabled {{ color: #3b5a73; border-color: #26405a; }}
QPushButton#mode {{ font-family: "{FONT_NARROW}"; font-size: 16px; font-weight: 600; padding: 8px 0; }}
QPushButton#mode:checked {{ background: #10362a; border: 1px solid {GREEN}; color: {GREEN}; }}
QPushButton#danger {{ background: transparent; border: 1px solid {RED}; color: {RED}; font-weight: 600; }}
QPushButton#danger:hover {{ background: #3a1d26; }}
QPushButton#stopAll {{ background: {RED}; border: none; color: white; font-family: "{FONT_NARROW}";
                      font-size: 18px; font-weight: 700; padding: 9px 28px; border-radius: 4px; }}
QPushButton#stopAll:hover {{ background: #ff7070; }}
QLineEdit, QSpinBox, QDoubleSpinBox {{ background: {FIELD}; color: {ACCENT}; border: 1px solid {BORDER};
                                       border-radius: 3px; padding: 4px 6px; font-weight: 500;
                                       selection-background-color: {ACCENT}; selection-color: {BG}; }}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{ width: 0; border: none; }}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {{ border-color: {ACCENT}; }}
QRadioButton, QCheckBox {{ color: {TEXT}; spacing: 6px; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#value {{ font-size: 15px; font-weight: 500; }}
QLabel#bigValue {{ font-size: 21px; font-weight: 600; }}
QLabel#readout {{ font-family: "{FONT_NARROW}"; font-size: 40px; font-weight: 600; }}
QLabel#readoutName {{ color: {MUTED}; font-family: "{FONT_NARROW}"; font-size: 15px; font-weight: 600; }}
QLabel#target {{ color: {TARGET}; font-size: 14px; font-weight: 600; }}
QLabel#engaged {{ font-family: "{FONT_NARROW}"; font-size: 19px; font-weight: 600; padding: 3px 0; }}
QLabel#chip {{ background: {FIELD}; border-radius: 3px; padding: 6px; font-family: "{FONT_NARROW}";
              font-size: 20px; font-weight: 700; }}
QTabWidget::pane {{ border: none; background: {BG}; }}
QTabBar::tab {{ background: transparent; color: {MUTED}; padding: 8px 18px; font-family: "{FONT_NARROW}";
               font-size: 15px; font-weight: 600; }}
QTabBar::tab:selected {{ color: {TEXT}; border-bottom: 2px solid {ACCENT}; }}
QStatusBar {{ background: {PANEL}; color: {MUTED}; border-top: 1px solid {BORDER}; }}
QScrollArea {{ border: none; background: transparent; }}
QScrollBar:vertical {{ background: transparent; width: 8px; margin: 0; }}
QScrollBar::handle:vertical {{ background: #2e4a78; border-radius: 4px; min-height: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
QToolTip {{ background: {PANEL}; color: {TEXT}; border: 1px solid {BORDER}; }}
"""

ADI_SPAN_DEG = 25  # deg of pitch from the center of the attitude indicator to its rim
_ADI_CLASS = []  # the AttitudeIndicator widget class, made once Qt is imported


def attitude_indicator_class():
    """The attitude indicator widget: sky and ground that roll and pitch with
    the rig, the pitch ladder, the roll scale, a heading tape, and the target
    attitude in magenta. Made on first use, so this module imports without Qt

    Returns:
        type: a QWidget subclass with set_state(roll, pitch, yaw, target)
    """
    if _ADI_CLASS:
        return _ADI_CLASS[0]
    from PySide6 import QtCore, QtGui, QtWidgets

    QPointF, QRectF, Qt = QtCore.QPointF, QtCore.QRectF, QtCore.Qt

    class AttitudeIndicator(QtWidgets.QWidget):
        TAPE = 34  # px, the heading tape under the ball

        def __init__(self):
            super().__init__()
            self.setMinimumSize(270, 300)
            self.state = None  # roll, pitch, yaw (deg), None before the first message
            self.target = None  # roll, pitch, yaw (deg, yaw may be NaN), None without a goal

        def set_state(self, roll, pitch, yaw, target=None):
            """New attitude and target (deg), redraws"""
            self.state, self.target = (roll, pitch, yaw), target
            self.update()

        def paintEvent(self, event):
            p = QtGui.QPainter(self)
            p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
            w, h = self.width(), self.height() - self.TAPE - 8
            r = min(w, h) / 2 - 22
            c = QPointF(w / 2, h / 2 + 4)
            ppd = r / ADI_SPAN_DEG
            roll, pitch, yaw = self.state or (0.0, 0.0, 0.0)

            ball = QtGui.QPainterPath()
            ball.addEllipse(c, r, r)
            p.setClipPath(ball)
            p.save()
            p.translate(c)
            p.rotate(-roll)  # the horizon turns against the roll
            p.translate(0, pitch * ppd)  # and drops when the nose goes up
            sky = QtGui.QLinearGradient(0, -3 * r, 0, 0)
            sky.setColorAt(0, QtGui.QColor("#173e6b"))
            sky.setColorAt(1, QtGui.QColor(SKY))
            p.fillRect(QRectF(-3 * r, -6 * r, 6 * r, 6 * r), sky)
            ground = QtGui.QLinearGradient(0, 0, 0, 3 * r)
            ground.setColorAt(0, QtGui.QColor(GROUND))
            ground.setColorAt(1, QtGui.QColor("#3f2a19"))
            p.fillRect(QRectF(-3 * r, 0, 6 * r, 6 * r), ground)
            p.setPen(QtGui.QPen(QtGui.QColor("white"), 2))
            p.drawLine(QPointF(-3 * r, 0), QPointF(3 * r, 0))
            font = QtGui.QFont(FONT_NARROW, 9)
            font.setWeight(QtGui.QFont.Weight.DemiBold)
            p.setFont(font)
            for deg in range(-60, 65, 5):
                if deg == 0:
                    continue
                y = -deg * ppd
                half = r * (0.32 if deg % 10 == 0 else 0.15)
                p.setPen(QtGui.QPen(QtGui.QColor(255, 255, 255, 220), 1.4))
                p.drawLine(QPointF(-half, y), QPointF(half, y))
                if deg % 10 == 0:
                    for x in (-half - 22, half + 4):
                        p.drawText(QRectF(x, y - 8, 18, 16), Qt.AlignmentFlag.AlignCenter, str(abs(deg)))
            p.restore()

            if self.target is not None:
                t_roll, t_pitch = self.target[0], self.target[1]
                p.save()
                p.translate(c)
                p.rotate(-t_roll)  # where the horizon is at the target: bring the white line onto it
                p.translate(0, t_pitch * ppd)
                pen = QtGui.QPen(QtGui.QColor(TARGET), 2.5, Qt.PenStyle.DashLine)
                p.setPen(pen)
                p.drawLine(QPointF(-r, 0), QPointF(r, 0))
                p.restore()
            p.setClipping(False)

            # roll scale over the ball, the pointer turns with the sky
            p.setPen(QtGui.QPen(QtGui.QColor(TEXT), 1.6))
            for deg in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
                p.save()
                p.translate(c)
                p.rotate(deg)
                length = 12 if deg % 30 == 0 else 7
                p.drawLine(QPointF(0, -r - 2), QPointF(0, -r - 2 - length))
                p.restore()
            p.save()
            p.translate(c)
            p.rotate(-roll)
            p.setBrush(QtGui.QColor(TEXT))
            p.setPen(Qt.PenStyle.NoPen)
            p.drawPolygon(QtGui.QPolygonF([QPointF(0, -r + 2), QPointF(-7, -r + 14), QPointF(7, -r + 14)]))
            p.restore()
            if self.target is not None:
                p.save()
                p.translate(c)
                p.rotate(-self.target[0])
                p.setBrush(QtGui.QColor(TARGET))
                p.drawPolygon(QtGui.QPolygonF([QPointF(0, -r - 4), QPointF(-6, -r - 15), QPointF(6, -r - 15)]))
                p.restore()

            # the rig symbol, fixed: wings and a center dot
            wing = r * 0.42
            for pen_color, width in (("#101010", 7), ("#ffd23f", 4)):
                p.setPen(QtGui.QPen(QtGui.QColor(pen_color), width, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
                p.drawLine(c + QPointF(-wing, 0), c + QPointF(-wing * 0.35, 0))
                p.drawLine(c + QPointF(-wing * 0.35, 0), c + QPointF(-wing * 0.35, 9))
                p.drawLine(c + QPointF(wing * 0.35, 0), c + QPointF(wing, 0))
                p.drawLine(c + QPointF(wing * 0.35, 0), c + QPointF(wing * 0.35, 9))
                p.drawPoint(c)
            p.setPen(QtGui.QPen(QtGui.QColor(BORDER), 3))
            p.setBrush(Qt.BrushStyle.NoBrush)
            p.drawEllipse(c, r, r)

            # heading tape: yaw in the middle, a tick every 5 deg, a number every 30
            tape = QRectF(c.x() - r, h + 8, 2 * r, self.TAPE)
            p.setPen(Qt.PenStyle.NoPen)
            p.setBrush(QtGui.QColor(FIELD))
            p.drawRoundedRect(tape, 3, 3)
            p.save()
            p.setClipRect(tape)
            ppd_tape = 2 * r / 60  # 60 deg across
            p.setFont(font)
            for deg in range(int(yaw) - 40, int(yaw) + 41):
                if deg % 5:
                    continue
                x = tape.center().x() + (deg - yaw) * ppd_tape
                p.setPen(QtGui.QPen(QtGui.QColor(MUTED), 1.2))
                p.drawLine(QPointF(x, tape.top()), QPointF(x, tape.top() + (10 if deg % 30 == 0 else 5)))
                if deg % 30 == 0:
                    p.setPen(QtGui.QColor(TEXT))
                    p.drawText(QRectF(x - 20, tape.top() + 11, 40, 18), Qt.AlignmentFlag.AlignCenter,
                               str((deg + 180) % 360 - 180))
            if self.target is not None and not math.isnan(self.target[2]):
                off = (self.target[2] - yaw + 180) % 360 - 180
                x = tape.center().x() + max(-r, min(r, off * ppd_tape))
                p.setPen(Qt.PenStyle.NoPen)
                p.setBrush(QtGui.QColor(TARGET))
                p.drawRect(QRectF(x - 6, tape.top(), 12, 6))
            p.restore()
            p.setPen(QtGui.QPen(QtGui.QColor(TEXT), 2))
            x = tape.center().x()
            p.drawLine(QPointF(x, tape.top() - 4), QPointF(x, tape.bottom()))
            p.end()

    _ADI_CLASS.append(AttitudeIndicator)
    return AttitudeIndicator


class Plot:
    """Rolling time plot on a pyqtgraph PlotItem: the last WINDOW s of a few
    series, the y axis fits the data but never spans less than min_span"""

    WINDOW = 10.0  # s shown

    def __init__(self, pg, item, title, names, unit, min_span, setpoints=False):
        """
        Args:
            pg: the pyqtgraph module
            item (pyqtgraph.PlotItem): where to draw
            title (str): above the plot
            names (tuple): one per series, for the legend
            unit (str): of the y axis
            min_span (float): smallest y range, so sensor noise stays flat
            setpoints (bool): add() also gets one setpoint per name after
                them, drawn dashed in the color of its series
        """
        self.item, self.min_span = item, min_span
        self.samples = collections.deque()  # (time.monotonic, values)
        item.setTitle(title, color=MUTED, size="10.5pt")
        item.setLabel("left", unit, color=MUTED)
        item.showGrid(x=True, y=True, alpha=0.10)
        for axis in ("left", "bottom"):
            item.getAxis(axis).setPen(pg.mkPen(BORDER))
            item.getAxis(axis).setTextPen(pg.mkPen(MUTED))
        item.setXRange(-self.WINDOW, 0, padding=0)
        item.setMouseEnabled(x=False, y=False)
        item.hideButtons()
        item.addLegend(offset=(-8, 4), labelTextColor=MUTED, brush=pg.mkBrush(PANEL + "d0"))
        self.curves = [item.plot(name=name, pen=pg.mkPen(color, width=1.8)) for name, color in zip(names, SERIES)]
        if setpoints:
            dash = pg.QtCore.Qt.PenStyle.DashLine
            self.curves += [item.plot(pen=pg.mkPen(color, width=1.5, style=dash)) for color in SERIES[:len(names)]]

    def add(self, values):
        """One sample of every series, NaN leaves a gap"""
        now = time.monotonic()
        self.samples.append((now, values))
        while now - self.samples[0][0] > self.WINDOW:
            self.samples.popleft()

    def clear(self):
        self.samples.clear()
        for curve in self.curves:
            curve.setData([], [])

    def draw(self):
        import numpy as np

        if not self.samples:
            return
        now = self.samples[-1][0]
        t = np.array([s[0] - now for s in self.samples])
        v = np.array([s[1] for s in self.samples], dtype=float)
        for k, curve in enumerate(self.curves):
            curve.setData(t, v[:, k], connect="finite")  # a NaN breaks the line
        finite = v[np.isfinite(v)]
        if finite.size:
            middle = (finite.min() + finite.max()) / 2
            half = max(finite.max() - finite.min(), self.min_span) * 0.55
            self.item.setYRange(middle - half, middle + half, padding=0)


class UINode:
    """Qt window: every topic live, the graphs, the mass commands, the mode
    and the RW goals.

    One thread per hardware stream keeps the newest message, a QTimer shows it
    every PERIOD_MS on the Qt thread. A stream that drops (node stopped)
    retries once a second. The commands run in their own thread, so a slow
    reply never freezes the window. The nodes check the values, a refused
    command shows its reason in the status bar.
    """

    PERIOD_MS = 50  # window refresh, 20 Hz

    def __init__(self, hw_host, rw_host, amb_host, title="HIL rig"):
        """
        Args:
            hw_host (str): address of the hardware node, host:port
            rw_host (str): address of the RW control node, host:port
            amb_host (str): address of the AMB control node, host:port
            title (str): window title
        """
        import pyqtgraph as pg
        from PySide6 import QtCore, QtGui, QtWidgets

        self.title = title
        self.channel = self.stub = self.rw = self.amb = None  # set by connect
        self.links = {"hw": "IDLE", "rw": "IDLE", "amb": "IDLE"}  # channel connectivity, from the gRPC threads
        self.running = True
        self.lock = threading.Lock()
        self.latest = {topic: None for topic in TOPICS}  # (arrival ns, message)
        self.counts = {topic: 0 for topic in TOPICS}
        self.errors = {topic: "connecting" for topic in TOPICS}  # None: streaming
        self.streams = {}
        self.rates = {topic: 0.0 for topic in TOPICS}
        self.rate_counts = dict(self.counts)
        self.rate_time = time.monotonic()
        self.results = queue.Queue()  # command results for the Qt thread
        self.active = set()  # the modes switched on, "RW" and "AMB" can run together
        self.setpoint_deg = (math.nan,) * 3  # the RW goal this UI sent last, for the attitude graph
        self.amb_setpoint_deg = AMB_LEVEL_DEG  # the AMB setpoint this UI sent last
        self.shown_state = {"rw": None, "amb": None}

        self.app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
        self.app.setStyle("Fusion")
        for font_file in sorted(pathlib.Path(__file__).with_name("fonts").glob("*.ttf")):
            QtGui.QFontDatabase.addApplicationFont(str(font_file))
        app_font = QtGui.QFont(FONT, 10)
        app_font.setFeature(QtGui.QFont.Tag("tnum"), 1)  # tabular digits, numbers do not jump
        self.app.setFont(app_font)
        palette = QtGui.QPalette()
        for role, color in (("Window", BG), ("WindowText", TEXT), ("Base", FIELD), ("AlternateBase", PANEL),
                            ("Text", TEXT), ("Button", "#1c3050"), ("ButtonText", TEXT), ("Highlight", ACCENT),
                            ("HighlightedText", "#ffffff"), ("ToolTipBase", PANEL), ("ToolTipText", TEXT),
                            ("PlaceholderText", MUTED)):
            palette.setColor(getattr(QtGui.QPalette.ColorRole, role), QtGui.QColor(color))
        self.app.setPalette(palette)
        self.app.setStyleSheet(STYLE)
        pg.setConfigOptions(antialias=True, background=PANEL, foreground=MUTED)
        self.QtGui = QtGui
        self.app.aboutToQuit.connect(self._shutdown)

        self.window = QtWidgets.QMainWindow()
        self.window.resize(1640, 1000)
        central = QtWidgets.QWidget(objectName="central")
        self.window.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)
        W = QtWidgets

        def label(text="", name=None, align=None):
            widget = W.QLabel(text)
            if name:
                widget.setObjectName(name)
            if align:
                widget.setAlignment(align)
            return widget

        def button(text, slot, name=None):
            widget = W.QPushButton(text)
            if name:
                widget.setObjectName(name)
            widget.clicked.connect(slot)
            widget.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
            return widget

        def spin(low, high, value, decimals=None, step=1, width=80, suffix=""):
            widget = W.QSpinBox() if decimals is None else W.QDoubleSpinBox()
            if decimals is not None:
                widget.setDecimals(decimals)
            widget.setRange(low, high)
            widget.setSingleStep(step)
            widget.setValue(value)
            widget.setSuffix(suffix)
            widget.setMinimumWidth(width)
            # arrows hidden by STYLE: NoButtons with a style sheet draws no text (Qt 6.12)
            widget.setAlignment(QtCore.Qt.AlignmentFlag.AlignRight)
            return widget

        right = QtCore.Qt.AlignmentFlag.AlignRight | QtCore.Qt.AlignmentFlag.AlignVCenter

        # top bar: name, connection, link lights, STOP ALL
        top = W.QFrame(objectName="topbar")
        bar = W.QHBoxLayout(top)
        bar.setContentsMargins(16, 10, 16, 10)
        bar.setSpacing(10)
        bar.addWidget(label("HIL attitude rig", "appTitle"))
        bar.addWidget(label("lunar team air bearing", "appSub"))
        bar.addSpacing(24)
        hw_ip, hw_port = hw_host.rsplit(":", 1)
        rw_port, amb_port = rw_host.rsplit(":", 1)[1], amb_host.rsplit(":", 1)[1]
        self.ip_edit = W.QLineEdit(hw_ip)
        self.ip_edit.setFixedWidth(150)
        self.ip_edit.returnPressed.connect(self.on_connect)
        self.hw_port_spin = spin(1, 65535, int(hw_port), width=70)
        self.rw_port_spin = spin(1, 65535, int(rw_port), width=70)
        self.amb_port_spin = spin(1, 65535, int(amb_port), width=70)
        for text, widget in (("Rig IP", self.ip_edit), ("HW port", self.hw_port_spin),
                             ("RW port", self.rw_port_spin), ("AMB port", self.amb_port_spin)):
            bar.addWidget(label(text, "muted"))
            bar.addWidget(widget)
        bar.addWidget(button("Connect", self.on_connect, "primary"))
        bar.addSpacing(18)
        self.link_labels = {"hw": label(), "rw": label(), "amb": label()}
        for widget in self.link_labels.values():
            bar.addWidget(widget)
        bar.addStretch(1)
        bar.addWidget(button("STOP ALL   Esc", self.on_stop_all, "stopAll"))
        root.addWidget(top)

        body = W.QHBoxLayout()
        body.setContentsMargins(14, 8, 14, 8)
        body.setSpacing(14)
        root.addLayout(body, 1)

        # left: mode, then the panels of the modes switched on: RW goal, RW
        # status, PD gains and AMB goal, AMB status. Scrolls when both are on
        left = W.QVBoxLayout()
        left.setSpacing(4)
        left_widget = W.QWidget()
        left_widget.setLayout(left)
        left_scroll = W.QScrollArea()
        left_scroll.setWidgetResizable(True)
        left_scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        left_scroll.setWidget(left_widget)
        left_scroll.setFixedWidth(375)
        body.addWidget(left_scroll)

        mode_box = W.QGroupBox("Modes, RW and AMB can run together")
        mode_row = W.QHBoxLayout(mode_box)
        self.mode_buttons = {}
        for mode in ("Idle", "RW", "AMB"):
            widget = W.QPushButton(mode)
            widget.setObjectName("mode")
            widget.setCheckable(mode != "Idle")  # Idle switches both off
            widget.setCursor(QtCore.Qt.CursorShape.PointingHandCursor)
            widget.clicked.connect(lambda checked, mode=mode: self.on_mode(mode, checked))
            mode_row.addWidget(widget)
            self.mode_buttons[mode] = widget
        self.mode_buttons["Idle"].setToolTip("switches RW and AMB off, each through its Stop")
        left.addWidget(mode_box)

        goal_box = W.QGroupBox("Reaction wheel goal")
        goal = W.QGridLayout(goal_box)
        goal.setVerticalSpacing(8)
        self.hover_button = button("Hover   (0, 0, yaw now)", self.on_hover, "primary")
        goal.addWidget(self.hover_button, 0, 0, 1, 3)
        self.setpoint_spins = []
        for column, name in enumerate(("Roll", "Pitch", "Yaw")):
            goal.addWidget(label(f"{name} (deg)", "muted"), 1, column)
            widget = spin(-180.0, 180.0, 0.0, decimals=1, width=70)
            goal.addWidget(widget, 2, column)
            self.setpoint_spins.append(widget)
        self.moveto_button = button("Moveto", self.on_moveto, "primary")
        goal.addWidget(self.moveto_button, 3, 0, 1, 3)
        goal.addWidget(button("RW Stop", self.on_rw_stop, "danger"), 4, 0, 1, 3)
        left.addWidget(goal_box)

        def status_box(title, rows):
            """A goal status box: the state chip, then one label per (name, key)

            Returns:
                tuple: (box, chip, labels by key)
            """
            box = W.QGroupBox(title)
            grid = W.QGridLayout(box)
            chip = label("---", "chip", QtCore.Qt.AlignmentFlag.AlignCenter)
            grid.addWidget(chip, 0, 0, 1, 2)
            labels = {}
            for row, (name, key) in enumerate(rows, 1):
                grid.addWidget(label(name, "muted"), row, 0)
                widget = label("---", "value")
                widget.setWordWrap(True)
                grid.addWidget(widget, row, 1)
                labels[key] = widget
            grid.setColumnStretch(1, 1)
            return box, chip, labels

        manual_box = W.QGroupBox("Manual torque")
        manual = W.QGridLayout(manual_box)
        self.manual_spins = []
        for column in range(4):
            manual.addWidget(label(f"RW{column + 1} (Nm)", "muted"), 0, column)
            widget = spin(-MAX_TORQUE_NM, MAX_TORQUE_NM, MANUAL_TORQUE_NM, decimals=3, step=0.005, width=60)
            manual.addWidget(widget, 1, column)
            self.manual_spins.append(widget)
        self.manual_button = button("Manual", self.on_manual, "primary")
        manual.addWidget(self.manual_button, 2, 0, 1, 4)
        manual.addWidget(label("sent as they are until RW Stop or a fault,\n"
                               "press again to change them", "muted"), 3, 0, 1, 4)
        left.addWidget(manual_box)

        rw_status_box, rw_chip, self.rw_status_labels = status_box("RW status", (
            ("Holding", "holding"), ("Goal", "goal"), ("Torque mNm", "torque"), ("Reason", "reason"),
            ("Stream", "stream")))
        left.addWidget(rw_status_box)

        gains_box = W.QGroupBox("PD gains (#5)")
        gains = W.QGridLayout(gains_box)
        for column, axis in enumerate(("x", "y", "z"), 1):
            gains.addWidget(label(axis, "muted", QtCore.Qt.AlignmentFlag.AlignCenter), 0, column)
        gains.addWidget(label("wn (rad/s)", "muted"), 1, 0)
        gains.addWidget(label("zeta", "muted"), 2, 0)
        # ReactionWheelControl starts at wn 0.5, zeta 1 on every axis
        self.wn_spins = [spin(0.01, 20.0, 0.5, decimals=2, step=0.1, width=60) for _ in range(3)]
        self.zeta_spins = [spin(0.01, 5.0, 1.0, decimals=2, step=0.1, width=60) for _ in range(3)]
        for column, (wn, zeta) in enumerate(zip(self.wn_spins, self.zeta_spins), 1):
            gains.addWidget(wn, 1, column)
            gains.addWidget(zeta, 2, column)
        gains.addWidget(button("Set gains", self.on_set_gains), 3, 0, 1, 4)
        left.addWidget(gains_box)

        amb_box = W.QGroupBox("Mass balancing goal")
        amb_goal = W.QGridLayout(amb_box)
        self.amb_spins = []
        for column, (name, level) in enumerate(zip(("Roll", "Pitch"), AMB_LEVEL_DEG)):
            amb_goal.addWidget(label(f"{name} (deg)", "muted"), 0, column)
            widget = spin(-5.0, 5.0, level, decimals=2, step=0.05, width=70)
            amb_goal.addWidget(widget, 1, column)
            self.amb_spins.append(widget)
        amb_goal.addWidget(button("Use current", self.on_use_attitude), 1, 2)
        # the run modes of the mass-balance app, MPC is its default
        self.amb_mpc = W.QRadioButton("MPC")
        self.amb_mpc.setChecked(True)
        self.amb_lqi = W.QRadioButton("LQI")
        self.amb_post_balance = W.QCheckBox("XY pre-balanced")
        self.amb_post_balance.setToolTip("MPC: the ModelInit_PostBalance preset of the app")
        self.amb_lqi.toggled.connect(lambda lqi: self.amb_post_balance.setEnabled(not lqi))
        mode_row = W.QHBoxLayout()
        for widget in (self.amb_mpc, self.amb_lqi, self.amb_post_balance):
            mode_row.addWidget(widget)
        amb_goal.addLayout(mode_row, 5, 0, 1, 3)
        self.balance_button = button("Balance", self.on_balance, "primary")
        amb_goal.addWidget(self.balance_button, 2, 0, 1, 3)
        amb_goal.addWidget(button("AMB Stop", self.on_amb_stop, "danger"), 3, 0, 1, 3)
        amb_goal.addWidget(label("a mass near 0: all 4 go to 0.20 m first, then\n"
                                 "one step per 2 s (MPC) or 3.25 s (LQI)", "muted"), 4, 0, 1, 3)
        left.addWidget(amb_box)
        amb_status_box, amb_chip, self.amb_status_labels = status_box("AMB status", (
            ("Step", "cycle"), ("Tracking", "tracking"), ("Estimate deg", "estimate"), ("Targets m", "targets"),
            ("Still moving", "busy"), ("Reason", "reason"), ("Stream", "stream")))
        left.addWidget(amb_status_box)
        left.addStretch(1)
        self.chips = {"rw": rw_chip, "amb": amb_chip}
        self.mode_panels = {"RW": (goal_box, manual_box, rw_status_box, gains_box), "AMB": (amb_box, amb_status_box)}

        # center: the attitude indicator and the readouts, then the graphs
        center = W.QVBoxLayout()
        center.setSpacing(10)
        hero = W.QFrame()
        hero.setStyleSheet(f"QFrame {{ background: {PANEL}; border-radius: 4px; }}")
        hero_row = W.QHBoxLayout(hero)
        hero_row.setContentsMargins(12, 10, 18, 10)
        self.adi = attitude_indicator_class()()
        self.adi.setFixedSize(300, 330)
        hero_row.addWidget(self.adi)
        readouts = W.QGridLayout()
        readouts.setHorizontalSpacing(26)
        readouts.setVerticalSpacing(2)
        self.att_labels, self.target_labels = {}, {}
        for column, (name, field, rate) in enumerate((("Roll", "roll", "x_rate"), ("Pitch", "pitch", "y_rate"),
                                                      ("Yaw", "yaw", "z_rate"))):
            readouts.addWidget(label(name, "readoutName"), 0, column)
            self.att_labels[field] = label("---", "readout")
            readouts.addWidget(self.att_labels[field], 1, column)
            self.att_labels[rate] = label("---", "value")
            readouts.addWidget(self.att_labels[rate], 2, column)
            self.target_labels[field] = label("", "target")
            readouts.addWidget(self.target_labels[field], 3, column)
        readouts.addWidget(label("angles in deg, rates in deg/s, the goal in magenta", "muted"), 4, 0, 1, 3)
        self.att_stream = label("connecting", "muted")
        readouts.addWidget(self.att_stream, 5, 0, 1, 3)
        readouts.setRowStretch(6, 1)
        # what runs now, so the left column is not needed to see it
        self.engaged_labels = {"rw": label("", "engaged"), "amb": label("", "engaged")}
        readouts.addWidget(self.engaged_labels["rw"], 7, 0, 1, 3)
        readouts.addWidget(self.engaged_labels["amb"], 8, 0, 1, 3)
        hero_row.addLayout(readouts, 1)
        center.addWidget(hero)

        graphs = pg.GraphicsLayoutWidget()
        graphs.ci.setSpacing(12)
        graphs.ci.setContentsMargins(6, 6, 6, 6)
        self.plots = {
            "attitude": Plot(pg, graphs.addPlot(row=0, col=0, colspan=2), "Attitude, deg   dashed: the goal",
                             ("roll", "pitch", "yaw"), "deg", min_span=2.0, setpoints=True),
            "rpm": Plot(pg, graphs.addPlot(row=1, col=0), "Wheel speed, rpm",
                        ("RW1", "RW2", "RW3", "RW4"), "rpm", min_span=100.0),
            "wheel_torque": Plot(pg, graphs.addPlot(row=1, col=1), "Wheel torque measured, mNm",
                                 ("RW1", "RW2", "RW3", "RW4"), "mNm", min_span=2.0),
            "torque": Plot(pg, graphs.addPlot(row=2, col=0), "Body torque commanded, mNm",
                           ("x", "y", "z"), "mNm", min_span=2.0),
            "masses": Plot(pg, graphs.addPlot(row=2, col=1), "Mass position, m   dashed: AMB target",
                           ("M1", "M2", "M3", "M4"), "m", min_span=0.01, setpoints=True),
        }
        for key in ("torque", "masses"):
            self.plots[key].item.setLabel("bottom", "s", color=MUTED)
        center.addWidget(graphs, 1)
        body.addLayout(center, 1)

        # right: telemetry numbers and the masses
        tabs = W.QTabWidget()
        tabs.setFixedWidth(400)
        body.addWidget(tabs)

        tele = W.QWidget()
        tele_layout = W.QVBoxLayout(tele)
        wheels_box = W.QGroupBox("Reaction wheels (#9)")
        wheels = W.QGridLayout(wheels_box)
        for column, head in enumerate(("", "rpm", "mNm", "W", "V")):
            wheels.addWidget(label(head, "muted", right), 0, column)
        self.wheel_labels = []
        for k in range(4):
            dot = label(f"RW{k + 1}")
            dot.setStyleSheet(f"color: {SERIES[k]}; font-weight: 700; border-left: 3px solid {SERIES[k]};"
                              " padding-left: 6px;")
            wheels.addWidget(dot, k + 1, 0)
            row = [label("---", "value", right) for _ in range(4)]
            for column, widget in enumerate(row, 1):
                wheels.addWidget(widget, k + 1, column)
            self.wheel_labels.append(row)
        self.rw_stream = label("connecting", "muted")
        wheels.addWidget(self.rw_stream, 5, 0, 1, 5)
        tele_layout.addWidget(wheels_box)
        tele_layout.addStretch(1)
        tabs.addTab(tele, "Wheels")

        masses = W.QWidget()
        mass_layout = W.QVBoxLayout(masses)
        self.mass_labels, self.speed_spins, self.acc_spins, self.abs_spins, self.rel_spins = [], [], [], [], []
        for k in range(4):
            box = W.QGroupBox(f"Mass M{k + 1}  (#10)")
            grid = W.QGridLayout(box)
            position = label("---", "bigValue")
            grid.addWidget(label("position (m)", "muted"), 0, 0)
            grid.addWidget(position, 0, 1, 1, 2)
            grid.addWidget(button("Stop", lambda _=False, i=k: self.on_stop(i), "danger"), 0, 3)
            speed = spin(0, 3000, DEFAULT_SPEED, width=60)
            acc = spin(0, 255, 255, width=50)
            absolute = spin(-0.5, 0.5, 0.0, decimals=3, step=0.01, width=60)
            relative = spin(-0.5, 0.5, 0.01, decimals=3, step=0.01, width=60)
            for column, (text, widget) in enumerate((("speed rpm", speed), ("acc", acc))):
                grid.addWidget(label(text, "muted"), 1, column * 2)
                grid.addWidget(widget, 1, column * 2 + 1)
            grid.addWidget(absolute, 2, 0)
            grid.addWidget(button("Go to", lambda _=False, i=k: self.on_abs(i)), 2, 1)
            grid.addWidget(relative, 2, 2)
            grid.addWidget(button("Move", lambda _=False, i=k: self.on_rel(i)), 2, 3)
            mass_layout.addWidget(box)
            for store, widget in zip((self.mass_labels, self.speed_spins, self.acc_spins, self.abs_spins,
                                      self.rel_spins), (position, speed, acc, absolute, relative)):
                store.append(widget)
        home_row = W.QHBoxLayout()
        home_row.addWidget(button("Home all", self.on_home_all))
        self.mass_stream = label("connecting", "muted")
        home_row.addWidget(self.mass_stream, 1)
        mass_layout.addLayout(home_row)
        mass_layout.addStretch(1)
        scroll = W.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(masses)
        tabs.addTab(scroll, "Masses")

        self.status = self.window.statusBar()
        QtGui.QShortcut(QtGui.QKeySequence("Escape"), self.window, self.on_stop_all,
                        context=QtCore.Qt.ShortcutContext.ApplicationShortcut)

        self.QtWidgets = W
        self._show_mode()
        self.connect(hw_host, rw_host, amb_host)
        for topic in TOPICS:
            threading.Thread(target=self._listen, args=(topic,), daemon=True).start()
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.tick)
        self.timer.start(self.PERIOD_MS)

    # connection

    def connect(self, hw_host, rw_host, amb_host):
        """Connects to the nodes at these addresses and drops the old ones. A
        goal running on an old control node stops: its stream is cancelled.

        Args:
            hw_host (str): address of the hardware node, host:port
            rw_host (str): address of the RW control node, host:port
            amb_host (str): address of the AMB control node, host:port
        """
        old_channel, old_rw, old_amb = self.channel, self.rw, self.amb
        self.rw, self.amb = RWClient(rw_host), AMBClient(amb_host)
        with self.lock:
            self.channel = grpc.insecure_channel(hw_host)
            self.stub = hardware_pb2_grpc.HardwareServiceStub(self.channel)
            self.latest = {topic: None for topic in TOPICS}
            self.errors = {topic: "connecting" for topic in TOPICS}
        for key, channel in (("hw", self.channel), ("rw", self.rw.channel), ("amb", self.amb.channel)):
            channel.subscribe(lambda state, key=key, channel=channel: self._link(key, channel, state),
                              try_to_connect=True)
        for plot in self.plots.values():
            plot.clear()
        for widget in (*self.rw_status_labels.values(), *self.amb_status_labels.values()):
            widget.setText("---")
        self.shown_state = {"rw": None, "amb": None}
        self.setpoint_deg = (math.nan,) * 3
        self.hw_host, self.rw_host, self.amb_host = hw_host, rw_host, amb_host
        self.window.setWindowTitle(f"{self.title} - hardware {hw_host}, RW {rw_host}, AMB {amb_host}")
        self.status.showMessage(f"Hardware node at {hw_host}, RW control node at {rw_host}, "
                                f"AMB control node at {amb_host}")
        if old_rw is not None:
            old_rw.close()
            old_amb.close()
            # ends every stream on it, the listeners subscribe again on the new
            # one. Not stream.cancel(): a listener may already have a new stream there
            old_channel.close()

    def _link(self, key, channel, state):
        """Connectivity callback of a channel, from a gRPC thread"""
        if channel in (self.channel, self.rw.channel, self.amb.channel):
            self.links[key] = state.name if hasattr(state, "name") else str(state)

    def on_connect(self):
        host = self.ip_edit.text().strip()
        if not host:
            self.status.showMessage("Connect: needs the rig IP")
            return
        self.connect(f"{host}:{self.hw_port_spin.value()}", f"{host}:{self.rw_port_spin.value()}",
                     f"{host}:{self.amb_port_spin.value()}")

    # hardware streams, one thread each

    def _listen(self, topic):
        method, request = TOPICS[topic]
        while self.running:
            stub = self.stub
            try:
                stream = getattr(stub, method)(request())
                self.streams[topic] = stream
                for msg in stream:
                    with self.lock:
                        if stub is not self.stub:
                            break  # Connect switched nodes, drop the old one's messages
                        self.latest[topic] = (time.time_ns(), msg)
                        self.counts[topic] += 1
                        self.errors[topic] = None
            except (grpc.RpcError, ValueError) as error:  # ValueError: Connect closed this channel
                if not self.running:
                    return
                with self.lock:
                    if stub is self.stub:
                        self.errors[topic] = error.code().name if isinstance(error, grpc.RpcError) else "closed"
            if stub is self.stub:
                time.sleep(1.0)  # the node is gone or restarting, try again

    # commands, one thread each

    def _in_thread(self, text, run):
        """Runs run() in its own thread, its returned text goes to the status bar"""
        self.status.showMessage(f"{text} ...")
        threading.Thread(target=lambda: self.results.put(run()), daemon=True).start()

    def _command(self, text, method, request):
        """One unary command to the hardware node"""
        stub = self.stub

        def run():
            try:
                getattr(stub, method)(request, timeout=COMMAND_TIMEOUT)
            except grpc.RpcError as error:
                return f"{text}: refused, {error.code().name}: {error.details()}"
            return f"{text}: sent"

        self._in_thread(text, run)

    def on_abs(self, k):
        dist, speed, acc = self.abs_spins[k].value(), self.speed_spins[k].value(), self.acc_spins[k].value()
        self._command(f"M{k + 1} go to {dist:g} m at {speed} RPM", "SetMassPosition",
                      hardware_pb2.MassPositionCommand(motor_id=k + 1, position=dist, speed=speed, acc=acc))

    def on_rel(self, k):
        dist, speed, acc = self.rel_spins[k].value(), self.speed_spins[k].value(), self.acc_spins[k].value()
        self._command(f"M{k + 1} move {dist:+g} m at {speed} RPM", "SetMassRelative",
                      hardware_pb2.MassRelativeCommand(motor_id=k + 1, distance=dist, speed=speed, acc=acc))

    def on_stop(self, k):
        acc = self.acc_spins[k].value()
        self._command(f"M{k + 1} stop (acc {acc})", "MassStop", hardware_pb2.MassStopCommand(motor_id=k + 1, acc=acc))

    def on_stop_all(self):
        """No question first: AMB, all 4 masses and the wheels stop at once"""
        self._command("STOP ALL masses", "MassStop", hardware_pb2.MassStopCommand())
        for client in (self.rw, self.amb):
            threading.Thread(target=lambda c=client: self.results.put(c.stop()), daemon=True).start()

    def on_home_all(self):
        W = self.QtWidgets
        answer = W.QMessageBox.question(self.window, "Home all", "Send all 4 masses home?")
        if answer == W.QMessageBox.StandardButton.Yes:
            self._command("Home all", "MassGoHome", hardware_pb2.MassGoHomeCommand())

    # mode and goals

    def _show_mode(self):
        """The goal buttons of the modes switched on only, and their panels.
        With none on (Idle) the RW panels show, disabled"""
        for widget in (self.hover_button, self.moveto_button, self.manual_button):
            widget.setEnabled("RW" in self.active)
        self.balance_button.setEnabled("AMB" in self.active)
        shown = self.active or {"RW"}
        for mode, boxes in self.mode_panels.items():
            for box in boxes:
                box.setVisible(mode in shown)
        for mode in ("RW", "AMB"):
            self.mode_buttons[mode].setChecked(mode in self.active)

    def on_mode(self, mode, on):
        """RW and AMB switch on and off on their own, so Hover can hold the
        attitude while AMB moves the masses. Switching one off goes through its
        Stop. Idle switches both off

        Args:
            mode (str): "Idle", "RW" or "AMB"
            on (bool): the RW or AMB button is checked now
        """
        stops = {"RW": self.rw.stop, "AMB": self.amb.stop}
        leaving = set(self.active) if mode == "Idle" else (set() if on else {mode} & self.active)
        for name in sorted(leaving):
            self._in_thread(f"Leaving {name} mode, {name} Stop", stops[name])
        self.active -= leaving
        if mode != "Idle" and on:
            self.active.add(mode)
        self._show_mode()

    def on_use_attitude(self):
        """The roll, pitch of now as the AMB setpoint"""
        with self.lock:
            att = self.latest["attitude"]
        if att is None:
            self.status.showMessage("Use current: no attitude yet")
            return
        for widget, angle in zip(self.amb_spins, (att[1].roll, att[1].pitch)):
            widget.setValue(math.degrees(angle))
        self.status.showMessage("AMB setpoint = the roll, pitch of now")

    def on_balance(self):
        self.amb_setpoint_deg = tuple(widget.value() for widget in self.amb_spins)
        roll, pitch = (math.radians(value) for value in self.amb_setpoint_deg)
        lqi = self.amb_lqi.isChecked()
        self.amb.execute(amb_control_pb2.AMBGoal(
            roll=roll, pitch=pitch, controller=amb_control_pb2.AMB_LQI if lqi else amb_control_pb2.AMB_MPC,
            post_balance=not lqi and self.amb_post_balance.isChecked(),
        ))
        self.status.showMessage(f"AMB Balance sent, {'LQI' if lqi else 'MPC'}")

    def on_amb_stop(self):
        self._in_thread("AMB Stop", self.amb.stop)

    def on_hover(self):
        self.rw.execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_HOVER))
        with self.lock:
            att = self.latest["attitude"]
        # the node holds the yaw it has when the goal starts, about this one
        self.setpoint_deg = (0.0, 0.0, math.nan if att is None else math.degrees(att[1].yaw))
        self.status.showMessage("RW Hover sent")

    def on_moveto(self):
        roll, pitch, yaw = (math.radians(widget.value()) for widget in self.setpoint_spins)
        self.rw.execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MOVETO, roll=roll, pitch=pitch, yaw=yaw))
        self.setpoint_deg = tuple(widget.value() for widget in self.setpoint_spins)
        self.status.showMessage("RW Moveto sent")

    def on_manual(self):
        torques = [widget.value() for widget in self.manual_spins]
        self.rw.execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MANUAL, **{
            f"torque_motor{k}": t for k, t in enumerate(torques, 1)}))
        self.setpoint_deg = (math.nan,) * 3  # no goal attitude
        self.status.showMessage(f"RW Manual sent, {' '.join(f'{t:+.3f}' for t in torques)} Nm")

    def on_rw_stop(self):
        self._in_thread("RW Stop", self.rw.stop)

    def on_set_gains(self):
        wn = [widget.value() for widget in self.wn_spins]
        zeta = [widget.value() for widget in self.zeta_spins]
        gains = rw_control_pb2.PDGains(wn_x=wn[0], wn_y=wn[1], wn_z=wn[2],
                                       zeta_x=zeta[0], zeta_y=zeta[1], zeta_z=zeta[2])
        rw = self.rw
        self._in_thread("Set PD gains", lambda: rw.set_gains(gains))

    # window

    @staticmethod
    def _fmt(value, spec):
        return "---" if math.isnan(value) else format(value, spec)

    def _stream_text(self, topic, entry, error):
        if error is not None:
            return f"{error}, retrying" if error != "connecting" else "connecting"
        arrival_ns, msg = entry
        # from another machine, this includes the clock offset to the rig
        age_ms = (arrival_ns - msg.header.stamp.ToNanoseconds()) / 1e6
        return f"{self.rates[topic]:.0f} Hz   ·   seq {msg.header.seq}   ·   age {age_ms:.1f} ms"

    def _show_links(self):
        colors = {"READY": GREEN, "CONNECTING": ORANGE, "TRANSIENT_FAILURE": RED, "IDLE": GRAY, "SHUTDOWN": GRAY}
        names = {"READY": "connected", "CONNECTING": "connecting", "TRANSIENT_FAILURE": "no answer",
                 "IDLE": "idle", "SHUTDOWN": "closed"}
        for key, text in (("hw", "Hardware"), ("rw", "RW control"), ("amb", "AMB")):
            state = self.links[key]
            self.link_labels[key].setText(
                f"<span style='color:{colors.get(state, GRAY)}; font-size:16px'>●</span> "
                f"{text} <span style='color:{MUTED}'>{names.get(state, state.lower())}</span>")

    def _show_goal(self, key, client, state_name, labels):
        """The parts every goal status has: state chip, reason (red on a
        fault), stream. Returns (status, running)"""
        status, age, error = client.snapshot()
        if status is not None:
            state = state_name(status.state)
            if state != self.shown_state[key]:
                self.chips[key].setText(state)
                color = STATE_COLORS.get(state, GRAY)
                self.chips[key].setStyleSheet(f"color: {color}; border-left: 4px solid {color};")
                self.shown_state[key] = state
            labels["reason"].setText(status.reason or "-")
            fault = state == "STOP" and status.reason not in ("", "Stop command", "goal stream closed")
            labels["reason"].setStyleSheet(f"color: {RED};" if fault else "")
        running = status is not None and state != "STOP"
        if error is not None:
            labels["stream"].setText(error)
        elif running and age > STATUS_STALE:
            labels["stream"].setText(f"no status for {age:.1f} s")
        elif status is not None:
            labels["stream"].setText(f"seq {status.header.seq}")
        return status, running

    def _show_amb(self):
        labels = self.amb_status_labels
        status, running = self._show_goal("amb", self.amb, lambda state: amb_control_pb2.AMBState.Name(
            state).removeprefix("AMB_"), labels)
        if status is not None:
            controller = amb_control_pb2.AMBController.Name(status.controller).removeprefix("AMB_")
            labels["cycle"].setText("centering at 0.20 m" if status.centering else f"{controller} {status.cycle}")
            labels["tracking"].setText("yes" if status.tracking else "no, holding targets")
            labels["tracking"].setStyleSheet("" if status.tracking else f"color: {ORANGE};")
            labels["estimate"].setText(f"{math.degrees(status.roll_est):+.2f} {math.degrees(status.pitch_est):+.2f}")
            labels["targets"].setText(" ".join(f"{d:.3f}" for d in status.targets) or "-")
            labels["busy"].setText(" ".join(f"M{k}" for k in status.busy) or "-")
        return status, running

    def _show_rw(self):
        labels = self.rw_status_labels
        status, running = self._show_goal("rw", self.rw, lambda state: rw_control_pb2.RWState.Name(
            state).removeprefix("RW_"), labels)
        if status is not None:
            labels["holding"].setText("yes" if status.holding else "no")
            labels["holding"].setStyleSheet(f"color: {GREEN};" if status.holding else "")
            labels["goal"].setText(str(status.goal))
            labels["torque"].setText(" ".join(f"{1000 * t:+.2f}" for t in (status.torque_x, status.torque_y,
                                                                          status.torque_z)))
        return status, running

    def _plot(self, latest, status, running, amb_status, amb_running):
        """One sample per graph from the newest messages, NaN until the first came"""
        att, tele, masses = latest["attitude"], latest["rwtele"], latest["massdist"]
        setpoint = self.setpoint_deg if running else (math.nan,) * 3  # no goal, no setpoint line
        self.plots["attitude"].add(((math.nan,) * 3 if att is None else
                                    tuple(math.degrees(getattr(att[1], f)) for f in ("roll", "pitch", "yaw")))
                                   + setpoint)
        self.plots["rpm"].add((math.nan,) * 4 if tele is None else tuple(m.rpm for m in tele[1].motors))
        self.plots["wheel_torque"].add((math.nan,) * 4 if tele is None else
                                       tuple(1000 * m.torque for m in tele[1].motors))
        self.plots["torque"].add((math.nan,) * 3 if status is None else
                                 tuple(1000 * t for t in (status.torque_x, status.torque_y, status.torque_z)))
        targets = tuple(amb_status.targets) if amb_running and len(amb_status.targets) == 4 else (math.nan,) * 4
        self.plots["masses"].add(((math.nan,) * 4 if masses is None else
                                  (masses[1].dist_one, masses[1].dist_two, masses[1].dist_three,
                                   masses[1].dist_four)) + targets)
        for plot in self.plots.values():
            plot.draw()

    def tick(self):
        with self.lock:
            latest, counts, errors = dict(self.latest), dict(self.counts), dict(self.errors)
        now = time.monotonic()
        if now - self.rate_time >= 1.0:
            for topic in TOPICS:
                self.rates[topic] = (counts[topic] - self.rate_counts[topic]) / (now - self.rate_time)
            self.rate_counts, self.rate_time = counts, now

        if latest["attitude"] is not None:
            msg = latest["attitude"][1]
            for field, widget in self.att_labels.items():
                widget.setText(self._fmt(math.degrees(getattr(msg, field)), "+.2f"))
        self.att_stream.setText(self._stream_text("attitude", latest["attitude"], errors["attitude"])
                                if latest["attitude"] else errors["attitude"] or "connecting")

        if latest["rwtele"] is not None:
            msg = latest["rwtele"][1]
            for motor, row in zip(msg.motors, self.wheel_labels):
                for widget, value, spec in zip(row, (motor.rpm, 1000 * motor.torque, motor.power, motor.vin),
                                               (".0f", "+.1f", ".2f", ".2f")):
                    widget.setText(self._fmt(value, spec))
        self.rw_stream.setText(self._stream_text("rwtele", latest["rwtele"], errors["rwtele"])
                               if latest["rwtele"] else errors["rwtele"] or "connecting")

        if latest["massdist"] is not None:
            msg = latest["massdist"][1]
            for widget, position in zip(self.mass_labels, (msg.dist_one, msg.dist_two, msg.dist_three,
                                                           msg.dist_four)):
                widget.setText(self._fmt(position, "+.4f"))
        self.mass_stream.setText(self._stream_text("massdist", latest["massdist"], errors["massdist"])
                                 if latest["massdist"] else errors["massdist"] or "connecting")

        self._show_links()
        status, running = self._show_rw()
        amb_status, amb_running = self._show_amb()
        self._show_attitude(latest["attitude"], status, running, amb_running)
        self._show_engaged(status, running, amb_status, amb_running)
        self._plot(latest, status, running, amb_status, amb_running)
        while True:
            try:
                self.status.showMessage(self.results.get_nowait())
            except queue.Empty:
                break

    def _show_engaged(self, status, running, amb_status, amb_running):
        """RW and AMB in the readouts: green while a goal runs, gray when off"""
        rw = amb = f"<span style='color:{GRAY}'>off</span>"
        if status is not None:
            state = rw_control_pb2.RWState.Name(status.state).removeprefix("RW_")
            detail = " holding" if status.holding else ""
            rw = f"<span style='color:{STATE_COLORS.get(state, GRAY) if running else GRAY}'>{state.lower()}{detail}</span>"
        if amb_status is not None:
            if amb_running:
                step = "centering" if amb_status.centering else f"step {amb_status.cycle}"
                amb = f"<span style='color:{GREEN}'>running, {step}</span>"
            else:
                amb = f"<span style='color:{GRAY}'>stopped</span>"
        self.engaged_labels["rw"].setText(f"<span style='color:{MUTED}'>Reaction wheels</span>&nbsp;&nbsp;{rw}")
        self.engaged_labels["amb"].setText(f"<span style='color:{MUTED}'>Mass balancing</span>&nbsp;&nbsp;{amb}")

    def _show_attitude(self, att, status, running, amb_running):
        """The attitude indicator and the goal readouts: the RW goal while
        Hover or Moveto runs, else the AMB setpoint while Balance runs"""
        target = None
        if running and status.state in (rw_control_pb2.RW_HOVER, rw_control_pb2.RW_MOVETO):
            target = self.setpoint_deg
        elif amb_running:
            target = (*self.amb_setpoint_deg, math.nan)
        for field, value in zip(("roll", "pitch", "yaw"), target or (math.nan,) * 3):
            self.target_labels[field].setText("" if math.isnan(value) else f"goal {value:+.2f}")
        if att is not None:
            msg = att[1]
            self.adi.set_state(*(math.degrees(getattr(msg, f)) for f in ("roll", "pitch", "yaw")), target)

    def run(self):
        self.window.show()
        self.app.exec()

    def close(self):
        """Closes the window, see _shutdown"""
        self.window.close()
        self.app.quit()

    def _shutdown(self):
        """Cancels the goal streams (the wheels and the masses stop) and every hardware stream"""
        if not self.running:
            return
        self.running = False
        self.timer.stop()
        self.rw.close()
        self.amb.close()
        for stream in list(self.streams.values()):
            stream.cancel()
        self.channel.close()


def main():
    parser = argparse.ArgumentParser(description="UI node of the HIL rig")
    parser.add_argument("--host", default="localhost", help="address of the machine running the nodes")
    parser.add_argument("--hw-port", type=int, default=HW_PORT, help="hardware node port")
    parser.add_argument("--rw-port", type=int, default=RW_PORT, help="RW control node port")
    parser.add_argument("--amb-port", type=int, default=AMB_PORT, help="AMB control node port")
    args = parser.parse_args()
    UINode(f"{args.host}:{args.hw_port}", f"{args.host}:{args.rw_port}", f"{args.host}:{args.amb_port}").run()


if __name__ == "__main__":
    main()
