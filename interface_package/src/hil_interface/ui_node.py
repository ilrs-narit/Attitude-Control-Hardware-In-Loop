"""UI node of the hardware-in-the-loop rig: one Tkinter window, runs on any
machine that reaches the rig over the network. Needs python3-tk, grpcio and
protobuf only, none of the hardware libraries. From interface_package/:

    python -m hil_interface.ui_node                        # nodes on this machine
    python -m hil_interface.ui_node --host 192.168.68.65   # nodes on the rig
    python -m hil_interface.ui_node --host 192.168.68.65 --hw-port 50051 --rw-port 50052

The Connection bar on top of the window changes the rig IP and the ports
without restarting: Connect (or Enter) switches to the new address.

The lines of the system diagram:
    #9  Telemetry              SubscribeAttitude, SubscribeRWTele, SubscribeMassDist (hardware node)
    #10 Manual mass position   SetMassPosition, SetMassRelative, MassGoHome, MassStop (hardware node)
    #5  RW config              SetPDGains (RW control node)
    #6  RW status              the Execute stream of the running goal, Stop (RW control node)

The UI owns Idle and the mode selection (state machine slide). Leaving RW mode
sends Stop first. AMB mode waits for the AMB node. Only the RW control node
sets wheel torques, the UI never does. STOP ALL (Esc) stops the masses and the
wheels. Closing the window cancels the goal stream, which stops the wheels.
"""

import argparse
import collections
import math
import queue
import threading
import time

import grpc

from .grpc_gen import hardware_pb2, hardware_pb2_grpc, rw_control_pb2, rw_control_pb2_grpc

# the node ports and limits, not imported: hardware_node imports the hardware
# libraries and rw_control_node the control libraries, this machine has neither
HW_PORT = 50051  # hardware_node.GRPC_PORT
RW_PORT = 50052  # rw_control_node.GRPC_PORT
DEFAULT_SPEED = 3000  # mass rpm, hardware_node.DEFAULT_SPEED
COMMAND_TIMEOUT = 2.0  # s for one unary command
STATUS_STALE = 0.5  # s without an RW status while a goal runs before the window says so

# per topic: the stub method name and its request message
TOPICS = {
    "attitude": ("SubscribeAttitude", hardware_pb2.AttitudeSubscribeRequest),
    "massdist": ("SubscribeMassDist", hardware_pb2.MassDistSubscribeRequest),
    "rwtele": ("SubscribeRWTele", hardware_pb2.RWTeleSubscribeRequest),
}


class RWClient:
    """The UI side of the RW control node, no Tkinter: one goal stream at a
    time, its newest status. The window reads snapshot() every refresh.
    """

    def __init__(self, host):
        """
        Args:
            host (str): address of the RW control node
        """
        self.channel = grpc.insecure_channel(host)
        self.stub = rw_control_pb2_grpc.RWControlServiceStub(self.channel)
        self.lock = threading.Lock()
        self.stream = None  # the goal stream the window follows
        self.status = None  # newest RWStatus
        self.arrival = None  # time.monotonic of self.status
        self.error = None  # why the last goal was refused or its stream broke

    def execute(self, goal):
        """Starts goal, it replaces the running one. Returns at once, the
        statuses and a refusal come in snapshot()

        Args:
            goal (rw_control_pb2.RWGoal): Hover or Moveto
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
            status = self.stub.Stop(rw_control_pb2.RWStopRequest(), timeout=COMMAND_TIMEOUT)
        except grpc.RpcError as error:
            self.cancel()
            return f"RW Stop: {error.code().name}, goal stream cancelled"
        with self.lock:
            self.status, self.arrival = status, time.monotonic()
        return "RW Stop: wheel torques 0"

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

    def snapshot(self):
        """
        Returns:
            tuple: (newest RWStatus or None, s since it came or None, error or None)
        """
        with self.lock:
            age = None if self.arrival is None else time.monotonic() - self.arrival
            return self.status, age, self.error

    def cancel(self):
        """Cancels the goal stream, the node stops the wheels"""
        with self.lock:
            stream, self.stream = self.stream, None
        if stream is not None:
            stream.cancel()

    def close(self):
        self.cancel()
        self.channel.close()


class Plot:
    """Rolling time plot on a Tk canvas: the last WINDOW s of a few series,
    the y axis fits the data but never spans less than min_span"""

    WINDOW = 10.0  # s shown
    COLORS = ("#d62728", "#2ca02c", "#1f77b4", "#ff7f0e")
    WIDTH, HEIGHT = 400, 190

    def __init__(self, parent, title, names, min_span):
        """
        Args:
            parent: Tk widget the canvas goes in, grid it with self.canvas
            title (str): above the plot, with the unit
            names (tuple): one per series, for the legend
            min_span (float): smallest y range, so sensor noise stays flat

        add() takes one value per name, and may add a setpoint per name after
        them: drawn dashed in the color of its series
        """
        import tkinter as tk

        self.canvas = tk.Canvas(parent, width=self.WIDTH, height=self.HEIGHT, bg="white", highlightthickness=0)
        self.title, self.names, self.min_span = title, names, min_span
        self.samples = collections.deque()  # (time.monotonic, values)

    def add(self, values):
        """One sample of every series, NaN leaves a gap"""
        now = time.monotonic()
        self.samples.append((now, values))
        while now - self.samples[0][0] > self.WINDOW:
            self.samples.popleft()

    def draw(self):
        c = self.canvas
        c.delete("all")
        left, top, right, bottom = 50, 22, self.WIDTH - 6, self.HEIGHT - 16
        c.create_text(4, 3, anchor="nw", text=self.title, font=("TkDefaultFont", 9, "bold"))
        for k, name in enumerate(self.names):
            c.create_text(right - 48 * (len(self.names) - 1 - k), 3, anchor="ne", text=name, fill=self.COLORS[k])
        c.create_rectangle(left, top, right, bottom, outline="#bbb")
        c.create_text(left, bottom + 2, anchor="nw", text=f"-{self.WINDOW:g} s", fill="gray")
        c.create_text(right, bottom + 2, anchor="ne", text="now", fill="gray")
        finite = [v for _, values in self.samples for v in values if math.isfinite(v)]
        if not finite:
            return
        lo, hi = min(finite), max(finite)
        middle, half = (lo + hi) / 2, max(hi - lo, self.min_span) * 0.55
        lo, hi = middle - half, middle + half
        now = self.samples[-1][0]

        def x(t):
            return right - (now - t) / self.WINDOW * (right - left)

        def y(v):
            return bottom - (v - lo) / (hi - lo) * (bottom - top)

        if lo < 0 < hi:
            c.create_line(left, y(0), right, y(0), fill="#ddd")
        c.create_text(left - 3, top, anchor="ne", text=f"{hi:.4g}", fill="gray")
        c.create_text(left - 3, bottom, anchor="se", text=f"{lo:.4g}", fill="gray")
        n = len(self.names)
        for k in range(len(self.samples[-1][1])):
            style = {"fill": self.COLORS[k % n], **({"dash": (4, 3)} if k >= n else {})}  # dashed: a setpoint
            segment = []  # a NaN ends the line, the next value starts a new one
            for t, values in [*self.samples, (None, (math.nan,) * (k + 1))]:
                if math.isfinite(values[k]):
                    segment += (x(t), y(values[k]))
                    continue
                if len(segment) >= 4:
                    c.create_line(*segment, **style)
                segment = []


class UINode:
    """Tkinter window: every topic live, the mass commands, the mode and the
    RW goals.

    One thread per hardware stream keeps the newest message, the window shows
    it every PERIOD_MS. A stream that drops (node stopped) retries once a
    second. The commands run in their own thread, so a slow reply never
    freezes the window. The nodes check the values, a refused command shows
    its reason in the status line.
    """

    PERIOD_MS = 50  # window refresh, 20 Hz

    def __init__(self, hw_host, rw_host, title="HIL rig"):
        """
        Args:
            hw_host (str): address of the hardware node
            rw_host (str): address of the RW control node
            title (str): window title
        """
        import tkinter as tk
        from tkinter import messagebox, ttk

        self.messagebox = messagebox
        self.title = title
        self.channel = self.stub = self.rw = None  # set by connect
        self.running = True
        self.lock = threading.Lock()
        self.latest = {topic: None for topic in TOPICS}  # (arrival ns, message)
        self.counts = {topic: 0 for topic in TOPICS}
        self.errors = {topic: "connecting" for topic in TOPICS}  # None: streaming
        self.streams = {}
        self.rates = {topic: 0.0 for topic in TOPICS}
        self.rate_counts = dict(self.counts)
        self.rate_time = time.monotonic()
        self.results = queue.Queue()  # command results for the Tk thread
        self.active_mode = "Idle"
        self.setpoint_deg = (math.nan,) * 3  # the goal this UI sent last, for the attitude graph

        self.root = tk.Tk()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        bold = ("TkDefaultFont", 9, "bold")
        mono = ("TkFixedFont", 10)

        def value_label(parent, row, column, width=10):
            var = tk.StringVar(value="---")
            ttk.Label(parent, textvariable=var, font=mono, width=width, anchor="e").grid(
                row=row, column=column, padx=6, pady=2)
            return var

        def stream_label(frame, row, columnspan):
            var = tk.StringVar(value="connecting")
            ttk.Label(frame, textvariable=var, foreground="gray").grid(
                row=row, column=0, columnspan=columnspan, sticky="w", padx=6, pady=(4, 0))
            return var

        def entries(parent, row, values, width=7):
            out = []
            for column, value in enumerate(values, 1):
                var = tk.StringVar(value=value)
                ttk.Entry(parent, textvariable=var, width=width).grid(row=row, column=column, padx=3, pady=2)
                out.append(var)
            return out

        # connection: where the nodes run, Connect (or Enter) switches to it
        conn = ttk.LabelFrame(self.root, text="Connection", padding=6)
        conn.grid(row=0, column=0, columnspan=3, sticky="ew", padx=8, pady=4)
        hw_ip, hw_port = hw_host.rsplit(":", 1)
        rw_port = rw_host.rsplit(":", 1)[1]
        self.conn_vars = []
        for text, value, width in (("Rig IP", hw_ip, 16), ("Hardware node port", hw_port, 7),
                                   ("RW control node port", rw_port, 7)):
            ttk.Label(conn, text=text, font=bold).pack(side="left", padx=(6, 2))
            var = tk.StringVar(value=value)
            entry = ttk.Entry(conn, textvariable=var, width=width)
            entry.pack(side="left", padx=(0, 8))
            entry.bind("<Return>", lambda event: self.on_connect())
            self.conn_vars.append(var)
        ttk.Button(conn, text="Connect", command=self.on_connect).pack(side="left", padx=6)

        # attitude
        att = ttk.LabelFrame(self.root, text="Attitude (#9 SubscribeAttitude)", padding=6)
        att.grid(row=1, column=0, sticky="nsew", padx=8, pady=4)
        self.att_vars = {}
        for row, (name, field, unit) in enumerate((
            ("Roll", "roll", "deg"), ("Pitch", "pitch", "deg"), ("Yaw", "yaw", "deg"),
            ("X rate", "x_rate", "deg/s"), ("Y rate", "y_rate", "deg/s"), ("Z rate", "z_rate", "deg/s"),
        )):
            ttk.Label(att, text=name, font=bold).grid(row=row, column=0, sticky="w", padx=6)
            self.att_vars[field] = value_label(att, row, 1)
            ttk.Label(att, text=unit).grid(row=row, column=2, sticky="w")
        self.att_stream = stream_label(att, 6, 3)

        # reaction wheels, telemetry only: the RW control node sets the torques
        wheels = ttk.LabelFrame(self.root, text="Reaction wheels (#9 SubscribeRWTele)", padding=6)
        wheels.grid(row=1, column=1, sticky="nsew", padx=8, pady=4)
        for column, head in enumerate(("Motor", "RPM", "Power (W)", "Vin (V)")):
            ttk.Label(wheels, text=head, font=bold).grid(row=0, column=column, padx=6)
        self.rw_vars = []
        for k in range(4):
            ttk.Label(wheels, text=f"RW{k + 1}").grid(row=k + 1, column=0, padx=6)
            self.rw_vars.append([value_label(wheels, k + 1, column) for column in (1, 2, 3)])
        self.rw_stream = stream_label(wheels, 5, 4)

        # mode and RW control
        control = ttk.LabelFrame(self.root, text="Mode and RW control (#5 SetPDGains, #6 Execute, Stop)",
                                 padding=6)
        control.grid(row=1, column=2, rowspan=2, sticky="nsew", padx=8, pady=4)
        modes = ttk.Frame(control)
        modes.grid(row=0, column=0, columnspan=4, sticky="w")
        ttk.Label(modes, text="Mode", font=bold).pack(side="left", padx=6)
        self.mode = tk.StringVar(value="Idle")
        for mode in ("Idle", "RW", "AMB"):
            ttk.Radiobutton(modes, text=mode, value=mode, variable=self.mode, command=self.on_mode,
                            state="disabled" if mode == "AMB" else "normal").pack(side="left", padx=4)
        ttk.Label(modes, text="(AMB: no node yet)", foreground="gray").pack(side="left", padx=4)

        goal = ttk.Frame(control)
        goal.grid(row=1, column=0, columnspan=4, sticky="w", pady=(6, 0))
        for column, head in enumerate(("", "Roll", "Pitch", "Yaw (deg)")):
            ttk.Label(goal, text=head, font=bold).grid(row=0, column=column)
        self.setpoint_vars = entries(goal, 1, ("0.0", "0.0", "0.0"))
        self.rw_buttons = [
            ttk.Button(goal, text="Moveto", command=self.on_moveto),
            ttk.Button(goal, text="Hover", command=self.on_hover),
        ]
        self.rw_buttons[0].grid(row=1, column=4, padx=3)
        self.rw_buttons[1].grid(row=1, column=5, padx=3)
        ttk.Button(goal, text="RW Stop", command=self.on_rw_stop).grid(row=1, column=6, padx=3)

        status = ttk.Frame(control)
        status.grid(row=2, column=0, columnspan=4, sticky="w", pady=(6, 0))
        self.rw_status_vars = {}
        for row, (name, key) in enumerate((
            ("State", "state"), ("Holding", "holding"), ("Goal", "goal"),
            ("Body torque (mNm)", "torque"), ("Reason", "reason"), ("Stream", "stream"),
        )):
            ttk.Label(status, text=name, font=bold).grid(row=row, column=0, sticky="w", padx=6)
            var = tk.StringVar(value="---")
            ttk.Label(status, textvariable=var, font=mono).grid(row=row, column=1, sticky="w", padx=6)
            self.rw_status_vars[key] = var

        gains = ttk.Frame(control)
        gains.grid(row=3, column=0, columnspan=4, sticky="w", pady=(6, 0))
        for column, head in enumerate(("PD", "x", "y", "z")):
            ttk.Label(gains, text=head, font=bold).grid(row=0, column=column)
        ttk.Label(gains, text="wn (rad/s)").grid(row=1, column=0, sticky="w")
        ttk.Label(gains, text="zeta").grid(row=2, column=0, sticky="w")
        # ReactionWheelControl starts at wn 0.5, zeta 1 on every axis
        self.wn_vars = entries(gains, 1, ("0.5", "0.5", "0.5"))
        self.zeta_vars = entries(gains, 2, ("1.0", "1.0", "1.0"))
        ttk.Button(gains, text="Set gains", command=self.on_set_gains).grid(row=1, column=4, rowspan=2, padx=6)

        # masses: positions and the commands
        mass = ttk.LabelFrame(self.root, text="Masses (#9 SubscribeMassDist, #10 SetMassPosition, "
                                              "SetMassRelative, MassGoHome, MassStop)", padding=6)
        mass.grid(row=2, column=0, columnspan=2, sticky="nsew", padx=8, pady=4)
        heads = ("Servo", "Position (m)", "Speed (RPM)", "Acc", "Absolute (m)", "", "Relative (m)", "", "")
        for column, head in enumerate(heads):
            ttk.Label(mass, text=head, font=bold).grid(row=0, column=column, padx=6)
        self.mass_vars, self.speed_vars, self.acc_vars, self.abs_vars, self.rel_vars = [], [], [], [], []
        for k in range(4):
            row = k + 1
            ttk.Label(mass, text=f"M{k + 1}").grid(row=row, column=0, padx=6)
            self.mass_vars.append(value_label(mass, row, 1))
            row_vars = [tk.StringVar(value=v) for v in (str(DEFAULT_SPEED), "255", "0.0", "0.01")]
            for column, var in zip((2, 3, 4, 6), row_vars):
                ttk.Entry(mass, textvariable=var, width=8).grid(row=row, column=column, padx=4, pady=2)
            ttk.Button(mass, text="Go to", command=lambda i=k: self.on_abs(i)).grid(row=row, column=5, padx=2)
            ttk.Button(mass, text="Move", command=lambda i=k: self.on_rel(i)).grid(row=row, column=7, padx=2)
            ttk.Button(mass, text="Stop", command=lambda i=k: self.on_stop(i)).grid(row=row, column=8, padx=2)
            for store, var in zip((self.speed_vars, self.acc_vars, self.abs_vars, self.rel_vars), row_vars):
                store.append(var)
        bottom = ttk.Frame(mass)
        bottom.grid(row=5, column=0, columnspan=len(heads), sticky="ew", pady=(6, 0))
        tk.Button(bottom, text="STOP ALL (Esc)", bg="#c62828", fg="white", activebackground="#b71c1c",
                  activeforeground="white", command=self.on_stop_all).pack(side="left", padx=6)
        ttk.Button(bottom, text="Home all", command=self.on_home_all).pack(side="left", padx=6)
        self.root.bind("<Escape>", lambda event: self.on_stop_all())
        self.mass_stream = tk.StringVar(value="connecting")
        ttk.Label(bottom, textvariable=self.mass_stream, foreground="gray").pack(side="left", padx=6)

        self.status = tk.StringVar()
        ttk.Label(self.root, textvariable=self.status, padding=8).grid(row=4, column=0, columnspan=3, sticky="w")

        # RW graphs, sampled every refresh
        graphs = ttk.LabelFrame(self.root, text="RW graphs", padding=6)
        graphs.grid(row=3, column=0, columnspan=3, sticky="nsew", padx=8, pady=4)
        self.plots = {
            "attitude": Plot(graphs, "Attitude (deg), dashed: setpoint", ("roll", "pitch", "yaw"), min_span=2.0),
            "rpm": Plot(graphs, "Wheel speed (rpm)", ("RW1", "RW2", "RW3", "RW4"), min_span=100.0),
            "torque": Plot(graphs, "Body torque, RW control (mNm)", ("x", "y", "z"), min_span=2.0),
        }
        for column, plot in enumerate(self.plots.values()):
            plot.canvas.grid(row=0, column=column, padx=4)

        self._set_rw_buttons()
        self.connect(hw_host, rw_host)
        for topic in TOPICS:
            threading.Thread(target=self._listen, args=(topic,), daemon=True).start()
        self.root.after(self.PERIOD_MS, self.tick)

    # connection

    def connect(self, hw_host, rw_host):
        """Connects to the nodes at these addresses and drops the old ones. A
        goal running on the old RW control node stops: its stream is cancelled.

        Args:
            hw_host (str): address of the hardware node, host:port
            rw_host (str): address of the RW control node, host:port
        """
        old_channel, old_rw = self.channel, self.rw
        self.rw = RWClient(rw_host)
        with self.lock:
            self.channel = grpc.insecure_channel(hw_host)
            self.stub = hardware_pb2_grpc.HardwareServiceStub(self.channel)
            self.latest = {topic: None for topic in TOPICS}
            self.errors = {topic: "connecting" for topic in TOPICS}
        for plot in self.plots.values():
            plot.samples.clear()
        for var in self.rw_status_vars.values():
            var.set("---")
        self.setpoint_deg = (math.nan,) * 3
        self.root.title(f"{self.title} - hardware {hw_host}, RW {rw_host}")
        self.status.set(f"Hardware node at {hw_host}, RW control node at {rw_host}")
        if old_rw is not None:
            old_rw.close()
            # ends every stream on it, the listeners subscribe again on the new
            # one. Not stream.cancel(): a listener may already have a new stream there
            old_channel.close()

    def on_connect(self):
        host = self.conn_vars[0].get().strip()
        try:
            ports = [int(var.get()) for var in self.conn_vars[1:]]
        except ValueError:
            ports = []
        if not host or len(ports) != 2 or not all(0 < port < 65536 for port in ports):
            self.status.set("Connect: needs the rig IP and two ports 1-65535")
            return
        self.connect(f"{host}:{ports[0]}", f"{host}:{ports[1]}")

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
        """Runs run() in its own thread, its returned text goes to the status line"""
        self.status.set(f"{text} ...")
        threading.Thread(target=lambda: self.results.put(run()), daemon=True).start()

    def _command(self, text, method, request):
        """One unary command to the hardware node"""
        def run():
            try:
                getattr(self.stub, method)(request, timeout=COMMAND_TIMEOUT)
            except grpc.RpcError as error:
                return f"{text}: refused, {error.code().name}: {error.details()}"
            return f"{text}: sent"

        self._in_thread(text, run)

    def _move_values(self, k, dist_var, what):
        """(dist, speed, acc) from row k, None and a status message if one is not a number"""
        try:
            dist = float(dist_var.get())
            speed = int(self.speed_vars[k].get())
            acc = int(self.acc_vars[k].get())
        except ValueError:
            self.status.set(f"M{k + 1}: {what}, speed and acc must be numbers (speed and acc whole)")
            return None
        if speed < 0 or acc < 0:
            self.status.set(f"M{k + 1}: speed and acc must not be negative")
            return None
        return dist, speed, acc

    def on_abs(self, k):
        values = self._move_values(k, self.abs_vars[k], "absolute position")
        if values:
            dist, speed, acc = values
            self._command(f"M{k + 1} go to {dist:g} m at {speed} RPM", "SetMassPosition",
                          hardware_pb2.MassPositionCommand(motor_id=k + 1, position=dist, speed=speed, acc=acc))

    def on_rel(self, k):
        values = self._move_values(k, self.rel_vars[k], "relative distance")
        if values:
            dist, speed, acc = values
            self._command(f"M{k + 1} move {dist:+g} m at {speed} RPM", "SetMassRelative",
                          hardware_pb2.MassRelativeCommand(motor_id=k + 1, distance=dist, speed=speed, acc=acc))

    def on_stop(self, k):
        try:
            acc = int(self.acc_vars[k].get())
        except ValueError:
            acc = 0  # a stop is never refused for a bad entry, 0 stops at once
        acc = acc if 0 <= acc <= 255 else 0
        self._command(f"M{k + 1} stop (acc {acc})", "MassStop",
                      hardware_pb2.MassStopCommand(motor_id=k + 1, acc=acc))

    def on_stop_all(self):
        """No question first: all 4 masses and the wheels stop at once"""
        self._command("STOP ALL masses", "MassStop", hardware_pb2.MassStopCommand())
        threading.Thread(target=lambda: self.results.put(self.rw.stop()), daemon=True).start()

    def on_home_all(self):
        if self.messagebox.askyesno("Home all", "Send all 4 masses home?", parent=self.root):
            self._command("Home all", "MassGoHome", hardware_pb2.MassGoHomeCommand())

    # mode and RW goals

    def _set_rw_buttons(self):
        state = "normal" if self.active_mode == "RW" else "disabled"
        for button in self.rw_buttons:
            button.configure(state=state)

    def on_mode(self):
        """Leaving a mode goes through its Stop first, then the new mode"""
        mode = self.mode.get()
        if mode == self.active_mode:
            return
        if self.active_mode == "RW":
            self._in_thread("Leaving RW mode, RW Stop", self.rw.stop)
        self.active_mode = mode
        self._set_rw_buttons()

    def on_hover(self):
        self.rw.execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_HOVER))
        self.setpoint_deg = (0.0, 0.0, 0.0)
        self.status.set("RW Hover sent")

    def on_moveto(self):
        try:
            roll, pitch, yaw = (math.radians(float(var.get())) for var in self.setpoint_vars)
        except ValueError:
            self.status.set("Moveto: roll, pitch and yaw must be numbers (deg)")
            return
        self.rw.execute(rw_control_pb2.RWGoal(state=rw_control_pb2.RW_MOVETO, roll=roll, pitch=pitch, yaw=yaw))
        self.setpoint_deg = tuple(math.degrees(angle) for angle in (roll, pitch, yaw))
        self.status.set("RW Moveto sent")

    def on_rw_stop(self):
        self._in_thread("RW Stop", self.rw.stop)

    def on_set_gains(self):
        try:
            wn = [float(var.get()) for var in self.wn_vars]
            zeta = [float(var.get()) for var in self.zeta_vars]
        except ValueError:
            self.status.set("PD gains must be numbers")
            return
        gains = rw_control_pb2.PDGains(wn_x=wn[0], wn_y=wn[1], wn_z=wn[2],
                                       zeta_x=zeta[0], zeta_y=zeta[1], zeta_z=zeta[2])
        self._in_thread("Set PD gains", lambda: self.rw.set_gains(gains))

    # window

    @staticmethod
    def _fmt(value, spec):
        return "---" if math.isnan(value) else format(value, spec)

    def _stream_text(self, topic, entry, error, age_name):
        if error is not None:
            return f"{error}, retrying" if error != "connecting" else "connecting"
        arrival_ns, msg = entry
        # from another machine, this includes the clock offset to the rig
        age_ms = (arrival_ns - msg.header.stamp.ToNanoseconds()) / 1e6
        return f"{self.rates[topic]:5.0f} Hz   seq {msg.header.seq}   {age_name} {age_ms:6.1f} ms"

    def _show_rw(self):
        status, age, error = self.rw.snapshot()
        v = self.rw_status_vars
        if status is not None:
            v["state"].set(rw_control_pb2.RWState.Name(status.state).removeprefix("RW_"))
            v["holding"].set("yes" if status.holding else "no")
            v["goal"].set(str(status.goal))
            v["torque"].set(" ".join(f"{1000 * t:+7.2f}" for t in (status.torque_x, status.torque_y,
                                                                     status.torque_z)))
            v["reason"].set(status.reason or "-")
        running = status is not None and status.state != rw_control_pb2.RW_STOP
        if error is not None:
            v["stream"].set(error)
        elif running and age > STATUS_STALE:
            v["stream"].set(f"no status for {age:.1f} s")
        elif status is not None:
            v["stream"].set(f"seq {status.header.seq}")

    def _plot(self, latest):
        """One sample per graph from the newest messages, NaN until the first came"""
        att, tele = latest["attitude"], latest["rwtele"]
        status = self.rw.snapshot()[0]
        running = status is not None and status.state != rw_control_pb2.RW_STOP
        setpoint = self.setpoint_deg if running else (math.nan,) * 3  # no goal, no setpoint line
        self.plots["attitude"].add(((math.nan,) * 3 if att is None else
                                    tuple(math.degrees(getattr(att[1], f)) for f in ("roll", "pitch", "yaw")))
                                   + setpoint)
        self.plots["rpm"].add((math.nan,) * 4 if tele is None else tuple(m.rpm for m in tele[1].motors))
        self.plots["torque"].add((math.nan,) * 3 if status is None else
                                 tuple(1000 * t for t in (status.torque_x, status.torque_y, status.torque_z)))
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
            for field, var in self.att_vars.items():
                var.set(self._fmt(math.degrees(getattr(msg, field)), "10.3f"))
            self.att_stream.set(self._stream_text("attitude", latest["attitude"], errors["attitude"], "latency"))
        else:
            self.att_stream.set(errors["attitude"] or "connecting")

        if latest["rwtele"] is not None:
            msg = latest["rwtele"][1]
            for motor, row in zip(msg.motors, self.rw_vars):
                for var, value, spec in zip(row, (motor.rpm, motor.power, motor.vin), ("10.1f", "9.2f", "8.2f")):
                    var.set(self._fmt(value, spec))
            self.rw_stream.set(self._stream_text("rwtele", latest["rwtele"], errors["rwtele"], "age"))
        else:
            self.rw_stream.set(errors["rwtele"] or "connecting")

        if latest["massdist"] is not None:
            msg = latest["massdist"][1]
            positions = (msg.dist_one, msg.dist_two, msg.dist_three, msg.dist_four)
            for var, position in zip(self.mass_vars, positions):
                var.set(self._fmt(position, "10.4f"))
            self.mass_stream.set(self._stream_text("massdist", latest["massdist"], errors["massdist"], "age"))
        else:
            self.mass_stream.set(errors["massdist"] or "connecting")

        self._show_rw()
        self._plot(latest)
        while True:
            try:
                self.status.set(self.results.get_nowait())
            except queue.Empty:
                break
        self.root.after(self.PERIOD_MS, self.tick)

    def run(self):
        self.root.mainloop()

    def close(self):
        """Cancels the goal stream (the wheels stop) and every hardware stream"""
        self.running = False
        self.rw.close()
        for stream in list(self.streams.values()):
            stream.cancel()
        self.channel.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="UI node of the HIL rig")
    parser.add_argument("--host", default="localhost", help="address of the machine running the nodes")
    parser.add_argument("--hw-port", type=int, default=HW_PORT, help="hardware node port")
    parser.add_argument("--rw-port", type=int, default=RW_PORT, help="RW control node port")
    args = parser.parse_args()
    UINode(f"{args.host}:{args.hw_port}", f"{args.host}:{args.rw_port}").run()


if __name__ == "__main__":
    main()
