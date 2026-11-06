"""The attitude indicator (ADI) of the UI window"""

import math

from .theme import BORDER, FIELD, FONT_NARROW, GROUND, MUTED, SKY, TARGET, TEXT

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
            self.target = (
                None  # roll, pitch, yaw (deg, yaw may be NaN), None without a goal
            )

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
                        p.drawText(
                            QRectF(x, y - 8, 18, 16),
                            Qt.AlignmentFlag.AlignCenter,
                            str(abs(deg)),
                        )
            p.restore()

            if self.target is not None:
                t_roll, t_pitch = self.target[0], self.target[1]
                p.save()
                p.translate(c)
                p.rotate(
                    -t_roll
                )  # where the horizon is at the target: bring the white line onto it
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
            p.drawPolygon(
                QtGui.QPolygonF(
                    [QPointF(0, -r + 2), QPointF(-7, -r + 14), QPointF(7, -r + 14)]
                )
            )
            p.restore()
            if self.target is not None:
                p.save()
                p.translate(c)
                p.rotate(-self.target[0])
                p.setBrush(QtGui.QColor(TARGET))
                p.drawPolygon(
                    QtGui.QPolygonF(
                        [QPointF(0, -r - 4), QPointF(-6, -r - 15), QPointF(6, -r - 15)]
                    )
                )
                p.restore()

            # the rig symbol, fixed: wings and a center dot
            wing = r * 0.42
            for pen_color, width in (("#101010", 7), ("#ffd23f", 4)):
                p.setPen(
                    QtGui.QPen(
                        QtGui.QColor(pen_color),
                        width,
                        Qt.PenStyle.SolidLine,
                        Qt.PenCapStyle.RoundCap,
                    )
                )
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
                p.drawLine(
                    QPointF(x, tape.top()),
                    QPointF(x, tape.top() + (10 if deg % 30 == 0 else 5)),
                )
                if deg % 30 == 0:
                    p.setPen(QtGui.QColor(TEXT))
                    p.drawText(
                        QRectF(x - 20, tape.top() + 11, 40, 18),
                        Qt.AlignmentFlag.AlignCenter,
                        str((deg + 180) % 360 - 180),
                    )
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
