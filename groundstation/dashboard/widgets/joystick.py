from PyQt6.QtWidgets import QWidget
from PyQt6.QtGui import QPainter, QColor, QPen
from PyQt6.QtCore import Qt, QPointF, pyqtSignal
import math

from joystick import Joystick

class JoystickWidget(QWidget):
    moved = pyqtSignal(float, float)

    BASE_RADIUS = 70
    STICK_RADIUS = 25

    def __init__(self):
        super().__init__()

        # joystick
        self.using_mouse = False
        self.joy_comm = Joystick()

        # canvas
        self.stick_pos = QPointF(0, 0)

        self.setMinimumSize(100, 100)

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        center = QPointF(self.width()/2, self.height()/2)

        # BASE
        painter.setPen(QPen(QColor("#555"), 3))
        painter.setBrush(QColor("#222"))
        painter.drawEllipse(center, self.BASE_RADIUS, self.BASE_RADIUS)

        # STICK
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#00AAFF"))
        painter.drawEllipse(center + self.stick_pos, self.STICK_RADIUS, self.STICK_RADIUS)

    def mouseMoveEvent(self, event):
        self._update_stick(event.position())

    def mousePressEvent(self, event):
        self.using_mouse = True
        self._update_stick(event.position())

    def mouseReleaseEvent(self, event):
        self.using_mouse = False
        self.stick_pos = QPointF(0, 0)
        self.moved.emit(0.0, 0.0)
        self.update()

    def _update_stick(self, pos):
        center = QPointF(self.width()/2, self.height()/2)
        delta = pos - center
        dist = math.hypot(delta.x(), delta.y())

        if dist > self.BASE_RADIUS:
            scale = self.BASE_RADIUS / dist
            delta = QPointF(delta.x() * scale, delta.y() * scale)

        self.stick_pos = delta

        x = delta.x() / self.BASE_RADIUS
        y = delta.y() / self.BASE_RADIUS

        self.moved.emit(x, y)
        self.update()

    def tick(self):
        # get esp32 joystick info
        if not self.using_mouse and self.joy_comm.esp_serial.connected:
            pos = self.joy_comm.request_package()
            if pos is not None and len(pos) == 2:
                # invert axis
                pos[0] = -pos[0]
                pos[1] = -pos[1]

                # validate range
                if math.isnan(pos[0]) or pos[0] < -1.0 or pos[0] > 1.0: return
                if math.isnan(pos[1]) or pos[1] < -1.0 or pos[1] > 1.0: return

                self.stick_pos = QPointF(pos[0]*self.BASE_RADIUS, pos[1]*cls.BASE_RADIUS)
                self.moved.emit(pos[0], pos[1])
                self.update()
