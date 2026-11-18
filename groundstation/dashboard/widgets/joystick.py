from PyQt6.QtWidgets import QWidget
from PyQt6.QtGui import QPainter, QColor, QPen
from PyQt6.QtCore import Qt, QPointF, pyqtSignal

from joystick import Joystick

import math

class JoystickWidget(QWidget):
    moved = pyqtSignal(float, float)

    def __init__(self, parent=None):
        super().__init__(parent)

        self.joy_comm = Joystick() # DEBUG
        self.joy_comm.connect(port="/dev/ttyUSB1")

        self.setMinimumSize(180, 180)

        self.stick_pos = QPointF(0, 0)

        self.base_radius = 70
        self.stick_radius = 25

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        center = QPointF(self.width()/2, self.height()/2)

        # BASE
        painter.setPen(QPen(QColor("#555"), 3))
        painter.setBrush(QColor("#222"))
        painter.drawEllipse(center, self.base_radius, self.base_radius)

        # STICK
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#00AAFF"))

        painter.drawEllipse(center + self.stick_pos, self.stick_radius, self.stick_radius)

    def mouseMoveEvent(self, event):
        self._update_stick(event.position())

    def mousePressEvent(self, event):
        self._update_stick(event.position())

    def mouseReleaseEvent(self, event):
        self.stick_pos = QPointF(0, 0)
        self.moved.emit(0.0, 0.0)
        self.update()

    def _update_stick(self, pos):
        center = QPointF(self.width()/2, self.height()/2)

        delta = pos - center

        dist = math.hypot(delta.x(), delta.y())

        if dist > self.base_radius:
            scale = self.base_radius / dist

            delta = QPointF(delta.x() * scale, delta.y() * scale)

        self.stick_pos = delta

        x =  delta.x() / self.base_radius
        y = -delta.y() / self.base_radius

        self.moved.emit(x, y)

        self.update()

    def tick(self):
        if self.joy_comm.enabled:
            pos = self.joy_comm.request_package()
            if pos is not None and len(pos) == 2 :
                # validate range
                if math.isnan(pos[0]) or pos[0] < -1.0 or pos[0] > 1.0: return
                if math.isnan(pos[1]) or pos[1] < -1.0 or pos[1] > 1.0: return

                self.stick_pos = QPointF(pos[0]*self.base_radius, pos[1]*self.base_radius)
                self.moved.emit(pos[0], pos[1])
                self.update()
