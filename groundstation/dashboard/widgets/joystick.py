from PyQt6.QtWidgets import QWidget, QCheckBox, QVBoxLayout
from PyQt6.QtGui import QPainter, QColor, QPen
from PyQt6.QtCore import Qt, QPointF
import math

class JoystickCanvas(QWidget):
    BASE_RADIUS = 70
    STICK_RADIUS = 25

    def __init__(self, parent=None):
        super().__init__(parent)
        self.value = (0.0, 0.0)
        self.using_mouse = False
        self.stick_pos = QPointF(0, 0)
        self.setMinimumSize(160, 160)

    def mousePressEvent(self, event):
        self.using_mouse = True
        self._update_stick(event.position())

    def mouseMoveEvent(self, event):
        self._update_stick(event.position())

    def mouseReleaseEvent(self, event):
        self.using_mouse = False
        self.stick_pos = QPointF(0, 0)
        self.value = (0.0, 0.0)
        self.update()

    def _update_stick(self, pos):
        center = QPointF(self.width() / 2, self.height() / 2)
        delta = pos - center
        dist = math.hypot(delta.x(), delta.y())

        if dist > self.BASE_RADIUS:
            scale = self.BASE_RADIUS / dist
            delta = QPointF(delta.x() * scale, delta.y() * scale)

        self.stick_pos = delta

        x = delta.x() / self.BASE_RADIUS
        y = delta.y() / self.BASE_RADIUS
        self.value = (x, y)

        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        center = QPointF(self.width() / 2, self.height() / 2)

        # BASE
        painter.setPen(QPen(QColor("#555"), 3))
        painter.setBrush(QColor("#222"))
        painter.drawEllipse(center, self.BASE_RADIUS, self.BASE_RADIUS)

        # STICK
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#00AAFF"))
        painter.drawEllipse(center + self.stick_pos, self.STICK_RADIUS, self.STICK_RADIUS)


class JoystickWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)

        self.enable_controller = True

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 5)
        layout.setSpacing(4)

        self.canvas = JoystickCanvas(self)
        layout.addWidget(self.canvas, stretch=1)

        self.checkbox = QCheckBox("Enable Controller")
        self.checkbox.setChecked(self.enable_controller)
        self.checkbox.toggled.connect(self.set_enable_controller)
        layout.addWidget(self.checkbox, alignment=Qt.AlignmentFlag.AlignCenter)

    @property
    def value(self) -> tuple[float, float]:
        return self.canvas.value

    def value_from_controller(self, value:tuple[float, float]):
        if self.enable_controller and not self.canvas.using_mouse:
            self.canvas.value = (value[0], value[1])
            self.canvas.stick_pos = QPointF(value[0]*self.canvas.BASE_RADIUS, value[1]*self.canvas.BASE_RADIUS)
            self.canvas.update()

    def set_enable_controller(self, checked:bool):
        self.enable_controller = checked