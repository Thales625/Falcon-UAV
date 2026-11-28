from PyQt6.QtWidgets import QWidget, QCheckBox, QVBoxLayout
from PyQt6.QtGui import QPainter, QColor, QPen, QLinearGradient
from PyQt6.QtCore import Qt

class ThrusterCanvas(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.value = 0.0
        self.using_mouse = False
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def mousePressEvent(self, event):
        self.using_mouse = True
        self._setFromY(event.position().y())

    def mouseMoveEvent(self, event):
        self._setFromY(event.position().y())

    def mouseReleaseEvent(self, event):
        self.using_mouse = False

    def _setFromY(self, y):
        margin = 40
        top = margin
        bottom = self.height() - margin
        if bottom <= top:
            return

        y = max(top, min(bottom, y))
        self.value = (bottom - y) / (bottom - top)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)

        w = self.width()
        h = self.height()

        track_x = w // 2
        margin = 40
        top = margin
        bottom = h - margin
        track_height = bottom - top

        # TRACK
        track_width = 12
        p.setPen(Qt.PenStyle.NoPen)

        grad = QLinearGradient(0, bottom, 0, top)
        grad.setColorAt(0.0, QColor("#00cc44"))
        grad.setColorAt(0.70, QColor("#00cc44"))
        grad.setColorAt(0.70, QColor("#ffcc00"))
        grad.setColorAt(0.90, QColor("#ffcc00"))
        grad.setColorAt(0.90, QColor("#ff3333"))
        grad.setColorAt(1.00, QColor("#ff3333"))

        p.setBrush(grad)
        p.drawRoundedRect(track_x - track_width // 2, top, track_width, track_height, 6, 6)

        # VALUES MARKS
        p.setPen(QPen(QColor("#BBBBBB"), 1))
        for pct in range(0, 101, 10):
            y = bottom - (pct / 100) * track_height
            tick = 12 if pct % 20 == 0 else 6
            p.drawLine(track_x + 15, int(y), track_x + 15 + tick, int(y))

            if pct % 20 == 0:
                p.drawText(track_x + 35, int(y) + 5, f"{pct}")

        # THROTTLE
        handle_y = bottom - self.value * track_height
        lever_grad = QLinearGradient(0, handle_y - 18, 0, handle_y + 18)
        lever_grad.setColorAt(0, QColor("#D0D0D0"))
        lever_grad.setColorAt(0.5, QColor("#808080"))
        lever_grad.setColorAt(1, QColor("#404040"))

        p.setBrush(lever_grad)
        p.setPen(QPen(QColor("#DDDDDD"), 2))
        p.drawRoundedRect(15, int(handle_y - 18), w - 30, 36, 10, 10)

        # DISPLAY
        thrust_pct = int(self.value * 100)
        p.setPen(QColor("#000000"))
        p.drawText(0, int(handle_y - 10), w, 20, Qt.AlignmentFlag.AlignCenter, f"{thrust_pct:03d}%")


class ThrusterWidget(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)

        self.enable_controller = True

        self.setMinimumSize(120, 350)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 5)
        layout.setSpacing(4)

        self.canvas = ThrusterCanvas(self)
        layout.addWidget(self.canvas, stretch=1)

        self.checkbox = QCheckBox("Enable Controller")
        self.checkbox.setChecked(self.enable_controller)
        self.checkbox.clicked.connect(self.set_enable_controller)
        layout.addWidget(self.checkbox, alignment=Qt.AlignmentFlag.AlignCenter)

    @property
    def value(self) -> float:
        return self.canvas.value

    def value_from_controller(self, value:float):
        if self.enable_controller and not self.canvas.using_mouse:
            self.canvas.value = value
            self.canvas.update()

    def set_enable_controller(self, checked:bool):
        self.enable_controller = checked