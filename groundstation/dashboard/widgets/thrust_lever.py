from PyQt6.QtWidgets import QWidget
from PyQt6.QtGui import QPainter, QColor, QPen, QLinearGradient
from PyQt6.QtCore import Qt, pyqtSignal

class ThrustLeverWidget(QWidget):
    thrust = pyqtSignal(float)

    def __init__(self, parent=None):
        super().__init__(parent)

        self.value = 0.0

        self.setMinimumSize(120, 350)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)

    def keyPressEvent(self, event:QKeyEvent):
        key = event.key()
        value = None
        if key >= 48 and key <= 57:
            value = (key-48)/9.0
        elif key == Qt.Key.Key_Space:
            value = 0.0
            print("ZERO THROTTLE")

        if value is not None:
            self.value = value
            self.thrust.emit(self.value)
            self.update()

        super().keyPressEvent(event)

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

        # BACKGROUND
        # p.fillRect(self.rect(), QColor("#181818"))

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

        # p.setPen(QColor("#00FF66"))
        p.setPen(QColor("#000000"))

        p.drawText(0, int(handle_y-10), w, 20, Qt.AlignmentFlag.AlignCenter, f"{thrust_pct:03d}%")

    def mousePressEvent(self, event):
        self._setFromY(event.position().y())

    def mouseMoveEvent(self, event):
        if event.buttons() & Qt.MouseButton.LeftButton:
            self._setFromY(event.position().y())

    def _setFromY(self, y):
        margin = 40

        top = margin
        bottom = self.height() - margin

        y = max(top, min(bottom, y))

        self.value = (bottom - y ) / (bottom - top)

        self.thrust.emit(self.value)

        self.update()