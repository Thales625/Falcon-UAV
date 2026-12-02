from collections import deque
from dataclasses import dataclass
from enum import Enum, auto
from time import monotonic

from PyQt6.QtWidgets import QWidget
from PyQt6.QtGui import QPainter, QColor, QPen, QFont, QPolygonF
from PyQt6.QtCore import Qt, QPointF

class PacketType(Enum):
    TELEMETRY = "TM"
    TELECOMMAND = "TC"
    TELECONFIG = "TCFG"

class PacketDirection(Enum):
    RX = auto()
    TX = auto()

@dataclass
class PacketEvent:
    id: int
    type: PacketType
    direction: PacketDirection
    time: float

class PacketTimelineWidget(QWidget):
    def __init__(self, time_window=5.0, parent=None):
        super().__init__(parent)

        self.store = deque(maxlen=30)
        self.time_window = time_window

        self.setMinimumHeight(170)

        self.rx_color = QColor("#34A1FF")
        self.tx_color = QColor("#F0A33A")

        self.background = QColor("#121212")
        self.axis_color = QColor("#555555")
        self.text_color = QColor("#AAAAAA")

    def comm_callback(self, id, direction, type, time):
        self.store.append(PacketEvent(id, type, direction, time))

    def tick(self):
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        width = self.width()
        height = self.height()

        # background
        painter.fillRect(self.rect(), self.background)

        # timeline geometry
        left = 20
        right = width - 20
        center_y = height // 2

        timeline_width = right - left

        # draw horizontal axis
        painter.setPen(QPen(self.axis_color, 1))
        painter.drawLine(left, center_y, right, center_y)

        # current time
        now = monotonic()

        # time scale
        font = QFont("Arial", 8)
        painter.setFont(font)
        painter.setPen(self.text_color)

        for seconds in range(0, int(self.time_window) + 1, 5):
            x = right - (seconds / self.time_window) * timeline_width

            painter.drawLine(int(x), center_y - 4, int(x), center_y + 4)

            label = f"-{seconds}s"
            label = "NOW" if seconds == 0 else f"-{seconds}s"
            painter.drawText(int(x) - 15, center_y + 17, 30, 14, Qt.AlignmentFlag.AlignCenter, label)

        # snapshot of packet events
        packets = list(self.store)

        # draw packets
        for packet in packets:
            age = now - packet.time

            # ignore events outside the visible window
            if age < 0 or age > self.time_window:
                continue

            # map timestamp to horizontal position
            x = right - (age / self.time_window) * timeline_width

            # packet direction
            direction = packet.direction.name

            if direction == "RX":
                color = self.rx_color

                # arrow pointing down
                start_y = center_y - 38
                end_y = center_y - 8

            elif direction == "TX":
                color = self.tx_color

                # arrow pointing up
                start_y = center_y + 38
                end_y = center_y + 8

            else:
                continue

            painter.setPen(QPen(color, 2))
            painter.setBrush(color)

            # arrow shaft
            painter.drawLine(int(x), start_y, int(x), end_y)

            # arrow head
            if direction == "RX":
                arrow = QPolygonF([
                    QPointF(x - 5, end_y - 6),
                    QPointF(x + 5, end_y - 6),
                    QPointF(x, end_y)
                ])
            else:
                arrow = QPolygonF([
                    QPointF(x - 5, end_y + 6),
                    QPointF(x + 5, end_y + 6),
                    QPointF(x, end_y)
                ])

            painter.drawPolygon(arrow)

            # packet type
            label = packet.type.value

            painter.setPen(color)

            if direction == "RX":
                label_y = start_y - 5
            else:
                label_y = start_y + 15

            painter.drawText(int(x) - 20, label_y - 10, 40, 15, Qt.AlignmentFlag.AlignCenter, label)

        painter.end()