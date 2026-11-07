from __future__ import annotations

import math

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QPainter, QPen, QPolygonF
from PyQt6.QtCore import QPointF
from PyQt6.QtWidgets import QSizePolicy

from .base.widget import Widget

class NavballWidget(Widget):
    attitude_changed = pyqtSignal(float, float, float)  # roll, pitch, yaw in degrees
    def __init__(self, title, telemetry_store, roll_key, pitch_key, yaw_key, **kwargs):
        super().__init__(title, **kwargs)

        self.setMinimumSize(240, 310)
        self.setSizePolicy(self.sizePolicy().Policy.Expanding, self.sizePolicy().Policy.Expanding)

        self.store = telemetry_store

        self.roll_key = roll_key
        self.pitch_key = pitch_key
        self.yaw_key = yaw_key

        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0

        # visual settings
        self.sky_color = QColor("#2877B8")
        self.ground_color = QColor("#8B5938")
        self.horizon_color = QColor("#F4F4F4")
        self.mark_color = QColor("#F4F4F4")
        self.text_color = QColor("#E6E6E6")

    def set_euler(self, roll_deg:float, pitch_deg:float, yaw_deg:float = 0.0):
        self.roll = float(roll_deg)
        self.pitch = max(-90., min(90., float(pitch_deg)))
        self.yaw = float(yaw_deg) % 360.
        self.attitude_changed.emit(self.roll, self.pitch, self.yaw)
        self.update()

    def set_quaternion(self, w:float, x:float, y:float, z:float):
        norm = math.sqrt(w*w + x*x + y*y + z*z)
        if norm < 1e-12:
            return

        w, x, y, z = w/norm, x/norm, y/norm, z/norm

        # quat-to-euler conversion
        sinr_cosp = 2. * (w*x + y*z)
        cosr_cosp = 1. - 2. * (x*x + y*y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2. * (w*y - z*x)
        pitch = math.copysign(math.pi/2., sinp) if abs(sinp) >= 1. else math.asin(sinp)

        siny_cosp = 2. * (w*z + x*y)
        cosy_cosp = 1. - 2. * (y*y + z*z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        self.set_euler(math.degrees(roll), math.degrees(pitch), math.degrees(yaw))

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setRenderHint(QPainter.RenderHint.TextAntialiasing)

        width = self.width()
        height = self.height()

        top_margin = 30
        bottom_margin = 45
        available_height = height - top_margin - bottom_margin

        side = min(width, available_height)
        cx, cy = width/2., top_margin + available_height/2.
        radius = side * 0.36
        if radius < 10: return

        # yaw indicator
        self._paint_heading_tape(p, width, top_margin)

        # outer bezel
        p.setPen(QPen(QColor("#07090C"), max(3.0, side*0.018)))
        p.setBrush(QColor("#242A32"))
        p.drawEllipse(QPointF(cx, cy), radius + side*0.035, radius + side*0.035)

        # clip the moving sky/ground and pitch ladder to the circular face
        p.save()
        p.setClipPath(self._circle_path(cx, cy, radius))
        p.translate(cx, cy)

        # positive pitch moves the horizon down; positive roll banks the horizon
        pixels_per_degree = radius/45.
        p.rotate(-self.roll)
        p.translate(0., self.pitch*pixels_per_degree)

        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(self.sky_color)
        p.drawRect(
            int(-radius * 2), int(-radius * 3),
            int(radius * 4), int(radius * 3),
        )
        p.setBrush(self.ground_color)
        p.drawRect(
            int(-radius * 2), 0,
            int(radius * 4), int(radius * 3),
        )

        # horizon line
        p.setPen(QPen(self.horizon_color, max(1.5, side * 0.007)))
        p.drawLine(QPointF(-radius * 2, 0), QPointF(radius * 2, 0))

        # pitch ladder, every 10 degrees; longer marks at 10-degree intervals.
        p.setFont(QFont("Sans Serif", max(7, int(side * 0.032)), QFont.Weight.DemiBold))
        for angle in range(-80, 81, 10):
            if angle == 0: continue
            y = -angle * pixels_per_degree
            half_len = radius * (0.34 if angle % 20 == 0 else 0.23)
            p.setPen(QPen(self.mark_color, max(1.0, side * 0.004)))
            p.drawLine(QPointF(-half_len, y), QPointF(half_len, y))

            # labels sit just outside the ladder marks
            label = str(abs(angle))
            p.drawText(
                int(-half_len - radius * 0.28), int(y + side * 0.018),
                int(radius * 0.22), int(side * 0.06),
                Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter,
                label,
            )
            p.drawText(
                int(half_len + radius * 0.06), int(y + side * 0.018),
                int(radius * 0.22), int(side * 0.06),
                Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignVCenter,
                label,
            )

        p.restore()

        # roll scale and fixed roll pointer.
        p.save()
        p.translate(cx, cy)
        p.setPen(QPen(self.mark_color, max(1.0, side * 0.004)))
        for angle in range(-60, 61, 10):
            # scale is fixed to the bezel; zero is at the top.
            a = math.radians(angle - 90.0)
            outer = radius + side * 0.012
            inner = radius - (side * 0.045 if angle % 30 == 0 else side * 0.025)
            p.drawLine(
                QPointF(math.cos(a) * inner, math.sin(a) * inner),
                QPointF(math.cos(a) * outer, math.sin(a) * outer),
            )

        # fixed triangular index at the top of the dial.
        pointer = QPolygonF([
            QPointF(0, -radius + side * 0.015),
            QPointF(-side * 0.025, -radius - side * 0.025),
            QPointF(side * 0.025, -radius - side * 0.025),
        ])
        p.setPen(QPen(QColor("#FFCC33"), 1))
        p.setBrush(QColor("#FFCC33"))
        p.drawPolygon(pointer)

        # fixed aircraft reference symbol.
        p.setPen(QPen(QColor("#FFCC33"), max(2.0, side * 0.009), Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
        p.drawLine(QPointF(-radius * 0.48, 0), QPointF(-radius * 0.12, 0))
        p.drawLine(QPointF(radius * 0.12, 0), QPointF(radius * 0.48, 0))
        p.drawLine(QPointF(-radius * 0.12, 0), QPointF(-radius * 0.12, radius * 0.10))
        p.drawLine(QPointF(radius * 0.12, 0), QPointF(radius * 0.12, radius * 0.10))
        p.drawLine(QPointF(-radius * 0.12, radius * 0.10), QPointF(radius * 0.12, radius * 0.10))

        # face border
        p.setBrush(Qt.BrushStyle.NoBrush)
        p.setPen(QPen(QColor("#D8DDE4"), max(1.2, side * 0.006)))
        p.drawEllipse(QPointF(0, 0), radius, radius)
        p.restore()

        # numeric readouts beneath the dial.
        font_size = max(8, min(11, int(min(width, height) * 0.045)))
        p.setFont(QFont("Monospace", font_size, QFont.Weight.DemiBold))
        p.setPen(self.text_color)
        line_height = font_size + 4
        readout_top = height - (3*line_height) - 4
        p.drawText(
            2, int(readout_top), max(0, width-4), line_height,
            Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignVCenter,
            f"ROLL {self.roll:+06.1f}°",
        )
        p.drawText(
            2, int(readout_top + line_height), max(0, width-4), line_height,
            Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignVCenter,
            f"PITCH {self.pitch:+06.1f}°",
        )
        p.drawText(
            2, int(readout_top + (2*line_height)), max(0, width-4), line_height,
            Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignVCenter,
            f"YAW {self.yaw:05.1f}°",
        )

    def _paint_heading_tape(self, p:QPainter, width:float, height:float):
        p.save()

        tape_x = width * 0.1
        tape_y = 4.0
        tape_width = width * 0.8
        tape_height = height - 8.0

        # tape background
        p.setPen(QPen(QColor("#3A4452"), 1))
        p.setBrush(QColor("#181C22"))
        p.drawRoundedRect(int(tape_x), int(tape_y), int(tape_width), int(tape_height), 4, 4)

        # clip inside tape
        p.setClipRect(int(tape_x+2), int(tape_y), int(tape_width-4), int(tape_height))

        center_x = width / 2.0
        pixels_per_deg = tape_width / 80.0

        p.setFont(QFont("Sans Serif", 8, QFont.Weight.Bold))
        p.setPen(QPen(QColor("#E6E6E6"), 1))

        # marks every 10 deg
        min_deg = self.yaw - 45.0
        max_deg = self.yaw + 45.0

        start_deg = math.floor(min_deg / 5.0) * 5.0

        deg = start_deg
        while deg <= max_deg:
            x_pos = center_x + (deg - self.yaw) * pixels_per_deg

            norm_deg = int(round(deg)) % 360
            if norm_deg < 0: norm_deg += 360

            # if norm_deg % 15 == 0 or norm_deg % 90 == 0:
            if norm_deg % 15 == 0:
                if norm_deg == 0: label = "N"
                elif norm_deg == 90: label = "E"
                elif norm_deg == 180: label = "S"
                elif norm_deg == 270: label = "W"
                else: label = str(norm_deg)

                p.drawLine(QPointF(x_pos, tape_y + tape_height - 10), QPointF(x_pos, tape_y + tape_height - 3))
                p.drawText(int(x_pos - 20), int(tape_y + 2), 40, 14, Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop, label)
            elif int(round(deg)) % 10 == 0:
                p.drawLine(QPointF(x_pos, tape_y + tape_height - 8), QPointF(x_pos, tape_y + tape_height - 3))
            else:
                p.drawLine(QPointF(x_pos, tape_y + tape_height - 6), QPointF(x_pos, tape_y + tape_height - 3))

            deg += 5.0

        p.restore()

        # indicator (triangle)
        p.save()
        cx = width / 2.0
        indicator = QPolygonF([
            QPointF(cx, height - 2),
            QPointF(cx - 5, height - 8),
            QPointF(cx + 5, height - 8),
        ])
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(QColor("#FFCC33"))
        p.drawPolygon(indicator)
        p.restore()

    @staticmethod
    def _circle_path(cx:float, cy:float, radius:float):
        from PyQt6.QtGui import QPainterPath

        path = QPainterPath()
        path.addEllipse(QPointF(cx, cy), radius, radius)
        return path

    def tick(self): # polling
        roll_latest = self.store.get(self.roll_key, -1)
        pitch_latest = self.store.get(self.pitch_key, -1)
        yaw_latest = self.store.get(self.yaw_key, -1)

        if roll_latest is not None:
            self.roll = roll_latest
        if pitch_latest is not None:
            self.pitch = pitch_latest
        if yaw_latest is not None:
            self.yaw = yaw_latest % 360.

        self.update()
