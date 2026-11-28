from PyQt6.QtWidgets import QVBoxLayout, QHBoxLayout, QPushButton
from PyQt6.QtCore import Qt
import struct
from math import isnan

from logger import Logger
from telemetry_link import TelemetryLink
from conn_toolbar import ConnToolbar
from controller import Controller

from .base.widget import Widget

from .joystick import JoystickWidget
from .thruster import ThrusterWidget

def encode_attitude_commands(roll: float, pitch: float) -> bytes:
    SCALE = 1 << 15

    def encode_axis(value: float) -> int:
        value = max(-32767 / SCALE, min(32767 / SCALE, value))

        sign = 1 if value < 0 else 0
        magnitude = round(abs(value) * SCALE)

        return (sign << 15) | magnitude

    roll_encoded = encode_axis(roll)
    pitch_encoded = encode_axis(pitch)

    packed = (roll_encoded << 16) | pitch_encoded

    return struct.pack("<I", packed)

class ControllerWidget(Widget):
    def __init__(self, title, telemetry_link:TelemetryLink, **kwargs):
        super().__init__(title, **kwargs)

        # sticks
        self.joystick = JoystickWidget()
        self.thruster = ThrusterWidget()

        # link
        self.link = telemetry_link
        self.link.add_tc_callback(lambda: {
            "id": self.link.TC_ENUM["SET_TARGET_ANG_VEL"],
            "param": encode_attitude_commands(roll=-self.joystick.value[0], pitch=self.joystick.value[1])
        }, 0, "joystick", 7)

        self.link.add_tc_callback(lambda: {
            "id": self.link.TC_ENUM["SET_TARGET_THROTTLE"],
            "param": self.thruster.value
        }, 350e-3, "throttle", 8)

        # serial port connection
        self.controller = Controller()

        # layout
        layout = QVBoxLayout()
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)

        layout_sticks = QHBoxLayout()
        layout_sticks.addWidget(self.joystick)
        layout_sticks.addWidget(self.thruster)

        layout.addLayout(layout_sticks)

        # ARM/DISARM buttons
        layout_buttons = QHBoxLayout()

        self.arm_button = QPushButton("ARM")
        self.arm_button.setMinimumHeight(50)
        self.arm_button.setMinimumWidth(170)
        self.arm_button.setStyleSheet("""
            QPushButton {
                background-color: #006600;
                color: white;
                font-size: 22px;
                font-weight: bold;
                border: 3px solid #00ff66;
                border-radius: 10px;
                padding: 10px;
            }
            QPushButton:hover { border: 3px solid #ffffff; }
            QPushButton:pressed { border: 5px solid #44ff44; }
        """)
        self.arm_button.clicked.connect(self.arm_callback)

        self.disarm_button = QPushButton("DISARM")
        self.disarm_button.setMinimumHeight(50)
        self.disarm_button.setMinimumWidth(170)
        self.disarm_button.setStyleSheet("""
            QPushButton {
                background-color: #500000;
                color: white;
                font-size: 22px;
                font-weight: bold;
                border: 3px solid #aa0000;
                border-radius: 10px;
                padding: 10px;
            }
            QPushButton:hover { border: 3px solid #ffffff; }
            QPushButton:pressed { border: 5px solid #ff4444; }
        """)
        self.disarm_button.clicked.connect(self.disarm_callback)

        layout_buttons.addWidget(self.arm_button)
        layout_buttons.addWidget(self.disarm_button)

        layout.addLayout(layout_buttons)

        # connection Toolbar
        self.conn_toolbar = ConnToolbar(self.controller)
        layout.addWidget(self.conn_toolbar, alignment=Qt.AlignmentFlag.AlignRight)

        self.setLayout(layout)

    def arm_callback(self):
        self.link.add_telecommand(id=self.link.TC_ENUM["ARM"], param=self.link.TC_MAGIC_BYTES, priority=10)

    def disarm_callback(self):
        self.link.add_telecommand(id=self.link.TC_ENUM["DISARM"], param=self.link.TC_MAGIC_BYTES, priority=10)

    def tick(self):
        if self.controller.connected:
            thruster = self.controller.request_thruster()
            if thruster is not None:
                self.thruster.value_from_controller(thruster)

            pos = self.controller.request_joystick()
            if pos is not None and len(pos) == 2:
                # invert axis
                pos[0] = -pos[0]
                pos[1] = -pos[1]

                # validate range
                if isnan(pos[0]) or pos[0] < -1.0 or pos[0] > 1.0: return
                if isnan(pos[1]) or pos[1] < -1.0 or pos[1] > 1.0: return

                self.joystick.value_from_controller(pos)
