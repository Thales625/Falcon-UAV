from PyQt6.QtWidgets import QVBoxLayout, QHBoxLayout, QPushButton
from PyQt6.QtCore import Qt
import struct

from logger import Logger
from telemetry_link import TelemetryLink
from conn_toolbar import ConnToolbar

from .base.widget import Widget

from .joystick import JoystickWidget
from .thrust_lever import ThrustLeverWidget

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

        self.link = telemetry_link
        self.link.add_tc_callback(lambda: {
            "id": self.link.TC_ENUM["SET_TARGET_ANG_VEL"],
            "param": encode_attitude_commands(roll=-self.roll_cmd, pitch=self.pitch_cmd)
        }, 0, "joystick", 7)

        self.link.add_tc_callback(lambda: {
            "id": self.link.TC_ENUM["SET_TARGET_THROTTLE"],
            "param": self.throttle_cmd
        }, 1/2, "throttle", 8)

        # states
        self.roll_cmd, self.pitch_cmd = 0., 0.
        self.throttle_cmd = 0.
        self.throttle_dirty = False

        # layout
        layout = QVBoxLayout()
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)

        # sticks
        self.joystick = JoystickWidget()
        self.thrust_lever = ThrustLeverWidget()

        self.joystick.moved.connect(self.on_ang_vel_stick)
        self.thrust_lever.thrust.connect(self.on_throttle_lever)

        layout_sticks = QHBoxLayout()
        layout_sticks.addWidget(self.joystick)
        layout_sticks.addWidget(self.thrust_lever)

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
        self.conn_toolbar = ConnToolbar(self.joystick.joy_comm.esp_serial)
        layout.addWidget(self.conn_toolbar, alignment=Qt.AlignmentFlag.AlignRight)

        self.setLayout(layout)

    def arm_callback(self):
        self.link.add_telecommand(id=self.link.TC_ENUM["ARM"], param=self.link.TC_MAGIC_BYTES, priority=10)

    def disarm_callback(self):
        self.link.add_telecommand(id=self.link.TC_ENUM["DISARM"], param=self.link.TC_MAGIC_BYTES, priority=10)

    def on_ang_vel_stick(self, x, y):
        self.roll_cmd = float(x)
        self.pitch_cmd = float(y)

    def on_throttle_lever(self, throttle):
        self.throttle_cmd = float(throttle)
        self.throttle_dirty = True

    def tick(self):
        self.joystick.tick()
