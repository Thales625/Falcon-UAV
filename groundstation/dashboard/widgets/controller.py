from PyQt6.QtWidgets import QVBoxLayout, QHBoxLayout, QPushButton
from PyQt6.QtCore import Qt

from logger import Logger

from .base.widget import Widget

from .joystick import JoystickWidget
from .thrust_lever import ThrustLeverWidget

class ControllerWidget(Widget):
    def __init__(self, title, telemetry_link, **kwargs):
        super().__init__(title, **kwargs)

        self.link = telemetry_link

        # states
        self.pitch_cmd, self.roll_cmd = 0., 0.
        self.thrust = 0.

        self.ang_vel_dirty = False
        self.thrust_dirty = False

        # layout
        layout = QVBoxLayout()
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)

        self.arm_button = QPushButton("DISARMED")
        self.arm_button.setCheckable(True)
        self.arm_button.setMinimumHeight(60)
        self.arm_button.setMinimumWidth(170)
        self.arm_button.setStyleSheet("""
            QPushButton {
                background-color: #500000;
                color: white;
                font-size: 22px;
                font-weight: bold;
                border: 3px solid #aa0000;
                border-radius: 10px;
                padding: 10px;
            }
            QPushButton:hover { border: 3px solid #ff4444; }
            QPushButton:checked {
                background-color: #006600;
                border: 3px solid #00ff66;
                color: white;
            }
        """)

        self.arm_button.toggled.connect(self.set_arm)

        layout.addWidget(self.arm_button, alignment=Qt.AlignmentFlag.AlignHCenter)

        layout.addStretch()

        # sticks
        sticks = QHBoxLayout()
        self.joystick = JoystickWidget()
        self.thrust_lever = ThrustLeverWidget()

        self.joystick.moved.connect(self.on_ang_vel_stick)
        self.thrust_lever.thrust.connect(self.on_thrust_stick)

        sticks.addWidget(self.joystick)
        sticks.addStretch()
        sticks.addWidget(self.thrust_lever)

        layout.addLayout(sticks)
        layout.addStretch()

        # apply layout
        self.setLayout(layout)

    def set_arm(self, state):
        if state: # arm
            self.link.transmit(id=self.link.TC_ENUM["ARM"], param=self.link.TC_MAGIC_BYTES)
            Logger.info("ARM send")
        else: # disarm
            self.link.transmit(id=self.link.TC_ENUM["DISARM"], param=self.link.TC_MAGIC_BYTES)
            Logger.info("DISARM send")

        self.arm_button.setText("ARMED" if state else "DISARMED")

    def on_ang_vel_stick(self, x, y):
        self.roll_cmd = float(x)
        self.pitch_cmd = float(y)
        self.ang_vel_dirty = True

    def on_thrust_stick(self, thrust):
        self.thrust = float(thrust)
        self.thrust_dirty = True

    def tick(self):
        if self.thrust_dirty:
            self.link.transmit(id=self.link.TC_ENUM["SET_TARGET_THROTTLE"], param=self.thrust)
            self.thrust_dirty = False

        if self.ang_vel_dirty:
            self.link.transmit(id=self.link.TC_ENUM["SET_PITCH_CMD"], param=self.pitch_cmd)
            self.link.transmit(id=self.link.TC_ENUM["SET_ROLL_CMD"], param=self.roll_cmd)
            self.ang_vel_dirty = False

        self.joystick.tick()
