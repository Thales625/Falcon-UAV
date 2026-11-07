from PyQt6.QtWidgets import QHBoxLayout, QVBoxLayout, QSpinBox, QLineEdit, QLabel, QPushButton
from PyQt6.QtGui import QIntValidator
from PyQt6.QtCore import Qt

from .base.widget import Widget

from logger import Logger

class ControllerDebuggerWidget(Widget):
    def __init__(self, title, telemetry_link, **kwargs):
        super().__init__(title, **kwargs)

        self.link = telemetry_link

        layout = QVBoxLayout()

        # ID (int16)
        id_layout = QHBoxLayout()
        id_layout.addWidget(QLabel("ID:"))

        self.id_input = QSpinBox()
        self.id_input.setRange(-32768, 32767)
        self.id_input.setValue(0)

        id_layout.addWidget(self.id_input)
        layout.addLayout(id_layout)

        # param (uint32)
        param_layout = QHBoxLayout()
        param_layout.addWidget(QLabel("Param:"))

        self.param_input = QLineEdit()
        self.param_input.setPlaceholderText("0 - 4294967295")
        self.param_input.setValidator(QIntValidator(0, 2147483647))

        param_layout.addWidget(self.param_input)
        layout.addLayout(param_layout)

        layout.addStretch()

        self.send_button = QPushButton("Send")
        self.send_button.clicked.connect(self.send_command)

        layout.addWidget(self.send_button)

        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setLayout(layout)

    def send_command(self):
        cmd_id = self.id_input.value()

        try:
            param = int(self.param_input.text())

            if not (0 <= param <= 0xFFFFFFFF):
                raise ValueError(f"{param} is out of uint32 bounds")

        except ValueError as e:
            Logger.warning("Invalid param:", e)
            return

        self.link.transmit(cmd_id, param)

    def tick(self):
        pass
