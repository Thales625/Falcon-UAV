from PyQt6.QtWidgets import QHBoxLayout, QVBoxLayout, QSpinBox, QComboBox, QLineEdit, QLabel, QPushButton
from PyQt6.QtGui import QIntValidator
from PyQt6.QtCore import Qt

from .base.widget import Widget

from logger import Logger

class TeleconfigWidget(Widget):
    def __init__(self, title, telemetry_link, **kwargs):
        super().__init__(title, **kwargs)

        self.link = telemetry_link

        layout = QVBoxLayout()

        layout.addStretch()

        # ID (combo box)
        id_layout = QHBoxLayout()
        id_layout.addWidget(QLabel("ID:"))

        self.combo_ids = QComboBox()
        self.combo_ids.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents)
        self.combo_ids.addItems(self.link.TCFG_ENUM)
        id_layout.addWidget(self.combo_ids)
        layout.addLayout(id_layout)

        # param (int32)
        param_layout = QHBoxLayout()
        param_layout.addWidget(QLabel("Param:"))

        self.param_input = QLineEdit()
        self.param_input.setPlaceholderText(f"{-2**31} - {2**31-1}")
        self.param_input.setValidator(QIntValidator(-2**31, 2**31-1))

        param_layout.addWidget(self.param_input)
        layout.addLayout(param_layout)

        layout.addStretch()

        self.send_button = QPushButton("Send")
        self.send_button.clicked.connect(self.send_teleconfig)

        layout.addWidget(self.send_button)

        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setLayout(layout)

    def send_teleconfig(self):
        cmd_id = self.link.TCFG_ENUM[self.combo_ids.currentText()]

        param = 0
        try:
            param_raw = self.param_input.text()
            if param_raw: param = int(param_raw)
        except ValueError as e:
            Logger.warning("Invalid param:", e)
            return

        self.link.transmit_TCFG(cmd_id, param)
