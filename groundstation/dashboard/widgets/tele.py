from PyQt6.QtWidgets import QHBoxLayout, QVBoxLayout, QCheckBox, QComboBox, QLineEdit, QSpinBox, QLabel, QPushButton
from PyQt6.QtGui import QIntValidator
from PyQt6.QtCore import Qt

from .base.widget import Widget
from .packet_timeline import PacketTimelineWidget

from logger import Logger

class TeleWidget(Widget):
    def __init__(self, title, telemetry_link, **kwargs):
        super().__init__(title, **kwargs)
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)

        self.link = telemetry_link

        layout = QVBoxLayout()

        # top row
        layout_top = QHBoxLayout()

        # TELECOMMAND
        tc_layout = QVBoxLayout()

        tc_layout.addWidget(QLabel("Telecommand"), alignment=Qt.AlignmentFlag.AlignCenter)

        tc_layout.addStretch()

        tc_pause_callback = QCheckBox("Pause Callback")
        tc_pause_callback.clicked.connect(self.set_pause_telecommand_callback)
        tc_layout.addWidget(tc_pause_callback)

        tc_layout.addStretch()

        # id (uint8)
        tc_id_layout = QHBoxLayout()
        tc_id_layout.addWidget(QLabel("ID:"))
        self.tc_id_input = QSpinBox()
        self.tc_id_input.setRange(0, 2**8)
        self.tc_id_input.setValue(0)
        tc_id_layout.addWidget(self.tc_id_input)
        tc_layout.addLayout(tc_id_layout)

        # param (int32)
        tc_param_layout = QHBoxLayout()
        tc_param_layout.addWidget(QLabel("Param:"))
        self.tc_param_input = QLineEdit()
        self.tc_param_input.setPlaceholderText(f"{-2**31} - {2**31-1}")
        self.tc_param_input.setValidator(QIntValidator(-2**31, 2**31-1))
        tc_param_layout.addWidget(self.tc_param_input)
        tc_layout.addLayout(tc_param_layout)

        tc_send_button = QPushButton("Send")
        tc_send_button.clicked.connect(self.send_telecommand)
        tc_layout.addWidget(tc_send_button)

        layout_top.addLayout(tc_layout)

        # TELECONFIG
        tcfg_layout = QVBoxLayout()

        tcfg_layout.addWidget(QLabel("Teleconfig"), alignment=Qt.AlignmentFlag.AlignCenter)

        tcfg_layout.addStretch()

        # id (from enum)
        tcfg_id_layout = QHBoxLayout()
        tcfg_id_layout.addWidget(QLabel("ID:"))
        self.tcfg_combo_ids = QComboBox()
        self.tcfg_combo_ids.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents)
        self.tcfg_combo_ids.addItems(self.link.TCFG_ENUM)
        tcfg_id_layout.addWidget(self.tcfg_combo_ids)
        tcfg_layout.addLayout(tcfg_id_layout)

        # param (int32)
        tcfg_param_layout = QHBoxLayout()
        tcfg_param_layout.addWidget(QLabel("Param:"))
        self.tcfg_param_input = QLineEdit()
        self.tcfg_param_input.setPlaceholderText(f"{-2**31} - {2**31-1}")
        self.tcfg_param_input.setValidator(QIntValidator(-2**31, 2**31-1))
        tcfg_param_layout.addWidget(self.tcfg_param_input)
        tcfg_layout.addLayout(tcfg_param_layout)

        tcfg_send_button = QPushButton("Send")
        tcfg_send_button.clicked.connect(self.send_teleconfig)
        tcfg_layout.addWidget(tcfg_send_button)

        layout_top.addLayout(tcfg_layout)

        # between rows
        layout.addLayout(layout_top)

        # bottom row
        layout_bottom = QVBoxLayout()
        layout_bottom.addStretch()

        # TELEMETRY WDT
        self.wdt_label = QLabel()
        self.wdt_label.setText("WDT: -- s")
        layout_bottom.addWidget(self.wdt_label, alignment=Qt.AlignmentFlag.AlignCenter)

        layout_bottom.addStretch()

        # TIMELINE
        timeline_layout = QVBoxLayout()
        timeline_layout.addWidget(QLabel("Timeline"), alignment=Qt.AlignmentFlag.AlignCenter)
        self.packet_timeline = PacketTimelineWidget(time_window=2*self.link.window_time + 0.2)
        self.link.add_comm_callback(self.packet_timeline.comm_callback)
        timeline_layout.addWidget(self.packet_timeline)
        layout_bottom.addLayout(timeline_layout)

        layout.addLayout(layout_bottom)
        self.setLayout(layout)

    def send_telecommand(self):
        cmd_id = self.tc_id_input.value()

        cmd_param = 0
        try:
            param_raw = self.tc_param_input.text()
            if param_raw: cmd_param = int(param_raw)
        except ValueError as e:
            Logger.warning("Invalid param:", e)
            return

        self.link.add_telecommand(cmd_id, cmd_param)

    def send_teleconfig(self):
        cmd_id = self.link.TCFG_ENUM[self.tcfg_combo_ids.currentText()]

        param = 0
        try:
            param_raw = self.tcfg_param_input.text()
            if param_raw: param = int(param_raw)
        except ValueError as e:
            Logger.warning("Invalid param:", e)
            return

        self.link.transmit_TCFG(cmd_id, param)

    def set_pause_telecommand_callback(self, checked: bool):
        self.link.pause_tc_callback = checked



    def tick(self):
        # update timeline
        self.packet_timeline.tick()

        # update wdt
        if self.link.running:
            time_without_signal = self._last_update - self.link.wdt_last_packet
            self.wdt_label.setText(f"WDT: {time_without_signal:.1f} s")
            if time_without_signal >= self.link.watchdog_safe_time:
                self.wdt_label.setStyleSheet("font-size: 22px; font-weight: bold; color: #c62828;")
            else:
                self.wdt_label.setStyleSheet("font-size: 22px; font-weight: bold; color: white;")
        else:
            self.wdt_label.setText("WDT: -- s")
            self.wdt_label.setStyleSheet("font-size: 22px; font-weight: bold; color: white;")
