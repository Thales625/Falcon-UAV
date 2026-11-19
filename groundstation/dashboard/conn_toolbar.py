from PyQt6.QtWidgets import QToolBar, QLabel, QComboBox, QPushButton, QMessageBox

from esp_serial import ESPSerialPort
from logger import Logger

class ConnToolbar(QToolBar):
    def __init__(self, esp_serial:ESPSerialPort, connect_callback=lambda: None, disconnect_callback=lambda: None, title="Serial Connection"):
        super().__init__(title)

        self.esp_serial = esp_serial
        self.connect_callback = connect_callback
        self.disconnect_callback = disconnect_callback

        self.setMovable(False)

        # --- elements ---
        self.addWidget(QLabel("Port"))
        self.combo_ports = QComboBox()
        self.combo_ports.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToContents)
        self.addWidget(self.combo_ports)

        self.btn_refresh = QPushButton("Refresh")
        self.btn_refresh.clicked.connect(self.refresh_ports)
        self.addWidget(self.btn_refresh)

        self.btn_connect = QPushButton("No ports")
        self.btn_connect.clicked.connect(self.toggle_connection)
        self.addWidget(self.btn_connect)

        self.refresh_ports()

    def refresh_ports(self):
        self.btn_refresh.setEnabled(True)
        self.combo_ports.clear()

        ports = ESPSerialPort.get_available_ports()

        if ports: # ports found
            self.combo_ports.addItems(ports)
            self.combo_ports.setEnabled(True)
            self.btn_connect.setEnabled(True)
            self.btn_connect.setText("Connect")
            self.btn_connect.setStyleSheet("background-color: #2e7d32; color: white; font-weight: bold;")
        else: # no ports found
            self.combo_ports.setEnabled(False)
            self.btn_connect.setEnabled(False)
            self.btn_connect.setText("No ports")
            self.btn_connect.setStyleSheet("background-color: #696969; color: white; font-weight: bold;")

    def toggle_connection(self):
        if not self.esp_serial.connected:
            selected_port = self.combo_ports.currentText()
            success, msg = self.esp_serial.connect(selected_port)

            if success:
                self.btn_connect.setText("Disconnect")
                self.btn_connect.setStyleSheet("background-color: #c62828; color: white; font-weight: bold;")
                self.combo_ports.setEnabled(False)
                self.btn_refresh.setEnabled(False)

                self.connect_callback()
            else:
                QMessageBox.critical(self, "Connection Error", msg)
                self.refresh_ports()
        else:
            self.esp_serial.disconnect()
            self.refresh_ports()
            self.disconnect_callback()

    def tick(self):
        if self.btn_connect.text() == "Disconnect" and not self.esp_serial.connected:
            self.esp_serial.disconnect()
            self.refresh_ports()
            Logger.warning("USB connection was lost.")
            QMessageBox.critical(self, "Disconnect", "USB connection was lost.")
