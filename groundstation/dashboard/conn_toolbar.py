from PyQt6.QtWidgets import QToolBar, QLabel, QComboBox, QPushButton, QMessageBox

from serial_port import SerialPort
from logger import Logger

class ConnToolbar(QToolBar):
    def __init__(self, serial_port:SerialPort, title="Serial Connection"):
        super().__init__(title)

        self.serial_port = serial_port
        self.connect_callback = lambda: None
        self.disconnect_callback = lambda: None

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

    def set_connect_callback(self, callback_func):
        self.connect_callback = callback_func

    def set_disconnect_callback(self, callback_func):
        self.disconnect_callback = callback_func

    def refresh_ports(self):
        self.btn_refresh.setEnabled(True)
        self.combo_ports.clear()

        ports = SerialPort.get_available_ports()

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
        if not self.serial_port.connected:
            selected_port = self.combo_ports.currentText()
            success, msg = self.serial_port.connect(selected_port)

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
            self.serial_port.disconnect()
            self.refresh_ports()
            self.disconnect_callback()

    def tick(self):
        if self.btn_connect.text() == "Disconnect" and not self.serial_port.connected:
            self.serial_port.disconnect()
            self.refresh_ports()
            Logger.warning("USB connection was lost.")
            QMessageBox.critical(self, "Disconnect", "USB connection was lost.")
