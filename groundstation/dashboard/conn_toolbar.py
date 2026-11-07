from PyQt6.QtWidgets import QToolBar, QPushButton, QMessageBox

from logger import Logger

class ConnToolbar(QToolBar):
    def __init__(self, telemetry_store, telemetry_link, title="Connection"):
        super().__init__(title)

        self.title = title
        self.telemetry_link = telemetry_link
        self.telemetry_store = telemetry_store

        self.was_connected = False
        self.user_requested_disconnect = False

        self.setMovable(False)

        self.btn_connect = QPushButton("Connect")
        self.btn_connect.clicked.connect(self.toggle_connection)
        self.addWidget(self.btn_connect)

    def _set_connected_ui(self):
        self.btn_connect.setText("Disconnect")
        self.btn_connect.setStyleSheet("background-color: #c62828; color: white; font-weight: bold;")

    def _set_disconnected_ui(self):
        self.btn_connect.setText("Connect")
        self.btn_connect.setStyleSheet("")

    def toggle_connection(self):
        if not self.telemetry_link.is_running:
            self.user_requested_disconnect = False

            success, msg = self.telemetry_link.connect()

            if success:
                self.was_connected = True
                self._set_connected_ui()

                # clear stored data
                self.telemetry_store.clear()
            else:
                QMessageBox.critical(self, "Connection Error", msg)
        else:
            self.was_connected = False
            self.user_requested_disconnect = False
            self.telemetry_link.disconnect()
            self._set_disconnected_ui()

    def tick(self):
        if self.was_connected and not self.telemetry_link.is_running:
            self.was_connected = False

            self._set_disconnected_ui()

            if not self.user_requested_disconnect:
                Logger.warning("Connection was lost.")
                QMessageBox.critical(self, "Disconnect", "Connection was lost.")

    def _update_disconnected_ui(self):
        self.btn_connect.setText("Connect")
        self.btn_connect.setStyleSheet("")
