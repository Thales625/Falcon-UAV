from PyQt6.QtWidgets import QApplication, QMainWindow, QDockWidget
from PyQt6.QtCore import Qt, QTimer

import sys
import queue
from time import monotonic

from telemetry_link import TelemetryLink
from telemetry_store import TelemetryStore
from conn_toolbar import ConnToolbar

from widgets.base.manager import WidgetManager

class MainWindow(QMainWindow):
    def __init__(self, title, width=1024, height=768):
        super().__init__()

        # --- telemetry link ---
        self.telemetry_queue = queue.Queue(maxsize=10)
        self.telecommand_queue = queue.PriorityQueue(maxsize=5)
        self.telemetry_link = TelemetryLink(self.telemetry_queue, self.telecommand_queue)

        # --- storage ---
        self.store = TelemetryStore(100)

        # --- widget manager ---
        self.widget_manager = WidgetManager()

        # --- timer ---
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_ui)
        self.timer.start(50)

        # --- toolbar ---
        self.conn_toolbar = ConnToolbar(self.telemetry_link.lora_serial)
        self.conn_toolbar.set_connect_callback(lambda: (self.store.clear(), setattr(self.telemetry_link, "wdt_last_packet", monotonic())))
        self.addToolBar(self.conn_toolbar)

        # --- window ---
        self.setDockNestingEnabled(True)
        self.setCentralWidget(None)

        self.setWindowTitle(title)
        self.resize(width, height)

    def register_widget(self, widget):
        self.widget_manager.register(widget)
        return widget

    def add_dock(self, widget, area=Qt.DockWidgetArea.LeftDockWidgetArea, visible=True, floating=False):
        title = widget.title if hasattr(widget, "title") else ""
        dock = QDockWidget(title, self)
        dock.setWidget(widget)
        self.addDockWidget(area, dock)
        dock.setVisible(visible)
        dock.setFloating(floating)
        return dock

    def update_ui(self):
        # store packets
        while not self.telemetry_queue.empty():
            packet = self.telemetry_queue.get()
            self.store.add(packet)

        # update widgets
        self.widget_manager.tick(monotonic())

        # update connection toolbar
        self.conn_toolbar.tick()

    def closeEvent(self, a0):
        # stop timer
        if self.timer.isActive(): self.timer.stop()

        # disconnect telemetry link
        self.telemetry_link.disconnect()

        if a0 is not None: a0.accept()

def init():
    app = QApplication(sys.argv)
    app.setStyle("Fusion")
    return app
