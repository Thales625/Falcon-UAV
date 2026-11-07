if __name__ == "__main__":
    import sys

    from PyQt6.QtCore import Qt
    from main_window import MainWindow, init

    from widgets.graph import GraphWidget
    from widgets.status import StatusWidget
    from widgets.navball import NavballWidget
    from widgets.controller import ControllerWidget
    from widgets.controller_debugger import ControllerDebuggerWidget

    STATUS_INTERVAL     = 200e-3
    CONTROLLER_INTERVAL = 100e-3
    GRAPH_INTERVAL      = 400e-3

    app = init()

    window = MainWindow("Falcon UAV - GroundStation")

    # LEFT PANEL
    status_widget = window.register_widget(
        StatusWidget(
            "Flight status",
            window.telemetry_link,
            window.store,
            {
                "rssi": lambda val: f"RSSI: {val} dBm",
                "ut": lambda val: f"Time: {val:.1f} s"
            },
            interval=STATUS_INTERVAL
        )
    )

    # CENTRAL PANEL
    accel_widget = window.register_widget(
        GraphWidget(
            "Position",
            window.store,
            "ut", ["position[0]", "position[1]", "position[2]"],
            min_y=-10, max_y=10,
            interval=GRAPH_INTERVAL
        )
    )
    gyro_widget = window.register_widget(
        GraphWidget(
            "Angular Velocity",
            window.store,
            "ut", ["angular_velocity[0]", "angular_velocity[1]", "angular_velocity[2]"],
            min_y=-10, max_y=10,
            interval=GRAPH_INTERVAL
        )
    )

    # RIGHT PANEL
    navball_widget = window.register_widget(
        NavballWidget(
            "Navball",
            window.store,
            "orientation[0]", "orientation[1]", "orientation[2]",
            interval=STATUS_INTERVAL
        )
    )
    controller_widget = window.register_widget(
        ControllerWidget(
            "Controller",
            window.telemetry_link,
            interval=CONTROLLER_INTERVAL
        )
    )
    controller_debugger_widget = window.register_widget(
        ControllerDebuggerWidget(
            "Controller Debugger",
            window.telemetry_link,
        )
    )

    # create docks
    dock_status = window.add_dock(status_widget)

    dock_navball = window.add_dock(navball_widget)
    dock_controller = window.add_dock(controller_widget)
    dock_controller_debugger = window.add_dock(controller_debugger_widget)

    dock_accel = window.add_dock(accel_widget)
    dock_gyro = window.add_dock(gyro_widget)

    # organize docks
    window.splitDockWidget(dock_status, dock_accel, Qt.Orientation.Horizontal)
    window.splitDockWidget(dock_accel, dock_navball, Qt.Orientation.Horizontal)

    window.splitDockWidget(dock_accel, dock_gyro, Qt.Orientation.Vertical)

    window.splitDockWidget(dock_navball, dock_controller, Qt.Orientation.Vertical)
    window.splitDockWidget(dock_controller, dock_controller_debugger, Qt.Orientation.Vertical)

    window.resizeDocks(
        [dock_status, dock_accel, dock_controller],
        [100, 600, 400],
        Qt.Orientation.Horizontal
    )

    # display window
    window.show()
    sys.exit(app.exec())
