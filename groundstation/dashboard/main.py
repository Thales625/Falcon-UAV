if __name__ == "__main__":
    import sys
    from pathlib import Path

    from PyQt6.QtCore import Qt
    from main_window import MainWindow, init
    from parser import parse_flight_phases

    from widgets.graph import GraphWidget
    from widgets.status import StatusWidget
    from widgets.navball import NavballWidget
    from widgets.controller import ControllerWidget
    from widgets.controller_debugger import ControllerDebuggerWidget

    STATUS_INTERVAL     = 200e-3
    CONTROLLER_INTERVAL = 200e-3
    GRAPH_INTERVAL      = 400e-3

    app = init()

    window = MainWindow("Falcon UAV - GroundStation")

    # get flight phase enum
    base_dir = Path(__file__).resolve().parent
    header_path = (base_dir / "../../firmware/lib/flight_logic/flight_logic.hpp").resolve()
    flight_phase_enum = parse_flight_phases(header_path)
    phase_by_value = {v: k.replace("_", " ").lower().capitalize() for k, v in flight_phase_enum.items()}

<<<<<<< Updated upstream
    # LEFT PANEL
    status_widget = window.register_widget(
        StatusWidget(
            "Flight status",
            window.telemetry_link,
            window.store,
            {
                "rssi": lambda val: f"RSSI: {val} dBm",
                "ut": lambda val: f"Time: {val:.1f} s",
                "phase": lambda val: f"Phase: {phase_by_value[val]}",
                "altitude": lambda val: f"Altitude: {val:.2f} m",
                "battery_voltage": lambda val: f"Battery: {val:.2f} V"
            },
            interval=STATUS_INTERVAL
        )
    )
=======
    # create panels
    widgets = [
        # left col
        ([
            StatusWidget(
                "Flight status",
                window.telemetry_link,
                window.store,
                {
                    "rssi": lambda val: f"RSSI: {val} dBm",
                    "ut": lambda val: f"Time: {val:.1f} s",
                    "phase": lambda val: f"Phase: {phase_by_value[val]}",
                    "battery_voltage": lambda val: f"Battery: {val:.2f} V",
                    "satellites": lambda val: f"Satellites: {val}",
                    "altitude": lambda val: f"Altitude: {val:.2f}",
                },
                interval=STATUS_INTERVAL
            ),
            TeleWidget(
                "Comms",
                window.telemetry_link,
                interval=COMM_INTERVAL
            )
        ], 200),
>>>>>>> Stashed changes

    # CENTRAL PANEL
    accel_widget = window.register_widget(
        GraphWidget(
            "Position",
            window.store,
            "ut", "altitude",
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

<<<<<<< Updated upstream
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
=======
        # right col
        ([
            NavballWidget(
                "Navball",
                window.store,
                "roll", "pitch", "yaw",
                interval=NAVBALL_INTERVAL
            ),
            ControllerWidget(
                "Controller",
                window.telemetry_link,
                interval=CONTROLLER_INTERVAL
            )
        ], 400)
    ]
>>>>>>> Stashed changes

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
