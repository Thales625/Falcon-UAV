if __name__ == "__main__":
    import sys
    from pathlib import Path

    from PyQt6.QtCore import Qt
    from main_window import MainWindow, init
    from parser import parse_enum

    from widgets.graph import GraphWidget
    from widgets.status import StatusWidget
    from widgets.navball import NavballWidget
    from widgets.gps import GpsWidget
    from widgets.controller import ControllerWidget
    from widgets.tele import TeleWidget

    COMM_INTERVAL       = 30e-3
    STATUS_INTERVAL     = 200e-3
    CONTROLLER_INTERVAL = 100e-3
    GRAPH_INTERVAL      = 400e-3
    NAVBALL_INTERVAL    = 100e-3

    app = init()

    window = MainWindow("Falcon UAV - GroundStation")

    # get flight phase enum
    base_dir = Path(__file__).resolve().parent
    header_path = (base_dir / "../../firmware/lib/flight_logic/flight_logic.hpp").resolve()
    flight_phase_enum = parse_enum(header_path, "FlightPhase")
    phase_by_value = {v: k.replace("_", " ").lower().capitalize() for k, v in flight_phase_enum.items()}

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

        # middle col
        ([
            GpsWidget(
                "GPS",
                window.store,
                "lat_nmea", "lon_nmea",
                # "assets/maps/anglo.tiff",
                "assets/maps/casa.tiff",
                # "assets/maps/fazendinha.tiff",
                interval=0.3 # 500ms
            ),
            GraphWidget(
                "Battery",
                window.store,
                "ut", "battery_voltage",
                min_y=0, max_y=15,
                interval=GRAPH_INTERVAL
            )
        ], 600),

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

    # register and create docks
    for col in widgets:
        for widget in col[0]:
            window.register_widget(widget)
            widget.dock = window.add_dock(widget)

    # organize docks horizontal
    for j in range(len(widgets)-1):
        first_widget = widgets[j][0][0]
        window.splitDockWidget(first_widget.dock, widgets[j+1][0][0].dock, Qt.Orientation.Horizontal)

    # organize docks vertical
    for col in widgets:
        for i in range(len(col[0])-1):
            window.splitDockWidget(col[0][i].dock, col[0][i+1].dock, Qt.Orientation.Vertical)

    window.resizeDocks(
        [col[0][0].dock for col in widgets],
        [col[1] for col in widgets],
        Qt.Orientation.Horizontal
    )

    # display window
    window.show()
    sys.exit(app.exec())
