from PyQt6.QtWidgets import QVBoxLayout, QMenu
from PyQt6.QtGui import QGuiApplication
import pyqtgraph as pg

from .base.widget import Widget

import rasterio
from math import radians, log, tan, atan, exp, pi

class GeoMapper:
    EARTH_RADIUS = 6378137.0

    def __init__(self, tif_path):
        self.dataset = rasterio.open(tif_path)
        self.img = self.dataset.read([1, 2, 3]).transpose(1, 2, 0)

        # print(self.dataset.crs)
        # print(self.dataset.bounds)

    def pixel_to_latlon(self, x, y):
        world_x, world_y = self.dataset.xy(int(y), int(x))

        lon = (world_x / self.EARTH_RADIUS) * 180.0 / pi
        lat = (2 * atan(exp(world_y / self.EARTH_RADIUS)) - pi / 2) * 180.0 / pi

        return lat, lon

    def latlon_to_pixel(self, lat, lon):
        # return self.dataset.index(lon, lat)

        x, y = self.latlon_to_webmercator(lat, lon)
        row, col = self.dataset.index(x, y)
        if not (0 <= col < self.dataset.width and 0 <= row < self.dataset.height):
            return None, None
        return col, row

    @classmethod
    def latlon_to_webmercator(cls, lat_deg, lon_deg):
        lat_rad = radians(lat_deg)
        lon_rad = radians(lon_deg)

        x = cls.EARTH_RADIUS * lon_rad
        y = cls.EARTH_RADIUS * log(tan(pi / 4 + lat_rad / 2))

        return x, y

    @staticmethod
    def nmea_to_degrees(value_nmea):
        sign = -1 if value_nmea < 0 else 1
        value_abs = abs(value_nmea)

        nmea_float = value_abs / 100000.0

        degrees = int(nmea_float // 100)
        minutes = nmea_float - (degrees * 100)

        decimal_degrees = degrees + (minutes / 60.0)

        return sign * decimal_degrees

class GpsWidget(Widget):
    def __init__(self, title, telemetry_store, lat_signal, lon_signal, tif_path, **kwargs):
        super().__init__(title, **kwargs)

        self.store = telemetry_store

        self.lat_signal = lat_signal
        self.lon_signal = lon_signal

        self.mapper = GeoMapper(tif_path)

        self.graph = pg.PlotWidget()
        self.graph.setTitle(title)
        self.graph.setBackground("#121212")

        self.graph.getAxis("bottom").setStyle(showValues=False)
        self.graph.getAxis("left").setStyle(showValues=False)

        self.graph.setAspectLocked(True)
        self.graph.invertY(True)

        self.img_item = pg.ImageItem(self.mapper.img, axisOrder="row-major")
        self.graph.addItem(self.img_item)

        pen = pg.mkPen(color="#ff0000", width=2, style=pg.QtCore.Qt.PenStyle.SolidLine)
        self.trajectory_curve = self.graph.plot([], [], pen=pen, name="Trajectory")

        self.current_lat = None
        self.current_lon = None
        self.current_pos = pg.ScatterPlotItem(
            size=12,
            pen=pg.mkPen(None),
            brush=pg.mkBrush("#00ff00")
        )
        self.graph.addItem(self.current_pos)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.graph)

        self.graph.scene().sigMouseClicked.connect(self._on_map_clicked)

        self.graph.setContextMenuPolicy(pg.QtCore.Qt.ContextMenuPolicy.CustomContextMenu)
        self.graph.customContextMenuRequested.connect(self._show_context_menu)

    def tick(self):
        lat_deque = self.store.get(self.lat_signal)
        lon_deque = self.store.get(self.lon_signal)

        if not lat_deque or not lon_deque: return

        n = min(len(lat_deque), len(lon_deque))
        lat_data = list(lat_deque)[-n:]
        lon_data = list(lon_deque)[-n:]

        # lat_data = list(lat_deque)[:n]
        # lon_data = list(lon_deque)[:n]

        x_coords = []
        y_coords = []

        for lat_nmea, lon_nmea in zip(lat_data, lon_data):
            lat_deg = GeoMapper.nmea_to_degrees(lat_nmea)
            lon_deg = GeoMapper.nmea_to_degrees(lon_nmea)

            px, py = self.mapper.latlon_to_pixel(lat_deg, lon_deg)

            if px is not None and py is not None:
                x_coords.append(px)
                y_coords.append(py)

        if x_coords:
            self.current_lat = lat_deg
            self.current_lon = lon_deg

            self.trajectory_curve.setData(x_coords, y_coords)
            self.current_pos.setData([x_coords[-1]], [y_coords[-1]])

    def copy_coords(self, lat, lon):
        text = f"{lat:.6f}, {lon:.6f}"
        QGuiApplication.clipboard().setText(text)
        print(f"copied to clipboard: {text}")

    def _on_map_clicked(self, event):
        if event.button() != pg.QtCore.Qt.MouseButton.LeftButton:
            return

        pos = event.scenePos()

        if not self.img_item.sceneBoundingRect().contains(pos):
            return

        mouse_point = self.img_item.mapFromScene(pos)

        lat, lon = self.mapper.pixel_to_latlon(mouse_point.x(), mouse_point.y())
        self.copy_coords(lat, lon)

    def _show_context_menu(self, pos):
        menu = QMenu(self)

        open_maps = menu.addAction("Copy current position")

        action = menu.exec(self.graph.mapToGlobal(pos))

        if action == open_maps and self.current_lat is not None and self.current_lon is not None:
            self.copy_coords(self.current_lat, self.current_lon)