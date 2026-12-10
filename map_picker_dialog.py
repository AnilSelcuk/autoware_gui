#!/usr/bin/env python3
"""Rough Goal map picker: OpenStreetMap basemap (Leaflet, via QWebEngineView)
with the lanelet2 map's centerlines overlaid. Clicking a point on the map —
or looking up an address — snaps to the nearest lanelet centerline point and
publishes a heading-aligned Rough Goal pose to Autoware (heading = lanelet
travel direction at that point).
"""
import json
import math
from pathlib import Path

from PyQt5.QtCore import Qt, QObject, pyqtSlot, pyqtSignal, QUrl, QThread
from PyQt5.QtWidgets import (
    QApplication, QDialog, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QTextEdit,
    QLineEdit, QMessageBox
)
from PyQt5.QtWebEngineWidgets import QWebEngineView
from PyQt5.QtWebChannel import QWebChannel

from map_geo import MapGeoData, geocode_address
from rough_goal_publisher import RoughGoalPublisher

# Beyond this distance from the nearest lanelet, ask for confirmation before
# publishing — most likely means the point (or address) isn't on this map.
FAR_FROM_LANE_THRESHOLD_M = 60.0

PAGE_TEMPLATE = """
<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8"/>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css"/>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script>
<script src="qrc:///qtwebchannel/qwebchannel.js"></script>
<style>
  html, body, #map { height:100%; margin:0; background:#1a1a1a; }
  .goal-arrow {
    width:0; height:0;
    border-left: 9px solid transparent;
    border-right: 9px solid transparent;
    border-bottom: 20px solid #ff3b3b;
    filter: drop-shadow(0 0 3px rgba(0,0,0,0.6));
    transform-origin: 50% 70%;
  }
  .leaflet-container { background:#1a1a1a; }
</style>
</head>
<body>
<div id="map"></div>
<script>
  var map = L.map('map', {zoomControl: true}).setView([__ORIGIN_LAT__, __ORIGIN_LON__], 19);
  L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', {
      maxZoom: 20,
      attribution: '&copy; OpenStreetMap contributors'
  }).addTo(map);

  var lanelets = __LANELETS_JSON__;
  lanelets.forEach(function(pts) {
      L.polyline(pts, {color:'#3ab0ff', weight:3, opacity:0.85}).addTo(map);
  });

  var goalMarker = null;
  function placeGoalMarker(lat, lon, bearingDeg) {
      var icon = L.divIcon({
          className: '',
          html: '<div class="goal-arrow" style="transform:rotate(' + bearingDeg + 'deg)"></div>',
          iconSize: [20, 20],
          iconAnchor: [10, 14],
      });
      if (goalMarker) { map.removeLayer(goalMarker); }
      goalMarker = L.marker([lat, lon], {icon: icon}).addTo(map);
  }
  function panTo(lat, lon) {
      map.setView([lat, lon], 19);
  }

  var bridge = null;
  new QWebChannel(qt.webChannelTransport, function(channel) {
      bridge = channel.objects.bridge;
  });

  map.on('click', function(e) {
      if (bridge) { bridge.on_map_click(e.latlng.lat, e.latlng.lng); }
  });
</script>
</body>
</html>
"""


class Bridge(QObject):
    def __init__(self, on_click):
        super().__init__()
        self._on_click = on_click

    @pyqtSlot(float, float)
    def on_map_click(self, lat, lon):
        self._on_click(lat, lon)


class GeocodeWorker(QThread):
    found = pyqtSignal(float, float, str)
    not_found = pyqtSignal()
    failed = pyqtSignal(str)

    def __init__(self, query, bias_lat, bias_lon):
        super().__init__()
        self._query = query
        self._bias_lat = bias_lat
        self._bias_lon = bias_lon

    def run(self):
        try:
            res = geocode_address(self._query, self._bias_lat, self._bias_lon)
        except Exception as e:
            self.failed.emit(str(e))
            return
        if res is None:
            self.not_found.emit()
        else:
            lat, lon, name = res
            self.found.emit(lat, lon, name)


class MapPickerDialog(QDialog):
    def __init__(self, parent, map_folder, log_fn=None, publisher=None):
        super().__init__(parent)
        self.setWindowTitle(f"Rough Goal — {Path(map_folder).name}")
        # Fit the screen (available geometry is in scaled/logical pixels).
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(900, int(avail.width() * 0.9)), min(760, int(avail.height() * 0.9)))
        self._log_fn = log_fn or (lambda msg: None)
        self._geo = MapGeoData(map_folder)
        self._publisher = publisher or RoughGoalPublisher()
        self._publisher.start()
        self._geocode_worker = None

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)

        info = QLabel(
            "Click a point on the map, or search an address below — a Rough Goal "
            "will be sent to Autoware, aligned with the nearest lane's direction."
        )
        info.setWordWrap(True)
        info.setStyleSheet("color:#ccc; background:#242424; padding:8px 12px; font-size:11px;")
        layout.addWidget(info)

        search_row = QHBoxLayout()
        search_row.setContentsMargins(12, 8, 12, 8)
        search_row.setSpacing(8)
        self.address_input = QLineEdit()
        self.address_input.setPlaceholderText("Enter an address…")
        self.address_input.returnPressed.connect(self._search_address)
        search_row.addWidget(self.address_input, stretch=1)
        self.search_btn = QPushButton("Find")
        self.search_btn.clicked.connect(self._search_address)
        search_row.addWidget(self.search_btn)
        layout.addLayout(search_row)

        self.web = QWebEngineView()
        self.channel = QWebChannel()
        self.bridge = Bridge(self._handle_click)
        self.channel.registerObject("bridge", self.bridge)
        self.web.page().setWebChannel(self.channel)

        html = (PAGE_TEMPLATE
                .replace("__ORIGIN_LAT__", str(self._geo.origin_lat))
                .replace("__ORIGIN_LON__", str(self._geo.origin_lon))
                .replace("__LANELETS_JSON__", json.dumps(self._geo.centerline_polylines_latlon())))
        self.web.setHtml(html, QUrl("https://autoware-gui.local/"))
        layout.addWidget(self.web, stretch=1)

        self.status = QLabel("No point selected yet.")
        self.status.setStyleSheet("color:#9ad; background:#242424; padding:6px 12px; font-size:11px;")
        layout.addWidget(self.status)

        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.setFixedHeight(90)
        self.log.setStyleSheet("QTextEdit{background:#111;color:#0f0;font-family:monospace;font-size:10px;border:none;}")
        layout.addWidget(self.log)

        close_row = QHBoxLayout()
        close_row.setContentsMargins(10, 8, 10, 8)
        close_row.addStretch()
        close_btn = QPushButton("Close")
        close_btn.clicked.connect(self.accept)
        close_row.addWidget(close_btn)
        layout.addLayout(close_row)

    # ---- address search ----
    def _search_address(self):
        query = self.address_input.text().strip()
        if not query:
            return
        self.search_btn.setEnabled(False)
        self.status.setText(f"Searching for '{query}'…")
        self._geocode_worker = GeocodeWorker(query, self._geo.origin_lat, self._geo.origin_lon)
        self._geocode_worker.found.connect(self._on_address_found)
        self._geocode_worker.not_found.connect(self._on_address_not_found)
        self._geocode_worker.failed.connect(self._on_address_failed)
        self._geocode_worker.finished.connect(lambda: self.search_btn.setEnabled(True))
        self._geocode_worker.start()

    def _on_address_found(self, lat, lon, name):
        self.web.page().runJavaScript(f"panTo({lat}, {lon});")
        self._process_point(lat, lon, source=f"address '{name}'")

    def _on_address_not_found(self):
        self.status.setText("Address not found.")

    def _on_address_failed(self, err):
        self.status.setText(f"Address lookup failed: {err}")

    # ---- map click ----
    def _handle_click(self, lat, lon):
        self._process_point(lat, lon, source="map click")

    # ---- shared: snap to nearest lanelet + publish ----
    def _process_point(self, lat, lon, source):
        res = self._geo.find_nearest_pose(lat, lon)
        if res is None:
            self.status.setText("No lanelets found on this map.")
            return

        if res["dist_m"] > FAR_FROM_LANE_THRESHOLD_M:
            reply = QMessageBox.question(
                self, "Far from any lane",
                f"The nearest lane is {res['dist_m']:.0f} m away from this {source} — "
                "it may be outside this map's coverage. Send the Rough Goal anyway?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No,
            )
            if reply != QMessageBox.Yes:
                self.status.setText(f"Cancelled ({source}, {res['dist_m']:.0f} m from nearest lane).")
                return

        bearing_deg = (90.0 - math.degrees(res["yaw_rad"])) % 360.0
        self.web.page().runJavaScript(
            f"placeGoalMarker({res['lat']}, {res['lon']}, {bearing_deg});"
        )

        try:
            self._publisher.publish_goal(res["x"], res["y"], res["z"], res["yaw_rad"])
            status = (f"✓ Rough Goal sent ({source}) — x={res['x']:.2f} y={res['y']:.2f} "
                       f"heading={math.degrees(res['yaw_rad']):.1f}° (lane distance {res['dist_m']:.2f} m)")
        except Exception as e:
            status = f"✗ Failed to send: {e}"

        self.status.setText(status)
        self.log.append(status)
        self._log_fn(status)


if __name__ == "__main__":
    import sys
    from PyQt5.QtWidgets import QApplication
    app = QApplication(sys.argv)
    dlg = MapPickerDialog(None, "/home/anil/cuip_autoware_map/mlk_sim_UTM")
    dlg.show()
    sys.exit(app.exec_())
