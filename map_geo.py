#!/usr/bin/env python3
"""Parses an Autoware lanelet2 (.osm) map + its map_projector_info.yaml and
provides lat/lon <-> local map-frame conversion plus 'nearest lanelet
centerline point + travel direction' lookups, using only pyproj (no lanelet2
python bindings / ROS2 needed).

Validated against real map data: pyproj TransverseMercator reproduces the
map's own embedded local_x/local_y ground truth to <1mm.
"""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pyproj
import requests
import yaml

NOMINATIM_URL = "https://nominatim.openstreetmap.org/search"


def geocode_address(query, bias_lat=None, bias_lon=None, timeout=8):
    """Look up an address via OpenStreetMap Nominatim. Returns
    (lat, lon, display_name) for the best match, biased towards
    (bias_lat, bias_lon) if given, or None if nothing was found.
    """
    params = {"q": query, "format": "json", "limit": 1}
    if bias_lat is not None and bias_lon is not None:
        d = 0.05  # ~5km soft bias box around the map area
        params["viewbox"] = f"{bias_lon-d},{bias_lat+d},{bias_lon+d},{bias_lat-d}"
        params["bounded"] = 0
    headers = {"User-Agent": "autoware-gui-rough-goal/1.0"}
    resp = requests.get(NOMINATIM_URL, params=params, headers=headers, timeout=timeout)
    resp.raise_for_status()
    results = resp.json()
    if not results:
        return None
    top = results[0]
    return float(top["lat"]), float(top["lon"]), top.get("display_name", query)


class MapGeoData:
    def __init__(self, map_folder: Path):
        map_folder = Path(map_folder)
        osm_path = map_folder / "lanelet2_map.osm"
        proj_path = map_folder / "map_projector_info.yaml"
        if not osm_path.exists():
            raise FileNotFoundError(f"lanelet2_map.osm not found in {map_folder}")
        if not proj_path.exists():
            raise FileNotFoundError(f"map_projector_info.yaml not found in {map_folder}")

        info = yaml.safe_load(proj_path.read_text())
        self.projector_type = info.get("projector_type", "TransverseMercator")

        if self.projector_type == "TransverseMercator":
            origin = info["map_origin"]
            self.origin_lat = float(origin["latitude"])
            self.origin_lon = float(origin["longitude"])
            scale = float(info.get("scale_factor", 1))
            self._to_local = pyproj.Transformer.from_crs(
                "EPSG:4326",
                f"+proj=tmerc +lat_0={self.origin_lat} +lon_0={self.origin_lon} "
                f"+k={scale} +x_0=0 +y_0=0 +ellps=WGS84 +units=m +no_defs",
                always_xy=True,
            )
            self._to_latlon = pyproj.Transformer.from_crs(
                f"+proj=tmerc +lat_0={self.origin_lat} +lon_0={self.origin_lon} "
                f"+k={scale} +x_0=0 +y_0=0 +ellps=WGS84 +units=m +no_defs",
                "EPSG:4326",
                always_xy=True,
            )
        elif self.projector_type == "MGRS":
            raise NotImplementedError(
                "MGRS-projected maps aren't supported by this tool yet — "
                "only TransverseMercator maps (map_origin lat/lon) are."
            )
        else:
            raise NotImplementedError(f"Unsupported projector_type: {self.projector_type}")

        self._parse_osm(osm_path)

    # ---- coordinate helpers ----
    def latlon_to_local(self, lat, lon):
        x, y = self._to_local.transform(lon, lat)
        return x, y

    def local_to_latlon(self, x, y):
        lon, lat = self._to_latlon.transform(x, y)
        return lat, lon

    # ---- osm parsing ----
    def _parse_osm(self, osm_path):
        tree = ET.parse(osm_path)
        root = tree.getroot()

        self.nodes = {}  # id -> (lat, lon, x, y, ele)
        for node in root.findall("node"):
            nid = node.get("id")
            lat = float(node.get("lat"))
            lon = float(node.get("lon"))
            ele = 0.0
            lx = ly = None
            for tag in node.findall("tag"):
                k, v = tag.get("k"), tag.get("v")
                if k == "ele":
                    try:
                        ele = float(v)
                    except (TypeError, ValueError):
                        pass
                elif k == "local_x":
                    lx = float(v)
                elif k == "local_y":
                    ly = float(v)
            if lx is None or ly is None:
                lx, ly = self.latlon_to_local(lat, lon)
            self.nodes[nid] = (lat, lon, lx, ly, ele)

        self.ways = {}  # id -> [node_id, ...]
        for way in root.findall("way"):
            wid = way.get("id")
            self.ways[wid] = [nd.get("ref") for nd in way.findall("nd")]

        # lanelets: relations with tag type=lanelet, using the precomputed
        # 'centerline' member way (falls back to left/right midpoint).
        self.lanelets = []  # list of dicts: id, centerline=[(lat,lon,x,y,ele),...], subtype
        for rel in root.findall("relation"):
            tags = {t.get("k"): t.get("v") for t in rel.findall("tag")}
            if tags.get("type") != "lanelet":
                continue
            members = {m.get("role"): m.get("ref") for m in rel.findall("member") if m.get("type") == "way"}
            centerline_pts = None
            if "centerline" in members and members["centerline"] in self.ways:
                node_ids = self.ways[members["centerline"]]
                centerline_pts = [self.nodes[n] for n in node_ids if n in self.nodes]
            elif "left" in members and "right" in members:
                left = [self.nodes[n] for n in self.ways.get(members["left"], []) if n in self.nodes]
                right = [self.nodes[n] for n in self.ways.get(members["right"], []) if n in self.nodes]
                if left and right:
                    n = min(len(left), len(right))
                    centerline_pts = []
                    for i in range(n):
                        li, ri = left[int(i * (len(left) - 1) / max(n - 1, 1))], right[int(i * (len(right) - 1) / max(n - 1, 1))]
                        centerline_pts.append((
                            (li[0] + ri[0]) / 2, (li[1] + ri[1]) / 2,
                            (li[2] + ri[2]) / 2, (li[3] + ri[3]) / 2,
                            (li[4] + ri[4]) / 2,
                        ))
            if centerline_pts and len(centerline_pts) >= 2:
                self.lanelets.append({
                    "id": rel.get("id"),
                    "centerline": centerline_pts,
                    "subtype": tags.get("subtype", ""),
                })

    # ---- overlay data for the map widget ----
    def centerline_polylines_latlon(self):
        """List of [(lat, lon), ...] per lanelet, for drawing on a slippy map."""
        return [[(p[0], p[1]) for p in ll["centerline"]] for ll in self.lanelets]

    # ---- nearest-lanelet lookup ----
    def find_nearest_pose(self, lat, lon):
        """Given a clicked lat/lon, returns the pose (projected onto the
        nearest lanelet centerline segment, heading = lanelet direction) as:
        dict(lat, lon, x, y, z, yaw_rad)
        or None if the map has no lanelets.
        """
        cx, cy = self.latlon_to_local(lat, lon)

        best = None  # (dist2, x, y, z, yaw)
        for ll in self.lanelets:
            pts = ll["centerline"]
            for i in range(len(pts) - 1):
                _, _, x1, y1, z1 = pts[i]
                _, _, x2, y2, z2 = pts[i + 1]
                dx, dy = x2 - x1, y2 - y1
                seg_len2 = dx * dx + dy * dy
                if seg_len2 < 1e-9:
                    continue
                t = ((cx - x1) * dx + (cy - y1) * dy) / seg_len2
                t = max(0.0, min(1.0, t))
                px, py = x1 + t * dx, y1 + t * dy
                pz = z1 + t * (z2 - z1)
                dist2 = (cx - px) ** 2 + (cy - py) ** 2
                if best is None or dist2 < best[0]:
                    yaw = math.atan2(dy, dx)
                    best = (dist2, px, py, pz, yaw)

        if best is None:
            return None
        dist2, x, y, z, yaw = best
        plat, plon = self.local_to_latlon(x, y)
        return {
            "lat": plat, "lon": plon,
            "x": x, "y": y, "z": z,
            "yaw_rad": yaw,
            "dist_m": math.sqrt(dist2),
        }
