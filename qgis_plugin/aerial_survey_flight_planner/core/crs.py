# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Coordinate systems for Aerial Survey Flight Planner."""
import math
import re

from .geodesy import Ellipsoid, Helmert, TransverseMercator, ecef_to_geodetic, geodetic_to_ecef

WGS84 = Ellipsoid("WGS 84", 6378137.0, 298.257223563)
CLARKE_1880_RGS = Ellipsoid("Clarke 1880 (RGS)", 6378249.145, 293.465)          # EPSG:7012
PSD93_HELMERT = Helmert(tx=180.624, ty=225.516, tz=-173.919, rx=-0.80970, ry=-1.89755,
                        rz=8.33604, ds_ppm=-16.71006)                         # WGS 84 -> PSD93


class CrsError(Exception):
    """A coordinate system the planner cannot use; the message is meant for the user."""


def wgs84_to_psd93(lon, lat):
    la, lo, _ = ecef_to_geodetic(*PSD93_HELMERT.forward(*geodetic_to_ecef(lat, lon, 0.0, WGS84)),
                                 CLARKE_1880_RGS)
    return lo, la


def psd93_to_wgs84(lon, lat):
    la, lo, _ = ecef_to_geodetic(*PSD93_HELMERT.inverse(*geodetic_to_ecef(lat, lon, 0.0, CLARKE_1880_RGS)),
                                 WGS84)
    return lo, la


def utm_zone(lon):
    return max(1, min(60, int(math.floor((lon + 180.0) / 6.0)) + 1))


class Crs:
    """One supported system: to_wgs84(x, y) -> (lon, lat) and from_wgs84(lon, lat) -> (x, y)."""

    def __init__(self, code, label, kind, zone=None, south=False, datum="wgs84"):
        self.code = code
        self.label = label
        self.kind = kind
        self.zone = zone
        self.south = south
        self.datum = datum
        if kind == "utm":
            ell = CLARKE_1880_RGS if datum == "psd93" else WGS84
            self.tm = TransverseMercator(ell, lon0=zone * 6 - 183, false_northing=10000000.0 if south else 0.0)

    @property
    def projected(self):
        return self.kind != "geographic"

    def to_wgs84(self, x, y):
        if self.kind == "mercator":
            lon = math.degrees(x / 6378137.0)
            lat = math.degrees(2 * math.atan(math.exp(y / 6378137.0)) - math.pi / 2)
            return lon, lat
        if self.kind == "utm":
            lat, lon = self.tm.inverse(x, y)
        else:
            lon, lat = x, y
        if self.datum == "psd93":
            lon, lat = psd93_to_wgs84(lon, lat)
        return lon, lat

    def from_wgs84(self, lon, lat):
        if self.kind == "mercator":
            return (6378137.0 * math.radians(lon),
                    6378137.0 * math.log(math.tan(math.pi / 4 + math.radians(lat) / 2)))
        if self.datum == "psd93":
            lon, lat = wgs84_to_psd93(lon, lat)
        if self.kind == "utm":
            e, n = self.tm.forward(lat, lon)
            return e, n
        return lon, lat


def by_epsg(code):
    """A Crs from an EPSG number, or None when it is not supported."""
    code = int(code)
    if code in (4326, 4979, 4030, 7030, 9057):
        return Crs("EPSG:4326", "WGS 84 (lat/lon)", "geographic")
    if 32601 <= code <= 32660:
        z = code - 32600
        return Crs("EPSG:%d" % code, "WGS 84 / UTM zone %dN" % z, "utm", z)
    if 32701 <= code <= 32760:
        z = code - 32700
        return Crs("EPSG:%d" % code, "WGS 84 / UTM zone %dS" % z, "utm", z, south=True)
    if code == 3439:
        return Crs("EPSG:3439", "PSD93 / UTM zone 39N", "utm", 39, datum="psd93")
    if code == 3440:
        return Crs("EPSG:3440", "PSD93 / UTM zone 40N", "utm", 40, datum="psd93")
    if code == 4134:
        return Crs("EPSG:4134", "PSD93 (lat/lon)", "geographic", datum="psd93")
    if code in (3857, 900913, 3785, 102100):
        return Crs("EPSG:3857", "WGS 84 / Pseudo-Mercator", "mercator")
    return None


WGS84_GEO = by_epsg(4326)


def export_crs(key, lon=57.0, lat=22.0):
    """Grid system factory for exported GCP/QC tables."""
    if key == "psd93-utm40":
        return by_epsg(3440)
    if key == "psd93-utm39":
        return by_epsg(3439)
    if key == "wgs84-geo":
        return WGS84_GEO
    if key.startswith("wgs84-utm"):
        tail = key[9:].lower()
        m = re.fullmatch(r"(\d{1,2})([ns])?", tail)
        if m:
            z = int(m.group(1))
            if 1 <= z <= 60:
                south = (m.group(2) == "s") if m.group(2) else (lat < 0)
                return by_epsg((32700 if south else 32600) + z)
        if not tail:
            base = 32700 if lat < 0 else 32600
            return by_epsg(base + utm_zone(lon))
    raise CrsError("unknown output system %s" % key)
