# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Coordinate systems for Aerial Survey Flight Planner."""
import math
import re

from .geodesy import Ellipsoid, Helmert, TransverseMercator, ecef_to_geodetic, geodetic_to_ecef

WGS84 = Ellipsoid("WGS 84", 6378137.0, 298.257223563)
GRS80 = Ellipsoid("GRS 1980", 6378137.0, 298.257222101)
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
            if datum == "psd93":
                ell = CLARKE_1880_RGS
            elif datum in ("ongd17", "ongd14", "etrs89", "nad83", "gda2020"):
                ell = GRS80
            else:
                ell = WGS84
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
    if code == 9294:
        return Crs("EPSG:9294", "ONGD17 (lat/lon)", "geographic", datum="ongd17")
    if code in (9295, 9296, 9297):
        z = code - 9256
        return Crs("EPSG:%d" % code, "ONGD17 / UTM zone %dN" % z, "utm", z, datum="ongd17")
    if code == 7373:
        return Crs("EPSG:7373", "ONGD14 (lat/lon)", "geographic", datum="ongd14")
    if code in (7374, 7375):
        z = code - 7335
        return Crs("EPSG:%d" % code, "ONGD14 / UTM zone %dN" % z, "utm", z, datum="ongd14")
    if 25828 <= code <= 25838:
        z = code - 25800
        return Crs("EPSG:%d" % code, "ETRS89 / UTM zone %dN" % z, "utm", z, datum="etrs89")
    if 26901 <= code <= 26923:
        z = code - 26900
        return Crs("EPSG:%d" % code, "NAD83 / UTM zone %dN" % z, "utm", z, datum="nad83")
    if 7849 <= code <= 7856:
        z = code - 7800
        return Crs("EPSG:%d" % code, "GDA2020 / MGA zone %d" % z, "utm", z, south=True, datum="gda2020")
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
    if key == "ongd17-utm40":
        return by_epsg(9296)
    if key == "ongd17-utm39":
        return by_epsg(9295)
    if key == "ongd17-utm41":
        return by_epsg(9297)
    if key == "ongd14-utm40":
        return by_epsg(7375)
    if key == "ongd14-utm39":
        return by_epsg(7374)
    if key == "wgs84-geo":
        return WGS84_GEO
    m_etrs = re.fullmatch(r"etrs89-utm(\d{1,2})n?", key)
    if m_etrs:
        z = int(m_etrs.group(1))
        if 28 <= z <= 38:
            return by_epsg(25800 + z)
    m_nad = re.fullmatch(r"nad83-utm(\d{1,2})n?", key)
    if m_nad:
        z = int(m_nad.group(1))
        if 1 <= z <= 23:
            return by_epsg(26900 + z)
    m_gda = re.fullmatch(r"gda2020-mga(\d{1,2})s?", key)
    if m_gda:
        z = int(m_gda.group(1))
        if 49 <= z <= 56:
            return by_epsg(7800 + z)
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


def _crs_item(key, lon=57.0, lat=22.0):
    c = export_crs(key, lon, lat)
    return {"key": key, "code": c.code, "label": "%s (%s)" % (c.label, c.code), "short": c.label}


def recommend_crs(lon, lat):
    """Offline centroid-based lookup returning top-3 local/regional CRSs plus secondary fallbacks."""
    lon = float(lon)
    lat = float(lat)
    z = utm_zone(lon)
    hemi = "s" if lat < 0 else "n"
    cm = z * 6.0 - 183.0
    neighbor = min(60, z + 1) if lon >= cm else max(1, z - 1)
    if neighbor == z:
        neighbor = 2 if z == 1 else z - 1

    if 51.5 <= lon <= 60.5 and 16.0 <= lat <= 26.8:
        if lon >= 54.0:
            region = "Oman (UTM 40N)"
            top_keys = ["psd93-utm40", "ongd17-utm40", "wgs84-utm40n"]
            other_keys = ["psd93-utm39", "ongd17-utm39", "wgs84-utm39n", "wgs84-utm"]
        else:
            region = "Oman (UTM 39N)"
            top_keys = ["psd93-utm39", "ongd17-utm39", "wgs84-utm39n"]
            other_keys = ["psd93-utm40", "ongd17-utm40", "wgs84-utm40n", "wgs84-utm"]
    elif -10.5 <= lon <= 32.0 and 35.0 <= lat <= 71.5 and 28 <= z <= 38:
        region = "Europe (UTM %dN)" % z
        top_keys = ["etrs89-utm%d" % z, "wgs84-utm%dn" % z, "wgs84-utm%dn" % neighbor]
        other_keys = ["wgs84-utm"]
    elif -168.0 <= lon <= -52.0 and 24.0 <= lat <= 72.0 and 1 <= z <= 23:
        region = "North America (UTM %dN)" % z
        top_keys = ["nad83-utm%d" % z, "wgs84-utm%dn" % z, "wgs84-utm%dn" % neighbor]
        other_keys = ["wgs84-utm"]
    elif 112.0 <= lon <= 154.0 and -44.0 <= lat <= -10.0 and 49 <= z <= 56:
        region = "Australia (MGA %d)" % z
        top_keys = ["gda2020-mga%d" % z, "wgs84-utm%ds" % z, "wgs84-utm%ds" % neighbor]
        other_keys = ["wgs84-utm"]
    else:
        region = "Global (UTM %d%s)" % (z, hemi.upper())
        top_keys = ["wgs84-utm%d%s" % (z, hemi), "wgs84-utm%d%s" % (neighbor, hemi), "wgs84-utm"]
        other_keys = ["psd93-utm40", "ongd17-utm40"]

    return {
        "region": region,
        "top": [_crs_item(k, lon, lat) for k in top_keys],
        "others": [_crs_item(k, lon, lat) for k in other_keys],
    }
