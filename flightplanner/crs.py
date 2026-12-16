"""Coordinate systems the Flight Planner reads and writes.

Everything inside the planner is WGS 84 longitude/latitude. Inputs in a projected system are
converted on reading; GCP lists are written in the system chosen for export.

Supported: WGS 84 geographic (EPSG:4326), WGS 84 / UTM north and south (EPSG:326xx, 327xx),
PSD93 geographic (EPSG:4134), PSD93 / UTM zone 39N and 40N (EPSG:3439, 3440, PDO's grid in Oman) and
Web Mercator (EPSG:3857). The PSD93 datum shift is the 7-parameter transformation of the
PSHD93 Converter (PDO parameters, Coordinate Frame, full rotation matrix), which reproduces
Leica Geo Office to its 1 mm rounding. Heights are not converted (0 is used), which moves a
horizontal position by well under a millimetre.
"""
import math
import re

from .geodesy import Ellipsoid, Helmert, TransverseMercator, ecef_to_geodetic, geodetic_to_ecef

WGS84 = Ellipsoid("WGS 84", 6378137.0, 298.257223563)
GRS80 = Ellipsoid("GRS 1980", 6378137.0, 298.257222101)                         # EPSG:7019 (ONGD17/14, ETRS89, NAD83, GDA2020)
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
        self.code = code            # e.g. "EPSG:3440"
        self.label = label
        self.kind = kind            # "geographic", "utm" or "mercator"
        self.zone = zone
        self.south = south
        self.datum = datum          # "wgs84", "psd93", "ongd17", "ongd14", "etrs89", "nad83", "gda2020"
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


def from_text(text):
    """A Crs from a .prj WKT, an OGC URN / 'EPSG:n' string or a GeoJSON crs name.

    Returns None for an empty text (the caller decides the default) and raises CrsError
    for a system that is recognised as something else."""
    t = (text or "").strip()
    if not t:
        return None
    m = re.search(r"EPSG\D{0,3}(\d{4,6})\s*$", t) or re.search(r"^(\d{4,6})$", t)
    if m:
        c = by_epsg(m.group(1))
        if c:
            return c
    m = (re.search(r'AUTHORITY\["EPSG",\s*"?(\d+)"?\]\s*\]\s*$', t)
         or re.search(r'ID\["EPSG",\s*"?(\d+)"?\]\s*\]\s*$', t))
    if m:
        c = by_epsg(m.group(1))
        if c:
            return c
    low = t.lower()
    psd = any(k in low for k in ("psd93", "psd_93", "pdo_1993", "pdo survey datum", "pdo_survey_datum", "d_pdo"))
    ongd17 = "ongd17" in low or "ongd_17" in low or "ongd 2017" in low
    ongd14 = "ongd14" in low or "ongd_14" in low or "ongd 2014" in low
    etrs89 = "etrs89" in low or "etrs_1989" in low or "etrs 89" in low
    nad83 = "nad83" in low or "nad_1983" in low or "north_american_1983" in low
    gda2020 = "gda2020" in low or "gda_2020" in low
    if low.startswith(("projcs", "projcrs", "projectedcrs")) or "projection[" in low or "conversion[" in low:
        if "mercator_auxiliary_sphere" in low or "pseudo-mercator" in low or "pseudo_mercator" in low or "popular visualisation" in low:
            return by_epsg(3857)
        m = re.search(r"(?:utm|mga)[ _]zone[ _](\d{1,2})\s*([ns])?", low)
        cm = re.search(r'(?:central_meridian|longitude of natural origin)"?\s*,\s*(-?[\d.]+)', low)
        fn = re.search(r'(?:false_northing|false northing)"?\s*,\s*(-?[\d.]+)', low)
        zone = int(m.group(1)) if m else None
        south = bool(m and m.group(2) == "s") or (fn is not None and float(fn.group(1)) > 1e6)
        if zone is None and cm and ("transverse_mercator" in low or "transverse mercator" in low):
            lon0 = float(cm.group(1))
            if abs((lon0 + 183) / 6 - round((lon0 + 183) / 6)) < 1e-9:
                zone = int(round((lon0 + 183) / 6))
        if zone is not None and 1 <= zone <= 60:
            if psd:
                if zone not in (39, 40) or south:
                    raise CrsError("PSD93 is only supported in UTM zones 39N and 40N (EPSG:3439, EPSG:3440)")
                return by_epsg(3400 + zone)
            if ongd17 and not south and zone in (39, 40, 41):
                return by_epsg(9256 + zone)
            if ongd14 and not south and zone in (39, 40):
                return by_epsg(7335 + zone)
            if etrs89 and not south and 28 <= zone <= 38:
                return by_epsg(25800 + zone)
            if nad83 and not south and 1 <= zone <= 23:
                return by_epsg(26900 + zone)
            if gda2020 and 49 <= zone <= 56:
                return by_epsg(7800 + zone)
            if "wgs" in low and "84" in low:
                return by_epsg((32700 if south else 32600) + zone)
        name = re.search(r'^\w+\["([^"]+)"', t)
        raise CrsError("the coordinate system '%s' is not supported; export the layer in WGS 84 "
                       "(EPSG:4326), a WGS 84 UTM zone or PSD93 / UTM 39N / 40N" % (name.group(1) if name else t[:60]))
    if low.startswith(("geogcs", "geogcrs", "geodcrs", "geographiccrs")):
        if psd:
            return by_epsg(4134)
        if ongd17:
            return by_epsg(9294)
        if ongd14:
            return by_epsg(7373)
        if ("wgs" in low and "84" in low) or etrs89 or nad83 or gda2020:
            return WGS84_GEO
        name = re.search(r'^\w+\["([^"]+)"', t)
        raise CrsError("the datum of '%s' is not supported; export the layer in WGS 84" % (name.group(1) if name else t[:60]))
    raise CrsError("cannot tell the coordinate system from '%s'" % t[:80])


# systems offered when writing GCP lists: key -> factory(data_lon, data_lat) -> Crs
def export_crs(key, lon=57.0, lat=22.0):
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
