"""Writing a flight plan.

The page sends the finished plan (segments and points in WGS 84 lon/lat); this module writes:

  Segments for DJI Pilot 2/<segment>.kml   one flight polygon per file, in StandardKML's layout
                                           (Google Earth's), which the DJI Pilot 2 app imports
  <name> - control points.csv / .kml       GCP, QC and base positions for the survey crew
  <name> - segments.csv                    one row per segment (size, GCPs, flight estimate)
  <name> - segments.geojson / control points.geojson   for QGIS
  <name> - plan settings.json              the parameters, to plan the same way again

Grid coordinates in the CSV are computed here (crs.py), not taken from the page.
"""
import csv
import io
import json
import os
import re
from xml.sax.saxutils import escape

from . import __version__, crs as crsmod, wpml

# ---- StandardKML's template (the same strings as the KML Standardizer) ------------------------------
_DOC_START = '''<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2" xmlns:gx="http://www.google.com/kml/ext/2.2" xmlns:kml="http://www.opengis.net/kml/2.2" xmlns:atom="http://www.w3.org/2005/Atom">
<Document>
\t<name>@#kml#@</name>
\t<StyleMap id="m_ylw-pushpin1">
\t\t<Pair>
\t\t\t<key>normal</key>
\t\t\t<styleUrl>#s_ylw-pushpin00</styleUrl>
\t\t</Pair>
\t\t<Pair>
\t\t\t<key>highlight</key>
\t\t\t<styleUrl>#s_ylw-pushpin_hl0</styleUrl>
\t\t</Pair>
\t</StyleMap>
\t<Style id="s_ylw-pushpin00">
\t\t<IconStyle>
\t\t\t<scale>1.1</scale>
\t\t\t<Icon>
\t\t\t\t<href>http://maps.google.com/mapfiles/kml/pushpin/ylw-pushpin.png</href>
\t\t\t</Icon>
\t\t\t<hotSpot x="20" y="2" xunits="pixels" yunits="pixels"/>
\t\t</IconStyle>
\t</Style>
\t<Style id="s_ylw-pushpin_hl0">
\t\t<IconStyle>
\t\t\t<scale>1.3</scale>
\t\t\t<Icon>
\t\t\t\t<href>http://maps.google.com/mapfiles/kml/pushpin/ylw-pushpin.png</href>
\t\t\t</Icon>
\t\t\t<hotSpot x="20" y="2" xunits="pixels" yunits="pixels"/>
\t\t</IconStyle>
\t</Style>'''
_POLY_START = '''\t<Placemark>
\t\t<name>%s</name>
\t\t<styleUrl>#m_ylw-pushpin1</styleUrl>
\t\t<Polygon>
\t\t\t<tessellate>1</tessellate>
\t\t\t<outerBoundaryIs>
\t\t\t\t<LinearRing>
\t\t\t\t\t<coordinates>'''
_OUTER_END = '''
\t\t\t\t\t</coordinates>
\t\t\t\t</LinearRing>
\t\t\t</outerBoundaryIs>'''
_POLY_CLOSE = '''
\t\t</Polygon>
\t</Placemark>'''
_HOLE_START = "\n\t\t\t<innerBoundaryIs>\n\t\t\t\t<LinearRing>\n\t\t\t\t\t<coordinates>"
_HOLE_END = "\n\t\t\t\t\t</coordinates>\n\t\t\t\t</LinearRing>\n\t\t\t</innerBoundaryIs>"
_DOC_END = '</Document>\n</kml>'

_RESERVED = {"CON", "PRN", "AUX", "NUL"} | {"COM%d" % i for i in range(1, 10)} | {"LPT%d" % i for i in range(1, 10)}


class ExportError(Exception):
    """Something that stops the export; the message is meant for the user."""


def safe_name(text, fallback="plan"):
    name = re.sub(r'[<>:"/\\|?*\x00-\x1f]+', "_", str(text or "")).strip().rstrip(". ")
    name = re.sub(r"\s+", " ", name)[:120].rstrip(". ")
    if name.upper().split(".")[0] in _RESERVED:
        name += "_"
    return name or fallback


def _closed(ring):
    ring = [list(p) for p in ring]
    if ring and (ring[0][0] != ring[-1][0] or ring[0][1] != ring[-1][1]):
        ring.append(ring[0])
    return ring


def _ccw(ring, outer=True):
    s = 0.0
    for i in range(len(ring)):
        x1, y1 = ring[i][:2]
        x2, y2 = ring[(i + 1) % len(ring)][:2]
        s += x1 * y2 - x2 * y1
    return ring if (s > 0) == outer else ring[::-1]


def _coords(ring, tabs):
    text = " ".join("%.9f,%.9f,0" % (p[0], p[1]) for p in _closed(ring))
    indent = "\t" * tabs
    return "\n%s%s \n%s" % (indent, text, indent[:-1])


def segment_kml(file_name, rings, placemark="Untitled Polygon"):
    """One flight polygon in StandardKML's layout. The outer ring is written counter-clockwise
    and holes clockwise (KML's rule); a polygon without holes has no innerBoundaryIs."""
    if not rings or len(rings[0]) < 3:
        raise ExportError("%s: invalid polygon geometry" % file_name)
    parts = [_DOC_START.replace("@#kml#@", escape(file_name)), _POLY_START % escape(placemark),
             _coords(_ccw(rings[0], True), 6), _OUTER_END]
    for hole in rings[1:]:
        parts += [_HOLE_START, _coords(_ccw(hole, False), 6), _HOLE_END]
    parts += [_POLY_CLOSE, _DOC_END]
    return "".join(parts)


# ---- point KML ----------------------------------------------------------------------------------------
def _table(rows):
    cells = "".join("<tr><td>%s</td><td><b>%s</b></td></tr>" % (escape(str(k)), escape(str(v))) for k, v in rows)
    return "<![CDATA[<table style=\"font-family:Arial;font-size:12px\">%s</table>]]>" % cells


def _point_rows(p):
    rows = [("Point", p["name"]), ("Type", TYPE_LABEL.get(p["kind"], p["kind"])),
            ("Latitude (WGS 84)", "%.9f" % p["lat"]), ("Longitude (WGS 84)", "%.9f" % p["lon"])]
    if p.get("grid"):
        rows += [("Easting (%s)" % p["gridLabel"], "%.3f" % p["grid"][0]), ("Northing (%s)" % p["gridLabel"], "%.3f" % p["grid"][1])]
    if p.get("segNames"):
        rows.append(("Segments", ", ".join(p["segNames"])))
    return rows


POINT_ICONS = {"gcp": ("ff4d48e5", "http://maps.google.com/mapfiles/kml/shapes/triangle.png"),
               "qc": ("ffe6b822", "http://maps.google.com/mapfiles/kml/shapes/target.png"),
               "base": ("ff3bc2f0", "http://maps.google.com/mapfiles/kml/shapes/square.png")}


def _point_styles():
    return ['<Style id="%s"><IconStyle><color>%s</color><scale>1.0</scale><Icon><href>%s</href></Icon></IconStyle>'
            '<LabelStyle><scale>0.8</scale></LabelStyle></Style>' % (k, col, href) for k, (col, href) in POINT_ICONS.items()]


def points_kml(title, points):
    """GCP, QC and D-RTK base points, one folder each, with both WGS 84 and grid coordinates in the description."""
    st = ['<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2">\n<Document>', "<name>%s</name>" % escape(title)]
    st += _point_styles()
    for kind, label in (("gcp", "GCPs"), ("qc", "QC (check) points"), ("base", "D-RTK base stations")):
        pts = [p for p in points if p["kind"] == kind]
        if not pts:
            continue
        st.append("<Folder><name>%s</name>" % label)
        for p in pts:
            st.append("<Placemark><name>%s</name><description>%s</description><styleUrl>#%s</styleUrl><Point><coordinates>%.9f,%.9f,0</coordinates></Point></Placemark>"
                      % (escape(p["name"]), _table(_point_rows(p)), kind, p["lon"], p["lat"]))
        st.append("</Folder>")
    st.append("</Document>\n</kml>")
    return "\n".join(st)


# ---- tables -------------------------------------------------------------------------------------------
TYPE_LABEL = {"gcp": "GCP", "qc": "QC", "base": "Base"}


def grid_coordinates(points, crs_key, fallback_lon=57.0, fallback_lat=22.0):
    lons = [p["lon"] for p in points] or [fallback_lon]
    lats = [p["lat"] for p in points] or [fallback_lat]
    c = crsmod.export_crs(crs_key, sum(lons) / len(lons), sum(lats) / len(lats))
    for p in points:
        p["grid"] = c.from_wgs84(p["lon"], p["lat"])
        p["gridLabel"] = c.label
    return c


def points_csv(points, c, layout="full"):
    """Every layout has both WGS 84 latitude/longitude and the grid easting/northing (c: a projected system)."""
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\r\n")
    en = lambda p: ("%.3f" % p["grid"][0], "%.3f" % p["grid"][1])
    ll = lambda p: ("%.9f" % p["lat"], "%.9f" % p["lon"])
    if layout == "simple":
        w.writerow(["Name", "Easting", "Northing", "Latitude", "Longitude"])
        for p in points:
            w.writerow([p["name"], *en(p), *ll(p)])
        return buf.getvalue()
    if layout == "standard":
        w.writerow(["Name", "Type", "Easting", "Northing", "Latitude", "Longitude"])
        for p in points:
            w.writerow([p["name"], TYPE_LABEL.get(p["kind"], p["kind"]), *en(p), *ll(p)])
        return buf.getvalue()
    w.writerow(["Name", "Type", "Easting", "Northing", "Latitude", "Longitude", "Grid system", "Segments"])
    for p in points:
        w.writerow([p["name"], TYPE_LABEL.get(p["kind"], p["kind"]), *en(p), *ll(p), "%s (%s)" % (c.label, c.code),
                    " ".join(p.get("segNames") or [])])
    return buf.getvalue()


def segments_csv(segments):
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\r\n")
    w.writerow(["Segment", "Area (km2)", "Flight area (km2)", "Length (m)", "Width (m)", "Cut direction (deg)", "Course (deg)",
                "GCPs", "QC", "Base station", "Flight (min)", "Lines", "Photos", "Checks"])
    for s in segments:
        est = s.get("est") or {}
        w.writerow([s["name"], "%.4f" % (s["area"] / 1e6), "%.4f" % (s["flyArea"] / 1e6), round(s["dims"][0]), round(s["dims"][1]),
                    "" if s.get("cutAz") is None else "%.0f" % s["cutAz"], "%.0f" % est.get("course", 0), s["gcp"], s["qc"], s.get("baseName", ""),
                    "%.1f" % est.get("minutes", 0), est.get("lines", ""), est.get("photos", ""),
                    "; ".join(t for lvl, t in (s.get("flags") or []) if lvl != "info")])
    return buf.getvalue()


def _gj_poly(rings):
    return {"type": "Polygon", "coordinates": [[[round(p[0], 9), round(p[1], 9)] for p in _closed(_ccw(r, i == 0))] for i, r in enumerate(rings)]}


def segments_geojson(segments):
    feats = []
    for s in segments:
        est = s.get("est") or {}
        props = {"name": s["name"], "area_km2": round(s["area"] / 1e6, 5), "fly_km2": round(s["flyArea"] / 1e6, 5),
                 "length_m": round(s["dims"][0], 1), "width_m": round(s["dims"][1], 1), "cut_deg": s.get("cutAz"),
                 "gcp": s["gcp"], "qc": s["qc"], "base": s.get("baseName", ""), "minutes": round(est.get("minutes", 0), 1),
                 "checks": "; ".join(t for lvl, t in (s.get("flags") or []) if lvl != "info")}
        feats.append({"type": "Feature", "properties": dict(props, layer="flight"), "geometry": _gj_poly(s["fly"])})
        feats.append({"type": "Feature", "properties": dict(props, layer="core"), "geometry": _gj_poly(s["core"])})
    return json.dumps({"type": "FeatureCollection", "name": "segments", "features": feats}, ensure_ascii=False)


def points_geojson(points):
    feats = []
    for p in points:
        props = {"name": p["name"], "type": TYPE_LABEL.get(p["kind"], p["kind"]), "segments": " ".join(p.get("segNames") or []),
                 "lat": round(p["lat"], 9), "lon": round(p["lon"], 9)}
        if p.get("grid"):
            props.update({"x": round(p["grid"][0], 3), "y": round(p["grid"][1], 3), "crs": p.get("gridLabel")})
        feats.append({"type": "Feature", "properties": props, "geometry": {"type": "Point", "coordinates": [round(p["lon"], 9), round(p["lat"], 9)]}})
    return json.dumps({"type": "FeatureCollection", "name": "control_points", "features": feats}, ensure_ascii=False)


# ---- the export ---------------------------------------------------------------------------------------
SEGMENT_FOLDER = "Segments for DJI Pilot 2"


def targets(payload):
    """(relative path, maker) for every file the export writes."""
    name = safe_name(payload.get("name"), "Flight plan")
    out = payload.get("outputs") or {}
    plan = payload
    files = []
    if out.get("segments", True):
        seen = {}
        for s in plan["segments"]:
            stem = safe_name(s["name"], "segment")
            key = stem.lower()
            if key in seen:
                seen[key] += 1
                stem = "%s (%d)" % (stem[:110], seen[key])
            else:
                seen[key] = 1
            fn = stem + ".kml"
            files.append((os.path.join(SEGMENT_FOLDER, fn), lambda s=s, fn=fn: segment_kml(fn, s["fly"])))
    if out.get("wpmlKmz", False):
        seen_w = {}
        wpml_opts = payload.get("wpml") or {}
        params = payload.get("params") or {}
        for s in plan["segments"]:
            stem = safe_name(s["name"], "segment")
            key = stem.lower()
            if key in seen_w:
                seen_w[key] += 1
                stem = "%s (%d)" % (stem[:110], seen_w[key])
            else:
                seen_w[key] = 1
            fn = stem + ".kmz"
            files.append((
                os.path.join(wpml.WPML_FOLDER, fn),
                lambda s=s, stem=stem, params=params, wpml_opts=wpml_opts: wpml.segment_wpml_kmz(
                    stem, s, params, wpml_opts
                ),
            ))
    pts = plan["points"]
    if out.get("pointsCsv", True) and pts:
        files.append((name + " - control points.csv", lambda: points_csv(pts, plan["_crs"], payload.get("csvLayout", "full"))))
    if out.get("pointsKml", True) and pts:
        files.append((name + " - control points.kml", lambda: points_kml(name + " - control points", pts)))
    if out.get("summary", True):
        files.append((name + " - segments.csv", lambda: segments_csv(plan["segments"])))
    if out.get("geojson", False):
        files.append((name + " - segments.geojson", lambda: segments_geojson(plan["segments"])))
        if pts:
            files.append((name + " - control points.geojson", lambda: points_geojson(pts)))
    if out.get("settings", True):
        files.append((name + " - plan settings.json", lambda: json.dumps({"app": "Flight Planner", "version": __version__, "source": payload.get("source"),
                                                                         "parameters": payload.get("params"), "crs": plan["_crs"].code}, indent=1, ensure_ascii=False)))
    return files


def export(payload, overwrite=False):
    """Write the plan. Returns {"folder", "written": [relative paths]} or, when files exist and
    overwrite is False, {"exists": [relative paths]} without writing anything."""
    folder = (payload.get("folder") or "").strip()
    if not folder:
        raise ExportError("choose a folder to write to")
    if not payload.get("segments"):
        raise ExportError("there are no segments to write")
    segs = [dict(s) for s in payload["segments"]]
    pts = [dict(p) for p in (payload.get("points") or [])]
    work = dict(payload, folder=folder, segments=segs, points=pts)
    for s in segs:
        names = [p["name"] for p in pts if s["id"] in p.get("segs", [])]
        s.setdefault("pointNames", names)
    seg_name = {s["id"]: s["name"] for s in segs}
    for p in pts:
        p["segNames"] = [seg_name[i] for i in p.get("segs", []) if i in seg_name]
    key = work.get("crs") or "psd93-utm40"
    if key == "wgs84-geo":            # latitude/longitude are always written; the grid columns need a projected system
        key = "psd93-utm40"
    first_pt = segs[0]["fly"][0][0] if segs and segs[0].get("fly") and segs[0]["fly"][0] else [57.0, 22.0]
    work["_crs"] = grid_coordinates(pts, key, fallback_lon=first_pt[0], fallback_lat=first_pt[1])
    files = targets(work)
    existing = [rel for rel, _ in files if os.path.exists(os.path.join(folder, rel))]
    if existing and not overwrite:
        return {"exists": existing, "folder": folder}
    seg_dir = os.path.join(folder, SEGMENT_FOLDER)
    wpml_dir = os.path.join(folder, wpml.WPML_FOLDER)
    try:
        os.makedirs(folder, exist_ok=True)
        if any(rel.startswith(SEGMENT_FOLDER) for rel, _ in files):
            os.makedirs(seg_dir, exist_ok=True)
        if any(rel.startswith(wpml.WPML_FOLDER) for rel, _ in files):
            os.makedirs(wpml_dir, exist_ok=True)
    except OSError as exc:
        raise ExportError("cannot create %s: %s" % (folder, exc.strerror or exc))
    written = []
    for rel, make in files:
        path = os.path.join(folder, rel)
        data = make()
        tmp = path + ".part"
        try:
            if isinstance(data, (bytes, bytearray)):
                with open(tmp, "wb") as fh:
                    fh.write(data)
            elif rel.startswith(SEGMENT_FOLDER):
                with open(tmp, "w", encoding="utf-8", newline="\r\n") as fh:      # CRLF, as StandardKML
                    fh.write(data)
            else:
                with open(tmp, "w", encoding="utf-8", newline="") as fh:
                    fh.write(data)
            os.replace(tmp, path)
        except OSError as exc:
            try:
                os.remove(tmp)
            except OSError:
                pass
            raise ExportError("cannot write %s: %s" % (rel, exc.strerror or exc))
        written.append(rel)
    return {"folder": folder, "written": written}
