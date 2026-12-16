"""Reading the input formats, the coordinate systems, and writing the flight plan.

Run from the project folder:  python -m unittest discover tests
(The planning engine has its own tests: node --test tests/test_engine.mjs)
"""
import base64
import csv
import io
import json
import os
import shutil
import struct
import sys
import tempfile
import unittest
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))

from flightplanner import crs, readers, writers  # noqa: E402

SAMPLE = ROOT / "Guide & Sample" / "Topo_Requested_Area.kmz"
STANDARDIZER = ROOT.parent / "KML Standardizer"
NS = "{http://www.opengis.net/kml/2.2}"

UTM40N_PRJ = ('PROJCS["WGS_1984_UTM_Zone_40N",GEOGCS["GCS_WGS_1984",DATUM["D_WGS_1984",SPHEROID["WGS_1984",6378137.0,298.257223563]],'
              'PRIMEM["Greenwich",0.0],UNIT["Degree",0.0174532925199433]],PROJECTION["Transverse_Mercator"],PARAMETER["False_Easting",500000.0],'
              'PARAMETER["False_Northing",0.0],PARAMETER["Central_Meridian",57.0],PARAMETER["Scale_Factor",0.9996],'
              'PARAMETER["Latitude_Of_Origin",0.0],UNIT["Meter",1.0]]')


def shp_polygons(polys):
    """A polygon shapefile (type 5), one record per entry of polys (a list of rings each)."""
    recs, allx, ally = [], [], []
    for i, rings in enumerate(polys):
        pts = [p for r in rings for p in r]
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        allx += xs
        ally += ys
        starts, k = [], 0
        for r in rings:
            starts.append(k)
            k += len(r)
        content = (struct.pack("<i", 5) + struct.pack("<4d", min(xs), min(ys), max(xs), max(ys)) + struct.pack("<ii", len(rings), len(pts))
                   + struct.pack("<%di" % len(rings), *starts) + b"".join(struct.pack("<dd", *p) for p in pts))
        recs.append(struct.pack(">ii", i + 1, len(content) // 2) + content)
    body = b"".join(recs)
    header = (struct.pack(">i", 9994) + b"\0" * 20 + struct.pack(">i", (100 + len(body)) // 2) + struct.pack("<ii", 1000, 5)
              + struct.pack("<4d", min(allx), min(ally), max(allx), max(ally)) + b"\0" * 32)
    return header + body


def dbf_names(names, field="Name", width=24):
    head = struct.pack("<BBBBIHH", 3, 126, 11, 18, len(names), 32 + 32 + 1, 1 + width) + b"\0" * 20
    fd = field.encode().ljust(11, b"\0") + b"C" + b"\0" * 4 + bytes([width, 0]) + b"\0" * 14
    return head + fd + b"\r" + b"".join(b" " + n.encode("utf-8").ljust(width) for n in names) + b"\x1a"


def square_ring(x0, y0, size, clockwise=True):
    r = [(x0, y0), (x0, y0 + size), (x0 + size, y0 + size), (x0 + size, y0), (x0, y0)]
    return r if clockwise else r[::-1]


class TestCrs(unittest.TestCase):
    def test_psd93_utm40(self):
        c = crs.export_crs("psd93-utm40", 56.3)
        e, n = c.from_wgs84(56.3, 22.23)
        self.assertAlmostEqual(e, 427571.8686, places=3)      # same figures as the page's engine.js
        self.assertAlmostEqual(n, 2458208.8129, places=3)
        lon, lat = c.to_wgs84(e, n)
        self.assertAlmostEqual(lon, 56.3, places=8)
        self.assertAlmostEqual(lat, 22.23, places=8)

    def test_wgs84_utm_zone_from_longitude(self):
        c = crs.export_crs("wgs84-utm", 56.3)
        self.assertEqual(c.code, "EPSG:32640")
        self.assertEqual(crs.export_crs("wgs84-utm", 53.9).code, "EPSG:32639")
        # Southern Hemisphere UTM uses 327xx with 10,000,000 m false northing
        cs = crs.export_crs("wgs84-utm", 18.4, -33.9)
        self.assertEqual(cs.code, "EPSG:32734")
        e, n = cs.from_wgs84(18.4, -33.9)
        self.assertGreater(n, 6000000)
        lon, lat = cs.to_wgs84(e, n)
        self.assertAlmostEqual(lon, 18.4, places=7)
        self.assertAlmostEqual(lat, -33.9, places=7)
        # PSD93 / UTM 39N (western Oman)
        c39 = crs.export_crs("psd93-utm39", 53.5)
        self.assertEqual(c39.code, "EPSG:3439")
        e39, n39 = c39.from_wgs84(53.5, 17.5)
        lon39, lat39 = c39.to_wgs84(e39, n39)
        self.assertAlmostEqual(lon39, 53.5, places=8)
        self.assertAlmostEqual(lat39, 17.5, places=8)

    def test_from_text(self):
        self.assertEqual(crs.from_text("EPSG:3440").code, "EPSG:3440")
        self.assertEqual(crs.from_text("EPSG:3439").code, "EPSG:3439")
        self.assertEqual(crs.from_text("urn:ogc:def:crs:EPSG::32640").code, "EPSG:32640")
        self.assertEqual(crs.from_text(UTM40N_PRJ).code, "EPSG:32640")
        wkt2 = ('PROJCRS["WGS 84 / UTM zone 40N",BASEGEOGCRS["WGS 84"],CONVERSION["UTM zone 40N",'
                'METHOD["Transverse Mercator"],PARAMETER["Latitude of natural origin",0],'
                'PARAMETER["Longitude of natural origin",57]],USAGE[SCOPE["Engineering"]],ID["EPSG","32640"]]')
        self.assertEqual(crs.from_text(wkt2).code, "EPSG:32640")
        self.assertFalse(crs.from_text("EPSG:4326").projected)
        with self.assertRaises(crs.CrsError):
            crs.from_text('PROJCS["Lambert_Conformal_Conic",GEOGCS["GCS_Unknown"],PROJECTION["Lambert_Conformal_Conic"]]')
        with self.assertRaises(crs.CrsError):
            crs.from_text('PROJCS["WGS_1984_UTM_Zone_99N",GEOGCS["GCS_WGS_1984"],PROJECTION["Transverse_Mercator"]]')


class TestReaders(unittest.TestCase):
    @unittest.skipUnless(SAMPLE.is_file(), "optional local sample KMZ not present")
    def test_sample_kmz(self):
        (name, fmt, c, feats, notes), = readers.read_path(SAMPLE)
        self.assertEqual(fmt, "KMZ")
        self.assertEqual(len(feats), 46)
        self.assertTrue(all(f["geom"] == "polygon" and not f["problem"] for f in feats))
        self.assertEqual(feats[0]["name"], "YKC_LOC_1")
        self.assertIn("MS_1_11", [f["name"] for f in feats])
        lon, lat = feats[0]["parts"][0][0][0]
        self.assertTrue(55 < lon < 60 and 20 < lat < 25)

    def test_kml_multigeometry_hole_and_line(self):
        kml = b"""<?xml version="1.0"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document>
          <Placemark><name>Block A</name><MultiGeometry>
            <Polygon><outerBoundaryIs><LinearRing><coordinates>57,22 57.02,22 57.02,22.02 57,22.02 57,22</coordinates></LinearRing></outerBoundaryIs>
              <innerBoundaryIs><LinearRing><coordinates>57.005,22.005 57.01,22.005 57.01,22.01 57.005,22.01 57.005,22.005</coordinates></LinearRing></innerBoundaryIs></Polygon>
            <Polygon><outerBoundaryIs><LinearRing><coordinates>57.1,22 57.11,22 57.11,22.01 57.1,22</coordinates></LinearRing></outerBoundaryIs></Polygon>
          </MultiGeometry></Placemark>
          <Placemark><name>Pipeline</name><LineString><coordinates>57,22.1,0 57.05,22.12,0 57.1,22.1,0</coordinates></LineString></Placemark>
        </Document></kml>"""
        (_, fmt, _, feats, _), = readers.read_bytes(kml, "areas.kml")
        poly = next(f for f in feats if f["name"] == "Block A")
        self.assertEqual(poly["geom"], "polygon")
        self.assertEqual(len(poly["parts"]), 2)
        self.assertEqual(len(poly["parts"][0]), 2)                  # outer + hole
        self.assertEqual(len(poly["parts"][0][0]), 4)               # rings are open
        line = next(f for f in feats if f["name"] == "Pipeline")
        self.assertEqual(line["geom"], "line")
        self.assertEqual(len(line["parts"][0]), 3)

    def test_shapefile_projected_with_dbf(self):
        shp = shp_polygons([[square_ring(400000, 2450000, 1000)], [square_ring(402000, 2450000, 500)]])
        (_, fmt, c, feats, notes), = readers.read_bytes(shp, "blocks.shp", {".dbf": dbf_names(["North", "South"]), ".prj": UTM40N_PRJ.encode()})
        self.assertEqual(fmt, "Shapefile")
        self.assertEqual(c.code, "EPSG:32640")
        self.assertEqual([f["name"] for f in feats], ["North", "South"])
        lon, lat = feats[0]["parts"][0][0][0]
        back = crs.by_epsg(32640).from_wgs84(lon, lat)
        self.assertAlmostEqual(back[0], 400000, places=3)
        self.assertAlmostEqual(back[1], 2450000, places=3)
        self.assertEqual(notes, [])

    def test_shapefile_in_zip_and_without_prj(self):
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w") as z:
            z.writestr("area/aoi.shp", shp_polygons([[square_ring(57.0, 22.0, 0.01)]]))
            z.writestr("area/aoi.dbf", dbf_names(["Site 1"]))
        layers = readers.read_bytes(buf.getvalue(), "aoi.zip")
        self.assertEqual(len(layers), 1)
        self.assertEqual(layers[0][3][0]["name"], "Site 1")
        (_, _, _, _, notes), = readers.read_bytes(shp_polygons([[square_ring(57.0, 22.0, 0.01)]]), "x.shp")
        self.assertTrue(any(n[0] == "warning" for n in notes))

    def test_geojson(self):
        gj = {"type": "FeatureCollection", "features": [
            {"type": "Feature", "properties": {"name": "Pad 7"}, "geometry": {"type": "Polygon", "coordinates": [[[57, 22], [57.01, 22], [57.01, 22.01], [57, 22.01], [57, 22]]]}},
            {"type": "Feature", "properties": {"name": "Road"}, "geometry": {"type": "LineString", "coordinates": [[57, 22.1], [57.1, 22.1]]}}]}
        (_, fmt, _, feats, _), = readers.read_bytes(json.dumps(gj).encode(), "aoi.geojson")
        self.assertEqual([f["geom"] for f in feats], ["polygon", "line"])
        self.assertEqual(feats[0]["name"], "Pad 7")

    def test_csv_lonlat_groups_and_projected(self):
        text = "block,lon,lat\nA,57,22\nA,57.01,22\nA,57.01,22.01\nA,57,22.01\nA,57,22\nR,57,22.1\nR,57.05,22.11\nR,57.1,22.1\n"
        (_, fmt, c, feats, notes), = readers.read_bytes(text.encode(), "corners.csv")
        self.assertEqual(c.code, "EPSG:4326")
        self.assertEqual({f["name"]: f["geom"] for f in feats}, {"A": "polygon", "R": "line"})
        e, n = crs.export_crs("psd93-utm40").from_wgs84(57.0, 22.0)
        rows = "Easting,Northing\n%f,%f\n%f,%f\n%f,%f\n%f,%f\n" % (e, n, e + 800, n, e + 800, n + 600, e, n + 600)
        (_, _, c, feats, notes), = readers.read_bytes(rows.encode(), "pts.csv", projected_crs="EPSG:3440")
        self.assertEqual(c.code, "EPSG:3440")
        lon, lat = feats[0]["parts"][0][0][0]
        self.assertAlmostEqual(lon, 57.0, places=7)
        self.assertAlmostEqual(lat, 22.0, places=7)

    def test_gpx_track(self):
        gpx = b"""<?xml version="1.0"?><gpx version="1.1" xmlns="http://www.topografix.com/GPX/1/1"><trk><name>Survey line</name><trkseg>
          <trkpt lat="22.0" lon="57.0"/><trkpt lat="22.01" lon="57.02"/><trkpt lat="22.0" lon="57.04"/></trkseg>
          <trkseg><trkpt lat="22.5" lon="57.5"/><trkpt lat="22.51" lon="57.52"/></trkseg></trk></gpx>"""
        (_, fmt, _, feats, _), = readers.read_bytes(gpx, "route.gpx")
        self.assertEqual(feats[0]["geom"], "line")
        self.assertEqual(feats[0]["name"], "Survey line")
        # Each <trkseg> stays a separate part instead of joining across the gap
        self.assertEqual(len(feats[0]["parts"]), 2)
        self.assertEqual(len(feats[0]["parts"][0]), 3)
        self.assertEqual(len(feats[0]["parts"][1]), 2)

    def test_edge_cases_readers(self):
        # Headerless lat,lon CSV with lon > 90 is detected as geographic and swapped to lon,lat
        csv_latlon = b"22.0,120.0\n22.01,120.0\n22.01,120.01\n22.0,120.01\n"
        (_, _, c, feats, _), = readers.read_bytes(csv_latlon, "latlon.csv")
        self.assertEqual(c.code, "EPSG:4326")
        self.assertAlmostEqual(feats[0]["parts"][0][0][0][0], 120.0, places=6)
        self.assertAlmostEqual(feats[0]["parts"][0][0][0][1], 22.0, places=6)
        # Header-only CSV raises ReadError cleanly (not IndexError)
        with self.assertRaises(readers.ReadError):
            readers.read_bytes(b"foo,bar\n", "empty.csv")
        # Non-object JSON raises ReadError cleanly (not AttributeError)
        with self.assertRaises(readers.ReadError):
            readers.read_bytes(b"[1, 2, 3]", "arr.geojson")
        # 1-point LineString in GeoJSON is ignored cleanly
        (_, _, _, feats, _), = readers.read_bytes(
            b'{"type":"Feature","properties":{"name":"L"},"geometry":{"type":"LineString","coordinates":[[57,22]]}}', "one.geojson")
        self.assertEqual(feats, [])
        # Zip with __MACOSX junk and missing .prj still reads cleanly with warning
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w") as z:
            z.writestr("__MACOSX/._aoi.shp", b"junk")
            z.writestr("aoi.shp", shp_polygons([[square_ring(57.0, 22.0, 0.01)]]))
        layers = readers.read_bytes(buf.getvalue(), "mac.zip")
        self.assertEqual(len(layers), 1)
        self.assertTrue(any(n[0] == "warning" for n in layers[0][4]))
        # GeoPackage with '#' and '%' in path opens cleanly
        import sqlite3
        tmpd = tempfile.mkdtemp(prefix="fp#test%")
        try:
            gp = os.path.join(tmpd, "site #1.gpkg")
            con = sqlite3.connect(gp)
            con.execute("CREATE TABLE gpkg_spatial_ref_sys (srs_id INT, organization TEXT, organization_coordsys_id INT, definition TEXT)")
            con.execute("CREATE TABLE gpkg_geometry_columns (table_name TEXT, column_name TEXT, srs_id INT)")
            con.close()
            self.assertEqual(readers.read_gpkg_path(gp, "site #1.gpkg"), [])
        finally:
            shutil.rmtree(tmpd, ignore_errors=True)

        # KML with generic 'Untitled Polygon' falls back to Document name (stripped of .kml) or file stem
        untitled = b"""<?xml version="1.0"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>AOI-2-01.kml</name>
          <Placemark><name>Untitled Polygon</name><Polygon><outerBoundaryIs><LinearRing>
          <coordinates>57,22 57.01,22 57.01,22.01 57,22.01 57,22</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark>
        </Document></kml>"""
        (_, _, _, ufeats, _), = readers.read_bytes(untitled, "AOI-2-01.kml")
        self.assertEqual(ufeats[0]["name"], "AOI-2-01")

    def test_unsupported(self):
        with self.assertRaises(readers.ReadError):
            readers.read_bytes(b"hello", "notes.docx")


def synthetic_plan(folder):
    """Two 500 m squares side by side near 57 E 22 N, with points and a base."""
    from flightplanner.crs import export_crs
    c = export_crs("wgs84-utm", 57.0)

    def sq(e0, n0, s):
        return [[list(c.to_wgs84(e, n)) for e, n in ((e0, n0), (e0 + s, n0), (e0 + s, n0 + s), (e0, n0 + s))]]
    e0, n0 = c.from_wgs84(57.0, 22.0)
    segs = []
    for i, de in enumerate((0, 500)):
        segs.append({"id": i, "name": "Site-0%d" % (i + 1), "fly": sq(e0 + de - (7.5 if i else 0), n0, 507.5), "core": sq(e0 + de, n0, 500),
                     "area": 250000.0, "flyArea": 253750.0, "dims": [500, 500], "cutAz": 0.0,
                     "est": {"minutes": 11.2, "lines": 17, "km": 9.1, "photos": 700, "course": 90.0}, "gcp": 3, "qc": 1,
                     "baseName": "D-RTK-01", "flags": [], "color": "4fb39a" if i else "e5a23a"})
    lon, lat = c.to_wgs84(e0 + 500, n0 + 250)
    pts = [{"name": "GCP-01", "kind": "gcp", "lon": lon, "lat": lat, "segs": [0, 1]},
           {"name": "QC-01", "kind": "qc", "lon": segs[0]["core"][0][0][0] + 0.001, "lat": segs[0]["core"][0][0][1] + 0.001, "segs": [0]},
           {"name": "D-RTK-01", "kind": "base", "lon": lon, "lat": lat, "segs": [0, 1], "range": 2000}]
    return {"folder": folder, "name": "Test site", "outputs": {}, "csvLayout": "full", "crs": "psd93-utm40", "segments": segs, "points": pts,
            "aoi": [{"name": "Site", "parts": [sq(e0, n0, 1000)], "lines": []}], "zones": [], "params": {"area": 0.25}, "source": "test"}


class TestWriters(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="fp-test-")

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def test_segment_kml_layout(self):
        ring = [[57.0, 22.0], [57.01, 22.0], [57.01, 22.01], [57.0, 22.01]]
        text = writers.segment_kml("A-01.kml", [ring])
        root = ET.fromstring(text.encode("utf-8"))
        coords = root.find(".//%scoordinates" % NS).text.split()
        self.assertEqual(len(coords), 5)
        self.assertEqual(coords[0], coords[-1])
        self.assertTrue(coords[0].endswith(",0"))
        self.assertEqual(root.find(".//%sPlacemark/%sname" % (NS, NS)).text, "Untitled Polygon")
        self.assertIsNone(root.find(".//%sinnerBoundaryIs" % NS))
        # counter-clockwise outer ring whatever the input order
        self.assertEqual(text, writers.segment_kml("A-01.kml", [ring[::-1]]))

    @unittest.skipUnless((STANDARDIZER / "kmlstd" / "kml.py").is_file(), "KML Standardizer not next to this project")
    def test_same_bytes_as_kml_standardizer(self):
        import types
        sys.path.insert(0, str(STANDARDIZER))
        try:
            from kmlstd import kml as std
        finally:
            sys.path.remove(str(STANDARDIZER))
        ring = [[56.31, 22.24], [56.33, 22.241], [56.329, 22.26], [56.309, 22.258]]
        closed = writers._closed(writers._ccw(ring, True))
        f = types.SimpleNamespace(kind="polygon", raw="", coords=[("%.9f" % a, "%.9f" % b, "0") for a, b in closed], label="x", holes=[], hole_raw=[])
        self.assertEqual(writers.segment_kml("Site-01", [ring]), std.kml_text("Site-01", [f]))

    def test_export_files(self):
        plan = synthetic_plan(self.tmp)
        plan["points"][0]["pinned"] = True
        res = writers.export(plan)
        self.assertIn("written", res)
        seg_dir = Path(self.tmp) / writers.SEGMENT_FOLDER
        self.assertEqual(sorted(p.name for p in seg_dir.iterdir()), ["Site-01.kml", "Site-02.kml"])
        raw = (seg_dir / "Site-01.kml").read_bytes()
        self.assertIn(b"\r\n", raw)
        self.assertNotIn(b"\n\n", raw.replace(b"\r\n", b"\n").replace(b"\n\t", b"\t"))
        self.assertFalse(any(r.endswith(".kmz") for r in res["written"]), "no overview KMZ any more")
        # GeoJSON is optional (off by default unless explicitly requested)
        self.assertFalse(any(r.endswith(".geojson") for r in res["written"]), "GeoJSON is optional by default")
        doc = ET.fromstring((Path(self.tmp) / "Test site - control points.kml").read_bytes())
        names = [e.text for e in doc.iter(NS + "name")]
        for n in ("GCP-01", "QC-01", "D-RTK-01"):
            self.assertIn(n, names)
        rows = list(csv.reader(io.StringIO((Path(self.tmp) / "Test site - control points.csv").read_text(encoding="utf-8"))))
        self.assertEqual(rows[0], ["Name", "Type", "Easting", "Northing", "Latitude", "Longitude", "Grid system", "Segments"])
        gcp = rows[1]
        self.assertEqual(gcp[0], "GCP-01")
        self.assertEqual(gcp[7], "Site-01 Site-02")
        self.assertNotIn("by hand", " ".join(gcp))
        e, n = crs.export_crs("psd93-utm40").from_wgs84(float(gcp[5]), float(gcp[4]))
        self.assertAlmostEqual(float(gcp[2]), e, places=2)
        self.assertAlmostEqual(float(gcp[3]), n, places=2)
        self.assertIn("EPSG:3440", gcp[6])
        # the points KML carries both systems and never leaks manual-edit attributes
        doc = ET.fromstring((Path(self.tmp) / "Test site - control points.kml").read_bytes())
        desc = " ".join(e.text or "" for e in doc.iter(NS + "description"))
        self.assertIn("Latitude (WGS 84)", desc)
        self.assertIn("Easting (PSD93", desc)
        self.assertNotIn("by hand", desc)
        self.assertNotIn("Placed", desc)
        seg_rows = list(csv.reader(io.StringIO((Path(self.tmp) / "Test site - segments.csv").read_text(encoding="utf-8"))))
        self.assertEqual(seg_rows[1][0], "Site-01")
        settings = json.loads((Path(self.tmp) / "Test site - plan settings.json").read_text(encoding="utf-8"))
        self.assertEqual(settings["parameters"], {"area": 0.25})
        # Explicit GeoJSON export and standard 6-column CSV layout
        plan_gj = synthetic_plan(self.tmp)
        plan_gj["outputs"] = {"segments": False, "pointsCsv": True, "pointsKml": False, "summary": False, "geojson": True, "settings": False}
        plan_gj["csvLayout"] = "standard"
        res_gj = writers.export(plan_gj, overwrite=True)
        self.assertIn("Test site - segments.geojson", res_gj["written"])
        self.assertIn("Test site - control points.geojson", res_gj["written"])
        gj = json.loads((Path(self.tmp) / "Test site - segments.geojson").read_text(encoding="utf-8"))
        self.assertEqual(len(gj["features"]), 4)
        std_rows = list(csv.reader(io.StringIO((Path(self.tmp) / "Test site - control points.csv").read_text(encoding="utf-8"))))
        self.assertEqual(std_rows[0], ["Name", "Type", "Easting", "Northing", "Latitude", "Longitude"])

    def test_export_asks_before_replacing(self):
        writers.export(synthetic_plan(self.tmp))
        again = writers.export(synthetic_plan(self.tmp))
        self.assertIn("exists", again)
        self.assertNotIn("written", again)
        self.assertIn(os.path.join(writers.SEGMENT_FOLDER, "Site-01.kml"), again["exists"])
        self.assertIn("written", writers.export(synthetic_plan(self.tmp), overwrite=True))

    def test_export_choices_and_simple_csv(self):
        p = synthetic_plan(self.tmp)
        p["outputs"] = {k: False for k in ("overview", "pointsKml", "summary", "geojson", "settings")}
        p["csvLayout"] = "simple"
        p["crs"] = "wgs84-geo"
        res = writers.export(p)
        self.assertEqual(sorted(os.path.basename(r) for r in res["written"]), ["Site-01.kml", "Site-02.kml", "Test site - control points.csv"])
        rows = list(csv.reader(io.StringIO((Path(self.tmp) / "Test site - control points.csv").read_text(encoding="utf-8"))))
        # lat/lon only (an old setting) still gets grid columns: PSD93 / UTM 40N
        self.assertEqual(rows[0], ["Name", "Easting", "Northing", "Latitude", "Longitude"])
        e, n = crs.export_crs("psd93-utm40").from_wgs84(float(rows[1][4]), float(rows[1][3]))
        self.assertAlmostEqual(float(rows[1][1]), e, places=2)
        self.assertAlmostEqual(float(rows[1][2]), n, places=2)

    def test_export_errors(self):
        p = synthetic_plan("")
        with self.assertRaises(writers.ExportError):
            writers.export(p)
        p = synthetic_plan(self.tmp)
        p["segments"] = []
        with self.assertRaises(writers.ExportError):
            writers.export(p)

    def test_export_dedup_long_names_and_southern_utm(self):
        p = synthetic_plan(self.tmp)
        long_base = "A" * 130
        p["segments"][0]["name"] = long_base + "-01"
        p["segments"][1]["name"] = long_base + "-02"
        res = writers.export(p)
        seg_kmls = [r for r in res["written"] if r.startswith(writers.SEGMENT_FOLDER)]
        self.assertEqual(len(seg_kmls), 2)
        self.assertEqual(len(set(seg_kmls)), 2)
        # Southern Hemisphere UTM export produces 327xx
        p2 = synthetic_plan(tempfile.mkdtemp(prefix="fp-south-"))
        try:
            p2["crs"] = "wgs84-utm"
            for pt in p2["points"]:
                pt["lon"], pt["lat"] = 18.4, -33.9
            res2 = writers.export(p2)
            settings = json.loads((Path(p2["folder"]) / "Test site - plan settings.json").read_text(encoding="utf-8"))
            self.assertEqual(settings["crs"], "EPSG:32734")
        finally:
            shutil.rmtree(p2["folder"], ignore_errors=True)


class TestServerReading(unittest.TestCase):
    def test_cli_arg_parsing(self):
        from flightplanner import app
        existing = str(Path(__file__).resolve())
        no_b, port, files = app._parse_args(["--no-browser", "--port", "9123", existing])
        self.assertTrue(no_b)
        self.assertEqual(port, 9123)
        self.assertEqual(files, [existing])
        no_b, port, files = app._parse_args(["--port=9456"])
        self.assertFalse(no_b)
        self.assertEqual(port, 9456)
        self.assertEqual(files, [])
        no_b, port, files = app._parse_args(["--port"])
        self.assertEqual(port, app.DEFAULT_PORT)

    def test_http_handler_auth_and_bye_flush(self):
        from email.message import Message
        from flightplanner import app

        def call(method, path, body=b"", headers=None):
            h = app.Handler.__new__(app.Handler)
            h.path = path
            h.headers = Message()
            h.headers["Host"] = "127.0.0.1:8781"
            for k, v in (headers or {}).items():
                h.headers[k] = v
            if body:
                h.headers["Content-Length"] = str(len(body))
            h.rfile = io.BytesIO(body)
            h.wfile = io.BytesIO()
            code = []
            h.send_response = lambda c, m=None: code.append(c)
            h.send_header = lambda k, v: None
            h.end_headers = lambda: None
            getattr(h, "do_" + method)()
            return code[0], h.wfile.getvalue()

        tmp = tempfile.mkdtemp(prefix="fp-http-")
        orig_data, orig_set = app.DATA_DIR, app.SETTINGS_FILE
        app.DATA_DIR = tmp
        app.SETTINGS_FILE = os.path.join(tmp, "settings.json")
        try:
            c, html = call("GET", "/")
            self.assertEqual(c, 200)
            self.assertIn(app.TOKEN.encode(), html)
            self.assertIn(b"measureBtn", html)
            self.assertIn(b"segSearch", html)
            # 403 without token
            c, _ = call("POST", "/api/init", b"{}")
            self.assertEqual(c, 403)
            # 400 on malformed JSON
            c, _ = call("POST", "/api/init", b"{bad", {"X-Token": app.TOKEN})
            self.assertEqual(c, 400)
            # valid init
            c, data = call("POST", "/api/init", json.dumps({"page": "p1"}).encode(), {"X-Token": app.TOKEN})
            self.assertEqual(c, 200)
            self.assertEqual(json.loads(data)["version"], "1.0.1")
            # /api/bye flushes pending settings and preserves negative multi-monitor x
            bye_path = "/api/bye?t=%s&page=p1&w=1400&h=900&x=-800&y=100" % app.TOKEN
            c, data = call("POST", bye_path, json.dumps({"params": {"area": 1.25}}).encode())
            self.assertEqual(c, 200)
            saved = app.load_settings()
            self.assertEqual(saved["window"]["x"], -800)
            self.assertEqual(saved["params"]["area"], 1.25)
        finally:
            app.DATA_DIR, app.SETTINGS_FILE = orig_data, orig_set
            app.PAGES.pop("p1", None)
            shutil.rmtree(tmp, ignore_errors=True)

    def test_dropped_files(self):
        from flightplanner import app
        if SAMPLE.is_file():
            data = base64.b64encode(SAMPLE.read_bytes()).decode()
            res = app.read_dropped([{"name": "Topo_Requested_Area.kmz", "data": data}])
            self.assertEqual(res["errors"], [])
            self.assertEqual(len(res["sources"][0]["features"]), 46)
        else:
            kmz_buf = io.BytesIO()
            with zipfile.ZipFile(kmz_buf, "w") as zf:
                zf.writestr("doc.kml", '<?xml version="1.0"?><kml xmlns="http://www.opengis.net/kml/2.2"><Document><Placemark><name>DropAOI</name><Polygon><outerBoundaryIs><LinearRing><coordinates>57,22 57.01,22 57.01,22.01 57,22.01 57,22</coordinates></LinearRing></outerBoundaryIs></Polygon></Placemark></Document></kml>')
            data = base64.b64encode(kmz_buf.getvalue()).decode()
            res = app.read_dropped([{"name": "drop_sample.kmz", "data": data}])
            self.assertEqual(res["errors"], [])
            self.assertEqual(len(res["sources"][0]["features"]), 1)
        shp = shp_polygons([[square_ring(400000, 2450000, 1000)]])
        files = [{"name": n, "data": base64.b64encode(b).decode()} for n, b in
                 (("aoi.shp", shp), ("aoi.dbf", dbf_names(["Pad"])), ("aoi.prj", UTM40N_PRJ.encode()), ("readme.txt.xml", b"x"))]
        res = app.read_dropped(files)
        self.assertEqual(res["errors"], [])
        self.assertEqual(res["sources"][0]["crsCode"], "EPSG:32640")
        self.assertEqual(res["sources"][0]["features"][0]["name"], "Pad")
        res = app.read_dropped([{"name": "aoi.dbf", "data": base64.b64encode(dbf_names(["x"])).decode()}])
        self.assertTrue(res["errors"])


class TestRegionalCrsWpmlAndOverlap(unittest.TestCase):
    def test_ongd17_regional_crs_and_recommendations(self):
        c9296 = crs.export_crs("ongd17-utm40", 58.5, 23.6)
        self.assertEqual(c9296.code, "EPSG:9296")
        e, n = c9296.from_wgs84(58.5, 23.6)
        lon, lat = c9296.to_wgs84(e, n)
        self.assertAlmostEqual(lon, 58.5, places=7)
        self.assertAlmostEqual(lat, 23.6, places=7)

        self.assertEqual(crs.from_text("EPSG:9295").code, "EPSG:9295")
        self.assertEqual(crs.from_text("EPSG:7375").code, "EPSG:7375")
        self.assertEqual(crs.export_crs("etrs89-utm32").code, "EPSG:25832")
        self.assertEqual(crs.export_crs("nad83-utm13").code, "EPSG:26913")
        self.assertEqual(crs.export_crs("gda2020-mga56").code, "EPSG:7856")

        rec_east = crs.recommend_crs(58.5, 23.6)
        self.assertEqual([x["code"] for x in rec_east["top"]], ["EPSG:3440", "EPSG:9296", "EPSG:32640"])
        rec_west = crs.recommend_crs(53.5, 17.0)
        self.assertEqual([x["code"] for x in rec_west["top"]], ["EPSG:3439", "EPSG:9295", "EPSG:32639"])
        self.assertEqual(crs.recommend_crs(11.5, 48.1)["top"][0]["code"], "EPSG:25832")
        self.assertEqual(crs.recommend_crs(-105.0, 39.7)["top"][0]["code"], "EPSG:26913")
        self.assertEqual(crs.recommend_crs(151.2, -33.9)["top"][0]["code"], "EPSG:7856")
        self.assertEqual(crs.recommend_crs(139.7, 35.7)["top"][0]["code"], "EPSG:32654")

    def test_wpml_kmz_generation_and_export(self):
        from flightplanner import wpml
        seg = {
            "id": 0,
            "name": "Block-01",
            "kind": "area",
            "fly": [[[57.0, 22.0], [57.005, 22.0], [57.005, 22.005], [57.0, 22.005]]],
            "core": [[[57.0, 22.0], [57.005, 22.0], [57.005, 22.005], [57.0, 22.005]]],
            "area": 250000.0,
            "flyArea": 250000.0,
            "dims": [500.0, 500.0],
            "gcp": 3,
            "qc": 1,
        }
        params = {"camera": "m3e", "alt": 100.0, "front": 80.0, "side": 70.0, "speed": 12.0}
        kmz_bytes = wpml.segment_wpml_kmz("Block-01", seg, params, {"aircraft": "m3e", "gimbalPitch": -90.0})
        with zipfile.ZipFile(io.BytesIO(kmz_bytes), "r") as zf:
            self.assertEqual(sorted(zf.namelist()), ["wpmz/template.kml", "wpmz/waylines.wpml"])
            tpl = ET.fromstring(zf.read("wpmz/template.kml"))
            wpl = ET.fromstring(zf.read("wpmz/waylines.wpml"))
            ns = {"w": "http://www.dji.com/wpmz/1.0.2"}
            self.assertEqual(tpl.find(".//w:droneEnumValue", ns).text, "77")
            self.assertEqual(tpl.find(".//w:payloadEnumValue", ns).text, "66")
            triggers = [el.text for el in wpl.findall(".//w:actionTriggerType", ns)]
            self.assertIn("reachPoint", triggers)
            self.assertIn("multipleDistance", triggers)

        tmp = tempfile.mkdtemp(prefix="fp-wpml-")
        try:
            res = writers.export({
                "folder": tmp,
                "name": "WPMLTest",
                "crs": "ongd17-utm40",
                "outputs": {"wpmlKmz": True, "segments": True, "pointsCsv": False, "pointsKml": False, "summary": False, "settings": False},
                "params": params,
                "segments": [seg],
                "points": [],
            }, overwrite=True)
            self.assertTrue(any(f.endswith(".kmz") and wpml.WPML_FOLDER in f for f in res["written"]))
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_overlap_preflight_eo_and_geotiff(self):
        from flightplanner import overlap, wpml
        seg = {
            "id": 0,
            "name": "Block-01",
            "kind": "area",
            "fly": [[[57.0, 22.0], [57.004, 22.0], [57.004, 22.004], [57.0, 22.004]]],
        }
        params = {"camera": "p1_35", "alt": 100.0, "front": 80.0, "side": 70.0, "speed": 15.0}
        cam = wpml.camera_of(params)
        stations = overlap.generate_preflight_stations([seg], params)
        self.assertGreater(len(stations), 10)

        # Sloped DEM sampler: elevation increases eastward -> GSD gets finer eastward
        ov = overlap.compute_overlap_grid(
            stations, cam, cell_m=20.0, dem_sampler=lambda lon, lat: (lon - 57.0) * 5000.0
        )
        self.assertGreater(ov["stats"]["mean_overlap"], 2.0)
        self.assertGreater(ov["stats"]["gsd_max_cm"], ov["stats"]["gsd_min_cm"])

        ov_fast = overlap.compute_overlap_grid(stations, cam, compute_rasters=False)
        self.assertEqual(ov_fast["overlap_grid"], [])
        self.assertEqual(ov_fast["gsd_grid"], [])
        self.assertEqual(ov_fast["stats"]["stations"], len(stations))
        self.assertGreater(ov_fast["stats"]["gsd_mean_cm"], 0.5)

        eo_csv = "Image,Lat,Lon,Alt,Yaw,Pitch,Roll\nIMG_01,22.001,57.001,100,0,-90,0\nIMG_02,22.002,57.001,100,0,-90,0\n"
        parsed = overlap.parse_eo_csv(eo_csv)
        self.assertEqual(len(parsed["stations"]), 2)
        self.assertAlmostEqual(parsed["stations"][0]["pitch_deg"], 0.0, places=4)

        tmp = tempfile.mkdtemp(prefix="fp-tif-")
        try:
            tif_ov = os.path.join(tmp, "ov.tif")
            tif_gsd = os.path.join(tmp, "gsd.tif")
            overlap.write_geotiff_uint16(tif_ov, ov["overlap_grid"], ov["width"], ov["height"], ov["origin_e"], ov["origin_n"], ov["cell_m"], ov["epsg"])
            overlap.write_geotiff_float32(tif_gsd, ov["gsd_grid"], ov["width"], ov["height"], ov["origin_e"], ov["origin_n"], ov["cell_m"], ov["epsg"])
            self.assertEqual(Path(tif_ov).read_bytes()[:4], b"II*\x00")
            self.assertEqual(Path(tif_gsd).read_bytes()[:4], b"II*\x00")
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
