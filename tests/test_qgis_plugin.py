"""Pure-Python QGIS plugin core, parity, writer export, and package build tests.

Run from the project folder:
    python -B -m unittest tests/test_qgis_plugin.py -v
"""

import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PLUGIN_ROOT = ROOT / "qgis_plugin"
TOOLS_ROOT = ROOT / "tools"
sys.path.insert(0, str(PLUGIN_ROOT))
sys.path.insert(0, str(TOOLS_ROOT))

from aerial_survey_flight_planner.core import engine as py_eng, geodesy as py_geo, geometry as py_geom, writers as py_wr  # noqa: E402
import build_qgis_plugin  # noqa: E402


def _run_js_plan(features, params):
    """Run flightplanner/web/engine.js via Node to cross-check parity with core/engine.py."""
    js_path = str(ROOT / "flightplanner" / "web" / "engine.js").replace("\\", "/")
    script = (
        f"const E = require({json.dumps(js_path)});"
        f"const f = {json.dumps(features)}, q = {json.dumps(params)};"
        "const p = E.plan(f, q);"
        "console.log(JSON.stringify({stats: p.stats, segs: p.segments.map(s => ({name: s.name, area: s.area, flyArea: s.flyArea, gcp: s.gcp, qc: s.qc, zone: s.zone})), warnings: p.warnings}));"
    )
    out = subprocess.check_output(["node", "-e", script], text=True)
    return json.loads(out)


class TestQgisPluginCore(unittest.TestCase):
    def _ll_square_with_hole(self):
        fr = py_geo.local_frame(57.1, 21.815)
        outer = [fr.inv(x, y) for x, y in ((0, 0), (2000, 0), (2000, 2000), (0, 2000))]
        hole = [fr.inv(x, y) for x, y in ((850, 850), (1150, 850), (1150, 1150), (850, 1150))]
        return [{"id": "sq1", "index": 1, "name": "Square", "geom": "polygon", "include": True, "parts": [[outer, hole]]}]

    def test_square_with_hole_and_js_parity(self):
        feats = self._ll_square_with_hole()
        q = {"area": 1.0, "mode": "target", "overlap": 20, "minGcp": 3, "minQc": 1, "shared": True, "centerGcp": False}
        py_res = py_eng.plan(feats, q)
        js_res = _run_js_plan(feats, q)
        self.assertEqual(py_res["stats"]["segments"], js_res["stats"]["segments"])
        self.assertEqual(py_res["stats"]["gcp"], js_res["stats"]["gcp"])
        self.assertEqual(py_res["stats"]["qc"], js_res["stats"]["qc"])
        self.assertEqual(py_res["stats"]["bases"], js_res["stats"]["bases"])
        self.assertAlmostEqual(py_res["stats"]["area"], js_res["stats"]["area"], delta=1.0)
        self.assertEqual(len(py_eng.flight_lines(py_res["segments"][0]["fly"], q)), py_res["segments"][0]["est"]["lines"])

    def test_concave_dogleg_zones_and_fork_balance(self):
        fr = py_geo.local_frame(57.5, 22.8)
        ll = lambda pts: [fr.inv(x, y) for x, y in pts]
        dog = [[0, 0], [2600, 0], [3800, 1900], [2800, 2500], [1900, 1000], [0, 1000]]
        dog_feat = [{"id": "d1", "index": 1, "name": "Dog_AOI", "geom": "polygon", "include": True, "parts": [[ll(dog)]]}]
        p_d = py_eng.plan(dog_feat, {"area": 0.6, "mode": "target", "zones": True})
        js_d = _run_js_plan(dog_feat, {"area": 0.6, "mode": "target", "zones": True})
        self.assertGreaterEqual(len(p_d["zones"]), 2)
        self.assertEqual(len(p_d["segments"]), js_d["stats"]["segments"])
        self.assertEqual(p_d["warnings"], [])

        fork = [[0, 0], [2200, 0], [2200, 1800], [1500, 1800], [1500, 700], [900, 700], [900, 1800], [0, 1800]]
        p_f = py_eng.plan([{"id": "fk", "index": 1, "name": "Fork", "geom": "polygon", "include": True, "parts": [[ll(fork)]]}],
                          {"area": 0.55, "mode": "target", "align": False, "zones": False, "angleMode": "fixed", "angle": 90})
        ideal = p_f["stats"]["area"] / len(p_f["segments"])
        max_err = max(abs(s["area"] - ideal) / ideal for s in p_f["segments"])
        self.assertLess(max_err, 0.005)

    def test_shape_dependent_center_anchor(self):
        fr = py_geo.local_frame(57.1, 21.815)
        # 1. Acute narrow diamond (~933 x 208 m, aspect > 4): skips interior anchor, keeps 4 perimeter framing GCPs
        diamond = [{"id": "d1", "index": 1, "name": "AOI-2-01", "geom": "polygon", "include": True, "parts": [[[
            [57.098164221, 21.811596157], [57.098665551, 21.812113937], [57.099045452, 21.815188985],
            [57.098466366, 21.820107186], [57.097022166, 21.815187598],
        ]]]}]
        pd = py_eng.plan(diamond, {"area": 0.8, "mode": "target", "minGcp": 4, "minQc": 2, "shared": False, "centerGcp": True})
        self.assertEqual(len(pd["segments"]), 1)
        self.assertEqual(pd["segments"][0]["name"], "AOI-2-01")
        self.assertEqual(pd["segments"][0]["gcp"], 4)
        self.assertEqual(pd["segments"][0]["qc"], 2)
        d_core = [[fr.fwd(c[0], c[1]) for c in diamond[0]["parts"][0][0]]]
        d_depths = [py_geom.boundary_dist(fr.fwd(p["lon"], p["lat"]), d_core) for p in pd["points"] if p["kind"] == "gcp"]
        # Should NOT cluster at the narrow centroid (half-width ~100 m); kept near edges/ends
        self.assertLess(max(d_depths), 60.0)

        # 2. Compact 1 km x 1 km block (aspect = 1.0 <= 2.5): anchors 1 GCP deep in center at 4+ GCPs
        sq_core = [[[0, 0], [1000, 0], [1000, 1000], [0, 1000]]]
        sq = [{"id": "s1", "index": 1, "name": "AOI-1-01", "geom": "polygon", "include": True,
               "parts": [[[fr.inv(x, y) for x, y in sq_core[0]]]]}]
        ps = py_eng.plan(sq, {"area": 1.0, "mode": "target", "minGcp": 4, "minQc": 1, "shared": False, "centerGcp": True})
        s_depths = [py_geom.boundary_dist(fr.fwd(p["lon"], p["lat"]), sq_core) for p in ps["points"] if p["kind"] == "gcp"]
        self.assertEqual(len(s_depths), 4)
        self.assertGreater(max(s_depths), 400.0)

    def test_centered_middle_gcp_on_rectangular_blocks(self):
        fr = py_geo.local_frame(57.8, 22.4)
        # Single 600 m x 1200 m rectangular block (aspect = 2.0 <= 2.5): interior GCP must sit right at centroid (300, 600)
        rect_core = [[[0, 0], [600, 0], [600, 1200], [0, 1200]]]
        feat = [{"id": "r1", "index": 1, "name": "Rect", "geom": "polygon", "include": True,
                 "parts": [[[fr.inv(x, y) for x, y in rect_core[0]]]]}]
        q = {"area": 0.8, "mode": "target", "minGcp": 5, "minQc": 2, "shared": False, "centerGcp": True}
        py_res = py_eng.plan(feat, q)
        js_res = _run_js_plan(feat, q)
        self.assertEqual(py_res["stats"]["gcp"], js_res["stats"]["gcp"])
        center_gcp = max(
            (fr.fwd(p["lon"], p["lat"]) for p in py_res["points"] if p["kind"] == "gcp"),
            key=lambda pt: py_geom.boundary_dist(pt, rect_core),
        )
        self.assertLess(((center_gcp[0] - 300.0) ** 2 + (center_gcp[1] - 600.0) ** 2) ** 0.5, 25.0)

        # 3 x 4 shared grid of rectangular blocks: every non-T-junction block's interior GCP stays centered
        grid = [{"id": "g1", "index": 1, "name": "Grid", "geom": "polygon", "include": True,
                 "parts": [[[fr.inv(x, y) for x, y in ((0, 0), (2400, 0), (2400, 3600), (0, 3600))]]]}]
        pg = py_eng.plan(grid, {"area": 0.72, "mode": "target", "minGcp": 5, "minQc": 2, "shared": True, "centerGcp": True})
        self.assertEqual(len(pg["segments"]), 12)
        own_gcps = [p for p in pg["points"] if p["kind"] == "gcp" and len(p["segs"]) == 1]
        for s in pg["segments"]:
            s_core = [[fr.fwd(c[0], c[1]) for c in s["core"][0]]]
            ctr = py_geom.centroid(s_core)
            interior = [
                fr.fwd(p["lon"], p["lat"])
                for p in own_gcps
                if s["id"] in p["segs"] and py_geom.boundary_dist(fr.fwd(p["lon"], p["lat"]), s_core) > 120.0
            ]
            for pt in interior:
                self.assertLess(((pt[0] - ctr[0]) ** 2 + (pt[1] - ctr[1]) ** 2) ** 0.5, 40.0)

    def test_corridor_antimeridian_and_writers_export(self):
        fr = py_geo.local_frame(56.5, 22.3)
        line = [fr.inv(x, y) for x, y in ((0, 0), (1600, 0), (3000, 1200))]
        pc = py_eng.plan([{"id": "c1", "index": 1, "name": "Pipe", "geom": "line", "include": True, "parts": [line]}],
                         {"corridorWidth": 100, "maxLen": 2000, "minGcp": 3, "minQc": 1, "shared": False})
        self.assertGreaterEqual(len(pc["segments"]), 2)
        self.assertTrue(all(s["gcp"] >= 3 and s["qc"] >= 1 for s in pc["segments"]))

        # Antimeridian
        anti = [{"id": "am", "index": 1, "name": "Fiji", "geom": "polygon", "include": True, "parts": [[[
            [179.99, -16.5], [-179.99, -16.5], [-179.99, -16.48], [179.99, -16.48],
        ]]]}]
        pa = py_eng.plan(anti, {"area": 1.0, "mode": "target"})
        self.assertEqual(pa["warnings"], [])
        self.assertTrue(4e6 < pa["stats"]["area"] < 6e6)

        # Writers export test
        tmp = tempfile.mkdtemp(prefix="fp-qgis-wr-")
        try:
            res = py_wr.export_plan({
                "folder": tmp,
                "name": "PipePlan",
                "crs": "psd93-utm40",
                "csvLayout": "standard",
                "outputs": {"segments": True, "pointsCsv": True, "pointsKml": True, "summary": True},
                "params": pc["params"],
                "segments": pc["segments"],
                "points": pc["points"],
                "bases": pc["bases"],
            }, overwrite=True)
            self.assertTrue(any(f.endswith(".kml") and py_wr.SEGMENT_FOLDER in f for f in res["written"]))
            csv_text = (Path(tmp) / "PipePlan - control points.csv").read_text(encoding="utf-8")
            self.assertIn("Name,Type,Easting,Northing,Latitude,Longitude", csv_text)
            self.assertNotIn("Placed", csv_text)
            self.assertNotIn("by hand", csv_text)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    def test_build_zip_and_security_validation(self):
        tmp = tempfile.mkdtemp(prefix="fp-qgis-zip-")
        try:
            zip_out = Path(tmp) / "aerial_survey_flight_planner.zip"
            version, count, size, warnings = build_qgis_plugin.build_zip(
                src_dir=str(PLUGIN_ROOT / "aerial_survey_flight_planner"),
                zip_path=str(zip_out),
                strict=False,
            )
            self.assertEqual(version, "0.2.0")
            self.assertGreaterEqual(count, 15)
            self.assertLess(size, build_qgis_plugin.MAX_ZIP_BYTES)
            with zipfile.ZipFile(zip_out, "r") as zf:
                names = zf.namelist()
                self.assertIn("aerial_survey_flight_planner/metadata.txt", names)
                self.assertIn("aerial_survey_flight_planner/LICENSE", names)
                self.assertIn("aerial_survey_flight_planner/icon.png", names)
                self.assertIn("aerial_survey_flight_planner/ui/dock_widget.py", names)
                self.assertIn("aerial_survey_flight_planner/ui/web_dialog.py", names)
                self.assertIn("aerial_survey_flight_planner/web/index.html", names)
                self.assertTrue(all(n.startswith("aerial_survey_flight_planner/") for n in names))
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
