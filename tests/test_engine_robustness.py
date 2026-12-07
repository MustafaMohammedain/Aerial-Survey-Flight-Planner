"""Degenerate-input and Python/JS parity regressions for the planning engines.

Run from the project folder:
    python -B -m unittest tests/test_engine_robustness.py -v
(The JS checks need Node.js on PATH; they are skipped otherwise.)
"""

import json
import shutil
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "qgis_plugin"))

from aerial_survey_flight_planner.core import engine, geodesy  # noqa: E402

HAVE_NODE = shutil.which("node") is not None
JS_ENGINE = str(ROOT / "flightplanner" / "web" / "engine.js").replace("\\", "/")


def _js_plan(features, params):
    script = (
        f"const E = require({json.dumps(JS_ENGINE)});"
        f"const p = E.plan({json.dumps(features)}, {json.dumps(params)});"
        "console.log(JSON.stringify({stats: p.stats, warnings: p.warnings}));"
    )
    return json.loads(subprocess.check_output(["node", "-e", script], text=True))


def _poly(name, xy, lon=57.0, lat=22.0):
    fr = geodesy.local_frame(lon, lat)
    ring = [list(fr.inv(x, y)) for x, y in xy]
    return [{"id": name, "index": 1, "name": name, "geom": "polygon", "include": True, "parts": [[ring]]}]


DEGENERATE = {
    "tiny": [(0, 0), (1, 0), (1, 1)],
    "collinear": [(0, 0), (1000, 0), (2000, 0)],
    "bowtie": [(0, 0), (2000, 2000), (2000, 0), (0, 2000)],
    "uneven_bowtie": [(0, 0), (3000, 2000), (3000, 0), (0, 1200)],
}


class TestDegenerateInputs(unittest.TestCase):
    def test_degenerate_polygons_warn_instead_of_crashing_or_hanging(self):
        for name, xy in DEGENERATE.items():
            with self.subTest(name=name):
                res = engine.plan(_poly(name, xy), {"area": 0.8})
                self.assertEqual(res["stats"]["segments"], 0)
                self.assertEqual(len(res["warnings"]), 1, res["warnings"])

    def test_self_crossing_outline_is_reported(self):
        res = engine.plan(_poly("bow", DEGENERATE["uneven_bowtie"]), {"area": 0.8})
        self.assertIn("crosses itself", res["warnings"][0])

    def test_simple_concave_polygon_is_not_flagged_as_crossing(self):
        L = [(0, 0), (3000, 0), (3000, 1200), (1200, 1200), (1200, 3200), (0, 3200)]
        fr = geodesy.local_frame(57.0, 22.0)
        P = engine.normalize([[list(fr.fwd(*fr.inv(x, y))) for x, y in L]])
        self.assertFalse(engine.self_crosses(P))

    @unittest.skipUnless(HAVE_NODE, "Node.js not available")
    def test_js_engine_reports_the_same_warnings(self):
        for name, xy in DEGENERATE.items():
            with self.subTest(name=name):
                feats = _poly(name, xy)
                py = engine.plan(feats, {"area": 0.8})
                js = _js_plan(feats, {"area": 0.8})
                self.assertEqual(py["warnings"], js["warnings"])


class TestTieBreakParity(unittest.TestCase):
    @unittest.skipUnless(HAVE_NODE, "Node.js not available")
    def test_twin_offcuts_resolve_identically_in_both_engines(self):
        # Used to plan 125 blocks in JS but 115 in Python: two offcuts had equal area and
        # last-bit float noise between V8 and CPython decided which one was merged first.
        case = json.loads((ROOT / "tests" / "data" / "parity_twin_offcuts.json").read_text(encoding="utf-8"))
        py = engine.plan(case["features"], case["params"])["stats"]
        js = _js_plan(case["features"], case["params"])["stats"]
        for key in ("segments", "gcp", "qc", "bases"):
            self.assertEqual(py[key], js[key], key)
        self.assertAlmostEqual(py["area"], js["area"], delta=1.0)


if __name__ == "__main__":
    unittest.main()
