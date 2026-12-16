"""Plan-layer colours (pure Python) and built-in QGIS styling (needs QGIS's Python).

Run from the project folder:
    python -B -m unittest tests/test_qgis_styling.py -v

The QGIS tests are skipped unless ``qgis.core`` imports — run them with the Python
that ships with QGIS (e.g. the OSGeo4W shell) to exercise them.
"""

import math
import os
import shutil
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "qgis_plugin"))

from aerial_survey_flight_planner.core import colors, engine, geodesy  # noqa: E402

try:
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    from qgis.core import QgsApplication, QgsCoordinateReferenceSystem, QgsProject, QgsVectorLayer

    HAVE_QGIS = True
except ImportError:  # plain CPython without QGIS
    HAVE_QGIS = False


def _l_shape_plan():
    fr = geodesy.local_frame(57.1, 21.815)
    ring = [fr.inv(x, y) for x, y in ((0, 0), (3000, 0), (3000, 1200), (1200, 1200), (1200, 3200), (0, 3200), (0, 0))]
    feats = [{"id": "a", "index": 1, "name": "Block L", "geom": "polygon", "include": True, "parts": [[ring]]}]
    return engine.plan(feats, {"area": 0.8, "bases": True})


class TestPlanColours(unittest.TestCase):
    def test_touching_blocks_get_different_colours(self):
        segs = _l_shape_plan()["segments"]
        cols = colors.block_colors(segs)
        self.assertEqual(len(cols), len(segs))
        self.assertTrue(set(cols) <= set(colors.PALETTE))

        def bbox(s):
            r = s["fly"][0]
            return min(p[0] for p in r), min(p[1] for p in r), max(p[0] for p in r), max(p[1] for p in r)

        for i, a in enumerate(segs):
            for j in range(i + 1, len(segs)):
                A, B = bbox(a), bbox(segs[j])
                touch = not (A[0] > B[2] or B[0] > A[2] or A[1] > B[3] or B[1] > A[3])
                if touch:
                    self.assertNotEqual(cols[i], cols[j], f"{a['name']} vs {segs[j]['name']}")

    def test_web_ui_colours_are_kept(self):
        segs = [{"fly": [[[0, 0], [1, 0], [1, 1], [0, 0]]], "color": "#123456"}]
        self.assertEqual(colors.segment_colors(segs), ["#123456"])
        self.assertEqual(colors.block_colors([]), [])

    def test_range_circle_radius(self):
        ring = colors.range_circle(57.0, 22.0, 2000.0, vertices=36)
        self.assertEqual(ring[0], ring[-1])
        fr = geodesy.local_frame(57.0, 22.0)
        for lon, lat in ring[:-1]:
            x, y = fr.fwd(lon, lat)
            self.assertAlmostEqual(math.hypot(x, y), 2000.0, delta=1.0)


@unittest.skipUnless(HAVE_QGIS, "QGIS Python bindings not available")
class TestQgisStyling(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QgsApplication([], False)
        cls.app.initQgis()

    def tearDown(self):
        QgsProject.instance().clear()

    def test_load_plan_styles_layers_and_replaces_previous_plan(self):
        from aerial_survey_flight_planner.ui import styling
        from aerial_survey_flight_planner.ui.layer_io import load_plan_to_qgis

        res = _l_shape_plan()
        proj = QgsProject.instance()
        crs = QgsCoordinateReferenceSystem("EPSG:32640")
        load_plan_to_qgis(res, {"area": 0.8}, target_crs=crs, group_name="T", include_cores=True)
        n_first = len(proj.mapLayers())
        layers = load_plan_to_qgis(res, {"area": 0.8}, target_crs=crs, group_name="T", include_cores=True)
        self.assertEqual(len(proj.mapLayers()), n_first, "re-planning must not leave orphaned layers")
        self.assertEqual(set(layers), {"bases", "points", "lines", "blocks", "cores", "coverage"})
        for role, vl in layers.items():
            self.assertEqual(styling.detect_role(vl), role)
        self.assertEqual(type(layers["points"].renderer()).__name__, "QgsRuleBasedRenderer")
        self.assertTrue(layers["blocks"].labelsEnabled())
        self.assertTrue(all(f["color"] for f in layers["blocks"].getFeatures()))
        shared = [f for f in layers["points"].getFeatures() if f["seg_count"] > 1]
        self.assertTrue(shared, "L-shape plan should share GCPs between blocks")

        # Scale-gated labels on control points & bases to keep overview maps clutter-free
        pts_pal = layers["points"].labeling().settings()
        self.assertTrue(pts_pal.scaleVisibility)
        self.assertLessEqual(pts_pal.maximumScale, 25000.0)
        bases_pal = layers["bases"].labeling().settings()
        self.assertTrue(bases_pal.scaleVisibility)
        self.assertLessEqual(styling.BLOCK_FILL_ALPHA, 40)

    def test_processing_post_processor_survives_and_persists_style(self):
        from processing.core.Processing import Processing
        import processing

        from aerial_survey_flight_planner.processing.provider import AerialSurveyFlightPlannerProvider

        Processing.initialize()
        reg = QgsApplication.processingRegistry()
        if reg.providerById("aerial_survey_flight_planner") is None:
            reg.addProvider(AerialSurveyFlightPlannerProvider())

        fr = geodesy.local_frame(57.1, 21.815)
        wkt = "POLYGON((" + ",".join(
            "%r %r" % tuple(fr.inv(x, y)) for x, y in ((0, 0), (2000, 0), (2000, 2000), (0, 2000), (0, 0))
        ) + "))"
        aoi = QgsVectorLayer("Polygon?crs=EPSG:4326&field=name:string", "AOI", "memory")
        from qgis.core import QgsFeature, QgsGeometry

        f = QgsFeature(aoi.fields())
        f.setGeometry(QgsGeometry.fromWkt(wkt))
        f.setAttributes(["Sq"])
        aoi.dataProvider().addFeatures([f])
        QgsProject.instance().addMapLayer(aoi)

        tmp = tempfile.mkdtemp()
        try:
            pts = os.path.join(tmp, "points.gpkg")
            processing.runAndLoadResults("aerial_survey_flight_planner:plan_survey_mission", {
                "INPUT": aoi, "SEGMENT_AREA_KM2": 1.0,
                "OUTPUT_BLOCKS": "TEMPORARY_OUTPUT", "OUTPUT_POINTS": pts,
            })
            loaded = [lyr for lyr in QgsProject.instance().mapLayers().values() if lyr.name().startswith("Control")]
            self.assertEqual(type(loaded[0].renderer()).__name__, "QgsRuleBasedRenderer")
            reopened = QgsVectorLayer(pts, "reopened", "ogr")
            self.assertEqual(type(reopened.renderer()).__name__, "QgsRuleBasedRenderer")
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
