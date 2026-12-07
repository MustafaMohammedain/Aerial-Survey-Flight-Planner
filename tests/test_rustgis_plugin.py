"""Tests for the RustGIS Python process plugin adapter, manifest, protocol, and .rgplugin packager.

Run from the project folder:
    python -B -m unittest tests/test_rustgis_plugin.py -v
"""

from __future__ import annotations

import base64
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
PLUGIN_DIR = ROOT / "rustgis_plugin"
TOOLS_DIR = ROOT / "tools"
QGIS_CORE_DIR = ROOT / "qgis_plugin"
for _p in (ROOT, PLUGIN_DIR, TOOLS_DIR, QGIS_CORE_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from aerial_survey_flight_planner.core import geodesy as fp_geo  # noqa: E402
import build_rustgis_plugin as packager  # noqa: E402
import main as plugin_main  # noqa: E402
import rustgis_plugin as sdk  # noqa: E402


# --------------------------------------------------------------------------- helpers

def _closed_ring(coords: list[list[float]]) -> list[list[float]]:
    ring = [list(p) for p in coords]
    if ring and ring[0] != ring[-1]:
        ring.append(ring[0][:])
    return ring


def _oman_square_fc(size_m: float = 1200.0, *, hole: bool = False) -> dict[str, Any]:
    fr = fp_geo.local_frame(57.1, 21.815)
    outer = _closed_ring([fr.inv(x, y) for x, y in ((0.0, 0.0), (size_m, 0.0), (size_m, size_m), (0.0, size_m))])
    rings = [outer]
    if hole:
        c = 0.5 * size_m
        r = 0.12 * size_m
        rings.append(_closed_ring([fr.inv(x, y) for x, y in ((c - r, c - r), (c - r, c + r), (c + r, c + r), (c + r, c - r))]))
    return {
        "type": "FeatureCollection",
        "features": [
            {
                "type": "Feature",
                "row": 0,
                "properties": {"name": "OmanBlock"},
                "geometry": {"type": "Polygon", "coordinates": rings},
            }
        ],
    }


def _oman_l_shape_fc() -> dict[str, Any]:
    fr = fp_geo.local_frame(57.5, 22.8)
    pts = [(0, 0), (2200, 0), (2200, 900), (900, 900), (900, 2200), (0, 2200)]
    outer = _closed_ring([fr.inv(float(x), float(y)) for x, y in pts])
    return {
        "type": "FeatureCollection",
        "features": [
            {
                "type": "Feature",
                "row": 0,
                "properties": {"aoi": "Dogleg_AOI"},
                "geometry": {"type": "Polygon", "coordinates": [outer]},
            }
        ],
    }


def _route_fc() -> dict[str, Any]:
    fr = fp_geo.local_frame(56.5, 22.3)
    pts = [fr.inv(float(x), float(y)) for x, y in ((0, 0), (1600, 0), (3000, 1200))]
    return {
        "type": "FeatureCollection",
        "features": [
            {
                "type": "Feature",
                "row": 0,
                "properties": {"name": "Pipeline_01"},
                "geometry": {"type": "LineString", "coordinates": pts},
            }
        ],
    }


def _continental_fc() -> dict[str, Any]:
    """20 deg x 20 deg polygon (~4.5M km2) to trigger the max_blocks safety guard (smoke.py parity)."""
    ring = [[10.0, 10.0], [30.0, 10.0], [30.0, 30.0], [10.0, 30.0], [10.0, 10.0]]
    return {
        "type": "FeatureCollection",
        "features": [
            {
                "type": "Feature",
                "row": 0,
                "properties": {"name": "Continent"},
                "geometry": {"type": "Polygon", "coordinates": [ring]},
            }
        ],
    }


class _MockTransport:
    """In-memory stand-in for rustgis_plugin._Transport."""

    def __init__(self, responses: dict[str, Any] | None = None) -> None:
        self.responses = responses or {}
        self.calls: list[tuple[str, dict[str, Any]]] = []
        self.sent: list[dict[str, Any]] = []

    def send(self, message: dict[str, Any]) -> None:
        self.sent.append(message)

    def call(self, op: str, params: dict[str, Any]) -> Any:
        self.calls.append((op, params))
        if op in self.responses:
            val = self.responses[op]
            if isinstance(val, Exception):
                raise val
            return val(params) if callable(val) else val
        return None


def _run_subprocess_protocol(
    script_path: Path,
    request_obj: dict[str, Any],
    host_replies: dict[str, dict[str, Any]] | None = None,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Run main.py in an isolated subprocess speaking RustGIS JSON-lines protocol."""
    proc = subprocess.Popen(
        [sys.executable, str(script_path)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
        cwd=str(script_path.parent),
    )
    assert proc.stdin is not None and proc.stdout is not None and proc.stderr is not None
    try:
        proc.stdin.write(json.dumps(request_obj) + "\n")
        proc.stdin.flush()

        events: list[dict[str, Any]] = []
        final: dict[str, Any] | None = None
        while True:
            line = proc.stdout.readline()
            if not line:
                break
            msg = json.loads(line)
            if "call" in msg:
                events.append(msg)
                op = msg["call"]["op"]
                reply = (host_replies or {}).get(op, {"ok": None})
                proc.stdin.write(json.dumps(reply) + "\n")
                proc.stdin.flush()
            elif "progress" in msg or "log" in msg:
                events.append(msg)
            else:
                final = msg
                break

        proc.stdin.close()
        stderr = proc.stderr.read()
        rc = proc.wait(timeout=30)
    finally:
        for stream in (proc.stdin, proc.stdout, proc.stderr):
            if stream is not None and not stream.closed:
                stream.close()
    assert rc == 0, f"Plugin process exited {rc}; stderr:\n{stderr}"
    assert final is not None, f"No final protocol message received; stderr:\n{stderr}"
    return events, final


# --------------------------------------------------------------------------- tests

class TestRustGisFlightPlanner(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = Path(tempfile.mkdtemp(prefix="fp-rustgis-test-"))
        self._orig_state = plugin_main._STATE_FILE
        self._orig_temp_export = plugin_main._TEMP_EXPORT_ROOT
        self._orig_transport = sdk.host.transport
        plugin_main._STATE_FILE = self._tmp / "last_plan.json"
        plugin_main._TEMP_EXPORT_ROOT = self._tmp / "temp_exports"
        sdk.host.transport = _MockTransport()

    def tearDown(self) -> None:
        plugin_main._STATE_FILE = self._orig_state
        plugin_main._TEMP_EXPORT_ROOT = self._orig_temp_export
        sdk.host.transport = self._orig_transport
        shutil.rmtree(self._tmp, ignore_errors=True)

    # --- Manifest & Packager ---

    def test_manifest_and_packaging_reproducible(self) -> None:
        manifest = json.loads((PLUGIN_DIR / "plugin.json").read_text(encoding="utf-8"))
        entries = packager.collect_package_entries(PLUGIN_DIR, version=manifest["version"])
        problems = packager.validate_manifest(
            manifest,
            set(entries),
            tag=f"v{manifest['version']}",
            app_version=packager._read_app_version(),
            categories=packager.DEFAULT_CATEGORIES,
        )
        self.assertEqual(problems, [])

        self.assertEqual(manifest["tab"]["label"], "Aerial Survey Flight Planner")
        for tool in manifest["tools"]:
            self.assertEqual(tool["toolbox"], "Aerial Survey Flight Planner")
            self.assertLessEqual(len(tool["params"]), 32)
            for param in tool["params"]:
                if param["kind"] == "file":
                    self.assertTrue(all(not ext.startswith(".") for ext in param["extensions"]))

        d1 = self._tmp / "d1"
        d2 = self._tmp / "d2"
        pkg1, entry1, sha1, size1, names1 = packager.build_package(dist_dir=d1)
        pkg2, _, sha2, size2, _ = packager.build_package(dist_dir=d2)
        self.assertEqual(sha1, sha2)
        self.assertEqual(size1, size2)
        self.assertEqual(hashlib.sha256(pkg1.read_bytes()).hexdigest(), sha1)
        self.assertLess(size1, 512 * 1024)

        for required in (
            "plugin.json",
            "main.py",
            "rustgis_plugin.py",
            "README.md",
            "LICENSE",
            "fpcore/__init__.py",
            "fpcore/engine.py",
            "fpcore/geometry.py",
            "fpcore/geodesy.py",
            "fpcore/crs.py",
            "fpcore/readers.py",
            "fpcore/writers.py",
        ):
            self.assertIn(required, names1)
        self.assertFalse(any("web/" in n or "qgis" in n or n.endswith(".pyc") for n in names1))

        entry = json.loads(entry1.read_text(encoding="utf-8"))
        self.assertEqual(entry["id"], "aerial-survey-flight-planner")
        self.assertEqual(entry["source"]["sha256"], sha1)
        self.assertTrue(entry["source"]["url"].startswith("https://github.com/"))
        self.assertTrue(set(entry["categories"]) <= packager.CATEGORIES)

        # If local opengeos/rustgis-plugins checkout is readable, run its official checks too.
        official_build = Path(r"C:\Users\musta\rustgis-plugins\scripts\build.py")
        try:
            if official_build.is_file():
                reg_problems = packager.run_registry_script_checks(official_build, pkg1.read_bytes(), manifest)
                self.assertEqual(reg_problems, [])
        except PermissionError:
            pass

    # --- Tools ---

    def test_tool_plan_survey_mission_outputs_and_export(self) -> None:
        fc = _oman_l_shape_fc()
        export_dir = self._tmp / "dji_out"
        req = sdk.Request({
            "kind": "tool",
            "id": "plan-survey-mission",
            "params": {
                "input": "Dogleg",
                "segment_area_km2": 0.6,
                "size_rule": "target",
                "overlap_m": 20,
                "gcps_per_seg": 4,
                "qcs_per_seg": 1,
                "shared_gcps": True,
                "center_gcp": True,
                "base_range_km": 2.0,
                "camera": "Zenmuse P1 (35 mm)",
                "altitude_m": 100,
                "grid_crs": "PSD93 / UTM 40N (EPSG:3440)",
                "include_flight_lines": True,
                "include_core_cuts": True,
                "export_folder": str(export_dir),
            },
            "layers": {"Dogleg": fc},
        })
        res = plugin_main.handle(req).to_dict()
        layer_names = [lyr["name"] for lyr in res["layers"]]
        self.assertIn("Flight Blocks", layer_names)
        self.assertIn("Control Points (GCP & QC)", layer_names)
        self.assertIn("D-RTK Base Stations", layer_names)
        self.assertIn("Preview Flight Lines", layer_names)
        self.assertIn("Core Segment Cuts", layer_names)
        self.assertEqual(len(res["tables"]), 1)
        self.assertEqual(res["tables"][0]["name"], "Mission Summary")

        blocks_fc = next(lyr["geojson"] for lyr in res["layers"] if lyr["name"] == "Flight Blocks")
        self.assertGreaterEqual(len(blocks_fc["features"]), 4)
        for feat in blocks_fc["features"]:
            ring = feat["geometry"]["coordinates"][0]
            self.assertEqual(ring[0], ring[-1])  # RFC 7946 closed ring

        pts_fc = next(lyr["geojson"] for lyr in res["layers"] if lyr["name"] == "Control Points (GCP & QC)")
        self.assertTrue(any(f["properties"]["type"] == "GCP" for f in pts_fc["features"]))
        self.assertTrue(any(f["properties"]["type"] == "QC" for f in pts_fc["features"]))
        self.assertTrue(all(f["properties"]["crs"] == "EPSG:3440" for f in pts_fc["features"]))

        kml_dir = export_dir / "Segments for DJI Pilot 2"
        self.assertTrue(kml_dir.is_dir())
        kmls = list(kml_dir.glob("*.kml"))
        self.assertEqual(len(kmls), len(blocks_fc["features"]))
        raw_kml = kmls[0].read_bytes()
        self.assertIn(b"\r\n", raw_kml)
        self.assertTrue((export_dir / "Dogleg - control points.csv").is_file())
        self.assertTrue((export_dir / "Dogleg - control points.kml").is_file())

    def test_tool_plan_survey_mission_safety_guard_for_huge_layer(self) -> None:
        req = sdk.Request({
            "kind": "tool",
            "id": "plan-survey-mission",
            "params": {"input": "Countries", "segment_area_km2": 0.8, "max_blocks": 500},
            "layers": {"Countries": _continental_fc()},
        })
        res = plugin_main.handle(req).to_dict()
        self.assertEqual(res["layers"], [])
        self.assertEqual(res["tables"][0]["name"], "Flight Plan Guard")
        row = res["tables"][0]["geojson"]["features"][0]["properties"]
        self.assertEqual(row["status"], "GUARDED")
        self.assertGreater(row["estimated_blocks"], 500)
        self.assertTrue(any("Safety guard triggered" in m for m in res["messages"]))

    def test_tool_plan_corridor_and_polygon_fallback(self) -> None:
        req = sdk.Request({
            "kind": "tool",
            "id": "plan-corridor",
            "params": {
                "input": "Pipeline",
                "corridor_width_m": 100,
                "max_len_m": 2000,
                "overlap_m": 20,
                "gcp_spacing_m": 400,
                "gcps_per_seg": 3,
                "qcs_per_seg": 1,
                "include_flight_lines": True,
            },
            "layers": {"Pipeline": _route_fc()},
        })
        res = plugin_main.handle(req).to_dict()
        names = [lyr["name"] for lyr in res["layers"]]
        self.assertIn("Corridor Flight Blocks", names)
        self.assertIn("Corridor Control Points", names)
        self.assertIn("Corridor Flight Passes", names)

        # smoke.py passes polygon layer "Countries" to plan-corridor -> must not fail
        poly_req = sdk.Request({
            "kind": "tool",
            "id": "plan-corridor",
            "params": {"input": "Countries"},
            "layers": {"Countries": _oman_square_fc()},
        })
        poly_res = plugin_main.handle(poly_req).to_dict()
        self.assertEqual(poly_res["layers"], [])
        self.assertTrue(any("No LineString" in m for m in poly_res["messages"]))

    def test_tool_plan_from_file_path_and_base64_fallback(self) -> None:
        fc = _oman_square_fc(size_m=1500.0, hole=True)
        gj_path = self._tmp / "site_with_hole.geojson"
        gj_path.write_text(json.dumps(fc), encoding="utf-8")

        req_path = sdk.Request({
            "kind": "tool",
            "id": "plan-from-file",
            "params": {
                "input": str(gj_path),
                "segment_area_km2": 0.6,
                "grid_crs": "WGS 84 / UTM (auto zone)",
            },
        })
        res1 = plugin_main.handle(req_path).to_dict()
        self.assertTrue(any(lyr["name"] == "Flight Blocks" for lyr in res1["layers"]))
        self.assertTrue(any("EPSG:32640" in m for m in res1["messages"]))

        # Base64 fallback (no local path)
        b64 = base64.b64encode(gj_path.read_bytes()).decode("ascii")
        req_b64 = sdk.Request({
            "kind": "tool",
            "id": "plan-from-file",
            "params": {"input": "", "segment_area_km2": 0.8},
            "files": {"input": {"name": "site_with_hole.geojson", "data": b64}},
        })
        res2 = plugin_main.handle(req_b64).to_dict()
        self.assertTrue(any(lyr["name"] == "Flight Blocks" for lyr in res2["layers"]))

    def test_tool_flight_check_and_custom_camera(self) -> None:
        req = sdk.Request({
            "kind": "tool",
            "id": "flight-check",
            "params": {
                "input": "Site",
                "segment_area_km2": 0.8,
                "camera": "Mavic 3 Enterprise",
                "altitude_m": 120,
                "custom_focal_mm": 24,
                "custom_sensor_w_mm": 36,
                "custom_px_w": 6000,
            },
            "layers": {"Site": _oman_square_fc(1600.0)},
        })
        res = plugin_main.handle(req).to_dict()
        self.assertEqual(res["tables"][0]["name"], "Flight Check")
        props = res["tables"][0]["geojson"]["features"][0]["properties"]
        self.assertEqual(props["camera"], "Custom")
        # GSD = 120 * 36 / 6000 / 24 * 100 = 3.00 cm
        self.assertAlmostEqual(props["gsd_cm"], 3.0, places=2)
        self.assertGreater(props["estimated_blocks"], 1)

    # --- Commands ---

    def test_commands_graceful_on_empty_map_and_missing_state(self) -> None:
        sdk.host.transport = _MockTransport({"host.layers": []})
        for cid in ("plan-active-layer", "inspect-aoi", "export-last-plan", "add-last-plan-layers"):
            ans = plugin_main.handle(sdk.Request({"kind": "command", "id": cid, "params": {}}))
            self.assertFalse(ans["ok"])
            self.assertTrue(ans["report"])

        calc = plugin_main.handle(sdk.Request({"kind": "command", "id": "flight-calculator", "params": {}}))
        self.assertTrue(calc["ok"])
        self.assertGreater(calc["gsd_cm"], 0.0)

    def test_cmd_plan_active_layer_selection_styling_export_and_reload(self) -> None:
        fc = _oman_square_fc(1200.0)
        transport = _MockTransport({
            "host.layers": [
                {"id": "1", "name": "SurveyAOI", "raster": False, "active": True, "selected": 1, "features": 5}
            ],
            "host.features": lambda p: fc,
            "host.addLayer": {"ok": True},
        })
        sdk.host.transport = transport

        ans = plugin_main.handle(sdk.Request({
            "kind": "command",
            "id": "plan-active-layer",
            "params": {
                "segment_area_km2": 0.4,
                "grid_crs": "PSD93 / UTM 40N (EPSG:3440)",
                "include_core_cuts": True,
            },
        }))
        self.assertTrue(ans["ok"])
        self.assertTrue(ans["selected_only"])
        feat_calls = [p for op, p in transport.calls if op == "host.features"]
        self.assertEqual(feat_calls[0]["selected"], True)
        add_names = [p["name"] for op, p in transport.calls if op == "host.addLayer"]
        self.assertIn("SurveyAOI - Flight Blocks", add_names)
        self.assertIn("SurveyAOI - Control Points (GCP & QC)", add_names)
        self.assertIn("SurveyAOI - Core Segment Cuts", add_names)
        self.assertTrue(any(op == "layer.symbology" for op, _ in transport.calls))
        self.assertTrue(any(op == "layer.zoomTo" for op, _ in transport.calls))

        # Inspect AOI
        insp = plugin_main.handle(sdk.Request({"kind": "command", "id": "inspect-aoi", "params": {}}))
        self.assertTrue(insp["ok"])
        self.assertTrue(any("EPSG:3440" in r for r in insp["recommended_crs"]))

        # Export last plan (to temp default folder)
        exp = plugin_main.handle(sdk.Request({
            "kind": "command",
            "id": "export-last-plan",
            "params": {"csv_layout": "full", "export_geojson": True},
        }))
        self.assertTrue(exp["ok"])
        self.assertTrue(exp["temporary"])
        out_dir = Path(exp["folder"])
        self.assertTrue((out_dir / "SurveyAOI - control points.csv").is_file())
        self.assertTrue((out_dir / "SurveyAOI - segments.geojson").is_file())
        self.assertTrue(list((out_dir / "Segments for DJI Pilot 2").glob("*.kml")))

        # Reload last plan layers
        transport.calls.clear()
        reload_ans = plugin_main.handle(sdk.Request({"kind": "command", "id": "add-last-plan-layers", "params": {}}))
        self.assertTrue(reload_ans["ok"])
        self.assertTrue(any(op == "host.addLayer" for op, _ in transport.calls))

    # --- Standalone Unpacked .rgplugin Subprocess Protocol ---

    def test_unpacked_rgplugin_runs_standalone_over_json_lines(self) -> None:
        dist_dir = self._tmp / "dist"
        unpack_dir = self._tmp / "unpacked"
        pkg_path, _, _, _, _ = packager.build_package(dist_dir=dist_dir)
        with zipfile.ZipFile(pkg_path) as zf:
            zf.extractall(unpack_dir)

        fc = _oman_square_fc(1200.0)
        events, final = _run_subprocess_protocol(
            unpack_dir / "main.py",
            {
                "kind": "tool",
                "id": "plan-survey-mission",
                "params": {"input": "AOI", "segment_area_km2": 0.4, "max_blocks": 500},
                "layers": {"AOI": fc},
            },
        )
        self.assertIn("ok", final)
        self.assertTrue(any("progress" in e for e in events))
        blocks = next(lyr["geojson"] for lyr in final["ok"]["layers"] if lyr["name"] == "Flight Blocks")
        self.assertGreaterEqual(len(blocks["features"]), 3)

        cmd_events, cmd_final = _run_subprocess_protocol(
            unpack_dir / "main.py",
            {"kind": "command", "id": "inspect-aoi", "params": {}},
            host_replies={
                "host.layers": {"ok": [{"id": "1", "name": "AOI", "raster": False, "active": True, "selected": 0}]},
                "host.features": {"ok": fc},
                "host.notify": {"ok": None},
            },
        )
        self.assertTrue(cmd_final["ok"]["ok"])
        self.assertTrue(any(e["call"]["op"] == "host.features" for e in cmd_events))


if __name__ == "__main__":
    unittest.main()
