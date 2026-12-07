"""RustGIS process plugin entry point for Aerial Survey Flight Planner.

Exposes equal-area UAV survey block segmentation, linear corridor planning,
automated GCP/QC framing, D-RTK base station siting, flight-time/GSD estimation,
and DJI Pilot 2 StandardKML + controller CSV/KML export to RustGIS Desktop and
``rustgis-cli``.
"""

from __future__ import annotations

import datetime as _dt
import json
import math
import sys
import tempfile
from pathlib import Path
from typing import Any

# Support both packaged .rgplugin layout (sibling fpcore/) and unpacked
# local development via RustGIS "Add Plugin Folder..." pointing at rustgis_plugin/.
_HERE = Path(__file__).resolve().parent
if (_HERE / "fpcore").is_dir():
    from fpcore import crs as fp_crs  # type: ignore[import-not-found]
    from fpcore import engine as fp_engine  # type: ignore[import-not-found]
    from fpcore import geometry as fp_geometry  # type: ignore[import-not-found]
    from fpcore import readers as fp_readers  # type: ignore[import-not-found]
    from fpcore import writers as fp_writers  # type: ignore[import-not-found]
else:
    _REPO_ROOT = _HERE.parent
    _QGIS_ROOT = _REPO_ROOT / "qgis_plugin"
    for _p in (_REPO_ROOT, _QGIS_ROOT):
        if _p.is_dir() and str(_p) not in sys.path:
            sys.path.insert(0, str(_p))

    from aerial_survey_flight_planner.core import engine as fp_engine  # noqa: E402
    from aerial_survey_flight_planner.core import geometry as fp_geometry  # noqa: E402
    from flightplanner import crs as fp_crs  # noqa: E402
    from flightplanner import readers as fp_readers  # noqa: E402
    from flightplanner import writers as fp_writers  # noqa: E402

from rustgis_plugin import PluginError, Request, ToolOutput, geojson, host, serve  # noqa: E402

_STATE_FILE = Path(tempfile.gettempdir()) / "rustgis_aerial_survey_flight_planner_last_plan.json"
_TEMP_EXPORT_ROOT = Path(tempfile.gettempdir()) / "flight_planner_exports"

_MAX_BLOCKS_HARD_CAP = 2000
_NAME_CANDIDATES = (
    "name",
    "Name",
    "NAME",
    "aoi",
    "AOI",
    "title",
    "label",
    "block",
    "block_id",
    "site",
    "id",
)

_CAMERA_ALIASES: dict[str, str] = {
    "p1_35": "p1_35",
    "zenmuse p1 (35 mm)": "p1_35",
    "zenmuse p1, 35 mm": "p1_35",
    "p1_24": "p1_24",
    "zenmuse p1 (24 mm)": "p1_24",
    "zenmuse p1, 24 mm": "p1_24",
    "p1_50": "p1_50",
    "zenmuse p1 (50 mm)": "p1_50",
    "zenmuse p1, 50 mm": "p1_50",
    "m3e": "m3e",
    "mavic 3 enterprise": "m3e",
    "m4e": "m4e",
    "matrice 4e": "m4e",
    "matrice 4e, wide": "m4e",
    "p4r": "p4r",
    "phantom 4 rtk": "p4r",
    "custom": "custom",
}

_GRID_CRS_ALIASES: dict[str, str] = {
    "wgs84-utm": "wgs84-utm",
    "wgs 84 / utm (auto zone)": "wgs84-utm",
    "wgs84_utm": "wgs84-utm",
    "psd93-utm40": "psd93-utm40",
    "psd93 / utm 40n (epsg:3440)": "psd93-utm40",
    "epsg:3440": "psd93-utm40",
    "psd93-utm39": "psd93-utm39",
    "psd93 / utm 39n (epsg:3439)": "psd93-utm39",
    "epsg:3439": "psd93-utm39",
}

_PROJ_CRS_ALIASES: dict[str, str] = {
    "psd93 / utm 40n (epsg:3440)": "EPSG:3440",
    "psd93-utm40": "EPSG:3440",
    "epsg:3440": "EPSG:3440",
    "psd93 / utm 39n (epsg:3439)": "EPSG:3439",
    "psd93-utm39": "EPSG:3439",
    "epsg:3439": "EPSG:3439",
    "wgs 84 / utm 40n (epsg:32640)": "EPSG:32640",
    "epsg:32640": "EPSG:32640",
    "wgs 84 / utm 39n (epsg:32639)": "EPSG:32639",
    "epsg:32639": "EPSG:32639",
    "wgs 84 / utm (auto / geographic)": "EPSG:4326",
    "wgs84-utm": "EPSG:4326",
    "epsg:4326": "EPSG:4326",
}


# --------------------------------------------------------------------------- parameter parsing

def _as_text(raw: Any, default: str = "") -> str:
    if raw is None:
        return default
    return str(raw).strip()


def _as_float(raw: Any, default: float, name: str = "value") -> float:
    if raw is None or (isinstance(raw, str) and not raw.strip()):
        return default
    try:
        val = float(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Invalid number for '{name}': {raw!r}") from exc
    if not math.isfinite(val):
        raise ValueError(f"Non-finite number for '{name}': {raw!r}")
    return val


def _as_int(raw: Any, default: int, name: str = "value") -> int:
    return int(round(_as_float(raw, float(default), name)))


def _as_bool(raw: Any, default: bool = False) -> bool:
    if raw is None:
        return default
    if isinstance(raw, bool):
        return raw
    if isinstance(raw, (int, float)):
        return bool(raw)
    if isinstance(raw, str):
        low = raw.strip().lower()
        if low in ("1", "true", "yes", "on"):
            return True
        if low in ("0", "false", "no", "off", ""):
            return False
    return bool(raw)


def _resolve_camera(raw: Any) -> str:
    txt = _as_text(raw, "p1_35").lower()
    return _CAMERA_ALIASES.get(txt, "p1_35")


def _resolve_grid_crs(raw: Any) -> str:
    txt = _as_text(raw, "wgs84-utm").lower()
    if txt in _GRID_CRS_ALIASES:
        return _GRID_CRS_ALIASES[txt]
    if txt.startswith("wgs84-utm"):
        return txt
    return "wgs84-utm"


def _resolve_projected_crs(raw: Any) -> str:
    txt = _as_text(raw, "EPSG:3440").lower()
    if txt in _PROJ_CRS_ALIASES:
        return _PROJ_CRS_ALIASES[txt]
    if txt.startswith("epsg:"):
        return txt.upper()
    return "EPSG:3440"


def _build_engine_params(params: dict[str, Any]) -> dict[str, Any]:
    """Map plugin manifest parameters into ``engine.plan`` option dictionary."""
    q = dict(fp_engine.DEFAULTS)

    area = max(0.01, _as_float(params.get("segment_area_km2"), q["area"], "segment_area_km2"))
    size_rule = _as_text(params.get("size_rule"), q["mode"]).lower()
    if size_rule not in ("target", "min", "max"):
        size_rule = "target"

    cut_az = _as_float(params.get("cut_azimuth_deg"), -1.0, "cut_azimuth_deg")
    angle_mode = "fixed" if cut_az >= 0.0 else "auto"
    fixed_angle = (cut_az % 180.0) if cut_az >= 0.0 else 0.0

    reg_tol = max(0.0, _as_float(params.get("regularize_tol_m"), 0.0, "regularize_tol_m"))
    apart_raw = _as_float(params.get("gcp_apart_m"), -1.0, "gcp_apart_m")
    if apart_raw < 0.0:
        apart_mode = "auto"
        apart_val = 500.0
    elif apart_raw == 0.0:
        apart_mode = "auto"
        apart_val = 0.0
    else:
        apart_mode = "fixed"
        apart_val = apart_raw

    base_range = _as_float(params.get("base_range_km"), q["baseRange"], "base_range_km")
    places_bases = base_range > 0.0

    cam_key = _resolve_camera(params.get("camera"))
    c_focal = max(0.0, _as_float(params.get("custom_focal_mm"), 0.0, "custom_focal_mm"))
    c_sw = max(0.0, _as_float(params.get("custom_sensor_w_mm"), 0.0, "custom_sensor_w_mm"))
    c_px = max(0.0, _as_float(params.get("custom_px_w"), 0.0, "custom_px_w"))
    if c_focal > 0.0 and c_sw > 0.0 and c_px > 0.0:
        base_cam = fp_engine.CAMERAS.get(cam_key, fp_engine.CAMERAS["p1_35"])
        cam_key = "custom"
        q["sw"] = c_sw
        q["sh"] = c_sw * (base_cam["h"] / base_cam["w"])
        q["focal"] = c_focal
        q["px"] = c_px
        q["interval"] = base_cam["interval"]

    q.update({
        "area": area,
        "mode": size_rule,
        "overlap": max(0.0, _as_float(params.get("overlap_m"), q["overlap"], "overlap_m")),
        "maxLen": max(50.0, _as_float(params.get("max_len_m"), q["maxLen"], "max_len_m")),
        "angleMode": angle_mode,
        "angle": fixed_angle,
        "zones": _as_bool(params.get("bend_zones"), q["zones"]),
        "align": _as_bool(params.get("align_cuts"), q["align"]),
        "offcut": max(0.0, min(99.0, _as_float(params.get("offcut_pct"), q["offcut"], "offcut_pct"))),
        "regular": reg_tol > 0.0,
        "regTol": reg_tol if reg_tol > 0.0 else q["regTol"],
        "minGcp": max(0, _as_int(params.get("gcps_per_seg"), q["minGcp"], "gcps_per_seg")),
        "minQc": max(0, _as_int(params.get("qcs_per_seg"), q["minQc"], "qcs_per_seg")),
        "shared": _as_bool(params.get("shared_gcps"), q["shared"]),
        "sharedPerEdge": max(0, min(9, _as_int(params.get("shared_per_edge"), q["sharedPerEdge"], "shared_per_edge"))),
        "centerGcp": _as_bool(params.get("center_gcp"), q["centerGcp"]),
        "density": max(0.0, _as_float(params.get("gcp_density"), q["density"], "gcp_density")),
        "qcRatio": max(0, _as_int(params.get("qc_ratio"), q["qcRatio"], "qc_ratio")),
        "gcpApartMode": apart_mode,
        "gcpApart": apart_val,
        "inset": max(0.0, _as_float(params.get("inset_m"), q["inset"], "inset_m")),
        "bases": places_bases,
        "baseRange": max(0.1, base_range) if places_bases else q["baseRange"],
        "corridorWidth": max(1.0, _as_float(params.get("corridor_width_m"), q["corridorWidth"], "corridor_width_m")),
        "gcpSpacing": max(20.0, _as_float(params.get("gcp_spacing_m"), q["gcpSpacing"], "gcp_spacing_m")),
        "bend": max(1.0, _as_float(params.get("bend_angle_deg"), q["bend"], "bend_angle_deg")),
        "camera": cam_key,
        "alt": max(1.0, _as_float(params.get("altitude_m"), q["alt"], "altitude_m")),
        "front": max(0.0, min(95.0, _as_float(params.get("front_overlap_pct"), q["front"], "front_overlap_pct"))),
        "side": max(0.0, min(95.0, _as_float(params.get("side_overlap_pct"), q["side"], "side_overlap_pct"))),
        "speed": max(1.0, min(30.0, _as_float(params.get("max_speed_ms"), q["speed"], "max_speed_ms"))),
        "turn": max(0.0, _as_float(params.get("turn_s"), q["turn"], "turn_s")),
        "overhead": max(0.0, _as_float(params.get("overhead_min"), q["overhead"], "overhead_min")),
    })
    return q


def _effective_max_blocks(params: dict[str, Any]) -> int:
    raw = _as_int(params.get("max_blocks"), 500, "max_blocks")
    if raw <= 0:
        return _MAX_BLOCKS_HARD_CAP
    return min(raw, _MAX_BLOCKS_HARD_CAP)


# --------------------------------------------------------------------------- GeoJSON <-> engine conversion

def _open_ring(coords: Any) -> list[list[float]]:
    """Strip Z/M values, validate finite WGS 84 lon/lat, and drop duplicate closing vertices."""
    out: list[list[float]] = []
    if not isinstance(coords, (list, tuple)):
        return out
    for pt in coords:
        if not isinstance(pt, (list, tuple)) or len(pt) < 2:
            continue
        try:
            lon = float(pt[0])
            lat = float(pt[1])
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(lon) and math.isfinite(lat)):
            continue
        if not (-180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0):
            raise ValueError(
                f"Coordinates ({lon:.4f}, {lat:.4f}) are outside WGS 84 lon/lat bounds; "
                "GeoJSON passed to Aerial Survey Flight Planner tools must use WGS 84."
            )
        if not out or lon != out[-1][0] or lat != out[-1][1]:
            out.append([lon, lat])
    while len(out) > 1 and out[0][0] == out[-1][0] and out[0][1] == out[-1][1]:
        out.pop()
    return out


def _open_line(coords: Any) -> list[list[float]]:
    out: list[list[float]] = []
    if not isinstance(coords, (list, tuple)):
        return out
    for pt in coords:
        if not isinstance(pt, (list, tuple)) or len(pt) < 2:
            continue
        try:
            lon = float(pt[0])
            lat = float(pt[1])
        except (TypeError, ValueError):
            continue
        if not (math.isfinite(lon) and math.isfinite(lat)):
            continue
        if not (-180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0):
            raise ValueError(
                f"Coordinates ({lon:.4f}, {lat:.4f}) are outside WGS 84 lon/lat bounds."
            )
        if not out or lon != out[-1][0] or lat != out[-1][1]:
            out.append([lon, lat])
    return out


def _extract_geom_parts(geom: dict[str, Any] | None) -> tuple[list[list[list[list[float]]]], list[list[list[float]]]]:
    """Return ``(polygon_parts, line_parts)`` extracted from any GeoJSON geometry."""
    polys: list[list[list[list[float]]]] = []
    lines: list[list[list[float]]] = []
    if not isinstance(geom, dict):
        return polys, lines
    gtype = geom.get("type")
    coords = geom.get("coordinates")
    if gtype == "Polygon" and isinstance(coords, list):
        rings = [_open_ring(r) for r in coords]
        if rings and len(rings[0]) >= 3:
            polys.append([rings[0]] + [h for h in rings[1:] if len(h) >= 3])
    elif gtype == "MultiPolygon" and isinstance(coords, list):
        for poly in coords:
            if not isinstance(poly, list):
                continue
            rings = [_open_ring(r) for r in poly]
            if rings and len(rings[0]) >= 3:
                polys.append([rings[0]] + [h for h in rings[1:] if len(h) >= 3])
    elif gtype == "LineString" and isinstance(coords, list):
        ln = _open_line(coords)
        if len(ln) >= 2:
            lines.append(ln)
    elif gtype == "MultiLineString" and isinstance(coords, list):
        for seg in coords:
            ln = _open_line(seg)
            if len(ln) >= 2:
                lines.append(ln)
    elif gtype == "GeometryCollection":
        for sub in geom.get("geometries") or []:
            sp, sl = _extract_geom_parts(sub)
            polys.extend(sp)
            lines.extend(sl)
    return polys, lines


def _pick_feature_name(props: dict[str, Any], preferred_field: str) -> str:
    if preferred_field:
        if preferred_field in props and props[preferred_field] is not None:
            txt = str(props[preferred_field]).strip()
            if txt:
                return txt
        low_map = {str(k).lower(): v for k, v in props.items()}
        val = low_map.get(preferred_field.lower())
        if val is not None and str(val).strip():
            return str(val).strip()

    low_map = {str(k).lower(): v for k, v in props.items()}
    for cand in _NAME_CANDIDATES:
        val = low_map.get(cand.lower())
        if val is not None:
            txt = str(val).strip()
            if txt and txt.lower() not in ("none", "null", "<null>", "nan"):
                return txt
    return ""


def _geojson_to_engine_features(
    raw_features: list[dict[str, Any]],
    *,
    name_field: str = "",
    allowed_geoms: tuple[str, ...] = ("polygon", "line"),
) -> tuple[list[dict[str, Any]], int]:
    """Convert GeoJSON features to ``engine.plan`` feature dictionaries.

    Returns ``(engine_features, skipped_count)``.
    """
    out: list[dict[str, Any]] = []
    skipped = 0
    idx = 1
    for pos, feat in enumerate(raw_features):
        if not isinstance(feat, dict):
            skipped += 1
            continue
        polys, lines = _extract_geom_parts(feat.get("geometry"))
        props = feat.get("properties") if isinstance(feat.get("properties"), dict) else {}
        base_id = feat.get("row", feat.get("id", pos + 1))
        nm = _pick_feature_name(props, name_field)

        emitted = False
        if "polygon" in allowed_geoms and polys:
            out.append({
                "id": f"f{base_id}",
                "index": idx,
                "name": nm or f"AOI-{idx}",
                "geom": "polygon",
                "parts": polys,
                "include": True,
            })
            idx += 1
            emitted = True
        if "line" in allowed_geoms and lines:
            out.append({
                "id": f"f{base_id}_line" if emitted else f"f{base_id}",
                "index": idx,
                "name": f"{nm}-Route" if (nm and emitted) else (nm or f"Route-{idx}"),
                "geom": "line",
                "parts": lines,
                "include": True,
            })
            idx += 1
            emitted = True
        if not emitted:
            skipped += 1
    return out, skipped


def _close_ring_ccw(ring: list[list[float]], outer: bool = True) -> list[list[float]]:
    """Return RFC 7946 closed ring rounded to 9 decimals (outer CCW, holes CW)."""
    pts = [[round(float(p[0]), 9), round(float(p[1]), 9)] for p in ring]
    if len(pts) < 3:
        return pts
    s = 0.0
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    if (s > 0.0) != outer:
        pts.reverse()
    if pts[0] != pts[-1]:
        pts.append(pts[0][:])
    return pts


def _geojson_polygon(rings: list[list[list[float]]]) -> dict[str, Any]:
    return {
        "type": "Polygon",
        "coordinates": [_close_ring_ccw(r, outer=(i == 0)) for i, r in enumerate(rings)],
    }


def _geojson_linestring(pts: list[list[float]]) -> dict[str, Any]:
    return {
        "type": "LineString",
        "coordinates": [[round(float(p[0]), 9), round(float(p[1]), 9)] for p in pts],
    }


# --------------------------------------------------------------------------- fast pre-flight & guard

def _estimate_plan_blocks(features: list[dict[str, Any]], params: dict[str, Any]) -> dict[str, Any]:
    """Compute polygon area, route length, bbox, and estimated segment count in O(vertices)."""
    target_m2 = max(0.01, float(params.get("area", 0.8))) * 1e6
    max_len_m = max(50.0, float(params.get("maxLen", 2000.0)))
    corridor_w = max(1.0, float(params.get("corridorWidth", 100.0)))

    poly_parts = 0
    line_parts = 0
    poly_area_m2 = 0.0
    line_len_m = 0.0
    est_blocks = 0

    lon_min, lat_min = math.inf, math.inf
    lon_max, lat_max = -math.inf, -math.inf

    def _accum_bbox(pts: list[list[float]]) -> None:
        nonlocal lon_min, lat_min, lon_max, lat_max
        for p in pts:
            if p[0] < lon_min:
                lon_min = p[0]
            if p[0] > lon_max:
                lon_max = p[0]
            if p[1] < lat_min:
                lat_min = p[1]
            if p[1] > lat_max:
                lat_max = p[1]

    for feat in features:
        if not feat.get("include", True):
            continue
        geom = feat.get("geom")
        parts = feat.get("parts") or []
        if geom == "polygon":
            for rings in parts:
                if not rings or len(rings[0]) < 3:
                    continue
                poly_parts += 1
                _accum_bbox(rings[0])
                fr = fp_engine.part_frame(rings)
                loc = [[fr.fwd(p[0], p[1]) for p in r] for r in rings]
                area = abs(fp_geometry.ring_area(loc[0]))
                for h in loc[1:]:
                    area -= abs(fp_geometry.ring_area(h))
                area = max(0.0, area)
                poly_area_m2 += area
                xs = [p[0] for p in loc[0]]
                ys = [p[1] for p in loc[0]]
                span_est = max(max(xs) - min(xs), max(ys) - min(ys))
                est_blocks += max(1, int(math.ceil(area / target_m2)), int(math.ceil(span_est / max_len_m)))
        elif geom == "line":
            for ln in parts:
                if len(ln) < 2:
                    continue
                line_parts += 1
                _accum_bbox(ln)
                fr = fp_engine.part_frame([ln])
                loc = [fr.fwd(p[0], p[1]) for p in ln]
                length = fp_geometry.line_length(loc)
                line_len_m += length
                est_blocks += max(1, int(math.ceil((length + corridor_w) / max_len_m)))

    total_area_m2 = poly_area_m2 + line_len_m * corridor_w
    if not math.isfinite(lon_min):
        bbox = [0.0, 0.0, 0.0, 0.0]
        center = [0.0, 0.0]
    else:
        bbox = [lon_min, lat_min, lon_max, lat_max]
        center = [0.5 * (lon_min + lon_max), 0.5 * (lat_min + lat_max)]

    return {
        "features": len(features),
        "polygon_parts": poly_parts,
        "line_parts": line_parts,
        "poly_area_m2": poly_area_m2,
        "line_len_m": line_len_m,
        "total_area_m2": total_area_m2,
        "estimated_blocks": est_blocks,
        "bbox": bbox,
        "center": center,
    }


def _recommended_grid_recommendations(lon: float, lat: float) -> list[str]:
    zone = fp_crs.utm_zone(lon)
    hemi = "S" if lat < 0 else "N"
    epsg_utm = (32700 if lat < 0 else 32600) + zone
    recs = [f"`wgs84-utm` — WGS 84 / UTM zone {zone}{hemi} (`EPSG:{epsg_utm}`)"]
    # Oman regional grids (PSD93 / UTM 39N & 40N)
    if 51.0 <= lon <= 60.5 and 16.0 <= lat <= 26.8:
        if lon >= 54.0:
            recs.insert(0, "`psd93-utm40` — PSD93 / UTM zone 40N (`EPSG:3440`) [Oman east]")
            recs.append("`psd93-utm39` — PSD93 / UTM zone 39N (`EPSG:3439`) [Oman west]")
        else:
            recs.insert(0, "`psd93-utm39` — PSD93 / UTM zone 39N (`EPSG:3439`) [Oman west]")
            recs.append("`psd93-utm40` — PSD93 / UTM zone 40N (`EPSG:3440`) [Oman east]")
    return recs


def _guard_summary(est: dict[str, Any], max_blocks: int, segment_area_km2: float) -> tuple[str, float]:
    total_km2 = est["total_area_m2"] / 1e6
    rec_km2 = max(segment_area_km2, round(total_km2 / max(1, max_blocks // 2), 2)) if total_km2 > 0 else segment_area_km2
    msg = (
        f"Safety guard triggered: input spans {total_km2:,.2f} km2 across {est['features']} feature(s), "
        f"which would require ~{est['estimated_blocks']:,} flight blocks at {segment_area_km2:g} km2/block "
        f"(limit {max_blocks:,}). Select specific AOI features or increase segment_area_km2 (e.g. >= {rec_km2:g} km2) "
        f"or raise max_blocks."
    )
    return msg, rec_km2


def _guard_tool_output(est: dict[str, Any], max_blocks: int, segment_area_km2: float) -> ToolOutput:
    msg, rec_km2 = _guard_summary(est, max_blocks, segment_area_km2)
    table = geojson.collection([
        geojson.feature(None, {
            "status": "GUARDED",
            "features": est["features"],
            "total_area_km2": round(est["total_area_m2"] / 1e6, 3),
            "route_km": round(est["line_len_m"] / 1000.0, 3),
            "estimated_blocks": est["estimated_blocks"],
            "max_blocks": max_blocks,
            "recommended_area_km2": rec_km2,
        })
    ])
    return ToolOutput().table("Flight Plan Guard", table).message(msg)


# --------------------------------------------------------------------------- GeoJSON & table builders

def _seg_properties(seg: dict[str, Any]) -> dict[str, Any]:
    est = seg.get("est") or {}
    checks = "; ".join(t for lvl, t in (seg.get("flags") or []) if lvl != "info")
    return {
        "name": seg["name"],
        "kind": seg["kind"],
        "area_km2": round(seg["area"] / 1e6, 5),
        "fly_km2": round(seg["flyArea"] / 1e6, 5),
        "length_m": round(seg["dims"][0], 1),
        "width_m": round(seg["dims"][1], 1),
        "cut_deg": None if seg.get("cutAz") is None else round(seg["cutAz"], 1),
        "course_deg": round(est.get("course", 0.0), 1),
        "gcp": int(seg["gcp"]),
        "qc": int(seg["qc"]),
        "base": seg.get("station", ""),
        "flight_min": round(est.get("minutes", 0.0), 1),
        "lines": int(est.get("lines", 0)),
        "photos": int(est.get("photos", 0)),
        "checks": checks,
    }


def _build_plan_collections(
    result: dict[str, Any],
    params: dict[str, Any],
    grid_key: str,
    *,
    include_flight_lines: bool = True,
    include_core_cuts: bool = False,
) -> dict[str, dict[str, Any]]:
    """Convert an ``engine.plan`` result into RFC 7946 GeoJSON FeatureCollections."""
    segs = result.get("segments") or []
    pts = result.get("points") or []
    bases = result.get("bases") or []
    stats = result.get("stats") or {}

    if not segs:
        return {}

    first_pt = segs[0]["fly"][0][0]
    grid_crs = fp_crs.export_crs(grid_key, first_pt[0], first_pt[1])
    seg_name_by_id = {s["id"]: s["name"] for s in segs}

    block_feats: list[dict[str, Any]] = []
    core_feats: list[dict[str, Any]] = []
    line_feats: list[dict[str, Any]] = []

    for s in segs:
        props = _seg_properties(s)
        block_feats.append(geojson.feature(_geojson_polygon(s["fly"]), props))
        if include_core_cuts:
            core_feats.append(geojson.feature(_geojson_polygon(s["core"]), props))
        if include_flight_lines:
            if s["kind"] == "corridor" and s.get("line"):
                lines_ll = fp_engine.corridor_lines(s["line"], params["corridorWidth"], params)
            else:
                lines_ll = fp_engine.flight_lines(s["fly"], params)
            for pass_no, ln in enumerate(lines_ll, 1):
                if len(ln) >= 2:
                    line_feats.append(geojson.feature(
                        _geojson_linestring(ln),
                        {"segment": s["name"], "pass_no": pass_no},
                    ))

    pt_feats: list[dict[str, Any]] = []
    for p in pts:
        e_val, n_val = grid_crs.from_wgs84(p["lon"], p["lat"])
        seg_names = " ".join(seg_name_by_id[i] for i in p.get("segs", []) if i in seg_name_by_id)
        pt_feats.append(geojson.feature(
            geojson.point(round(p["lon"], 9), round(p["lat"], 9)),
            {
                "name": p["name"],
                "type": fp_writers.TYPE_LABEL.get(p["kind"], p["kind"]),
                "easting": round(e_val, 3),
                "northing": round(n_val, 3),
                "lat": round(p["lat"], 9),
                "lon": round(p["lon"], 9),
                "crs": grid_crs.code,
                "segments": seg_names,
                "shared": len(p.get("segs", [])) > 1,
            },
        ))

    base_feats: list[dict[str, Any]] = []
    for b in bases:
        e_val, n_val = grid_crs.from_wgs84(b["lon"], b["lat"])
        seg_names = " ".join(seg_name_by_id[i] for i in b.get("segs", []) if i in seg_name_by_id)
        base_feats.append(geojson.feature(
            geojson.point(round(b["lon"], 9), round(b["lat"], 9)),
            {
                "name": b["name"],
                "easting": round(e_val, 3),
                "northing": round(n_val, 3),
                "lat": round(b["lat"], 9),
                "lon": round(b["lon"], 9),
                "radius_m": round(b["radius"], 1),
                "range_m": round(b["range"], 1),
                "crs": grid_crs.code,
                "segments": seg_names,
            },
        ))

    cam = fp_engine.camera_of(params)
    summary_fc = geojson.collection([
        geojson.feature(None, {
            "segments": int(stats.get("segments", len(segs))),
            "core_area_km2": round(stats.get("area", 0.0) / 1e6, 4),
            "flown_area_km2": round(stats.get("flyArea", 0.0) / 1e6, 4),
            "gcp_count": int(stats.get("gcp", 0)),
            "shared_gcp": int(stats.get("sharedGcp", 0)),
            "qc_count": int(stats.get("qc", 0)),
            "rtk_bases": int(stats.get("bases", len(bases))),
            "flight_min": round(stats.get("minutes", 0.0), 1),
            "gsd_cm": round(stats.get("gsd", 0.0), 2),
            "line_spacing_m": round(stats.get("lineSpacing", 0.0), 1),
            "speed_ms": round(stats.get("speed", 0.0), 1),
            "flagged_blocks": int(stats.get("flagged", 0)),
            "camera": cam["label"],
            "altitude_m": round(float(params.get("alt", 100.0)), 1),
            "grid_crs": grid_crs.code,
        })
    ])

    collections: dict[str, dict[str, Any]] = {
        "blocks": geojson.collection(block_feats),
        "points": geojson.collection(pt_feats),
        "summary": summary_fc,
    }
    if base_feats:
        collections["bases"] = geojson.collection(base_feats)
    if include_flight_lines and line_feats:
        collections["lines"] = geojson.collection(line_feats)
    if include_core_cuts and core_feats:
        collections["cores"] = geojson.collection(core_feats)
    return collections


# --------------------------------------------------------------------------- state & export helpers

def _save_last_plan(
    plan_name: str,
    grid_crs: str,
    params: dict[str, Any],
    result: dict[str, Any],
) -> None:
    payload = {
        "saved_at": _dt.datetime.now().isoformat(timespec="seconds"),
        "plan_name": plan_name,
        "grid_crs": grid_crs,
        "params": params,
        "result": {
            "segments": result.get("segments") or [],
            "points": result.get("points") or [],
            "bases": result.get("bases") or [],
            "stats": result.get("stats") or {},
            "warnings": result.get("warnings") or [],
        },
    }
    try:
        _STATE_FILE.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
    except OSError:
        return


def _load_last_plan() -> dict[str, Any] | None:
    try:
        data = json.loads(_STATE_FILE.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    res = data.get("result")
    if not isinstance(res, dict) or not res.get("segments"):
        return None
    return data


def _export_plan_to_disk(
    result: dict[str, Any],
    params: dict[str, Any],
    *,
    folder: str,
    plan_name: str,
    grid_key: str,
    csv_layout: str = "standard",
    outputs: dict[str, bool] | None = None,
    overwrite: bool = True,
) -> dict[str, Any]:
    """Export flight plan via ``flightplanner.writers.export``."""
    segs = []
    for s in result.get("segments") or []:
        copy_s = dict(s)
        copy_s["baseName"] = copy_s.get("baseName") or copy_s.get("station", "")
        segs.append(copy_s)

    base_pts = [dict(b, kind="base") for b in (result.get("bases") or [])]
    pts = [dict(p) for p in (result.get("points") or [])] + base_pts

    payload = {
        "folder": folder,
        "name": plan_name or "Flight plan",
        "crs": grid_key,
        "csvLayout": csv_layout if csv_layout in ("standard", "full", "simple") else "standard",
        "outputs": outputs or {
            "segments": True,
            "pointsCsv": True,
            "pointsKml": True,
            "summary": True,
            "geojson": False,
            "settings": True,
        },
        "params": params,
        "segments": segs,
        "points": pts,
        "bases": result.get("bases") or [],
    }
    return fp_writers.export(payload, overwrite=overwrite)


def _format_plan_markdown(
    title: str,
    result: dict[str, Any],
    params: dict[str, Any],
    grid_key: str,
    *,
    exported: dict[str, Any] | None = None,
    layer_names: list[str] | None = None,
) -> str:
    st = result.get("stats") or {}
    cam = fp_engine.camera_of(params)
    segs = result.get("segments") or []
    first_pt = segs[0]["fly"][0][0] if segs else [57.0, 22.0]
    gc = fp_crs.export_crs(grid_key, first_pt[0], first_pt[1])

    lines = [
        f"### {title}",
        f"- **Segments:** `{st.get('segments', 0)}` ({st.get('area', 0.0) / 1e6:.3f} km² core, "
        f"{st.get('flyArea', 0.0) / 1e6:.3f} km² flown)",
        f"- **Control points:** `{st.get('gcp', 0)}` GCP (`{st.get('sharedGcp', 0)}` shared) · "
        f"`{st.get('qc', 0)}` QC · `{st.get('bases', 0)}` D-RTK base(s)",
        f"- **Flight check:** {cam['label']} @ `{float(params.get('alt', 100.0)):g} m` AGL → "
        f"GSD `{st.get('gsd', 0.0):.2f} cm`, line spacing `{st.get('lineSpacing', 0.0):.1f} m`, "
        f"speed `{st.get('speed', 0.0):.1f} m/s`, total `{st.get('minutes', 0.0):.0f} min`",
        f"- **Grid CRS:** {gc.label} (`{gc.code}`)",
    ]
    if layer_names:
        lines.append("- **Map layers added:** " + ", ".join(f"`{n}`" for n in layer_names))
    if exported and exported.get("written"):
        lines.append(
            f"- **Exported ({len(exported['written'])} file(s)):** `{exported['folder']}`"
        )
    if st.get("flagged", 0):
        lines.append(f"- **Flagged segments:** `{st['flagged']}` (check `checks` attribute)")
    for w in result.get("warnings") or []:
        lines.append(f"- **Warning:** {w}")
    return "\n".join(lines)


def _format_plan_messages(
    result: dict[str, Any],
    params: dict[str, Any],
    grid_key: str,
    *,
    exported: dict[str, Any] | None = None,
) -> list[str]:
    st = result.get("stats") or {}
    cam = fp_engine.camera_of(params)
    segs = result.get("segments") or []
    first_pt = segs[0]["fly"][0][0] if segs else [57.0, 22.0]
    gc = fp_crs.export_crs(grid_key, first_pt[0], first_pt[1])
    msgs = [
        f"Planned {st.get('segments', 0)} block(s) ({st.get('area', 0.0) / 1e6:.3f} km2 core, "
        f"{st.get('flyArea', 0.0) / 1e6:.3f} km2 flown).",
        f"Control: {st.get('gcp', 0)} GCP ({st.get('sharedGcp', 0)} shared), "
        f"{st.get('qc', 0)} QC, {st.get('bases', 0)} D-RTK base(s).",
        f"Flight ({cam['label']} @ {float(params.get('alt', 100.0)):g} m): "
        f"GSD {st.get('gsd', 0.0):.2f} cm, line spacing {st.get('lineSpacing', 0.0):.1f} m, "
        f"speed {st.get('speed', 0.0):.1f} m/s, est. {st.get('minutes', 0.0):.0f} min.",
        f"Grid CRS: {gc.label} ({gc.code}).",
    ]
    if exported and exported.get("written"):
        msgs.append(f"Exported {len(exported['written'])} file(s) to {exported['folder']}.")
    for w in result.get("warnings") or []:
        msgs.append(f"Warning: {w}")
    return msgs


# --------------------------------------------------------------------------- RustGIS layer & styling helpers

def _pick_vector_layer(req: Request) -> tuple[dict[str, Any] | None, str | None]:
    """Resolve explicit ``layer`` parameter or active vector layer from ``host.layers()``."""
    requested = _as_text(req.params.get("layer"), "")
    layers = host.layers()
    if not layers:
        return None, "No layers are loaded in the current map."

    if requested:
        for lyr in layers:
            if lyr.get("name") == requested or lyr.get("id") == requested:
                if lyr.get("raster"):
                    return None, f"Layer '{requested}' is a raster layer; Aerial Survey Flight Planner requires a vector polygon or line layer."
                return lyr, None
        return None, f"Vector layer '{requested}' was not found in the current map."

    for lyr in layers:
        if lyr.get("active") and not lyr.get("raster"):
            return lyr, None
    for lyr in layers:
        if not lyr.get("raster"):
            return lyr, None
    return None, "No vector polygon or line layer is loaded in the current map."


def _try_run(command: str, params: dict[str, Any]) -> None:
    try:
        host.run(command, params)
    except PluginError:
        return


def _style_plan_layers(added: dict[str, str], *, zoom_to_blocks: bool = True) -> None:
    """Apply clean cartographic defaults (symbology, colors, labels) best-effort."""
    if "cores" in added:
        _try_run("layer.color", {"layer": added["cores"], "color": "#64748b80"})
    if "blocks" in added:
        _try_run("layer.symbology", {"layer": added["blocks"], "type": "unique", "field": "name"})
        _try_run("labels.field", {"layer": added["blocks"], "field": "name"})
        _try_run("labels.enable", {"layer": added["blocks"], "enabled": True})
    if "lines" in added:
        _try_run("layer.color", {"layer": added["lines"], "color": "#7c3aed99"})
    if "points" in added:
        _try_run("layer.symbology", {"layer": added["points"], "type": "unique", "field": "type"})
        _try_run("labels.field", {"layer": added["points"], "field": "name"})
        _try_run("labels.enable", {"layer": added["points"], "enabled": True})
    if "bases" in added:
        _try_run("layer.color", {"layer": added["bases"], "color": "#111827"})
        _try_run("labels.field", {"layer": added["bases"], "field": "name"})
        _try_run("labels.enable", {"layer": added["bases"], "enabled": True})
    if zoom_to_blocks and "blocks" in added:
        _try_run("layer.zoomTo", {"layer": added["blocks"]})


def _add_plan_layers_to_map(
    collections: dict[str, dict[str, Any]],
    *,
    prefix: str = "",
    zoom_to_blocks: bool = True,
) -> tuple[dict[str, str], list[str]]:
    """Add GeoJSON FeatureCollections to the RustGIS map in visual draw order."""
    specs = (
        ("cores", "Core Segment Cuts"),
        ("blocks", "Flight Blocks"),
        ("lines", "Preview Flight Lines"),
        ("points", "Control Points (GCP & QC)"),
        ("bases", "D-RTK Base Stations"),
    )
    added: dict[str, str] = {}
    names: list[str] = []
    for key, base_label in specs:
        fc = collections.get(key)
        if not fc or not fc.get("features"):
            continue
        lname = f"{prefix} - {base_label}" if prefix else base_label
        host.add_layer(lname, fc)
        added[key] = lname
        names.append(lname)
    _style_plan_layers(added, zoom_to_blocks=zoom_to_blocks)
    return added, names


# --------------------------------------------------------------------------- tools

def _tool_plan_survey_mission(req: Request) -> ToolOutput:
    raw_feats = req.features("input")
    name_field = _as_text(req.params.get("name_field"), "")
    features, skipped = _geojson_to_engine_features(raw_feats, name_field=name_field)
    if not features:
        return ToolOutput().message(
            "No valid polygon or route line features were found in the input layer."
        )

    params = _build_engine_params(req.params)
    grid_key = _resolve_grid_crs(req.params.get("grid_crs"))
    include_lines = _as_bool(req.params.get("include_flight_lines"), True)
    include_cores = _as_bool(req.params.get("include_core_cuts"), False)
    max_blocks = _effective_max_blocks(req.params)
    export_folder = _as_text(req.params.get("export_folder"), "")

    host.progress("Estimating AOI extent and block count...")
    est = _estimate_plan_blocks(features, params)
    if est["estimated_blocks"] > max_blocks:
        return _guard_tool_output(est, max_blocks, params["area"])

    def _on_progress(done: int, total: int) -> None:
        if total > 0:
            pct = int(min(90, max(5, round(85.0 * done / total))))
            host.progress(f"{pct}% Segmenting AOI part {done}/{total}...")

    result = fp_engine.plan(features, params, progress=_on_progress)
    segs = result.get("segments") or []
    if not segs:
        warns = "; ".join(result.get("warnings") or [])
        return ToolOutput().message(f"Planning produced zero segments.{(' ' + warns) if warns else ''}")

    host.progress("Building Aerial Survey Flight Planner output layers...")
    collections = _build_plan_collections(
        result,
        params,
        grid_key,
        include_flight_lines=include_lines,
        include_core_cuts=include_cores,
    )

    plan_name = _as_text(req.params.get("input"), "Flight plan")
    _save_last_plan(plan_name, grid_key, params, result)

    exported = None
    if export_folder:
        exported = _export_plan_to_disk(
            result,
            params,
            folder=export_folder,
            plan_name=plan_name,
            grid_key=grid_key,
        )

    out = ToolOutput()
    out.layer("Flight Blocks", collections["blocks"])
    if "points" in collections and collections["points"].get("features"):
        out.layer("Control Points (GCP & QC)", collections["points"])
    if "bases" in collections:
        out.layer("D-RTK Base Stations", collections["bases"])
    if "lines" in collections:
        out.layer("Preview Flight Lines", collections["lines"])
    if "cores" in collections:
        out.layer("Core Segment Cuts", collections["cores"])
    out.table("Mission Summary", collections["summary"])

    if skipped:
        out.message(f"Skipped {skipped} non-polygon/non-line or empty feature(s).")
    for msg in _format_plan_messages(result, params, grid_key, exported=exported):
        out.message(msg)
    return out


def _tool_plan_corridor(req: Request) -> ToolOutput:
    raw_feats = req.features("input")
    name_field = _as_text(req.params.get("name_field"), "")
    features, skipped = _geojson_to_engine_features(
        raw_feats, name_field=name_field, allowed_geoms=("line",)
    )
    if not features:
        return ToolOutput().message(
            "No LineString or MultiLineString route features found in the input layer "
            "(use 'Plan Survey Mission' for polygon AOIs)."
        )

    params = _build_engine_params(req.params)
    grid_key = _resolve_grid_crs(req.params.get("grid_crs"))
    include_lines = _as_bool(req.params.get("include_flight_lines"), True)
    max_blocks = _effective_max_blocks(req.params)
    export_folder = _as_text(req.params.get("export_folder"), "")

    host.progress("Estimating corridor sorties...")
    est = _estimate_plan_blocks(features, params)
    if est["estimated_blocks"] > max_blocks:
        return _guard_tool_output(est, max_blocks, params["area"])

    def _on_progress(done: int, total: int) -> None:
        if total > 0:
            host.progress(f"{int(round(85.0 * done / total))}% Planning route {done}/{total}...")

    result = fp_engine.plan(features, params, progress=_on_progress)
    if not (result.get("segments") or []):
        warns = "; ".join(result.get("warnings") or [])
        return ToolOutput().message(f"Corridor planning produced zero sorties.{(' ' + warns) if warns else ''}")

    collections = _build_plan_collections(
        result,
        params,
        grid_key,
        include_flight_lines=include_lines,
        include_core_cuts=False,
    )
    plan_name = _as_text(req.params.get("input"), "Corridor plan")
    _save_last_plan(plan_name, grid_key, params, result)

    exported = None
    if export_folder:
        exported = _export_plan_to_disk(
            result,
            params,
            folder=export_folder,
            plan_name=plan_name,
            grid_key=grid_key,
        )

    out = ToolOutput()
    out.layer("Corridor Flight Blocks", collections["blocks"])
    if "points" in collections and collections["points"].get("features"):
        out.layer("Corridor Control Points", collections["points"])
    if "bases" in collections:
        out.layer("D-RTK Base Stations", collections["bases"])
    if "lines" in collections:
        out.layer("Corridor Flight Passes", collections["lines"])
    out.table("Mission Summary", collections["summary"])

    if skipped:
        out.message(f"Skipped {skipped} non-line feature(s).")
    for msg in _format_plan_messages(result, params, grid_key, exported=exported):
        out.message(msg)
    return out


def _tool_plan_from_file(req: Request) -> ToolOutput:
    raw_input = _as_text(req.params.get("input"), "")
    proj_crs = _resolve_projected_crs(req.params.get("projected_crs"))

    src_path: Path | None = None
    temp_dir_obj: tempfile.TemporaryDirectory[str] | None = None
    display_name = "Flight plan"

    if raw_input:
        cand = Path(raw_input).expanduser()
        if cand.is_file():
            src_path = cand
            display_name = cand.stem

    if src_path is None:
        fname, fbytes = req.file("input")
        temp_dir_obj = tempfile.TemporaryDirectory(prefix="fp_input_")
        staged = Path(temp_dir_obj.name) / Path(fname).name
        staged.write_bytes(fbytes)
        src_path = staged
        display_name = Path(fname).stem

    try:
        host.progress(f"Reading {src_path.name}...")
        layers = fp_readers.read_path(str(src_path), projected_crs=proj_crs)
    finally:
        if temp_dir_obj is not None:
            temp_dir_obj.cleanup()

    features: list[dict[str, Any]] = []
    notes: list[str] = []
    idx = 1
    for lyr_name, _fmt, _crs_obj, lyr_feats, lyr_notes in layers:
        for _lvl, txt in lyr_notes:
            notes.append(f"{lyr_name}: {txt}")
        for feat in lyr_feats:
            if feat.get("problem"):
                notes.append(f"{feat.get('name') or lyr_name}: {feat['problem']}")
                continue
            if feat.get("geom") not in ("polygon", "line"):
                continue
            features.append({
                "id": f"file_{idx}",
                "index": idx,
                "name": feat.get("name") or f"AOI-{idx}",
                "geom": feat["geom"],
                "parts": feat["parts"],
                "include": True,
            })
            idx += 1

    if not features:
        raise ValueError(f"No valid polygon or route features could be read from {src_path.name}.")

    params = _build_engine_params(req.params)
    grid_key = _resolve_grid_crs(req.params.get("grid_crs"))
    include_lines = _as_bool(req.params.get("include_flight_lines"), True)
    include_cores = _as_bool(req.params.get("include_core_cuts"), False)
    max_blocks = _effective_max_blocks(req.params)
    export_folder = _as_text(req.params.get("export_folder"), "")
    export_name = _as_text(req.params.get("export_name"), "") or display_name

    est = _estimate_plan_blocks(features, params)
    if est["estimated_blocks"] > max_blocks:
        return _guard_tool_output(est, max_blocks, params["area"])

    def _on_progress(done: int, total: int) -> None:
        if total > 0:
            host.progress(f"{int(round(85.0 * done / total))}% Planning {display_name} ({done}/{total})...")

    result = fp_engine.plan(features, params, progress=_on_progress)
    if not (result.get("segments") or []):
        raise ValueError(f"Planning produced zero segments for {src_path.name}.")

    collections = _build_plan_collections(
        result,
        params,
        grid_key,
        include_flight_lines=include_lines,
        include_core_cuts=include_cores,
    )
    _save_last_plan(export_name, grid_key, params, result)

    exported = None
    if export_folder:
        exported = _export_plan_to_disk(
            result,
            params,
            folder=export_folder,
            plan_name=export_name,
            grid_key=grid_key,
        )

    out = ToolOutput()
    out.layer("Flight Blocks", collections["blocks"])
    if "points" in collections and collections["points"].get("features"):
        out.layer("Control Points (GCP & QC)", collections["points"])
    if "bases" in collections:
        out.layer("D-RTK Base Stations", collections["bases"])
    if "lines" in collections:
        out.layer("Preview Flight Lines", collections["lines"])
    if "cores" in collections:
        out.layer("Core Segment Cuts", collections["cores"])
    out.table("Mission Summary", collections["summary"])

    for note in notes:
        out.message(note)
    for msg in _format_plan_messages(result, params, grid_key, exported=exported):
        out.message(msg)
    return out


def _tool_flight_check(req: Request) -> ToolOutput:
    raw_feats = req.features("input")
    features, _ = _geojson_to_engine_features(raw_feats)
    params = _build_engine_params(req.params)
    fp = fp_engine.flight_params(params)
    cam = fp["cam"]
    est = _estimate_plan_blocks(features, params)

    # Analytical sortie-time estimate using footprint sweep + line turns
    area_m2 = est["total_area_m2"]
    est_blocks = max(1, est["estimated_blocks"]) if area_m2 > 0 else 0
    sweep_len_m = area_m2 / max(0.1, fp["lineSp"])
    side_turns_est = max(0, int(round(math.sqrt(max(area_m2, 0.0)) / max(0.1, fp["lineSp"]))))
    flight_sec = (
        sweep_len_m / fp["speed"]
        + side_turns_est * params["turn"]
        + est_blocks * params["overhead"] * 60.0
    ) if area_m2 > 0 else 0.0
    est_photos = int(math.ceil(sweep_len_m / max(0.1, fp["shotSp"]))) if area_m2 > 0 else 0

    table = geojson.collection([
        geojson.feature(None, {
            "camera": cam["label"],
            "altitude_m": round(params["alt"], 1),
            "gsd_cm": round(fp["gsd"], 2),
            "footprint_w_m": round(fp["across"], 1),
            "footprint_h_m": round(fp["along"], 1),
            "line_spacing_m": round(fp["lineSp"], 1),
            "shot_spacing_m": round(fp["shotSp"], 1),
            "effective_speed_ms": round(fp["speed"], 2),
            "polygon_area_km2": round(est["poly_area_m2"] / 1e6, 4),
            "route_km": round(est["line_len_m"] / 1000.0, 3),
            "estimated_blocks": est["estimated_blocks"],
            "estimated_flight_min": round(flight_sec / 60.0, 1),
            "estimated_photos": est_photos,
        })
    ])

    out = ToolOutput().table("Flight Check", table)
    out.message(
        f"{cam['label']} @ {params['alt']:g} m AGL: GSD={fp['gsd']:.2f} cm/px, "
        f"footprint={fp['across']:.1f} x {fp['along']:.1f} m, "
        f"line spacing={fp['lineSp']:.1f} m, shot spacing={fp['shotSp']:.1f} m, "
        f"effective speed={fp['speed']:.2f} m/s."
    )
    if area_m2 > 0:
        out.message(
            f"AOI extent: {area_m2 / 1e6:.3f} km2 (~{est['estimated_blocks']} block(s) at "
            f"{params['area']:g} km2), est. {flight_sec / 60.0:.1f} min, ~{est_photos:,} photos."
        )
    else:
        out.message("No polygon or line geometry found in input layer; reported camera parameters only.")
    return out


# --------------------------------------------------------------------------- commands

def _cmd_plan_active_layer(req: Request) -> dict[str, Any]:
    lyr, err = _pick_vector_layer(req)
    if err is not None or lyr is None:
        host.notify(err or "No vector layer found.", error=True)
        return {"ok": False, "report": err or "No vector layer found."}

    layer_name = str(lyr.get("name") or "")
    use_sel = _as_bool(req.params.get("use_selection"), True)
    selected_only = bool(use_sel and int(lyr.get("selected") or 0) > 0)
    fc = host.features(layer_name, selected=selected_only)
    raw_feats = (fc or {}).get("features") or []
    name_field = _as_text(req.params.get("name_field"), "")
    features, skipped = _geojson_to_engine_features(raw_feats, name_field=name_field)
    if not features:
        msg = f"Layer '{layer_name}' contains no valid polygon or line features."
        host.notify(msg, error=True)
        return {"ok": False, "layer": layer_name, "report": msg}

    params = _build_engine_params(req.params)
    grid_key = _resolve_grid_crs(req.params.get("grid_crs"))
    include_lines = _as_bool(req.params.get("include_flight_lines"), True)
    include_cores = _as_bool(req.params.get("include_core_cuts"), False)
    zoom_to_result = _as_bool(req.params.get("zoom_to_result"), True)
    max_blocks = _effective_max_blocks(req.params)
    export_folder = _as_text(req.params.get("export_folder"), "")

    est = _estimate_plan_blocks(features, params)
    if est["estimated_blocks"] > max_blocks:
        msg, rec_km2 = _guard_summary(est, max_blocks, params["area"])
        host.notify(msg, error=True)
        return {
            "ok": False,
            "guarded": True,
            "layer": layer_name,
            "estimated_blocks": est["estimated_blocks"],
            "max_blocks": max_blocks,
            "recommended_area_km2": rec_km2,
            "report": msg,
        }

    result = fp_engine.plan(features, params)
    segs = result.get("segments") or []
    if not segs:
        msg = f"Planning produced zero segments for '{layer_name}'."
        host.notify(msg, error=True)
        return {"ok": False, "layer": layer_name, "warnings": result.get("warnings") or [], "report": msg}

    collections = _build_plan_collections(
        result,
        params,
        grid_key,
        include_flight_lines=include_lines,
        include_core_cuts=include_cores,
    )
    _save_last_plan(layer_name, grid_key, params, result)

    added, added_names = _add_plan_layers_to_map(
        collections,
        prefix=layer_name,
        zoom_to_blocks=zoom_to_result,
    )

    exported = None
    if export_folder:
        exported = _export_plan_to_disk(
            result,
            params,
            folder=export_folder,
            plan_name=layer_name,
            grid_key=grid_key,
        )

    st = result["stats"]
    host.notify(
        f"Planned {st['segments']} block(s), {st['gcp']} GCP, {st['qc']} QC, "
        f"{st['bases']} D-RTK base(s) for '{layer_name}'."
    )
    report = _format_plan_markdown(
        f"Flight Plan: {layer_name}",
        result,
        params,
        grid_key,
        exported=exported,
        layer_names=added_names,
    )
    if skipped:
        report += f"\n- **Skipped:** {skipped} non-polygon/non-line feature(s)"
    return {
        "ok": True,
        "layer": layer_name,
        "selected_only": selected_only,
        "stats": st,
        "added_layers": added,
        "exported": exported,
        "warnings": result.get("warnings") or [],
        "report": report,
    }


def _cmd_export_last_plan(req: Request) -> dict[str, Any]:
    saved = _load_last_plan()
    if saved is None:
        msg = "No flight plan found yet. Run 'Plan Active AOI' or an Aerial Survey Flight Planner tool first."
        host.notify(msg, error=True)
        return {"ok": False, "report": msg}

    plan_name = _as_text(req.params.get("plan_name"), "") or str(saved.get("plan_name") or "Flight plan")
    grid_key = (
        _resolve_grid_crs(req.params.get("grid_crs"))
        if req.params.get("grid_crs")
        else str(saved.get("grid_crs") or "wgs84-utm")
    )
    csv_layout = _as_text(req.params.get("csv_layout"), "standard").lower()
    if csv_layout not in ("standard", "full", "simple"):
        csv_layout = "standard"

    folder_raw = _as_text(req.params.get("folder"), "")
    if folder_raw:
        folder = str(Path(folder_raw).expanduser())
        is_temp = False
    else:
        stamp = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_stem = fp_writers.safe_name(plan_name, "flight_plan")
        folder = str(_TEMP_EXPORT_ROOT / f"{safe_stem}_{stamp}")
        is_temp = True

    outputs = {
        "segments": _as_bool(req.params.get("export_segments"), True),
        "pointsCsv": _as_bool(req.params.get("export_points_csv"), True),
        "pointsKml": _as_bool(req.params.get("export_points_kml"), True),
        "summary": _as_bool(req.params.get("export_summary_csv"), True),
        "geojson": _as_bool(req.params.get("export_geojson"), False),
        "settings": _as_bool(req.params.get("export_settings"), True),
    }
    overwrite = _as_bool(req.params.get("overwrite"), True)

    ex = _export_plan_to_disk(
        saved["result"],
        saved.get("params") or dict(fp_engine.DEFAULTS),
        folder=folder,
        plan_name=plan_name,
        grid_key=grid_key,
        csv_layout=csv_layout,
        outputs=outputs,
        overwrite=overwrite,
    )

    if ex.get("exists"):
        msg = f"Skipped export: {len(ex['exists'])} file(s) already exist in {ex['folder']} and overwrite=false."
        host.notify(msg, error=True)
        return {"ok": False, "exists": ex["exists"], "folder": ex["folder"], "report": msg}

    written = ex.get("written") or []
    host.notify(f"Exported {len(written)} file(s) to {ex['folder']}")
    rows = [
        f"### Exported Flight Plan: {plan_name}",
        f"- **Folder{' (temporary)' if is_temp else ''}:** `{ex['folder']}`",
        f"- **Grid CRS:** `{grid_key}` · **CSV layout:** `{csv_layout}`",
        f"- **Files written ({len(written)}):**",
    ]
    for rel in written[:15]:
        rows.append(f"  - `{rel}`")
    if len(written) > 15:
        rows.append(f"  - …and {len(written) - 15} more")
    return {
        "ok": True,
        "folder": ex["folder"],
        "temporary": is_temp,
        "written": written,
        "report": "\n".join(rows),
    }


def _cmd_inspect_aoi(req: Request) -> dict[str, Any]:
    lyr, err = _pick_vector_layer(req)
    if err is not None or lyr is None:
        host.notify(err or "No vector layer found.", error=True)
        return {"ok": False, "report": err or "No vector layer found."}

    layer_name = str(lyr.get("name") or "")
    use_sel = _as_bool(req.params.get("use_selection"), True)
    selected_only = bool(use_sel and int(lyr.get("selected") or 0) > 0)
    fc = host.features(layer_name, selected=selected_only)
    raw_feats = (fc or {}).get("features") or []

    seg_km2 = max(0.01, _as_float(req.params.get("segment_area_km2"), 0.8, "segment_area_km2"))
    features, skipped = _geojson_to_engine_features(raw_feats)
    est = _estimate_plan_blocks(features, {**fp_engine.DEFAULTS, "area": seg_km2})
    lon, lat = est["center"]
    crs_recs = _recommended_grid_recommendations(lon, lat) if features else []

    bbox = est["bbox"]
    lines = [
        f"### AOI Inspection: {layer_name}",
        f"- **Scope:** {'Selected features' if selected_only else 'All features'} "
        f"(`{len(raw_feats)}` read, `{est['polygon_parts']}` polygon part(s), `{est['line_parts']}` route part(s), `{skipped}` skipped)",
        f"- **Polygon area:** `{est['poly_area_m2'] / 1e6:.4f} km²` · **Route length:** `{est['line_len_m'] / 1000.0:.3f} km`",
        f"- **Estimated blocks (@ {seg_km2:g} km²):** `{est['estimated_blocks']}`",
        f"- **WGS 84 BBox:** `W={bbox[0]:.6f}, S={bbox[1]:.6f}, E={bbox[2]:.6f}, N={bbox[3]:.6f}`",
    ]
    if crs_recs:
        lines.append("- **Recommended controller grid CRS:**")
        for r in crs_recs:
            lines.append(f"  - {r}")

    host.notify(
        f"Inspected '{layer_name}': {est['poly_area_m2'] / 1e6:.3f} km², "
        f"~{est['estimated_blocks']} block(s) @ {seg_km2:g} km²."
    )
    return {
        "ok": True,
        "layer": layer_name,
        "selected_only": selected_only,
        "stats": est,
        "recommended_crs": crs_recs,
        "report": "\n".join(lines),
    }


def _cmd_flight_calculator(req: Request) -> dict[str, Any]:
    params = _build_engine_params(req.params)
    fp = fp_engine.flight_params(params)
    cam = fp["cam"]

    # Nominal 1.0 km2 block (1000 x 1000 m) estimate for quick field budgeting
    nl = max(1, int(math.ceil(1000.0 / fp["lineSp"] - 1e-9)))
    line_len = nl * (1000.0 + fp["along"]) + (nl - 1) * fp["lineSp"]
    nominal_min = (line_len / fp["speed"] + nl * params["turn"] + params["overhead"] * 60.0) / 60.0
    nominal_photos = nl * (int(math.ceil((1000.0 + fp["along"]) / fp["shotSp"])) + 1)

    report = "\n".join([
        f"### Flight Check: {cam['label']}",
        f"- **Altitude:** `{params['alt']:g} m` AGL · **Overlap:** `{params['front']:g}%` front / `{params['side']:g}%` side",
        f"- **GSD:** `{fp['gsd']:.2f} cm/px`",
        f"- **Ground footprint:** `{fp['across']:.1f} m` (across) × `{fp['along']:.1f} m` (along)",
        f"- **Line spacing:** `{fp['lineSp']:.1f} m` · **Photo trigger spacing:** `{fp['shotSp']:.1f} m`",
        f"- **Effective flight speed:** `{fp['speed']:.2f} m/s` (capped by `{cam['interval']:g} s` shutter interval)",
        f"- **Nominal 1 km² block:** `{nl}` lines, `~{nominal_photos:,}` photos, `~{nominal_min:.1f} min`",
    ])
    host.notify(
        f"{cam['label']} @ {params['alt']:g} m: GSD {fp['gsd']:.2f} cm, "
        f"line spacing {fp['lineSp']:.1f} m, speed {fp['speed']:.1f} m/s"
    )
    return {
        "ok": True,
        "camera": cam["label"],
        "altitude_m": params["alt"],
        "gsd_cm": round(fp["gsd"], 3),
        "across_m": round(fp["across"], 2),
        "along_m": round(fp["along"], 2),
        "line_spacing_m": round(fp["lineSp"], 2),
        "shot_spacing_m": round(fp["shotSp"], 2),
        "speed_ms": round(fp["speed"], 2),
        "nominal_1km2_min": round(nominal_min, 1),
        "nominal_1km2_photos": nominal_photos,
        "report": report,
    }


def _cmd_add_last_plan_layers(req: Request) -> dict[str, Any]:
    saved = _load_last_plan()
    if saved is None:
        msg = "No saved flight plan found. Run 'Plan Active AOI' or an Aerial Survey Flight Planner tool first."
        host.notify(msg, error=True)
        return {"ok": False, "report": msg}

    plan_name = str(saved.get("plan_name") or "Flight Plan")
    grid_key = str(saved.get("grid_crs") or "wgs84-utm")
    params = saved.get("params") or dict(fp_engine.DEFAULTS)
    result = saved["result"]

    include_lines = _as_bool(req.params.get("include_flight_lines"), True)
    include_cores = _as_bool(req.params.get("include_core_cuts"), False)
    zoom_to_result = _as_bool(req.params.get("zoom_to_result"), True)

    collections = _build_plan_collections(
        result,
        params,
        grid_key,
        include_flight_lines=include_lines,
        include_core_cuts=include_cores,
    )
    added, added_names = _add_plan_layers_to_map(
        collections,
        prefix=plan_name,
        zoom_to_blocks=zoom_to_result,
    )
    host.notify(f"Loaded {len(added_names)} layer(s) for '{plan_name}'.")
    return {
        "ok": True,
        "plan_name": plan_name,
        "added_layers": added,
        "report": f"Loaded **{plan_name}** layers onto the map: " + ", ".join(f"`{n}`" for n in added_names),
    }


# --------------------------------------------------------------------------- dispatch

def handle(req: Request) -> Any:
    """Dispatch RustGIS tool and command requests."""
    if req.kind == "tool":
        if req.id == "plan-survey-mission":
            return _tool_plan_survey_mission(req)
        if req.id == "plan-corridor":
            return _tool_plan_corridor(req)
        if req.id == "plan-from-file":
            return _tool_plan_from_file(req)
        if req.id == "flight-check":
            return _tool_flight_check(req)
        raise ValueError(f"Aerial Survey Flight Planner has no tool '{req.id}'")

    if req.id == "plan-active-layer":
        return _cmd_plan_active_layer(req)
    if req.id == "export-last-plan":
        return _cmd_export_last_plan(req)
    if req.id == "inspect-aoi":
        return _cmd_inspect_aoi(req)
    if req.id == "flight-calculator":
        return _cmd_flight_calculator(req)
    if req.id == "add-last-plan-layers":
        return _cmd_add_last_plan_layers(req)
    raise ValueError(f"Aerial Survey Flight Planner has no command '{req.id}'")


if __name__ == "__main__":
    serve(handle)
