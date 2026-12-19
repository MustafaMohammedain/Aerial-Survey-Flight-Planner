# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Pure-Python actual overlap heatmap, GSD raster, and camera footprint analyzer.

Supports:
  1. Pre-flight simulation from planned segments (flat AGL or DEM terrain-aware).
  2. Post-flight Exterior Orientation (EO) CSV check with 3D camera ray-to-ground projection.
  3. Uncompressed little-endian GeoTIFF export (uint16 overlap count & float32 GSD cm/px).
"""

import csv
import io
import math
import re
import struct

from . import crs as crsmod, wpml
from .geodesy import Ellipsoid, TransverseMercator

_WGS84 = Ellipsoid("WGS 84", 6378137.0, 298.257223563)
_D2R = math.pi / 180.0
_R2D = 180.0 / math.pi
_GSD_NODATA = -9999.0


def _local_frame(lon0, lat0):
    tm = TransverseMercator(_WGS84, lon0, k0=1.0, false_easting=0.0, false_northing=0.0)
    x0, y0 = tm.forward(lat0, lon0)

    def fwd(lon, lat):
        x, y = tm.forward(lat, lon)
        return [x - x0, y - y0]

    def inv(x, y):
        la, lo = tm.inverse(x + x0, y + y0)
        return [lo, la]

    return fwd, inv


def _sample_dem(dem_sampler, lon, lat):
    if dem_sampler is None:
        return None
    try:
        val = dem_sampler(lon, lat)
        if val is not None and math.isfinite(val):
            return float(val)
    except (ValueError, TypeError, RuntimeError):
        return None
    return None


def generate_preflight_stations(segments, params, dem_sampler=None, terrain_follow=False):
    """Generate simulated camera exposure stations along planned segment passes."""
    p = params or {}
    fp = wpml.flight_params(p)
    alt_agl = fp["alt"]
    shot_sp = fp["shotSp"]

    # When a DEM is supplied in standard constant-altitude mode, fly at mean_dem + AGL
    # so hills and valleys reveal real overlap drops and GSD variation.
    const_z = alt_agl
    if dem_sampler is not None and not terrain_follow:
        zs = []
        for s in segments:
            ring = (s.get("fly") or [[]])[0]
            for pt in ring[::max(1, len(ring) // 8)]:
                z = _sample_dem(dem_sampler, pt[0], pt[1])
                if z is not None:
                    zs.append(z)
        if zs:
            const_z = (sum(zs) / len(zs)) + alt_agl

    stations = []
    seq = 1
    for seg in segments:
        mission = wpml.build_segment_waypoints(seg, p)
        wps = mission["waypoints"]
        seg_name = seg.get("name", "Segment")
        for line_idx, (s_idx, e_idx) in enumerate(mission["passes"], start=1):
            pass_pts = wps[s_idx:e_idx + 1]
            if len(pass_pts) < 2:
                continue
            fwd, inv = _local_frame(pass_pts[0][0], pass_pts[0][1])
            loc = [fwd(pt[0], pt[1]) for pt in pass_pts]
            cum = [0.0]
            for i in range(1, len(loc)):
                cum.append(cum[-1] + math.hypot(loc[i][0] - loc[i - 1][0], loc[i][1] - loc[i - 1][1]))
            total_len = cum[-1]
            if total_len < 0.1:
                continue
            n_shots = max(2, int(math.floor(total_len / shot_sp + 1e-9)) + 1)
            step = total_len / max(1, n_shots - 1) if n_shots > 1 else total_len
            for sh in range(n_shots):
                dist = min(total_len, sh * step)
                # Interpolate along polyline
                k = 0
                while k < len(cum) - 2 and cum[k + 1] < dist:
                    k += 1
                seg_len = max(1e-9, cum[k + 1] - cum[k])
                t = max(0.0, min(1.0, (dist - cum[k]) / seg_len))
                x = loc[k][0] + t * (loc[k + 1][0] - loc[k][0])
                y = loc[k][1] + t * (loc[k + 1][1] - loc[k][1])
                dx = loc[k + 1][0] - loc[k][0]
                dy = loc[k + 1][1] - loc[k][1]
                yaw_deg = (math.atan2(dx, dy) * _R2D) % 360.0
                lon, lat = inv(x, y)
                if dem_sampler is not None and terrain_follow:
                    gz = _sample_dem(dem_sampler, lon, lat)
                    z_m = (gz + alt_agl) if gz is not None else const_z
                else:
                    z_m = const_z
                stations.append({
                    "id": f"SIM-{seq:04d}",
                    "segment": seg_name,
                    "line": line_idx,
                    "shot": sh + 1,
                    "lon": lon,
                    "lat": lat,
                    "alt_agl": alt_agl,
                    "z_m": z_m,
                    "yaw_deg": yaw_deg,
                    "pitch_deg": 0.0,
                    "roll_deg": 0.0,
                })
                seq += 1
    return stations


_COL_ALIASES = {
    "id": ("image", "photo", "filename", "file", "name", "id", "station", "label"),
    "lat": ("lat", "latitude", "y_lat", "wgs84_lat"),
    "lon": ("lon", "lng", "long", "longitude", "x_lon", "wgs84_lon"),
    "easting": ("easting", "east", "x", "e", "x_m"),
    "northing": ("northing", "north", "y", "n", "y_m"),
    "alt": ("alt", "altitude", "z", "height", "elev", "elevation", "z_m", "alt_m", "agl", "ellipsoid_h"),
    "yaw": ("yaw", "kappa", "heading", "azimuth", "az", "course"),
    "pitch": ("pitch", "phi", "tilt"),
    "roll": ("roll", "omega", "bank"),
}


def _norm_col(name):
    return re.sub(r"[^a-z0-9]+", "_", str(name or "").strip().lower()).strip("_")


def parse_eo_csv(text, crs_key="wgs84-geo", default_alt=100.0, ground_z=0.0):
    """Parse a post-flight Exterior Orientation (EO) CSV/TSV into camera station dicts."""
    lines = [ln for ln in str(text or "").splitlines() if ln.strip() and not ln.lstrip().startswith("#")]
    if not lines:
        return {"stations": [], "warnings": ["EO file is empty."], "detected_columns": {}}

    sample = "\n".join(lines[:10])
    try:
        dialect = csv.Sniffer().sniff(sample, delimiters=",;\t ")
        delim = dialect.delimiter
    except csv.Error:
        delim = "\t" if "\t" in lines[0] else (";" if ";" in lines[0] else ",")

    reader = csv.reader(lines, delimiter=delim)
    rows = [r for r in reader if any(c.strip() for c in r)]
    if len(rows) < 2:
        return {"stations": [], "warnings": ["EO file needs a header row and at least one data row."], "detected_columns": {}}

    headers = [_norm_col(h) for h in rows[0]]
    col_map = {}
    for key, aliases in _COL_ALIASES.items():
        for idx, h in enumerate(headers):
            if h in aliases and key not in col_map:
                col_map[key] = idx
                break
        if key not in col_map:
            for idx, h in enumerate(headers):
                if any(h.startswith(a + "_") or h.endswith("_" + a) for a in aliases):
                    col_map[key] = idx
                    break

    has_ll = "lat" in col_map and "lon" in col_map
    has_en = "easting" in col_map and "northing" in col_map
    if not has_ll and not has_en:
        return {
            "stations": [],
            "warnings": ["Could not find Lat/Lon or Easting/Northing columns in EO header."],
            "detected_columns": col_map,
        }

    proj_crs = None
    if not has_ll or (crs_key and crs_key != "wgs84-geo" and has_en):
        proj_crs = crsmod.export_crs(crs_key or "psd93-utm40")

    def _fnum(row, k, default=None):
        idx = col_map.get(k)
        if idx is None or idx >= len(row):
            return default
        raw = row[idx].strip()
        if not raw:
            return default
        try:
            v = float(raw)
            return v if math.isfinite(v) else default
        except ValueError:
            return default

    stations = []
    warnings = []
    raw_pitches = []
    for r_idx, row in enumerate(rows[1:], start=1):
        if has_ll and (proj_crs is None or not has_en):
            lat = _fnum(row, "lat")
            lon = _fnum(row, "lon")
            if lat is None or lon is None:
                continue
        else:
            e_val = _fnum(row, "easting")
            n_val = _fnum(row, "northing")
            if e_val is None or n_val is None:
                continue
            lon, lat = proj_crs.to_wgs84(e_val, n_val)
        if not (-180.0 <= lon <= 180.0 and -90.0 <= lat <= 90.0):
            continue

        alt = _fnum(row, "alt", default_alt + ground_z)
        yaw = _fnum(row, "yaw", None)
        pitch = _fnum(row, "pitch", 0.0)
        roll = _fnum(row, "roll", 0.0)
        raw_pitches.append(pitch)
        sid = row[col_map["id"]].strip() if "id" in col_map and col_map["id"] < len(row) else f"EO-{r_idx:04d}"
        stations.append({
            "id": sid or f"EO-{r_idx:04d}",
            "segment": "EO",
            "line": 1,
            "shot": r_idx,
            "lon": float(lon),
            "lat": float(lat),
            "alt_agl": max(1.0, float(alt) - float(ground_z)),
            "z_m": float(alt),
            "yaw_deg": yaw,
            "pitch_deg": float(pitch),
            "roll_deg": float(roll),
        })

    if not stations:
        return {"stations": [], "warnings": ["No valid camera rows parsed from EO file."], "detected_columns": col_map}

    # Normalize DJI gimbal pitch (-90 = nadir) to nadir-offset (0 = nadir)
    sorted_p = sorted(raw_pitches)
    med_p = sorted_p[len(sorted_p) // 2]
    if med_p < -45.0:
        for st in stations:
            st["pitch_deg"] = st["pitch_deg"] + 90.0
    elif med_p > 45.0:
        for st in stations:
            st["pitch_deg"] = st["pitch_deg"] - 90.0

    # Fill missing yaw from flight track direction
    if any(st["yaw_deg"] is None for st in stations):
        fwd, _ = _local_frame(stations[0]["lon"], stations[0]["lat"])
        locs = [fwd(st["lon"], st["lat"]) for st in stations]
        for i, st in enumerate(stations):
            if st["yaw_deg"] is not None:
                continue
            j = i + 1 if i + 1 < len(locs) else max(0, i - 1)
            k = i if i + 1 < len(locs) else max(0, i - 1)
            m = i + 1 if i + 1 < len(locs) else i
            dx = locs[m][0] - locs[k][0]
            dy = locs[m][1] - locs[k][1]
            st["yaw_deg"] = (math.atan2(dx, dy) * _R2D) % 360.0 if (dx or dy) else 0.0

    return {"stations": stations, "warnings": warnings, "detected_columns": col_map}


def _rot_ray(vx, vy, vz, yaw_deg, pitch_deg, roll_deg):
    """Rotate a camera-frame ray (x=right, y=up/forward, z=-focal) into local ENU."""
    # Clamp tilt to avoid near-horizon blowup
    p = max(-60.0, min(60.0, float(pitch_deg or 0.0))) * _D2R
    r = max(-60.0, min(60.0, float(roll_deg or 0.0))) * _D2R
    y = float(yaw_deg or 0.0) * _D2R

    # Roll around Y (forward), Pitch around X (right)
    cr, sr = math.cos(r), math.sin(r)
    x1 = vx * cr + vz * sr
    y1 = vy
    z1 = -vx * sr + vz * cr

    cp, sp = math.cos(p), math.sin(p)
    x2 = x1
    y2 = y1 * cp - z1 * sp
    z2 = y1 * sp + z1 * cp

    # Clockwise azimuth yaw from North (+Y) towards East (+X)
    cy, sy = math.cos(y), math.sin(y)
    ex = x2 * cy + y2 * sy
    ny = -x2 * sy + y2 * cy
    uz = z2
    return ex, ny, uz


def station_footprint(station, cam, ground_z=0.0, dem_sampler=None, frame=None):
    """Project one camera station's 4 image corners onto the ground (DEM or flat Z)."""
    w = max(0.1, float(cam.get("w") or 35.9))
    h = max(0.1, float(cam.get("h") or 24.0))
    focal = max(0.1, float(cam.get("f") or 35.0))
    px = max(1.0, float(cam.get("px") or 8192.0))

    lon = float(station["lon"])
    lat = float(station["lat"])
    z_cam = float(station.get("z_m") if station.get("z_m") is not None else station.get("alt_agl", 100.0))
    gz_center = _sample_dem(dem_sampler, lon, lat)
    gz0 = gz_center if gz_center is not None else float(ground_z)
    agl = max(1.0, z_cam - gz0)
    gsd_cm = agl * w / px / focal * 100.0

    fwd, inv = frame if frame is not None else _local_frame(lon, lat)
    sx, sy = fwd(lon, lat) if frame is not None else (0.0, 0.0)
    corners_cam = [(-w * 0.5, h * 0.5), (w * 0.5, h * 0.5), (w * 0.5, -h * 0.5), (-w * 0.5, -h * 0.5)]
    ring_ll = []
    for cx, cy in corners_cam:
        rx, ry, rz = _rot_ray(cx, cy, -focal, station.get("yaw_deg", 0.0), station.get("pitch_deg", 0.0), station.get("roll_deg", 0.0))
        if rz >= -1e-3:
            rz = -1e-3
        gz = gz0
        gx, gy = 0.0, 0.0
        for _ in range(2 if dem_sampler is not None else 1):
            t = max(1.0, z_cam - gz) / (-rz)
            gx, gy = sx + rx * t, sy + ry * t
            if dem_sampler is not None:
                c_lon, c_lat = inv(gx, gy)
                gz_new = _sample_dem(dem_sampler, c_lon, c_lat)
                if gz_new is not None:
                    gz = gz_new
        ring_ll.append(inv(gx, gy))

    return {
        "id": station.get("id", ""),
        "segment": station.get("segment", ""),
        "line": int(station.get("line") or 1),
        "shot": int(station.get("shot") or 1),
        "lon": lon,
        "lat": lat,
        "z_m": z_cam,
        "agl_m": agl,
        "gsd_cm": gsd_cm,
        "yaw_deg": float(station.get("yaw_deg") or 0.0),
        "pitch_deg": float(station.get("pitch_deg") or 0.0),
        "roll_deg": float(station.get("roll_deg") or 0.0),
        "ring_ll": ring_ll,
    }


def _in_ring_xy(x, y, poly_xy):
    inside = False
    n = len(poly_xy)
    k = n - 1
    for i in range(n):
        xi, yi = poly_xy[i]
        xk, yk = poly_xy[k]
        if (yi > y) != (yk > y) and x < (xk - xi) * (y - yi) / (yk - yi + 1e-30) + xi:
            inside = not inside
        k = i
    return inside


def _in_quad(x, y, q):
    """Fast 4-edge orientation test for a convex quad."""
    pos = neg = False
    for i in range(4):
        ax, ay = q[i]
        bx, by = q[(i + 1) % 4]
        c = (bx - ax) * (y - ay) - (by - ay) * (x - ax)
        if c > 0.0:
            pos = True
        elif c < 0.0:
            neg = True
        if pos and neg:
            return False
    return True


def compute_overlap_grid(
    stations,
    cam,
    cell_m=None,
    bounds_polys=None,
    dem_sampler=None,
    ground_z=0.0,
    compute_rasters=True,
    progress=None,
    cancel_check=None,
):
    """Compute footprint polygons, overlap count raster, actual GSD raster, and coverage KPIs."""
    if not stations:
        raise ValueError("No camera stations provided for overlap calculation.")

    mean_lon = sum(float(s["lon"]) for s in stations) / len(stations)
    mean_lat = sum(float(s["lat"]) for s in stations) / len(stations)
    utm_zone = crsmod.utm_zone(mean_lon)
    epsg = (32700 if mean_lat < 0 else 32600) + utm_zone
    grid_crs = crsmod.by_epsg(epsg)
    shared_frame = _local_frame(mean_lon, mean_lat)

    w_mm = max(0.1, float(cam.get("w") or 35.9))
    focal_mm = max(0.1, float(cam.get("f") or 35.0))
    px_w = max(1.0, float(cam.get("px") or 8192.0))

    footprints = []
    fp_xy = []
    min_e = min_n = math.inf
    max_e = max_n = -math.inf

    total_st = len(stations)
    for idx, st in enumerate(stations):
        if cancel_check is not None and cancel_check():
            raise RuntimeError("Overlap analysis cancelled.")
        fp = station_footprint(st, cam, ground_z=ground_z, dem_sampler=dem_sampler, frame=shared_frame)
        footprints.append(fp)
        if compute_rasters:
            quad = [grid_crs.from_wgs84(p[0], p[1]) for p in fp["ring_ll"]]
            fp_xy.append(quad)
            for ex, ny in quad:
                if ex < min_e:
                    min_e = ex
                if ex > max_e:
                    max_e = ex
                if ny < min_n:
                    min_n = ny
                if ny > max_n:
                    max_n = ny
        if progress is not None and (idx % 25 == 0 or idx == total_st - 1):
            progress(int((95 if not compute_rasters else 35) * (idx + 1) / total_st))

    if not compute_rasters:
        gsd_vals = [fp["gsd_cm"] for fp in footprints]
        stats = {
            "stations": len(stations),
            "footprints_count": len(footprints),
            "epsg": epsg,
            "cell_m": 0.0,
            "width": 0,
            "height": 0,
            "origin_e": 0.0,
            "origin_n": 0.0,
            "mean_overlap": 0.0,
            "min_overlap": 0,
            "max_overlap": 0,
            "pct_ge_1": 0.0,
            "pct_ge_3": 0.0,
            "pct_ge_5": 0.0,
            "pct_ge_9": 0.0,
            "gsd_min_cm": min(gsd_vals) if gsd_vals else 0.0,
            "gsd_mean_cm": (sum(gsd_vals) / len(gsd_vals)) if gsd_vals else 0.0,
            "gsd_max_cm": max(gsd_vals) if gsd_vals else 0.0,
        }
        if progress is not None:
            progress(100)
        return {
            "footprints": footprints,
            "overlap_grid": [],
            "gsd_grid": [],
            "width": 0,
            "height": 0,
            "cell_m": 0.0,
            "origin_e": 0.0,
            "origin_n": 0.0,
            "epsg": epsg,
            "stats": stats,
        }

    span_e = max(10.0, max_e - min_e)
    span_n = max(10.0, max_n - min_n)
    if cell_m is None or cell_m <= 0.0:
        cell = max(2.0, min(50.0, round(max(span_e, span_n) / 160.0, 1)))
    else:
        cell = float(cell_m)
    while max(span_e / cell, span_n / cell) > 1000.0:
        cell *= 1.5

    width = max(1, int(math.ceil(span_e / cell)))
    height = max(1, int(math.ceil(span_n / cell)))
    origin_e = min_e
    origin_n = min_n + height * cell
    n_cells = width * height

    ov_grid = [0] * n_cells
    gsd_grid = [_GSD_NODATA] * n_cells

    # Pre-sample DEM at grid centres if provided, for fast terrain-aware GSD
    dem_grid = None
    if dem_sampler is not None:
        dem_grid = [None] * n_cells
        for r in range(height):
            cy = origin_n - (r + 0.5) * cell
            row_off = r * width
            for c_idx in range(width):
                cx = origin_e + (c_idx + 0.5) * cell
                lon_c, lat_c = grid_crs.to_wgs84(cx, cy)
                dem_grid[row_off + c_idx] = _sample_dem(dem_sampler, lon_c, lat_c)

    for idx, (fp, quad) in enumerate(zip(footprints, fp_xy)):
        if cancel_check is not None and cancel_check():
            raise RuntimeError("Overlap analysis cancelled.")
        qx0 = min(p[0] for p in quad)
        qx1 = max(p[0] for p in quad)
        qy0 = min(p[1] for p in quad)
        qy1 = max(p[1] for p in quad)

        c0 = max(0, int(math.floor((qx0 - origin_e) / cell)))
        c1 = min(width - 1, int(math.floor((qx1 - origin_e) / cell)))
        r0 = max(0, int(math.floor((origin_n - qy1) / cell)))
        r1 = min(height - 1, int(math.floor((origin_n - qy0) / cell)))

        z_cam = fp["z_m"]
        base_gsd = fp["gsd_cm"]
        for r in range(r0, r1 + 1):
            cy = origin_n - (r + 0.5) * cell
            row_off = r * width
            for c_idx in range(c0, c1 + 1):
                cx = origin_e + (c_idx + 0.5) * cell
                if not _in_quad(cx, cy, quad):
                    continue
                pos = row_off + c_idx
                ov_grid[pos] += 1
                if dem_grid is not None and dem_grid[pos] is not None:
                    agl_cell = max(1.0, z_cam - dem_grid[pos])
                    local_gsd = agl_cell * w_mm / px_w / focal_mm * 100.0
                else:
                    local_gsd = base_gsd
                if gsd_grid[pos] == _GSD_NODATA or local_gsd < gsd_grid[pos]:
                    gsd_grid[pos] = local_gsd
        if progress is not None and (idx % 20 == 0 or idx == total_st - 1):
            progress(35 + int(60 * (idx + 1) / total_st))

    # Compute KPI statistics (within AOI mask if bounds_polys given, else across covered cells)
    mask_polys_xy = []
    if bounds_polys:
        for rings in bounds_polys:
            if rings and len(rings[0]) >= 3:
                mask_polys_xy.append([[grid_crs.from_wgs84(p[0], p[1]) for p in r] for r in rings])

    ov_vals = []
    gsd_vals = []
    for r in range(height):
        cy = origin_n - (r + 0.5) * cell
        row_off = r * width
        for c_idx in range(width):
            pos = row_off + c_idx
            ov = ov_grid[pos]
            if mask_polys_xy:
                cx = origin_e + (c_idx + 0.5) * cell
                inside_aoi = False
                for mrings in mask_polys_xy:
                    if _in_ring_xy(cx, cy, mrings[0]) and not any(_in_ring_xy(cx, cy, h) for h in mrings[1:]):
                        inside_aoi = True
                        break
                if not inside_aoi:
                    continue
                ov_vals.append(ov)
                if gsd_grid[pos] != _GSD_NODATA:
                    gsd_vals.append(gsd_grid[pos])
            elif ov > 0:
                ov_vals.append(ov)
                if gsd_grid[pos] != _GSD_NODATA:
                    gsd_vals.append(gsd_grid[pos])

    n_eval = max(1, len(ov_vals))
    stats = {
        "stations": len(stations),
        "footprints_count": len(footprints),
        "epsg": epsg,
        "cell_m": cell,
        "width": width,
        "height": height,
        "origin_e": origin_e,
        "origin_n": origin_n,
        "mean_overlap": (sum(ov_vals) / n_eval) if ov_vals else 0.0,
        "min_overlap": min(ov_vals) if ov_vals else 0,
        "max_overlap": max(ov_vals) if ov_vals else 0,
        "pct_ge_1": 100.0 * sum(1 for v in ov_vals if v >= 1) / n_eval if ov_vals else 0.0,
        "pct_ge_3": 100.0 * sum(1 for v in ov_vals if v >= 3) / n_eval if ov_vals else 0.0,
        "pct_ge_5": 100.0 * sum(1 for v in ov_vals if v >= 5) / n_eval if ov_vals else 0.0,
        "pct_ge_9": 100.0 * sum(1 for v in ov_vals if v >= 9) / n_eval if ov_vals else 0.0,
        "gsd_min_cm": min(gsd_vals) if gsd_vals else 0.0,
        "gsd_mean_cm": (sum(gsd_vals) / len(gsd_vals)) if gsd_vals else 0.0,
        "gsd_max_cm": max(gsd_vals) if gsd_vals else 0.0,
    }
    if progress is not None:
        progress(100)

    return {
        "footprints": footprints,
        "overlap_grid": ov_grid,
        "gsd_grid": gsd_grid,
        "width": width,
        "height": height,
        "cell_m": cell,
        "origin_e": origin_e,
        "origin_n": origin_n,
        "epsg": epsg,
        "stats": stats,
    }


def _write_geotiff(path, pixel_bytes, width, height, bits_per_sample, sample_format, origin_e, origin_n, cell_m, epsg, nodata_str):
    """Write a minimal uncompressed little-endian GeoTIFF with standard GeoKeys."""
    n_tags = 14
    ifd_offset = 8
    ifd_size = 2 + n_tags * 12 + 4

    # External tag payloads placed right after IFD
    scale_bytes = struct.pack("<3d", float(cell_m), float(cell_m), 0.0)
    tie_bytes = struct.pack("<6d", 0.0, 0.0, 0.0, float(origin_e), float(origin_n), 0.0)
    geokeys = struct.pack(
        "<16H",
        1, 1, 0, 3,
        1024, 0, 1, 1,           # GTModelTypeGeoKey = ModelTypeProjected
        1025, 0, 1, 1,           # GTRasterTypeGeoKey = RasterPixelIsArea
        3072, 0, 1, int(epsg),   # ProjectedCSTypeGeoKey
    )
    nodata_bytes = nodata_str.encode("ascii") + b"\x00"

    scale_off = ifd_offset + ifd_size
    tie_off = scale_off + len(scale_bytes)
    geokey_off = tie_off + len(tie_bytes)
    nodata_off = geokey_off + len(geokeys)
    data_off = nodata_off + len(nodata_bytes)

    def _tag_inline(tid, dtype, count, val):
        if dtype == 3:  # SHORT
            return struct.pack("<HHII", tid, dtype, count, val & 0xFFFF)
        return struct.pack("<HHII", tid, dtype, count, val)

    def _tag_ptr(tid, dtype, count, offset):
        return struct.pack("<HHII", tid, dtype, count, offset)

    # Tags MUST be in strictly ascending tag-ID order
    tags = [
        _tag_inline(256, 4, 1, width),                          # ImageWidth (LONG)
        _tag_inline(257, 4, 1, height),                         # ImageLength (LONG)
        _tag_inline(258, 3, 1, bits_per_sample),                # BitsPerSample (SHORT)
        _tag_inline(259, 3, 1, 1),                              # Compression = None
        _tag_inline(262, 3, 1, 1),                              # PhotometricInterpretation = BlackIsZero
        _tag_inline(273, 4, 1, data_off),                       # StripOffsets (LONG)
        _tag_inline(277, 3, 1, 1),                              # SamplesPerPixel
        _tag_inline(278, 4, 1, height),                         # RowsPerStrip
        _tag_inline(279, 4, 1, len(pixel_bytes)),               # StripByteCounts
        _tag_inline(339, 3, 1, sample_format),                  # SampleFormat (1=uint, 3=float)
        _tag_ptr(33550, 12, 3, scale_off),                      # ModelPixelScaleTag (DOUBLE)
        _tag_ptr(33922, 12, 6, tie_off),                        # ModelTiepointTag (DOUBLE)
        _tag_ptr(34735, 3, 16, geokey_off),                     # GeoKeyDirectoryTag (SHORT)
        _tag_ptr(42113, 2, len(nodata_bytes), nodata_off),      # GDAL_NODATA (ASCII)
    ]

    header = struct.pack("<2sHI", b"II", 42, ifd_offset)
    ifd = struct.pack("<H", n_tags) + b"".join(tags) + struct.pack("<I", 0)

    with open(path, "wb") as fh:
        fh.write(header)
        fh.write(ifd)
        fh.write(scale_bytes)
        fh.write(tie_bytes)
        fh.write(geokeys)
        fh.write(nodata_bytes)
        fh.write(pixel_bytes)
    return path


def write_geotiff_uint16(path, values, width, height, origin_e, origin_n, cell_m, epsg, nodata=0):
    """Write a uint16 GeoTIFF (e.g. overlap image count)."""
    clamped = [max(0, min(65535, int(v))) for v in values]
    pixel_bytes = struct.pack(f"<{len(clamped)}H", *clamped)
    return _write_geotiff(path, pixel_bytes, width, height, 16, 1, origin_e, origin_n, cell_m, epsg, str(int(nodata)))


def write_geotiff_float32(path, values, width, height, origin_e, origin_n, cell_m, epsg, nodata=_GSD_NODATA):
    """Write a float32 GeoTIFF (e.g. actual GSD in cm/px)."""
    floats = [float(v) for v in values]
    pixel_bytes = struct.pack(f"<{len(floats)}f", *floats)
    return _write_geotiff(path, pixel_bytes, width, height, 32, 3, origin_e, origin_n, cell_m, epsg, f"{float(nodata):g}")
