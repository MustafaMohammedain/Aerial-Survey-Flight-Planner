# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Shared QGIS vector layer conversion, extraction, and auto-styled output builders."""

import math
import os
import tempfile

from qgis.core import (
    QgsCoordinateReferenceSystem,
    QgsCoordinateTransform,
    QgsFeature,
    QgsField,
    QgsFields,
    QgsGeometry,
    QgsPointXY,
    QgsProject,
    QgsRasterLayer,
    QgsVectorLayer,
)

from ..core import crs as crsmod, overlap as overlap_mod, writers
from ..core.colors import range_circle, segment_colors
from ..core.engine import corridor_lines, flight_lines
from .compat import (
    GEOM_LINE,
    GEOM_POLYGON,
    QVARIANT_DOUBLE,
    QVARIANT_INT,
    QVARIANT_STRING,
)
from .styling import apply_plan_style, style_gsd_raster, style_overlap_raster


def qgs_to_rings(geom, to_wgs):
    """Convert a QgsGeometry polygon/line into WGS84 nested ring coordinates."""
    g = QgsGeometry(geom)
    if to_wgs is not None and not to_wgs.isShortCircuited():
        g.transform(to_wgs)
    if g.type() == GEOM_POLYGON:
        polys = g.asMultiPolygon() if g.isMultipart() else [g.asPolygon()]
        return "polygon", [
            [[[float(p.x()), float(p.y())] for p in ring] for ring in poly]
            for poly in polys if poly
        ]
    if g.type() == GEOM_LINE:
        lines = g.asMultiPolyline() if g.isMultipart() else [g.asPolyline()]
        return "line", [[[float(p.x()), float(p.y())] for p in ln] for ln in lines if len(ln) >= 2]
    return None, []


def rings_to_qgs_poly(rings, from_wgs):
    """Convert WGS84 rings back into a target-CRS MultiPolygon QgsGeometry."""
    qrings = [[QgsPointXY(float(p[0]), float(p[1])) for p in ring] for ring in rings]
    g = QgsGeometry.fromMultiPolygonXY([qrings])
    if from_wgs is not None and not from_wgs.isShortCircuited():
        g.transform(from_wgs)
    return g


def pt_to_qgs(lon, lat, from_wgs):
    """Convert a WGS84 lon/lat pair into a target-CRS Point QgsGeometry."""
    g = QgsGeometry.fromPointXY(QgsPointXY(float(lon), float(lat)))
    if from_wgs is not None and not from_wgs.isShortCircuited():
        g.transform(from_wgs)
    return g


def line_to_qgs(line_ll, from_wgs):
    """Convert a WGS84 polyline into a target-CRS LineString QgsGeometry."""
    g = QgsGeometry.fromPolylineXY([QgsPointXY(float(p[0]), float(p[1])) for p in line_ll])
    if from_wgs is not None and not from_wgs.isShortCircuited():
        g.transform(from_wgs)
    return g


def seg_fields():
    fields = QgsFields()
    for f in (
        QgsField("name", QVARIANT_STRING),
        QgsField("kind", QVARIANT_STRING),
        QgsField("area_km2", QVARIANT_DOUBLE),
        QgsField("fly_km2", QVARIANT_DOUBLE),
        QgsField("length_m", QVARIANT_DOUBLE),
        QgsField("width_m", QVARIANT_DOUBLE),
        QgsField("cut_deg", QVARIANT_DOUBLE),
        QgsField("course_deg", QVARIANT_DOUBLE),
        QgsField("gcp", QVARIANT_INT),
        QgsField("qc", QVARIANT_INT),
        QgsField("base", QVARIANT_STRING),
        QgsField("flight_min", QVARIANT_DOUBLE),
        QgsField("lines", QVARIANT_INT),
        QgsField("photos", QVARIANT_INT),
        QgsField("checks", QVARIANT_STRING),
        QgsField("color", QVARIANT_STRING),
    ):
        fields.append(f)
    return fields


def point_fields():
    fields = QgsFields()
    for f in (
        QgsField("name", QVARIANT_STRING),
        QgsField("type", QVARIANT_STRING),
        QgsField("easting", QVARIANT_DOUBLE),
        QgsField("northing", QVARIANT_DOUBLE),
        QgsField("lat", QVARIANT_DOUBLE),
        QgsField("lon", QVARIANT_DOUBLE),
        QgsField("crs", QVARIANT_STRING),
        QgsField("segments", QVARIANT_STRING),
        QgsField("seg_count", QVARIANT_INT),
    ):
        fields.append(f)
    return fields


def base_fields():
    fields = QgsFields()
    for f in (
        QgsField("name", QVARIANT_STRING),
        QgsField("easting", QVARIANT_DOUBLE),
        QgsField("northing", QVARIANT_DOUBLE),
        QgsField("lat", QVARIANT_DOUBLE),
        QgsField("lon", QVARIANT_DOUBLE),
        QgsField("radius_m", QVARIANT_DOUBLE),
        QgsField("range_m", QVARIANT_DOUBLE),
        QgsField("crs", QVARIANT_STRING),
        QgsField("segments", QVARIANT_STRING),
    ):
        fields.append(f)
    return fields


def coverage_fields():
    fields = QgsFields()
    fields.append(QgsField("name", QVARIANT_STRING))
    fields.append(QgsField("range_m", QVARIANT_DOUBLE))
    fields.append(QgsField("segments", QVARIANT_STRING))
    return fields


def line_fields():
    fields = QgsFields()
    fields.append(QgsField("segment", QVARIANT_STRING))
    fields.append(QgsField("pass_no", QVARIANT_INT))
    return fields


def footprint_fields():
    fields = QgsFields()
    for f in (
        QgsField("id", QVARIANT_STRING),
        QgsField("segment", QVARIANT_STRING),
        QgsField("line_no", QVARIANT_INT),
        QgsField("shot_no", QVARIANT_INT),
        QgsField("agl_m", QVARIANT_DOUBLE),
        QgsField("gsd_cm", QVARIANT_DOUBLE),
        QgsField("yaw_deg", QVARIANT_DOUBLE),
        QgsField("pitch_deg", QVARIANT_DOUBLE),
    ):
        fields.append(f)
    return fields


def center_fields():
    fields = QgsFields()
    for f in (
        QgsField("id", QVARIANT_STRING),
        QgsField("segment", QVARIANT_STRING),
        QgsField("line_no", QVARIANT_INT),
        QgsField("shot_no", QVARIANT_INT),
        QgsField("lon", QVARIANT_DOUBLE),
        QgsField("lat", QVARIANT_DOUBLE),
        QgsField("z_m", QVARIANT_DOUBLE),
        QgsField("agl_m", QVARIANT_DOUBLE),
        QgsField("gsd_cm", QVARIANT_DOUBLE),
        QgsField("yaw_deg", QVARIANT_DOUBLE),
        QgsField("pitch_deg", QVARIANT_DOUBLE),
        QgsField("roll_deg", QVARIANT_DOUBLE),
    ):
        fields.append(f)
    return fields


def extract_layer_features(layer, selected_only=False, name_field="", transform_context=None):
    """Extract polygon/line features from a QgsVectorLayer as WGS84 engine inputs."""
    if not isinstance(layer, QgsVectorLayer):
        return [], QgsCoordinateReferenceSystem("EPSG:4326"), ["No valid vector layer selected."]
    src_crs = layer.crs()
    wgs_crs = QgsCoordinateReferenceSystem("EPSG:4326")
    tx_ctx = transform_context or QgsProject.instance().transformContext()
    to_wgs = QgsCoordinateTransform(src_crs, wgs_crs, tx_ctx) if src_crs.isValid() else None

    fname = (name_field or "").strip()
    fnames = [f.name() for f in layer.fields()]
    if not fname:
        for cand in ("name", "Name", "NAME", "aoi", "AOI", "title", "id"):
            if cand in fnames:
                fname = cand
                break

    qfeats = layer.selectedFeatures() if selected_only else layer.getFeatures()
    features = []
    warnings = []
    idx = 1
    for qf in qfeats:
        geom = qf.geometry()
        if geom is None or geom.isEmpty():
            continue
        try:
            gtype, parts = qgs_to_rings(geom, to_wgs)
        except Exception as exc:
            warnings.append(f"Skipped feature {qf.id()}: transform failed ({exc}).")
            continue
        if not parts:
            continue
        nm = ""
        if fname and fname in fnames:
            val = qf[fname]
            if val is not None:
                nm = str(val).strip()
        features.append({
            "id": f"f{qf.id()}",
            "index": idx,
            "name": nm or f"AOI-{idx}",
            "geom": gtype,
            "parts": parts,
            "include": True,
        })
        idx += 1
    return features, src_crs, warnings


def make_qgis_dem_sampler(raster_layer, transform_context=None):
    """Build a thread-safe callable (lon, lat) -> elevation (m) for a QGIS DEM raster layer."""
    if not isinstance(raster_layer, QgsRasterLayer) or not raster_layer.isValid():
        return None
    provider = raster_layer.dataProvider().clone()
    if provider is None or not provider.isValid():
        return None
    wgs = QgsCoordinateReferenceSystem("EPSG:4326")
    dem_crs = raster_layer.crs()
    tx_ctx = transform_context or QgsProject.instance().transformContext()
    to_dem = QgsCoordinateTransform(wgs, dem_crs, tx_ctx) if dem_crs.isValid() and dem_crs != wgs else None

    def sampler(lon, lat):
        pt = QgsPointXY(float(lon), float(lat))
        if to_dem is not None:
            pt = to_dem.transform(pt)
        val, ok = provider.sample(pt, 1)
        if not ok or val is None or not math.isfinite(val):
            return None
        return float(val)

    return sampler


def load_overlap_analysis_to_qgis(
    analysis,
    target_crs=None,
    group_name="Aerial Survey Plan",
    load_centers=True,
    load_footprints=True,
    footprint_stride=1,
    load_overlap=True,
    load_gsd=True,
    out_dir=None,
    prefix="survey",
    project=None,
):
    """Load styled projection centres, camera footprints, overlap heatmap, and GSD GeoTIFF into QGIS."""
    proj = project or QgsProject.instance()
    crs = target_crs if (target_crs is not None and target_crs.isValid()) else QgsCoordinateReferenceSystem("EPSG:4326")
    wgs_crs = QgsCoordinateReferenceSystem("EPSG:4326")
    from_wgs = QgsCoordinateTransform(wgs_crs, crs, proj.transformContext())

    root = proj.layerTreeRoot()
    grp = root.findGroup(group_name)
    if grp is None:
        grp = root.insertGroup(0, group_name)

    def _replace_in_group(layer_name):
        to_drop = []
        for child in list(grp.children()):
            lyr = child.layer() if hasattr(child, "layer") else None
            if lyr is not None and lyr.name() == layer_name:
                to_drop.append(lyr.id())
        if to_drop:
            proj.removeMapLayers(to_drop)

    loaded = {}
    fps = analysis.get("footprints") or []
    if load_centers and fps:
        _replace_in_group("Projection centres")
        cf = center_fields()
        c_feats = []
        for fp in fps:
            f = QgsFeature(cf)
            f.setGeometry(pt_to_qgs(fp["lon"], fp["lat"], from_wgs))
            f.setAttributes([
                fp["id"],
                fp["segment"],
                int(fp["line"]),
                int(fp["shot"]),
                round(fp["lon"], 9),
                round(fp["lat"], 9),
                round(fp["z_m"], 2),
                round(fp["agl_m"], 2),
                round(fp["gsd_cm"], 3),
                round(fp["yaw_deg"], 1),
                round(fp["pitch_deg"], 1),
                round(fp.get("roll_deg", 0.0), 1),
            ])
            c_feats.append(f)
        vlc = _make_memory_layer("Point", crs, "Projection centres", cf, c_feats)
        vlc.dataProvider().createSpatialIndex()
        apply_plan_style(vlc, "centers")
        proj.addMapLayer(vlc, False)
        grp.addLayer(vlc)
        loaded["centers"] = vlc

    if load_footprints and fps:
        _replace_in_group("Camera footprints")
        ff = footprint_fields()
        stride = max(1, int(footprint_stride or 1))
        feats = []
        for fp in fps[::stride]:
            f = QgsFeature(ff)
            f.setGeometry(rings_to_qgs_poly([fp["ring_ll"]], from_wgs))
            f.setAttributes([
                fp["id"],
                fp["segment"],
                int(fp["line"]),
                int(fp["shot"]),
                round(fp["agl_m"], 2),
                round(fp["gsd_cm"], 3),
                round(fp["yaw_deg"], 1),
                round(fp["pitch_deg"], 1),
            ])
            feats.append(f)
        vl = _make_memory_layer("MultiPolygon", crs, "Camera footprints", ff, feats)
        vl.dataProvider().createSpatialIndex()
        apply_plan_style(vl, "footprints")
        proj.addMapLayer(vl, False)
        grp.addLayer(vl)
        loaded["footprints"] = vl

    target_dir = out_dir if (out_dir and os.path.isdir(out_dir)) else tempfile.mkdtemp(prefix="fp-overlap-")
    safe_pre = writers.safe_name(prefix, "survey")

    if load_overlap and analysis.get("overlap_grid"):
        _replace_in_group("Overlap heatmap (images)")
        ov_path = os.path.join(target_dir, f"{safe_pre} - overlap_count.tif")
        overlap_mod.write_geotiff_uint16(
            ov_path,
            analysis["overlap_grid"],
            analysis["width"],
            analysis["height"],
            analysis["origin_e"],
            analysis["origin_n"],
            analysis["cell_m"],
            analysis["epsg"],
            nodata=0,
        )
        rl_ov = QgsRasterLayer(ov_path, "Overlap heatmap (images)")
        if rl_ov.isValid():
            style_overlap_raster(rl_ov)
            proj.addMapLayer(rl_ov, False)
            grp.addLayer(rl_ov)
            loaded["overlap"] = rl_ov

    if load_gsd and analysis.get("gsd_grid"):
        _replace_in_group("Actual GSD (cm/px)")
        gsd_path = os.path.join(target_dir, f"{safe_pre} - actual_gsd_cm.tif")
        overlap_mod.write_geotiff_float32(
            gsd_path,
            analysis["gsd_grid"],
            analysis["width"],
            analysis["height"],
            analysis["origin_e"],
            analysis["origin_n"],
            analysis["cell_m"],
            analysis["epsg"],
        )
        rl_gsd = QgsRasterLayer(gsd_path, "Actual GSD (cm/px)")
        if rl_gsd.isValid():
            st = analysis.get("stats") or {}
            style_gsd_raster(rl_gsd, st.get("gsd_min_cm", 0.5), st.get("gsd_max_cm", 5.0))
            proj.addMapLayer(rl_gsd, False)
            grp.addLayer(rl_gsd)
            loaded["gsd"] = rl_gsd

    return loaded


def _make_memory_layer(geom_str, crs, name, fields, feats):
    auth = crs.authid() if (crs is not None and crs.isValid()) else "EPSG:4326"
    vl = QgsVectorLayer(f"{geom_str}?crs={auth}", name, "memory")
    pr = vl.dataProvider()
    pr.addAttributes(list(fields))
    vl.updateFields()
    if feats:
        pr.addFeatures(feats)
        vl.updateExtents()
    return vl


def seg_attributes(s, color=None):
    est = s["est"]
    checks = "; ".join(t for lvl, t in s.get("flags") or () if lvl != "info")
    return [
        s["name"],
        s["kind"],
        round(s["area"] / 1e6, 5),
        round(s["flyArea"] / 1e6, 5),
        round(s["dims"][0], 1),
        round(s["dims"][1], 1),
        None if s.get("cutAz") is None else round(s["cutAz"], 1),
        round(est["course"], 1),
        int(s["gcp"]),
        int(s["qc"]),
        s.get("station", ""),
        round(est["minutes"], 1),
        int(est["lines"]),
        int(est["photos"]),
        checks,
        color or s.get("color") or "",
    ]


def point_attributes(p, grid_crs, seg_name_by_id):
    e_val, n_val = grid_crs.from_wgs84(p["lon"], p["lat"])
    segs = [seg_name_by_id[i] for i in p["segs"] if i in seg_name_by_id]
    return [
        p["name"],
        writers.TYPE_LABEL.get(p["kind"], p["kind"]),
        round(e_val, 3),
        round(n_val, 3),
        round(p["lat"], 9),
        round(p["lon"], 9),
        grid_crs.code,
        " ".join(segs),
        len(segs),
    ]


def base_attributes(b, grid_crs, seg_name_by_id):
    e_val, n_val = grid_crs.from_wgs84(b["lon"], b["lat"])
    return [
        b["name"],
        round(e_val, 3),
        round(n_val, 3),
        round(b["lat"], 9),
        round(b["lon"], 9),
        round(b["radius"], 1),
        round(b["range"], 1),
        grid_crs.code,
        " ".join(seg_name_by_id[i] for i in b["segs"] if i in seg_name_by_id),
    ]


def coverage_geometry(b, from_wgs):
    """Ground circle of the base's configured RTK range, in the target CRS."""
    return rings_to_qgs_poly([range_circle(b["lon"], b["lat"], float(b["range"]))], from_wgs)


def coverage_attributes(b, seg_name_by_id):
    return [
        b["name"],
        round(b["range"], 1),
        " ".join(seg_name_by_id[i] for i in b["segs"] if i in seg_name_by_id),
    ]


def load_plan_to_qgis(
    result,
    params,
    grid_key="psd93-utm40",
    target_crs=None,
    group_name="Aerial Survey Plan",
    include_cores=False,
    include_lines=True,
    project=None,
    include_coverage=True,
    apply_style=True,
):
    """Create auto-styled QGIS memory layers for a completed plan inside a Layer Tree group."""
    proj = project or QgsProject.instance()
    segs = result.get("segments") or []
    pts = result.get("points") or []
    bases = result.get("bases") or []
    if not segs:
        return {}

    crs = target_crs if (target_crs is not None and target_crs.isValid()) else QgsCoordinateReferenceSystem("EPSG:4326")
    wgs_crs = QgsCoordinateReferenceSystem("EPSG:4326")
    from_wgs = QgsCoordinateTransform(wgs_crs, crs, proj.transformContext())

    first_pt = segs[0]["fly"][0][0]
    grid_crs = crsmod.export_crs(grid_key or "psd93-utm40", first_pt[0], first_pt[1])
    seg_name_by_id = {s["id"]: s["name"] for s in segs}
    colors = segment_colors(segs)
    corridor_w = float((params or {}).get("corridorWidth") or 100.0)

    sf = seg_fields()
    pf = point_fields()
    bf = base_fields()
    cf = coverage_fields()
    lf = line_fields()

    block_feats = []
    core_feats = []
    line_feats = []
    for s, color in zip(segs, colors):
        attrs = seg_attributes(s, color)
        fb = QgsFeature(sf)
        fb.setGeometry(rings_to_qgs_poly(s["fly"], from_wgs))
        fb.setAttributes(attrs)
        block_feats.append(fb)

        if include_cores and s.get("core"):
            fc = QgsFeature(sf)
            fc.setGeometry(rings_to_qgs_poly(s["core"], from_wgs))
            fc.setAttributes(attrs)
            core_feats.append(fc)

        if include_lines:
            fl_list = (
                corridor_lines(s["line"], corridor_w, params)
                if s["kind"] == "corridor" and s.get("line")
                else flight_lines(s["fly"], params)
            )
            for li, line_ll in enumerate(fl_list, 1):
                fl = QgsFeature(lf)
                fl.setGeometry(line_to_qgs(line_ll, from_wgs))
                fl.setAttributes([s["name"], li])
                line_feats.append(fl)

    pt_feats = []
    for p in pts:
        fp = QgsFeature(pf)
        fp.setGeometry(pt_to_qgs(p["lon"], p["lat"], from_wgs))
        fp.setAttributes(point_attributes(p, grid_crs, seg_name_by_id))
        pt_feats.append(fp)

    base_feats = []
    cov_feats = []
    for b in bases:
        f_b = QgsFeature(bf)
        f_b.setGeometry(pt_to_qgs(b["lon"], b["lat"], from_wgs))
        f_b.setAttributes(base_attributes(b, grid_crs, seg_name_by_id))
        base_feats.append(f_b)
        if include_coverage and b.get("range"):
            f_c = QgsFeature(cf)
            f_c.setGeometry(coverage_geometry(b, from_wgs))
            f_c.setAttributes(coverage_attributes(b, seg_name_by_id))
            cov_feats.append(f_c)

    layers = {}
    if bases:
        layers["bases"] = _make_memory_layer("Point", crs, "D-RTK base stations", bf, base_feats)
    layers["points"] = _make_memory_layer("Point", crs, "Control points (GCP & QC)", pf, pt_feats)
    if include_lines and line_feats:
        layers["lines"] = _make_memory_layer("LineString", crs, "Preview flight lines", lf, line_feats)
    layers["blocks"] = _make_memory_layer("MultiPolygon", crs, "Flight blocks (with overlap)", sf, block_feats)
    if include_cores and core_feats:
        layers["cores"] = _make_memory_layer("MultiPolygon", crs, "Core segment cuts (no overlap)", sf, core_feats)
    if cov_feats:
        layers["coverage"] = _make_memory_layer("MultiPolygon", crs, "D-RTK coverage (range)", cf, cov_feats)

    if apply_style:
        for role, vl in layers.items():
            apply_plan_style(vl, role)

    root = proj.layerTreeRoot()
    old_grp = root.findGroup(group_name)
    if old_grp is not None:
        # Drop the previous plan's layers from the project too — removing only the
        # tree group would leave orphaned (invisible) memory layers behind.
        old_ids = [
            lid for lid in old_grp.findLayerIds()
            if proj.mapLayer(lid) is not None and proj.mapLayer(lid).providerType() == "memory"
        ]
        root.removeChildNode(old_grp)
        if old_ids:
            proj.removeMapLayers(old_ids)
    grp = root.insertGroup(0, group_name)

    hidden = ("lines", "coverage")
    for key in ("bases", "points", "lines", "blocks", "cores", "coverage"):
        vl = layers.get(key)
        if vl is None:
            continue
        proj.addMapLayer(vl, False)
        node = grp.addLayer(vl)
        if key in hidden and node is not None:
            node.setItemVisibilityChecked(False)

    return layers
