# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""QGIS Processing algorithm for Aerial Survey Flight Planner."""

import math
import traceback

from qgis.core import (
    QgsCoordinateReferenceSystem,
    QgsCoordinateTransform,
    QgsFeature,
    QgsProcessingAlgorithm,
    QgsProcessingException,
    QgsProcessingParameterBoolean,
    QgsProcessingParameterEnum,
    QgsProcessingParameterFeatureSink,
    QgsProcessingParameterFeatureSource,
    QgsProcessingParameterField,
    QgsProcessingParameterFolderDestination,
    QgsProcessingParameterNumber,
    QgsProcessingParameterString,
)

from ..core import crs as crsmod, writers
from ..core.engine import CAMERAS, CancelledError, corridor_lines, flight_lines, plan
from ..ui.compat import (
    MSG_WARNING,
    PARAM_FLAG_ADVANCED,
    PROC_TYPE_DOUBLE,
    PROC_TYPE_INT,
    PROC_TYPE_LINE,
    PROC_TYPE_POLYGON,
    SINK_FAST_INSERT,
    WKB_LINESTRING,
    WKB_MULTIPOLYGON,
    WKB_POINT,
    log_message,
    plugin_icon,
)
from ..core.colors import segment_colors
from ..ui.layer_io import (
    base_attributes,
    base_fields,
    coverage_attributes,
    coverage_fields,
    coverage_geometry,
    line_fields,
    line_to_qgs,
    point_attributes,
    point_fields,
    pt_to_qgs,
    qgs_to_rings,
    rings_to_qgs_poly,
    seg_attributes,
    seg_fields,
)
from ..ui.styling import PlanLayerPostProcessor

_MODE_KEYS = ("target", "min", "max")
_MODE_LABELS = (
    "Target (closest equal-area count)",
    "Minimum (every block >= segment size)",
    "Maximum (every block <= segment size)",
)

_CAMERA_KEYS = ("p1_35", "p1_24", "p1_50", "m3e", "m4e", "p4r")
_CAMERA_LABELS = tuple(CAMERAS[k]["label"] for k in _CAMERA_KEYS)

_APART_MODE_KEYS = ("auto", "fixed")
_APART_MODE_LABELS = (
    "Auto (scales dynamically from segment size & GCP count)",
    "Fixed (minimum metres between GCPs below)",
)

_GRID_CRS_KEYS = ("psd93-utm40", "ongd17-utm40", "psd93-utm39", "ongd17-utm39", "wgs84-utm")
_GRID_CRS_LABELS = (
    "PSD93 / UTM zone 40N (EPSG:3440)",
    "ONGD17 / UTM zone 40N (EPSG:9296)",
    "PSD93 / UTM zone 39N (EPSG:3439)",
    "ONGD17 / UTM zone 39N (EPSG:9295)",
    "WGS 84 / UTM (auto-detected zone)",
)


class PlanSurveyMissionAlgorithm(QgsProcessingAlgorithm):
    """Plan UAV survey flight blocks, GCPs, QC check points, D-RTK bases & DJI Pilot 2 KMLs."""

    INPUT = "INPUT"
    NAME_FIELD = "NAME_FIELD"
    SEGMENT_AREA_KM2 = "SEGMENT_AREA_KM2"
    SIZE_RULE = "SIZE_RULE"
    OVERLAP_M = "OVERLAP_M"
    GCPS_PER_SEG = "GCPS_PER_SEG"
    QCS_PER_SEG = "QCS_PER_SEG"
    SHARED_GCPS = "SHARED_GCPS"
    PLACE_BASES = "PLACE_BASES"
    CAMERA = "CAMERA"
    ALTITUDE_M = "ALTITUDE_M"

    MAX_LEN_M = "MAX_LEN_M"
    AUTO_ANGLE = "AUTO_ANGLE"
    FIXED_ANGLE_DEG = "FIXED_ANGLE_DEG"
    BEND_ZONES = "BEND_ZONES"
    ALIGN_CUTS = "ALIGN_CUTS"
    OFFCUT_PCT = "OFFCUT_PCT"
    REGULARIZE = "REGULARIZE"
    REG_TOL_M = "REG_TOL_M"
    SHARED_PER_EDGE = "SHARED_PER_EDGE"
    CENTER_GCP = "CENTER_GCP"
    GCP_DENSITY = "GCP_DENSITY"
    QC_RATIO = "QC_RATIO"
    QC_DENSITY = "QC_DENSITY"
    GCP_APART_MODE = "GCP_APART_MODE"
    GCP_APART_M = "GCP_APART_M"
    INSET_M = "INSET_M"
    BASE_RANGE_KM = "BASE_RANGE_KM"
    CORRIDOR_WIDTH_M = "CORRIDOR_WIDTH_M"
    CORRIDOR_GCP_SPACING_M = "CORRIDOR_GCP_SPACING_M"
    CORRIDOR_BEND_DEG = "CORRIDOR_BEND_DEG"
    FRONT_OVERLAP_PCT = "FRONT_OVERLAP_PCT"
    SIDE_OVERLAP_PCT = "SIDE_OVERLAP_PCT"
    MAX_SPEED_MS = "MAX_SPEED_MS"
    TURN_S = "TURN_S"
    OVERHEAD_MIN = "OVERHEAD_MIN"
    GRID_CRS = "GRID_CRS"
    EXPORT_FOLDER = "EXPORT_FOLDER"
    EXPORT_NAME = "EXPORT_NAME"
    EXPORT_WPML = "EXPORT_WPML"
    APPLY_STYLE = "APPLY_STYLE"

    OUTPUT_BLOCKS = "OUTPUT_BLOCKS"
    OUTPUT_POINTS = "OUTPUT_POINTS"
    OUTPUT_BASES = "OUTPUT_BASES"
    OUTPUT_CORES = "OUTPUT_CORES"
    OUTPUT_LINES = "OUTPUT_LINES"
    OUTPUT_COVERAGE = "OUTPUT_COVERAGE"

    def createInstance(self):
        return PlanSurveyMissionAlgorithm()

    def name(self):
        return "plan_survey_mission"

    def displayName(self):
        return "Plan Survey Mission (Blocks, GCPs, QC & D-RTK)"

    def group(self):
        return ""

    def groupId(self):
        return ""

    def icon(self):
        ic = plugin_icon()
        return ic if not ic.isNull() else super().icon()

    def shortHelpString(self):
        return (
            "<p><b>Interactive workspace:</b> For live tables, map picking, DJI WPML .kmz export, "
            "and Overlap/GSD checks, click the <b>Aerial Survey Flight Planner</b> icon on the "
            "Plugins toolbar (or <i>Vector → Aerial Survey Flight Planner</i>). This Processing "
            "tool is tailored for Batch Processing and Model Designer.</p>"
            "<p>Partitions UAV survey areas (polygons) or corridors (lines) into compact, "
            "flyable segments, automatically places perimeter-framing <b>GCPs</b>, interior "
            "<b>QC check points</b>, and <b>D-RTK base stations</b>, estimates flight time, "
            "and optionally writes DJI Pilot 2 <code>StandardKML</code> and WPML <code>.kmz</code> files.</p>"
            "<ul>"
            "<li><b>Shape-dependent central GCP:</b> On 4+ GCP compact blocks, anchors one "
            "GCP near the middle to prevent vertical doming while skipping narrow elongated shapes.</li>"
            "<li><b>Shared &amp; junction GCPs:</b> Places GCPs inside inter-block overlaps and "
            "4-way aligned corners to minimize field survey effort.</li>"
            "<li><b>Works in any CRS:</b> Input features are transformed to WGS 84 internally and "
            "results are emitted in the input layer's CRS, with grid Easting/Northing in PSD93, ONGD17, or WGS 84 UTM.</li>"
            "</ul>"
        )

    def _add_advanced(self, param):
        if PARAM_FLAG_ADVANCED is not None:
            param.setFlags(param.flags() | PARAM_FLAG_ADVANCED)
        self.addParameter(param)

    def initAlgorithm(self, config=None):
        types = [t for t in (PROC_TYPE_POLYGON, PROC_TYPE_LINE) if t is not None]
        self.addParameter(
            QgsProcessingParameterFeatureSource(
                self.INPUT, "Input AOI (polygons or route lines)", types
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.SEGMENT_AREA_KM2, "Segment size (km²)", PROC_TYPE_DOUBLE,
                defaultValue=0.8, minValue=0.01, maxValue=500.0,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.OVERLAP_M, "Overlap between segments (m)", PROC_TYPE_DOUBLE,
                defaultValue=20.0, minValue=0.0, maxValue=500.0,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.GCPS_PER_SEG, "GCPs per segment", PROC_TYPE_INT,
                defaultValue=3, minValue=0, maxValue=50,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.QCS_PER_SEG, "QC points per segment", PROC_TYPE_INT,
                defaultValue=1, minValue=0, maxValue=50,
            )
        )
        self.addParameter(
            QgsProcessingParameterEnum(
                self.CAMERA, "Camera preset", options=list(_CAMERA_LABELS), defaultValue=0,
            )
        )
        self.addParameter(
            QgsProcessingParameterNumber(
                self.ALTITUDE_M, "Flight altitude (m AGL)", PROC_TYPE_DOUBLE,
                defaultValue=100.0, minValue=10.0, maxValue=1500.0,
            )
        )

        # --- Advanced parameters ---
        self._add_advanced(QgsProcessingParameterField(
            self.NAME_FIELD,
            "AOI name field (optional)",
            parentLayerParameterName=self.INPUT,
            optional=True,
        ))
        self._add_advanced(QgsProcessingParameterEnum(
            self.SIZE_RULE, "Segment sizing rule", options=list(_MODE_LABELS), defaultValue=0,
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.SHARED_GCPS, "Share GCPs between neighbouring segments", defaultValue=True,
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.PLACE_BASES, "Place D-RTK base stations", defaultValue=True,
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.MAX_LEN_M, "Longest side of a segment (m)", PROC_TYPE_DOUBLE, defaultValue=2000.0, minValue=50.0, maxValue=50000.0
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.AUTO_ANGLE, "Auto-optimal cut direction", defaultValue=True
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.FIXED_ANGLE_DEG, "Fixed cut azimuth (deg, used when auto is off)", PROC_TYPE_DOUBLE, defaultValue=0.0, minValue=0.0, maxValue=180.0
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.BEND_ZONES, "Decompose bent shapes into orientation zones", defaultValue=True
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.ALIGN_CUTS, "Line up cuts across strips (4-way junctions)", defaultValue=True
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.OFFCUT_PCT, "Join offcuts smaller than (% of size)", PROC_TYPE_DOUBLE, defaultValue=30.0, minValue=0.0, maxValue=99.0
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.REGULARIZE, "Regularise jagged outlines outwards (experimental)", defaultValue=False
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.REG_TOL_M, "Outline regularisation max move-out (m)", PROC_TYPE_DOUBLE, defaultValue=100.0, minValue=5.0, maxValue=1000.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.SHARED_PER_EDGE, "Shared GCPs per common edge", PROC_TYPE_INT, defaultValue=2, minValue=0, maxValue=9
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.CENTER_GCP, "Anchor GCP in centre (compact blocks with 4+ GCPs)", defaultValue=True
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.GCP_DENSITY, "Minimum GCP density floor (per km², 0 = off)", PROC_TYPE_DOUBLE, defaultValue=0.0, minValue=0.0, maxValue=100.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.QC_RATIO, "One QC point per N GCPs (0 = off)", PROC_TYPE_INT, defaultValue=5, minValue=0, maxValue=50
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.QC_DENSITY, "Minimum QC density floor (per km², 0 = off)", PROC_TYPE_DOUBLE, defaultValue=0.0, minValue=0.0, maxValue=100.0
        ))
        self._add_advanced(QgsProcessingParameterEnum(
            self.GCP_APART_MODE, "Minimum GCP spacing mode", options=list(_APART_MODE_LABELS), defaultValue=0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.GCP_APART_M, "Fixed minimum distance between GCPs (m, 0 = off)", PROC_TYPE_DOUBLE, defaultValue=500.0, minValue=0.0, maxValue=5000.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.INSET_M, "Distance from AOI edge (m)", PROC_TYPE_DOUBLE, defaultValue=60.0, minValue=0.0, maxValue=1000.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.BASE_RANGE_KM, "D-RTK base range (km)", PROC_TYPE_DOUBLE, defaultValue=2.0, minValue=0.1, maxValue=50.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.CORRIDOR_WIDTH_M, "Route corridor width (m)", PROC_TYPE_DOUBLE, defaultValue=100.0, minValue=1.0, maxValue=5000.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.CORRIDOR_GCP_SPACING_M, "Route zig-zag GCP spacing (m)", PROC_TYPE_DOUBLE, defaultValue=400.0, minValue=20.0, maxValue=10000.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.CORRIDOR_BEND_DEG, "Extra route GCP at bends over (deg)", PROC_TYPE_DOUBLE, defaultValue=25.0, minValue=1.0, maxValue=180.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.FRONT_OVERLAP_PCT, "Front overlap (%)", PROC_TYPE_DOUBLE, defaultValue=80.0, minValue=0.0, maxValue=95.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.SIDE_OVERLAP_PCT, "Side overlap (%)", PROC_TYPE_DOUBLE, defaultValue=70.0, minValue=0.0, maxValue=95.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.MAX_SPEED_MS, "Max flight speed (m/s)", PROC_TYPE_DOUBLE, defaultValue=15.0, minValue=1.0, maxValue=30.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.TURN_S, "Turn time at line end (s)", PROC_TYPE_DOUBLE, defaultValue=6.0, minValue=0.0, maxValue=60.0
        ))
        self._add_advanced(QgsProcessingParameterNumber(
            self.OVERHEAD_MIN, "Take-off, climb & landing overhead (min)", PROC_TYPE_DOUBLE, defaultValue=2.5, minValue=0.0, maxValue=30.0
        ))
        self._add_advanced(QgsProcessingParameterEnum(
            self.GRID_CRS, "Controller grid Easting/Northing CRS", options=list(_GRID_CRS_LABELS), defaultValue=0
        ))
        export_param = QgsProcessingParameterFolderDestination(
            self.EXPORT_FOLDER, "Export folder for DJI Pilot 2 StandardKML & controller CSV/KML (optional)",
            defaultValue=None, optional=True,
        )
        # Optional destinations are created in a temp folder by default; only export when asked.
        export_param.setCreateByDefault(False)
        self._add_advanced(export_param)
        self._add_advanced(QgsProcessingParameterString(
            self.EXPORT_NAME, "Export file prefix (when export folder is set)",
            defaultValue="flight_plan", optional=True,
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.EXPORT_WPML,
            "Also write DJI WPML .kmz waypoint missions (when export folder is set)",
            defaultValue=True,
        ))
        self._add_advanced(QgsProcessingParameterBoolean(
            self.APPLY_STYLE,
            "Apply built-in styling & labels to output layers (saved into GeoPackage outputs)",
            defaultValue=True,
        ))

        # --- Output layers ---
        self.addParameter(QgsProcessingParameterFeatureSink(self.OUTPUT_BLOCKS, "Flight blocks (with overlap)"))
        self.addParameter(QgsProcessingParameterFeatureSink(self.OUTPUT_POINTS, "Control points (GCP & QC)"))
        self.addParameter(QgsProcessingParameterFeatureSink(self.OUTPUT_BASES, "D-RTK base stations", optional=True))
        self.addParameter(QgsProcessingParameterFeatureSink(self.OUTPUT_CORES, "Core segment cuts (no overlap)", optional=True))
        self.addParameter(QgsProcessingParameterFeatureSink(self.OUTPUT_LINES, "Preview flight lines", optional=True))
        coverage_param = QgsProcessingParameterFeatureSink(
            self.OUTPUT_COVERAGE, "D-RTK coverage (range circles)", optional=True
        )
        coverage_param.setCreateByDefault(False)
        self.addParameter(coverage_param)

    def processAlgorithm(self, parameters, context, feedback):
        source = self.parameterAsSource(parameters, self.INPUT, context)
        if source is None:
            raise QgsProcessingException(self.invalidSourceError(parameters, self.INPUT))

        src_crs = source.sourceCrs()
        wgs_crs = QgsCoordinateReferenceSystem("EPSG:4326")
        to_wgs = QgsCoordinateTransform(src_crs, wgs_crs, context.transformContext()) if src_crs.isValid() else None
        from_wgs = QgsCoordinateTransform(wgs_crs, src_crs, context.transformContext()) if src_crs.isValid() else None

        name_field = self.parameterAsString(parameters, self.NAME_FIELD, context).strip()
        field_names = [f.name() for f in source.fields()]
        if not name_field:
            for cand in ("name", "Name", "NAME", "aoi", "AOI", "title", "id"):
                if cand in field_names:
                    name_field = cand
                    break

        features = []
        idx = 1
        for qfeat in source.getFeatures():
            if feedback.isCanceled():
                raise QgsProcessingException("Planning cancelled by user.")
            geom = qfeat.geometry()
            if geom is None or geom.isEmpty():
                continue
            try:
                gtype, parts = qgs_to_rings(geom, to_wgs)
            except Exception as exc:
                feedback.pushWarning(f"Skipped feature {qfeat.id()}: transform failed ({exc}).")
                continue
            if not parts:
                continue
            nm = ""
            if name_field:
                val = qfeat[name_field]
                if val is not None:
                    nm = str(val).strip()
            features.append({
                "id": f"f{qfeat.id()}",
                "index": idx,
                "name": nm or f"AOI-{idx}",
                "geom": gtype,
                "parts": parts,
                "include": True,
            })
            idx += 1

        if not features:
            raise QgsProcessingException("No valid polygon or route features found in input layer.")

        size_idx = self.parameterAsEnum(parameters, self.SIZE_RULE, context)
        cam_idx = self.parameterAsEnum(parameters, self.CAMERA, context)
        ap_idx = self.parameterAsEnum(parameters, self.GCP_APART_MODE, context)
        grid_idx = self.parameterAsEnum(parameters, self.GRID_CRS, context)
        grid_key = _GRID_CRS_KEYS[grid_idx] if 0 <= grid_idx < len(_GRID_CRS_KEYS) else "psd93-utm40"

        params = {
            "area": self.parameterAsDouble(parameters, self.SEGMENT_AREA_KM2, context),
            "mode": _MODE_KEYS[size_idx] if 0 <= size_idx < len(_MODE_KEYS) else "target",
            "overlap": self.parameterAsDouble(parameters, self.OVERLAP_M, context),
            "minGcp": self.parameterAsInt(parameters, self.GCPS_PER_SEG, context),
            "minQc": self.parameterAsInt(parameters, self.QCS_PER_SEG, context),
            "shared": self.parameterAsBool(parameters, self.SHARED_GCPS, context),
            "bases": self.parameterAsBool(parameters, self.PLACE_BASES, context),
            "camera": _CAMERA_KEYS[cam_idx] if 0 <= cam_idx < len(_CAMERA_KEYS) else "p1_35",
            "alt": self.parameterAsDouble(parameters, self.ALTITUDE_M, context),
            "maxLen": self.parameterAsDouble(parameters, self.MAX_LEN_M, context),
            "angleMode": "auto" if self.parameterAsBool(parameters, self.AUTO_ANGLE, context) else "fixed",
            "angle": self.parameterAsDouble(parameters, self.FIXED_ANGLE_DEG, context),
            "zones": self.parameterAsBool(parameters, self.BEND_ZONES, context),
            "align": self.parameterAsBool(parameters, self.ALIGN_CUTS, context),
            "offcut": self.parameterAsDouble(parameters, self.OFFCUT_PCT, context),
            "regular": self.parameterAsBool(parameters, self.REGULARIZE, context),
            "regTol": self.parameterAsDouble(parameters, self.REG_TOL_M, context),
            "sharedPerEdge": self.parameterAsInt(parameters, self.SHARED_PER_EDGE, context),
            "centerGcp": self.parameterAsBool(parameters, self.CENTER_GCP, context),
            "density": self.parameterAsDouble(parameters, self.GCP_DENSITY, context),
            "qcRatio": self.parameterAsInt(parameters, self.QC_RATIO, context),
            "qcDensity": self.parameterAsDouble(parameters, self.QC_DENSITY, context),
            "gcpApartMode": _APART_MODE_KEYS[ap_idx] if 0 <= ap_idx < len(_APART_MODE_KEYS) else "auto",
            "gcpApart": self.parameterAsDouble(parameters, self.GCP_APART_M, context),
            "inset": self.parameterAsDouble(parameters, self.INSET_M, context),
            "baseRange": self.parameterAsDouble(parameters, self.BASE_RANGE_KM, context),
            "corridorWidth": self.parameterAsDouble(parameters, self.CORRIDOR_WIDTH_M, context),
            "gcpSpacing": self.parameterAsDouble(parameters, self.CORRIDOR_GCP_SPACING_M, context),
            "bend": self.parameterAsDouble(parameters, self.CORRIDOR_BEND_DEG, context),
            "front": self.parameterAsDouble(parameters, self.FRONT_OVERLAP_PCT, context),
            "side": self.parameterAsDouble(parameters, self.SIDE_OVERLAP_PCT, context),
            "speed": self.parameterAsDouble(parameters, self.MAX_SPEED_MS, context),
            "turn": self.parameterAsDouble(parameters, self.TURN_S, context),
            "overhead": self.parameterAsDouble(parameters, self.OVERHEAD_MIN, context),
        }

        def on_progress(done, total):
            if total > 0:
                feedback.setProgress(int(80 * done / total))

        try:
            result = plan(features, params, progress=on_progress, cancel_check=feedback.isCanceled)
        except CancelledError:
            raise QgsProcessingException("Planning cancelled by user.")
        except Exception as exc:
            log_message(traceback.format_exc(), MSG_WARNING)
            raise QgsProcessingException(str(exc))

        for w in result.get("warnings") or ():
            feedback.pushWarning(w)

        segs = result["segments"]
        pts = result["points"]
        bases = result["bases"]
        if not segs:
            raise QgsProcessingException("Planning produced zero segments.")

        # --- Fields ---
        sf = seg_fields()
        pf = point_fields()
        bf = base_fields()
        lf = line_fields()

        blocks_sink, blocks_id = self.parameterAsSink(
            parameters, self.OUTPUT_BLOCKS, context, sf, WKB_MULTIPOLYGON, src_crs
        )
        pts_sink, pts_id = self.parameterAsSink(
            parameters, self.OUTPUT_POINTS, context, pf, WKB_POINT, src_crs
        )
        bases_sink, bases_id = self.parameterAsSink(
            parameters, self.OUTPUT_BASES, context, bf, WKB_POINT, src_crs
        )
        cores_sink, cores_id = self.parameterAsSink(
            parameters, self.OUTPUT_CORES, context, sf, WKB_MULTIPOLYGON, src_crs
        )
        lines_sink, lines_id = self.parameterAsSink(
            parameters, self.OUTPUT_LINES, context, lf, WKB_LINESTRING, src_crs
        )
        coverage_sink, coverage_id = self.parameterAsSink(
            parameters, self.OUTPUT_COVERAGE, context, coverage_fields(), WKB_MULTIPOLYGON, src_crs
        )

        seg_name_by_id = {s["id"]: s["name"] for s in segs}
        first_pt = segs[0]["fly"][0][0]
        grid_crs = crsmod.export_crs(grid_key, first_pt[0], first_pt[1])

        for s, color in zip(segs, segment_colors(segs)):
            attrs = seg_attributes(s, color)
            if blocks_sink is not None:
                f = QgsFeature(sf)
                f.setGeometry(rings_to_qgs_poly(s["fly"], from_wgs))
                f.setAttributes(attrs)
                blocks_sink.addFeature(f, SINK_FAST_INSERT)
            if cores_sink is not None:
                fc = QgsFeature(sf)
                fc.setGeometry(rings_to_qgs_poly(s["core"], from_wgs))
                fc.setAttributes(attrs)
                cores_sink.addFeature(fc, SINK_FAST_INSERT)
            if lines_sink is not None:
                fl_list = (
                    corridor_lines(s["line"], params["corridorWidth"], params)
                    if s["kind"] == "corridor" and s.get("line")
                    else flight_lines(s["fly"], params)
                )
                for li, line_ll in enumerate(fl_list, 1):
                    fl = QgsFeature(lf)
                    fl.setGeometry(line_to_qgs(line_ll, from_wgs))
                    fl.setAttributes([s["name"], li])
                    lines_sink.addFeature(fl, SINK_FAST_INSERT)

        if pts_sink is not None:
            for p in pts:
                f = QgsFeature(pf)
                f.setGeometry(pt_to_qgs(p["lon"], p["lat"], from_wgs))
                f.setAttributes(point_attributes(p, grid_crs, seg_name_by_id))
                pts_sink.addFeature(f, SINK_FAST_INSERT)

        if bases_sink is not None:
            for b in bases:
                f = QgsFeature(bf)
                f.setGeometry(pt_to_qgs(b["lon"], b["lat"], from_wgs))
                f.setAttributes(base_attributes(b, grid_crs, seg_name_by_id))
                bases_sink.addFeature(f, SINK_FAST_INSERT)

        if coverage_sink is not None:
            cf = coverage_fields()
            for b in bases:
                f = QgsFeature(cf)
                f.setGeometry(coverage_geometry(b, from_wgs))
                f.setAttributes(coverage_attributes(b, seg_name_by_id))
                coverage_sink.addFeature(f, SINK_FAST_INSERT)

        if self.parameterAsBool(parameters, self.APPLY_STYLE, context):
            for layer_id, role in (
                (blocks_id, "blocks"),
                (pts_id, "points"),
                (bases_id, "bases"),
                (cores_id, "cores"),
                (lines_id, "lines"),
                (coverage_id, "coverage"),
            ):
                if layer_id and context.willLoadLayerOnCompletion(layer_id):
                    context.layerToLoadOnCompletionDetails(layer_id).setPostProcessor(
                        PlanLayerPostProcessor.create(role)
                    )

        export_folder = (self.parameterAsString(parameters, self.EXPORT_FOLDER, context) or "").strip()
        if export_folder and not math.isnan(params["area"]):
            export_name = (self.parameterAsString(parameters, self.EXPORT_NAME, context) or "").strip() or "flight_plan"
            try:
                ex = writers.export_plan({
                    "folder": export_folder,
                    "name": export_name,
                    "crs": grid_key,
                    "csvLayout": "standard",
                    "outputs": {
                        "wpmlKmz": self.parameterAsBool(parameters, self.EXPORT_WPML, context),
                        "segments": True,
                        "pointsCsv": True,
                        "pointsKml": True,
                        "summary": True,
                        "settings": False,
                    },
                    "params": params,
                    "segments": segs,
                    "points": pts,
                    "bases": bases,
                }, overwrite=True)
                feedback.pushInfo(f"Exported {len(ex['written'])} file(s) to {ex['folder']}.")
            except writers.ExportError as exc:
                raise QgsProcessingException(f"Export failed: {exc}")

        st = result["stats"]
        feedback.pushInfo(
            f"Planned {st['segments']} segment(s) ({st['area'] / 1e6:.3f} km² core, "
            f"{st['flyArea'] / 1e6:.3f} km² flown), {st['gcp']} GCP ({st['sharedGcp']} shared), "
            f"{st['qc']} QC, {st['bases']} D-RTK base(s), {st['minutes']:.0f} min flight, "
            f"GSD {st['gsd']:.2f} cm."
        )
        feedback.setProgress(100)
        return {
            self.OUTPUT_BLOCKS: blocks_id,
            self.OUTPUT_POINTS: pts_id,
            self.OUTPUT_BASES: bases_id,
            self.OUTPUT_CORES: cores_id,
            self.OUTPUT_LINES: lines_id,
            self.OUTPUT_COVERAGE: coverage_id,
        }
