# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Built-in QGIS symbology, labels, and Processing post-processors for plan layers.

Colours match the desktop app and the DJI / controller KML icons:
GCP red triangles, QC cyan targets, D-RTK amber squares and adjacency-coloured flight blocks.
"""

import collections
import contextlib

from qgis.core import (
    QgsColorRampShader,
    QgsFillSymbol,
    QgsLineSymbol,
    QgsMapLayer,
    QgsMarkerSymbol,
    QgsPalLayerSettings,
    QgsProcessingLayerPostProcessorInterface,
    QgsProperty,
    QgsRasterLayer,
    QgsRasterShader,
    QgsRuleBasedRenderer,
    QgsSimpleLineSymbolLayer,
    QgsSimpleMarkerSymbolLayer,
    QgsSingleBandPseudoColorRenderer,
    QgsSingleSymbolRenderer,
    QgsTextBufferSettings,
    QgsTextFormat,
    QgsVectorLayer,
    QgsVectorLayerSimpleLabeling,
)
from qgis.PyQt.QtGui import QColor, QFont

from ..core.colors import PALETTE, POINT_COLORS
from .compat import (
    FONT_DEMIBOLD,
    GEOM_LINE,
    GEOM_POLYGON,
    LABEL_AROUND_POINT,
    LABEL_HORIZONTAL,
    LABEL_PROP_SHOW,
    LABEL_PROP_SIZE,
    PROP_FILL_COLOR,
    PROP_LAYER_ENABLED,
    PROP_SIZE,
    PROP_STROKE_COLOR,
    PROP_STROKE_WIDTH,
    log_message,
)

GCP_COLOR = POINT_COLORS["gcp"]
QC_COLOR = POINT_COLORS["qc"]
BASE_COLOR = POINT_COLORS["base"]
WARN_COLOR = "#f04747"
INK = "#1e293b"

BLOCK_FILL_ALPHA = 32  # of 255 (~12.5 %) — airy over imagery without hiding it


def _field_names(layer):
    return {f.name() for f in layer.fields()}


# ----------------------------------------------------------------------------
# Labels
# ----------------------------------------------------------------------------
def _apply_labels(
    layer,
    expression,
    color_hex=INK,
    size_pt=8.0,
    is_point=False,
    is_expression=False,
    priority=5,
    max_scale=0,
    dist_mm=1.1,
    buf_mm=0.7,
    buf_opacity=0.88,
    bold=False,
    dd_size_expr=None,
    dd_show_expr=None,
    fit_in_polygon=False,
):
    if not isinstance(layer, QgsVectorLayer):
        return
    pal = QgsPalLayerSettings()
    pal.fieldName = expression
    pal.isExpression = bool(is_expression)
    pal.priority = int(priority)
    if max_scale and max_scale > 0:
        pal.scaleVisibility = True
        pal.maximumScale = float(max_scale)
    if is_point:
        pal.placement = LABEL_AROUND_POINT
        pal.dist = float(dist_mm)
    else:
        # Horizontal = best free spot inside the polygon, so labels dodge GCP/QC markers
        pal.placement = LABEL_HORIZONTAL
        pal.centroidInside = True
        if fit_in_polygon:
            with contextlib.suppress(AttributeError):
                pal.fitInPolygonOnly = True

    fmt = QgsTextFormat()
    if bold:
        font = QFont()
        font.setWeight(FONT_DEMIBOLD)
        fmt.setFont(font)
    fmt.setSize(size_pt)
    fmt.setColor(QColor(color_hex))

    buf = QgsTextBufferSettings()
    buf.setEnabled(True)
    buf.setSize(float(buf_mm))
    buf.setColor(QColor("#ffffff"))
    with contextlib.suppress(AttributeError):
        buf.setOpacity(float(buf_opacity))
    fmt.setBuffer(buf)

    pal.setFormat(fmt)
    if dd_size_expr or dd_show_expr:
        props = pal.dataDefinedProperties()
        if dd_size_expr:
            props.setProperty(LABEL_PROP_SIZE, QgsProperty.fromExpression(dd_size_expr))
        if dd_show_expr:
            props.setProperty(LABEL_PROP_SHOW, QgsProperty.fromExpression(dd_show_expr))
        pal.setDataDefinedProperties(props)

    layer.setLabeling(QgsVectorLayerSimpleLabeling(pal))
    layer.setLabelsEnabled(True)


# ----------------------------------------------------------------------------
# Polygon layers
# ----------------------------------------------------------------------------
def _block_color_expression(layer):
    """Prefer the per-feature ``color`` attribute; fall back to cycling the palette by feature id."""
    palette = "array(" + ",".join(f"'{c}'" for c in PALETTE) + ")"
    fallback = f"array_get({palette}, abs(coalesce($id, 0)) % {len(PALETTE)})"
    if "color" in _field_names(layer):
        return f"coalesce(\"color\", {fallback})"
    return fallback


def style_blocks_layer(layer):
    """Adjacency-coloured outlines + airy fill, red dashed halo on blocks with checks, scale-aware labels."""
    if not isinstance(layer, QgsVectorLayer):
        return
    color_expr = _block_color_expression(layer)
    sym = QgsFillSymbol.createSimple({
        "color": f"79,179,154,{BLOCK_FILL_ALPHA}",
        "outline_color": PALETTE[0],
        "outline_width": "0.48",
        "outline_width_unit": "MM",
    })
    fill = sym.symbolLayer(0)
    if fill is not None:
        fill.setDataDefinedProperty(PROP_STROKE_COLOR, QgsProperty.fromExpression(color_expr))
        fill.setDataDefinedProperty(
            PROP_STROKE_WIDTH,
            QgsProperty.fromExpression(
                "CASE WHEN @map_scale > 50000 THEN 0.38 WHEN @map_scale > 20000 THEN 0.50 ELSE 0.65 END"
            ),
        )
        fill.setDataDefinedProperty(
            PROP_FILL_COLOR,
            QgsProperty.fromExpression(f"set_color_part({color_expr}, 'alpha', {BLOCK_FILL_ALPHA})"),
        )

    names = _field_names(layer)
    if "checks" in names:
        warn = QgsSimpleLineSymbolLayer.create({
            "line_color": WARN_COLOR,
            "line_width": "0.38",
            "line_width_unit": "MM",
            "line_style": "dash",
            "offset": "-0.45",
            "offset_unit": "MM",
        })
        warn.setDataDefinedProperty(
            PROP_LAYER_ENABLED, QgsProperty.fromExpression("length(coalesce(\"checks\", '')) > 0")
        )
        sym.appendSymbolLayer(warn)

    layer.setRenderer(QgsSingleSymbolRenderer(sym))

    warn_pfx = "if(length(coalesce(\"checks\", '')) > 0, '⚠ ', '')" if "checks" in names else "''"
    short_lbl = f"{warn_pfx} || \"name\""
    detail_parts = []
    if "area_km2" in names:
        detail_parts.append("format_number(\"area_km2\", 2) || ' km²'")
    if "flight_min" in names:
        detail_parts.append("format_number(\"flight_min\", 0) || ' min'")
    if detail_parts:
        detail_expr = " || ' · ' || ".join(detail_parts)
        full_lbl = f"{short_lbl} || '\\n' || {detail_expr}"
        expr = f"if(@map_scale > 25000, {short_lbl}, {full_lbl})"
    else:
        expr = short_lbl

    dd_show = (
        "coalesce(sqrt(\"area_km2\" * 1000000.0) / max(@map_scale, 1) * 1000.0, 20.0) >= 6.5"
        if "area_km2" in names
        else None
    )
    _apply_labels(
        layer,
        expr,
        color_hex="#0f172a",
        size_pt=8.0,
        is_expression=True,
        priority=8,
        buf_mm=0.75,
        bold=True,
        dd_size_expr="CASE WHEN @map_scale > 80000 THEN 6.5 WHEN @map_scale > 35000 THEN 7.5 ELSE 8.5 END",
        dd_show_expr=dd_show,
        fit_in_polygon=True,
    )


def style_cores_layer(layer):
    """Dashed slate outline with no fill for core (no-overlap) cuts."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsFillSymbol.createSimple({
        "color": "0,0,0,0",
        "outline_color": "#64748b",
        "outline_width": "0.35",
        "outline_width_unit": "MM",
        "outline_style": "dash",
    })
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    layer.setLabelsEnabled(False)


def style_coverage_layer(layer):
    """Translucent amber discs showing each D-RTK base's configured radio range."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsFillSymbol.createSimple({
        "color": "245,184,46,14",
        "outline_color": BASE_COLOR,
        "outline_width": "0.45",
        "outline_width_unit": "MM",
        "outline_style": "dash",
    })
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    layer.setLabelsEnabled(False)


# ----------------------------------------------------------------------------
# Point layers
# ----------------------------------------------------------------------------
def _gcp_symbol(shared=False):
    sym = QgsMarkerSymbol.createSimple({
        "name": "triangle",
        "color": GCP_COLOR,
        "outline_color": "#ffffff",
        "outline_width": "0.30",
        "outline_width_unit": "MM",
        "size": "2.4",
        "size_unit": "MM",
    })
    tri = sym.symbolLayer(0)
    if tri is not None:
        tri.setDataDefinedProperty(
            PROP_SIZE,
            QgsProperty.fromExpression(
                "CASE WHEN @map_scale > 80000 THEN 1.5 WHEN @map_scale > 40000 THEN 1.9 "
                "WHEN @map_scale > 15000 THEN 2.5 ELSE 3.2 END"
            ),
        )
        tri.setDataDefinedProperty(
            PROP_STROKE_WIDTH,
            QgsProperty.fromExpression("CASE WHEN @map_scale > 40000 THEN 0.22 ELSE 0.35 END"),
        )
    if shared:
        ring = QgsSimpleMarkerSymbolLayer.create({
            "name": "circle",
            "color": "0,0,0,0",
            "outline_color": GCP_COLOR,
            "outline_width": "0.30",
            "outline_width_unit": "MM",
            "size": "3.8",
            "size_unit": "MM",
        })
        ring.setDataDefinedProperty(
            PROP_SIZE,
            QgsProperty.fromExpression(
                "CASE WHEN @map_scale > 80000 THEN 2.3 WHEN @map_scale > 40000 THEN 2.9 "
                "WHEN @map_scale > 15000 THEN 3.8 ELSE 4.8 END"
            ),
        )
        ring.setDataDefinedProperty(
            PROP_STROKE_WIDTH,
            QgsProperty.fromExpression("CASE WHEN @map_scale > 40000 THEN 0.25 ELSE 0.35 END"),
        )
        sym.insertSymbolLayer(0, ring)
    return sym


def _qc_symbol():
    sym = QgsMarkerSymbol.createSimple({
        "name": "circle",
        "color": QC_COLOR,
        "outline_color": "#ffffff",
        "outline_width": "0.28",
        "outline_width_unit": "MM",
        "size": "2.2",
        "size_unit": "MM",
    })
    circle = sym.symbolLayer(0)
    if circle is not None:
        circle.setDataDefinedProperty(
            PROP_SIZE,
            QgsProperty.fromExpression(
                "CASE WHEN @map_scale > 80000 THEN 1.4 WHEN @map_scale > 40000 THEN 1.8 "
                "WHEN @map_scale > 15000 THEN 2.3 ELSE 2.9 END"
            ),
        )
    cross = QgsSimpleMarkerSymbolLayer.create({
        "name": "cross",
        "color": "#ffffff",
        "outline_color": "#ffffff",
        "outline_width": "0.24",
        "outline_width_unit": "MM",
        "size": "1.2",
        "size_unit": "MM",
    })
    cross.setDataDefinedProperty(
        PROP_SIZE,
        QgsProperty.fromExpression(
            "CASE WHEN @map_scale > 80000 THEN 0.7 WHEN @map_scale > 40000 THEN 0.95 "
            "WHEN @map_scale > 15000 THEN 1.3 ELSE 1.7 END"
        ),
    )
    sym.appendSymbolLayer(cross)
    return sym


def _other_point_symbol():
    return QgsMarkerSymbol.createSimple({
        "name": "circle",
        "color": "#94a3b8",
        "outline_color": "#ffffff",
        "outline_width": "0.25",
        "outline_width_unit": "MM",
        "size": "2.0",
        "size_unit": "MM",
    })


def _rule(symbol, label, expression=None, is_else=False):
    r = QgsRuleBasedRenderer.Rule(symbol, 0, 0, expression or "", label)
    if is_else:
        r.setIsElse(True)
    return r


def style_points_layer(layer):
    """Rule-based GCP / shared GCP / QC symbology with scale-gated labels."""
    if not isinstance(layer, QgsVectorLayer):
        return
    names = _field_names(layer)
    root = QgsRuleBasedRenderer.Rule(None)
    if "seg_count" in names:
        root.appendChild(_rule(
            _gcp_symbol(shared=True), "GCP — shared by segments",
            "\"type\" = 'GCP' AND coalesce(\"seg_count\", 1) > 1",
        ))
        root.appendChild(_rule(
            _gcp_symbol(), "GCP", "\"type\" = 'GCP' AND coalesce(\"seg_count\", 1) <= 1",
        ))
    else:
        root.appendChild(_rule(_gcp_symbol(), "GCP", "\"type\" = 'GCP'"))
    root.appendChild(_rule(_qc_symbol(), "QC check point", "\"type\" = 'QC'"))
    root.appendChild(_rule(_other_point_symbol(), "Other", is_else=True))
    layer.setRenderer(QgsRuleBasedRenderer(root))
    _apply_labels(
        layer,
        "name",
        color_hex="#334155",
        size_pt=7.2,
        is_point=True,
        priority=3,
        max_scale=20000,
        dist_mm=1.0,
        buf_mm=0.65,
    )


def style_bases_layer(layer):
    """Amber squares (as in the controller KML) for D-RTK base stations."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsMarkerSymbol.createSimple({
        "name": "square",
        "color": BASE_COLOR,
        "outline_color": "#1f2937",
        "outline_width": "0.35",
        "outline_width_unit": "MM",
        "size": "3.2",
        "size_unit": "MM",
    })
    sq = sym.symbolLayer(0)
    if sq is not None:
        sq.setDataDefinedProperty(
            PROP_SIZE,
            QgsProperty.fromExpression(
                "CASE WHEN @map_scale > 80000 THEN 2.4 WHEN @map_scale > 40000 THEN 2.8 "
                "WHEN @map_scale > 15000 THEN 3.3 ELSE 4.0 END"
            ),
        )
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    _apply_labels(
        layer,
        "name",
        color_hex="#111827",
        size_pt=7.8,
        is_point=True,
        priority=7,
        max_scale=150000,
        dist_mm=1.4,
        buf_mm=0.75,
        bold=True,
    )


# ----------------------------------------------------------------------------
# Line layers
# ----------------------------------------------------------------------------
def style_lines_layer(layer):
    """Thin dashed violet preview flight lines."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsLineSymbol.createSimple({
        "line_color": "#7c3aed",
        "line_width": "0.24",
        "line_width_unit": "MM",
        "line_style": "dash",
    })
    ln = sym.symbolLayer(0)
    if ln is not None:
        ln.setDataDefinedProperty(
            PROP_STROKE_WIDTH,
            QgsProperty.fromExpression("CASE WHEN @map_scale > 60000 THEN 0.18 ELSE 0.26 END"),
        )
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    layer.setLabelsEnabled(False)
    layer.setOpacity(0.45)


def style_footprints_layer(layer):
    """Lightweight outline-only camera footprint polygons for fast rendering."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsFillSymbol.createSimple({
        "color": "0,0,0,0",
        "outline_color": "#2563eb",
        "outline_width": "0.18",
        "outline_width_unit": "MM",
    })
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    layer.setLabelsEnabled(False)
    layer.setOpacity(0.55)


def style_centers_layer(layer):
    """Crisp violet circles for camera projection centres."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsMarkerSymbol.createSimple({
        "name": "circle",
        "color": "#8b5cf6",
        "outline_color": "#ffffff",
        "outline_width": "0.25",
        "outline_width_unit": "MM",
        "size": "1.8",
        "size_unit": "MM",
    })
    dot = sym.symbolLayer(0)
    if dot is not None:
        dot.setDataDefinedProperty(
            PROP_SIZE,
            QgsProperty.fromExpression(
                "CASE WHEN @map_scale > 25000 THEN 1.1 WHEN @map_scale > 10000 THEN 1.6 ELSE 2.2 END"
            ),
        )
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    layer.setLabelsEnabled(False)


def style_overlap_raster(raster_layer):
    """Colorize overlap count GeoTIFF: 1-2 red, 3-4 amber, 5-8 green, 9+ teal."""
    if not isinstance(raster_layer, QgsRasterLayer) or not raster_layer.isValid():
        return
    shader = QgsRasterShader()
    ramp = QgsColorRampShader()
    ramp_type = getattr(QgsColorRampShader, "Type", QgsColorRampShader).Interpolated
    ramp.setColorRampType(ramp_type)
    items = [
        QgsColorRampShader.ColorRampItem(1.0, QColor("#dc2626"), "1 image (gap)"),
        QgsColorRampShader.ColorRampItem(2.0, QColor("#f97316"), "2 images (low)"),
        QgsColorRampShader.ColorRampItem(3.0, QColor("#f59e0b"), "3 images"),
        QgsColorRampShader.ColorRampItem(5.0, QColor("#22c55e"), "5 images (good)"),
        QgsColorRampShader.ColorRampItem(9.0, QColor("#0d9488"), "9+ images (high)"),
    ]
    ramp.setColorRampItemList(items)
    shader.setRasterShaderFunction(ramp)
    renderer = QgsSingleBandPseudoColorRenderer(raster_layer.dataProvider(), 1, shader)
    raster_layer.setRenderer(renderer)
    raster_layer.setOpacity(0.72)
    raster_layer.triggerRepaint()


def style_gsd_raster(raster_layer, gsd_min=0.5, gsd_max=5.0):
    """Colorize actual GSD (cm/px) GeoTIFF from crisp blue/green to coarse red."""
    if not isinstance(raster_layer, QgsRasterLayer) or not raster_layer.isValid():
        return
    lo = float(gsd_min)
    hi = float(gsd_max) if float(gsd_max) > lo + 1e-4 else lo + 1.0
    mid1 = lo + 0.33 * (hi - lo)
    mid2 = lo + 0.67 * (hi - lo)
    shader = QgsRasterShader()
    ramp = QgsColorRampShader()
    ramp_type = getattr(QgsColorRampShader, "Type", QgsColorRampShader).Interpolated
    ramp.setColorRampType(ramp_type)
    ramp.setColorRampItemList([
        QgsColorRampShader.ColorRampItem(lo, QColor("#2563eb"), f"{lo:.2f} cm/px"),
        QgsColorRampShader.ColorRampItem(mid1, QColor("#22c55e"), f"{mid1:.2f} cm/px"),
        QgsColorRampShader.ColorRampItem(mid2, QColor("#f59e0b"), f"{mid2:.2f} cm/px"),
        QgsColorRampShader.ColorRampItem(hi, QColor("#dc2626"), f"{hi:.2f} cm/px"),
    ])
    shader.setRasterShaderFunction(ramp)
    renderer = QgsSingleBandPseudoColorRenderer(raster_layer.dataProvider(), 1, shader)
    raster_layer.setRenderer(renderer)
    raster_layer.setOpacity(0.72)
    raster_layer.triggerRepaint()


STYLE_BY_ROLE = {
    "blocks": style_blocks_layer,
    "cores": style_cores_layer,
    "points": style_points_layer,
    "bases": style_bases_layer,
    "coverage": style_coverage_layer,
    "lines": style_lines_layer,
    "footprints": style_footprints_layer,
    "centers": style_centers_layer,
}
_STYLE_BY_ROLE = STYLE_BY_ROLE  # backwards-compatible alias


def detect_role(layer):
    """Guess which plan output a layer is from its fields/geometry (for restyling saved outputs)."""
    if not isinstance(layer, QgsVectorLayer):
        return None
    names = _field_names(layer)
    gtype = layer.geometryType()
    if gtype == GEOM_POLYGON:
        if "fly_km2" in names and "area_km2" in names:
            return "cores" if "core" in layer.name().lower() else "blocks"
        if "range_m" in names:
            return "coverage"
        if "gsd_cm" in names and "agl_m" in names:
            return "footprints"
        return None
    if gtype == GEOM_LINE:
        return "lines" if {"segment", "pass_no"} <= names else None
    if "type" in names and "easting" in names:
        return "points"
    if "range_m" in names and "radius_m" in names:
        return "bases"
    if "gsd_cm" in names and "agl_m" in names:
        return "centers"
    return None


def apply_plan_style(layer, role=None):
    """Style a plan layer by role (auto-detected when omitted). Returns the role used or None."""
    role = role or detect_role(layer)
    fn = STYLE_BY_ROLE.get(role)
    if fn is None or not isinstance(layer, QgsVectorLayer):
        return None
    fn(layer)
    layer.triggerRepaint()
    return role


def persist_default_style(layer):
    """Save the current style as the layer's default (inside a GeoPackage, or a .qml sidecar).

    Lets saved outputs reopen styled in any later QGIS session. Memory/temporary
    layers are skipped. Returns True when QGIS reports success.
    """
    if not isinstance(layer, QgsVectorLayer) or layer.providerType() != "ogr":
        return False
    try:
        all_cats = getattr(QgsMapLayer, "AllStyleCategories", None)
        if all_cats is None:  # QGIS 4 scoped enum
            all_cats = QgsMapLayer.StyleCategory.AllStyleCategories
        res = layer.saveDefaultStyle(all_cats)
    except TypeError:  # QGIS < 3.26: no categories argument
        res = layer.saveDefaultStyle()
    except Exception as exc:
        log_message(f"Could not save default style for '{layer.name()}': {exc}")
        return False
    ok = res[1] if isinstance(res, tuple) and len(res) > 1 else bool(res)
    if not ok:
        msg = res[0] if isinstance(res, tuple) and res else res
        log_message(f"Could not save default style for '{layer.name()}': {msg}")
    return bool(ok)


# ----------------------------------------------------------------------------
# Processing post-processor
# ----------------------------------------------------------------------------
# QGIS runs Processing algorithms on a temporary clone and deletes it before the
# post-processors run. If the only Python reference to a post-processor lives on
# that clone, the Python half is garbage-collected and QGIS silently calls the
# no-op base class instead — the layers then load with random default symbols.
# Keeping strong module-level references prevents that.
_LIVE_POST_PROCESSORS = collections.deque(maxlen=128)


class PlanLayerPostProcessor(QgsProcessingLayerPostProcessorInterface):
    """Applies built-in symbology & labels when Processing loads a plan output layer."""

    def __init__(self, role, persist=True):
        super().__init__()
        self.role = role
        self.persist = persist

    @classmethod
    def create(cls, role, persist=True):
        """Create a post-processor whose Python object survives until QGIS calls it."""
        pp = cls(role, persist)
        _LIVE_POST_PROCESSORS.append(pp)
        return pp

    def postProcessLayer(self, layer, context, feedback):
        if not isinstance(layer, QgsVectorLayer):
            return
        if apply_plan_style(layer, self.role) is None:
            return
        if self.persist:
            with contextlib.suppress(RuntimeError):
                persist_default_style(layer)
