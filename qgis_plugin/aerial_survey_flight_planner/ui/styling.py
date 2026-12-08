# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Built-in QGIS symbology, labels, and Processing post-processors for plan layers.

Colours match the standalone Web UI (``flightplanner/web/app.js``) and the DJI /
controller KML icons: GCP red triangles, QC cyan targets, D-RTK amber squares and
adjacency-coloured flight blocks.
"""

import collections
import contextlib

from qgis.core import (
    QgsFillSymbol,
    QgsLineSymbol,
    QgsMapLayer,
    QgsMarkerSymbol,
    QgsPalLayerSettings,
    QgsProcessingLayerPostProcessorInterface,
    QgsProperty,
    QgsRuleBasedRenderer,
    QgsSimpleLineSymbolLayer,
    QgsSimpleMarkerSymbolLayer,
    QgsSingleSymbolRenderer,
    QgsTextBufferSettings,
    QgsTextFormat,
    QgsVectorLayer,
    QgsVectorLayerSimpleLabeling,
)
from qgis.PyQt.QtGui import QColor

from ..core.colors import PALETTE, POINT_COLORS
from .compat import (
    GEOM_LINE,
    GEOM_POLYGON,
    LABEL_AROUND_POINT,
    LABEL_HORIZONTAL,
    PROP_FILL_COLOR,
    PROP_LAYER_ENABLED,
    PROP_STROKE_COLOR,
    log_message,
)

GCP_COLOR = POINT_COLORS["gcp"]
QC_COLOR = POINT_COLORS["qc"]
BASE_COLOR = POINT_COLORS["base"]
WARN_COLOR = "#f04747"
INK = "#1e293b"

BLOCK_FILL_ALPHA = 46  # of 255 (~18 %) — readable over imagery without hiding it


def _field_names(layer):
    return {f.name() for f in layer.fields()}


# ----------------------------------------------------------------------------
# Labels
# ----------------------------------------------------------------------------
def _apply_labels(layer, expression, color_hex=INK, size_pt=8.5, is_point=False, is_expression=False):
    if not isinstance(layer, QgsVectorLayer):
        return
    pal = QgsPalLayerSettings()
    pal.fieldName = expression
    pal.isExpression = bool(is_expression)
    if is_point:
        pal.placement = LABEL_AROUND_POINT
        pal.dist = 1.4
    else:
        # Horizontal = best free spot inside the polygon, so labels dodge GCP/QC markers
        pal.placement = LABEL_HORIZONTAL
        pal.centroidInside = True

    fmt = QgsTextFormat()
    fmt.setSize(size_pt)
    fmt.setColor(QColor(color_hex))

    buf = QgsTextBufferSettings()
    buf.setEnabled(True)
    buf.setSize(0.9)
    buf.setColor(QColor("#ffffff"))
    fmt.setBuffer(buf)

    pal.setFormat(fmt)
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
    """Adjacency-coloured outlines + light fill, red dashed halo on blocks with checks, rich labels."""
    if not isinstance(layer, QgsVectorLayer):
        return
    color_expr = _block_color_expression(layer)
    sym = QgsFillSymbol.createSimple({
        "color": "79,179,154,46",
        "outline_color": PALETTE[0],
        "outline_width": "0.6",
        "outline_width_unit": "MM",
    })
    fill = sym.symbolLayer(0)
    if fill is not None:
        fill.setDataDefinedProperty(PROP_STROKE_COLOR, QgsProperty.fromExpression(color_expr))
        fill.setDataDefinedProperty(
            PROP_FILL_COLOR,
            QgsProperty.fromExpression(f"set_color_part({color_expr}, 'alpha', {BLOCK_FILL_ALPHA})"),
        )

    if "checks" in _field_names(layer):
        warn = QgsSimpleLineSymbolLayer.create({
            "line_color": WARN_COLOR,
            "line_width": "0.5",
            "line_width_unit": "MM",
            "line_style": "dash",
            "offset": "-0.6",
            "offset_unit": "MM",
        })
        warn.setDataDefinedProperty(
            PROP_LAYER_ENABLED, QgsProperty.fromExpression("length(coalesce(\"checks\", '')) > 0")
        )
        sym.appendSymbolLayer(warn)

    layer.setRenderer(QgsSingleSymbolRenderer(sym))

    names = _field_names(layer)
    parts = ["\"name\""]
    if "area_km2" in names:
        parts.append("format_number(\"area_km2\", 2) || ' km²'")
    if "flight_min" in names:
        parts.append("format_number(\"flight_min\", 0) || ' min'")
    expr = " || '\\n' || ".join(parts)
    if "checks" in names:
        expr = f"if(length(coalesce(\"checks\", '')) > 0, '⚠ ', '') || {expr}"
    _apply_labels(layer, expr, color_hex="#0f172a", size_pt=8.5, is_expression=True)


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
        "outline_width": "0.4",
        "outline_width_unit": "MM",
        "size": "3.6",
        "size_unit": "MM",
    })
    if shared:
        ring = QgsSimpleMarkerSymbolLayer.create({
            "name": "circle",
            "color": "0,0,0,0",
            "outline_color": GCP_COLOR,
            "outline_width": "0.45",
            "outline_width_unit": "MM",
            "size": "6.0",
            "size_unit": "MM",
        })
        sym.insertSymbolLayer(0, ring)
    return sym


def _qc_symbol():
    sym = QgsMarkerSymbol.createSimple({
        "name": "circle",
        "color": QC_COLOR,
        "outline_color": "#ffffff",
        "outline_width": "0.4",
        "outline_width_unit": "MM",
        "size": "3.4",
        "size_unit": "MM",
    })
    cross = QgsSimpleMarkerSymbolLayer.create({
        "name": "cross",
        "color": "#ffffff",
        "outline_color": "#ffffff",
        "outline_width": "0.3",
        "outline_width_unit": "MM",
        "size": "2.0",
        "size_unit": "MM",
    })
    sym.appendSymbolLayer(cross)
    return sym


def _other_point_symbol():
    return QgsMarkerSymbol.createSimple({
        "name": "circle",
        "color": "#94a3b8",
        "outline_color": "#ffffff",
        "outline_width": "0.3",
        "outline_width_unit": "MM",
        "size": "2.4",
        "size_unit": "MM",
    })


def _rule(symbol, label, expression=None, is_else=False):
    r = QgsRuleBasedRenderer.Rule(symbol, 0, 0, expression or "", label)
    if is_else:
        r.setIsElse(True)
    return r


def style_points_layer(layer):
    """Rule-based GCP / shared GCP / QC symbology matching the Web UI and controller KML."""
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
    _apply_labels(layer, "name", color_hex=INK, size_pt=8.0, is_point=True)


def style_bases_layer(layer):
    """Amber squares (as in the controller KML) for D-RTK base stations."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsMarkerSymbol.createSimple({
        "name": "square",
        "color": BASE_COLOR,
        "outline_color": "#1f2937",
        "outline_width": "0.45",
        "outline_width_unit": "MM",
        "size": "4.0",
        "size_unit": "MM",
    })
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    _apply_labels(layer, "name", color_hex="#111827", size_pt=8.5, is_point=True)


# ----------------------------------------------------------------------------
# Line layers
# ----------------------------------------------------------------------------
def style_lines_layer(layer):
    """Thin dashed violet preview flight lines."""
    if not isinstance(layer, QgsVectorLayer):
        return
    sym = QgsLineSymbol.createSimple({
        "line_color": "#7c3aed",
        "line_width": "0.3",
        "line_width_unit": "MM",
        "line_style": "dash",
    })
    layer.setRenderer(QgsSingleSymbolRenderer(sym))
    layer.setLabelsEnabled(False)
    layer.setOpacity(0.65)


STYLE_BY_ROLE = {
    "blocks": style_blocks_layer,
    "cores": style_cores_layer,
    "points": style_points_layer,
    "bases": style_bases_layer,
    "coverage": style_coverage_layer,
    "lines": style_lines_layer,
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
        return None
    if gtype == GEOM_LINE:
        return "lines" if {"segment", "pass_no"} <= names else None
    if "type" in names and "easting" in names:
        return "points"
    if "range_m" in names and "radius_m" in names:
        return "bases"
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
