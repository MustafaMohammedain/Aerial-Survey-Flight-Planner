# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Compatibility helpers for QGIS 3.22+ (Qt5) and QGIS 4.x (Qt6)."""

import os

from qgis.core import (
    Qgis,
    QgsFeatureSink,
    QgsMapLayerProxyModel,
    QgsMessageLog,
    QgsPalLayerSettings,
    QgsSymbolLayer,
    QgsVectorFileWriter,
    QgsWkbTypes,
)
from qgis.PyQt.QtCore import Qt
from qgis.PyQt.QtGui import QFont, QIcon
from qgis.PyQt.QtWidgets import QAbstractItemView, QHeaderView

try:
    from qgis.PyQt.QtGui import QAction
except ImportError:  # Qt5
    from qgis.PyQt.QtWidgets import QAction

_PLUGIN_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def plugin_icon():
    """Return the plugin QIcon (prefers SVG for crisp scaling, falls back to PNG)."""
    for fname in ("icon.svg", "icon.png"):
        path = os.path.join(_PLUGIN_DIR, fname)
        if os.path.isfile(path):
            return QIcon(path)
    return QIcon()


def _qgis_enum(group_name, member_name, legacy_owner, legacy_name):
    group = getattr(Qgis, group_name, None)
    if group is not None and hasattr(group, member_name):
        return getattr(group, member_name)
    return getattr(legacy_owner, legacy_name)


def _scoped_enum(owner, enum_name, member_name, legacy_name=None):
    enum_cls = getattr(owner, enum_name, None)
    if enum_cls is not None and hasattr(enum_cls, member_name):
        return getattr(enum_cls, member_name)
    return getattr(owner, legacy_name or member_name)


GEOM_POLYGON = _qgis_enum("GeometryType", "Polygon", QgsWkbTypes, "PolygonGeometry")
GEOM_LINE = _qgis_enum("GeometryType", "Line", QgsWkbTypes, "LineGeometry")
WKB_MULTIPOLYGON = _qgis_enum("WkbType", "MultiPolygon", QgsWkbTypes, "MultiPolygon")
WKB_POINT = _qgis_enum("WkbType", "Point", QgsWkbTypes, "Point")
WKB_LINESTRING = _qgis_enum("WkbType", "LineString", QgsWkbTypes, "LineString")

MSG_INFO = _qgis_enum("MessageLevel", "Info", Qgis, "Info")
MSG_WARNING = _qgis_enum("MessageLevel", "Warning", Qgis, "Warning")
MSG_SUCCESS = _qgis_enum("MessageLevel", "Success", Qgis, "Success")

SINK_FAST_INSERT = _scoped_enum(QgsFeatureSink, "Flag", "FastInsert")
WRITER_NO_ERROR = _scoped_enum(QgsVectorFileWriter, "WriterError", "NoError")

DOCK_LEFT = _scoped_enum(Qt, "DockWidgetArea", "LeftDockWidgetArea")
DOCK_RIGHT = _scoped_enum(Qt, "DockWidgetArea", "RightDockWidgetArea")
ALIGN_LEFT = _scoped_enum(Qt, "AlignmentFlag", "AlignLeft")
ALIGN_RIGHT = _scoped_enum(Qt, "AlignmentFlag", "AlignRight")
ALIGN_CENTER = _scoped_enum(Qt, "AlignmentFlag", "AlignCenter")
ALIGN_VCENTER = _scoped_enum(Qt, "AlignmentFlag", "AlignVCenter")
USER_ROLE = _scoped_enum(Qt, "ItemDataRole", "UserRole")
CURSOR_CROSS = _scoped_enum(Qt, "CursorShape", "CrossCursor")
KEY_ESCAPE = _scoped_enum(Qt, "Key", "Key_Escape")
LEFT_BUTTON = _scoped_enum(Qt, "MouseButton", "LeftButton")
ORIENT_HORIZONTAL = _scoped_enum(Qt, "Orientation", "Horizontal")
ORIENT_VERTICAL = _scoped_enum(Qt, "Orientation", "Vertical")
WINDOW_STAYS_ON_TOP = _scoped_enum(Qt, "WindowType", "WindowStaysOnTopHint")
FONT_DEMIBOLD = _scoped_enum(QFont, "Weight", "DemiBold")

SELECT_ROWS = _scoped_enum(QAbstractItemView, "SelectionBehavior", "SelectRows")
SINGLE_SELECTION = _scoped_enum(QAbstractItemView, "SelectionMode", "SingleSelection")
NO_EDIT_TRIGGERS = _scoped_enum(QAbstractItemView, "EditTrigger", "NoEditTriggers")
HEADER_STRETCH = _scoped_enum(QHeaderView, "ResizeMode", "Stretch")
HEADER_RESIZE_CONTENTS = _scoped_enum(QHeaderView, "ResizeMode", "ResizeToContents")

if hasattr(Qgis, "LayerFilter"):  # QGIS 3.34+ and 4.x
    LAYER_FILTER_POLY_LINE = Qgis.LayerFilter.PolygonLayer | Qgis.LayerFilter.LineLayer
    LAYER_FILTER_RASTER = Qgis.LayerFilter.RasterLayer
    if hasattr(Qgis, "LayerFilters"):  # PyQt5 ORs to int; wrap so the non-deprecated overload is used
        LAYER_FILTER_POLY_LINE = Qgis.LayerFilters(LAYER_FILTER_POLY_LINE)
        LAYER_FILTER_RASTER = Qgis.LayerFilters(LAYER_FILTER_RASTER)
else:
    LAYER_FILTER_POLY_LINE = (
        _scoped_enum(QgsMapLayerProxyModel, "Filter", "PolygonLayer")
        | _scoped_enum(QgsMapLayerProxyModel, "Filter", "LineLayer")
    )
    LAYER_FILTER_RASTER = _scoped_enum(QgsMapLayerProxyModel, "Filter", "RasterLayer")

PROP_STROKE_COLOR = _scoped_enum(
    QgsSymbolLayer, "Property", "StrokeColor", "PropertyStrokeColor"
)
PROP_STROKE_WIDTH = _scoped_enum(
    QgsSymbolLayer, "Property", "StrokeWidth", "PropertyStrokeWidth"
)
PROP_FILL_COLOR = _scoped_enum(
    QgsSymbolLayer, "Property", "FillColor", "PropertyFillColor"
)
PROP_SIZE = _scoped_enum(
    QgsSymbolLayer, "Property", "Size", "PropertySize"
)
PROP_LAYER_ENABLED = _scoped_enum(
    QgsSymbolLayer, "Property", "LayerEnabled", "PropertyLayerEnabled"
)

LABEL_PROP_SIZE = _scoped_enum(QgsPalLayerSettings, "Property", "Size")
LABEL_PROP_SHOW = _scoped_enum(QgsPalLayerSettings, "Property", "Show")

LABEL_AROUND_POINT = _qgis_enum(
    "LabelPlacement", "AroundPoint", QgsPalLayerSettings, "AroundPoint"
)
LABEL_OVER_POINT = _qgis_enum(
    "LabelPlacement", "OverPoint", QgsPalLayerSettings, "OverPoint"
)
LABEL_FREE = _qgis_enum("LabelPlacement", "Free", QgsPalLayerSettings, "Free")
LABEL_HORIZONTAL = _qgis_enum("LabelPlacement", "Horizontal", QgsPalLayerSettings, "Horizontal")


def log_message(text, level=None):
    """Write a message to the QGIS Log Messages panel (thread-safe)."""
    QgsMessageLog.logMessage(
        str(text), "Aerial Survey Flight Planner", MSG_INFO if level is None else level
    )


try:
    from qgis.core import QgsProcessingParameterDefinition

    PARAM_FLAG_ADVANCED = _scoped_enum(
        QgsProcessingParameterDefinition, "Flag", "FlagAdvanced"
    )
except (ImportError, AttributeError):  # pragma: no cover
    PARAM_FLAG_ADVANCED = None


if getattr(Qgis, "QGIS_VERSION_INT", 0) >= 33800:
    from qgis.PyQt.QtCore import QMetaType

    QVARIANT_INT = QMetaType.Type.Int
    QVARIANT_DOUBLE = QMetaType.Type.Double
    QVARIANT_STRING = QMetaType.Type.QString
else:
    try:
        from qgis.PyQt.QtCore import QVariant

        QVARIANT_INT = QVariant.Int
        QVARIANT_DOUBLE = QVariant.Double
        QVARIANT_STRING = QVariant.String
    except (ImportError, AttributeError):
        from qgis.PyQt.QtCore import QMetaType

        QVARIANT_INT = QMetaType.Type.Int
        QVARIANT_DOUBLE = QMetaType.Type.Double
        QVARIANT_STRING = QMetaType.Type.QString

try:
    from qgis.core import QgsProcessingParameterNumber

    PROC_TYPE_INT = _scoped_enum(QgsProcessingParameterNumber, "Type", "Integer")
    PROC_TYPE_DOUBLE = _scoped_enum(QgsProcessingParameterNumber, "Type", "Double")
except (ImportError, AttributeError):  # pragma: no cover
    PROC_TYPE_INT = 0
    PROC_TYPE_DOUBLE = 1

try:
    from qgis.core import QgsProcessing

    PROC_TYPE_POLYGON = _scoped_enum(QgsProcessing, "SourceType", "TypeVectorPolygon")
    PROC_TYPE_LINE = _scoped_enum(QgsProcessing, "SourceType", "TypeVectorLine")
except (ImportError, AttributeError):  # pragma: no cover
    PROC_TYPE_POLYGON = None
    PROC_TYPE_LINE = None

__all__ = [
    "QAction",
    "plugin_icon",
    "GEOM_POLYGON",
    "GEOM_LINE",
    "WKB_MULTIPOLYGON",
    "WKB_POINT",
    "WKB_LINESTRING",
    "MSG_INFO",
    "MSG_WARNING",
    "MSG_SUCCESS",
    "SINK_FAST_INSERT",
    "WRITER_NO_ERROR",
    "DOCK_LEFT",
    "DOCK_RIGHT",
    "ALIGN_LEFT",
    "ALIGN_RIGHT",
    "ALIGN_CENTER",
    "ALIGN_VCENTER",
    "USER_ROLE",
    "CURSOR_CROSS",
    "KEY_ESCAPE",
    "LEFT_BUTTON",
    "ORIENT_HORIZONTAL",
    "ORIENT_VERTICAL",
    "WINDOW_STAYS_ON_TOP",
    "FONT_DEMIBOLD",
    "SELECT_ROWS",
    "SINGLE_SELECTION",
    "NO_EDIT_TRIGGERS",
    "HEADER_STRETCH",
    "HEADER_RESIZE_CONTENTS",
    "LAYER_FILTER_POLY_LINE",
    "LAYER_FILTER_RASTER",
    "PROP_STROKE_COLOR",
    "PROP_STROKE_WIDTH",
    "PROP_FILL_COLOR",
    "PROP_SIZE",
    "PROP_LAYER_ENABLED",
    "LABEL_PROP_SIZE",
    "LABEL_PROP_SHOW",
    "LABEL_AROUND_POINT",
    "LABEL_OVER_POINT",
    "LABEL_FREE",
    "LABEL_HORIZONTAL",
    "log_message",
    "PARAM_FLAG_ADVANCED",
    "QVARIANT_INT",
    "QVARIANT_DOUBLE",
    "QVARIANT_STRING",
    "PROC_TYPE_INT",
    "PROC_TYPE_DOUBLE",
    "PROC_TYPE_POLYGON",
    "PROC_TYPE_LINE",
]
