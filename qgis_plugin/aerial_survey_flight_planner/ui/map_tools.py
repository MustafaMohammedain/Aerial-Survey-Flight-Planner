# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Interactive QGIS map tools for placing manual GCP / QC points on canvas."""

from qgis.core import QgsCoordinateReferenceSystem, QgsCoordinateTransform, QgsProject
from qgis.gui import QgsMapToolEmitPoint
from qgis.PyQt.QtCore import pyqtSignal

from .compat import CURSOR_CROSS, KEY_ESCAPE, LEFT_BUTTON


class PointPickMapTool(QgsMapToolEmitPoint):
    """Map tool that emits WGS84 (lon, lat, kind) when clicking on the QGIS map canvas."""

    pointPicked = pyqtSignal(float, float, str)
    cancelled = pyqtSignal()

    def __init__(self, canvas, kind="gcp"):
        super().__init__(canvas)
        self.kind = kind
        self.setCursor(CURSOR_CROSS)

    def set_kind(self, kind):
        self.kind = kind

    def canvasReleaseEvent(self, event):
        if event.button() != LEFT_BUTTON:
            return
        pt = self.toMapCoordinates(event.pos())
        canvas = self.canvas()
        map_crs = canvas.mapSettings().destinationCrs()
        wgs = QgsCoordinateReferenceSystem("EPSG:4326")
        if map_crs.isValid() and map_crs != wgs:
            tx = QgsCoordinateTransform(map_crs, wgs, QgsProject.instance().transformContext())
            pt = tx.transform(pt)
        self.pointPicked.emit(float(pt.x()), float(pt.y()), self.kind)

    def keyPressEvent(self, event):
        if event.key() == KEY_ESCAPE:
            self.cancelled.emit()
        else:
            super().keyPressEvent(event)
