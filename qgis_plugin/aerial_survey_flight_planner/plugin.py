# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Main QGIS plugin class registering the Flight Planner workspace dialog and Processing provider."""

import contextlib

import processing
from qgis.core import QgsApplication, QgsSettings

from .core import APP_NAME, PROVIDER_ID
from .processing.provider import AerialSurveyFlightPlannerProvider
from .ui.compat import MSG_INFO, MSG_SUCCESS, QAction, plugin_icon
from .ui.styling import apply_plan_style


class AerialSurveyFlightPlannerPlugin:
    """QGIS plugin controller for Aerial Survey Flight Planner."""

    def __init__(self, iface):
        self.iface = iface
        self.actions = []
        self.open_action = None
        self.proc_action = None
        self.style_action = None
        self.dialog = None
        self.provider = None

    def initProcessing(self):
        self.provider = AerialSurveyFlightPlannerProvider()
        QgsApplication.processingRegistry().addProvider(self.provider)

    def initGui(self):
        self.initProcessing()
        win = self.iface.mainWindow()

        self.open_action = QAction(plugin_icon(), f"{APP_NAME}...", win)
        self.open_action.setToolTip(
            f"{APP_NAME} — Blocks, GCPs, QC, D-RTK, WPML .kmz & Overlap/GSD"
        )
        self.open_action.triggered.connect(self.open_dialog)

        self.proc_action = QAction(plugin_icon(), "Processing Tool (Batch / Modeler)...", win)
        self.proc_action.setToolTip("Open the Processing Toolbox algorithm dialog")
        self.proc_action.triggered.connect(self.open_processing)

        self.style_action = QAction(plugin_icon(), "Apply Plan Styling to Selected Layer(s)", win)
        self.style_action.setToolTip(
            "Re-apply the built-in Flight Planner symbology & labels to plan output layers"
        )
        self.style_action.triggered.connect(self.restyle_selected_layers)

        self.actions = [self.open_action, self.proc_action, self.style_action]
        self.iface.addToolBarIcon(self.open_action)
        for act in self.actions:
            self.iface.addPluginToVectorMenu(APP_NAME, act)

    def open_dialog(self):
        from .ui.dialog import FlightPlannerDialog

        if self.dialog is None:
            self.dialog = FlightPlannerDialog(self.iface, parent=self.iface.mainWindow())
            self.dialog.openProcessingRequested.connect(self.open_processing)
            if str(QgsSettings().value("aerial_survey_flight_planner/docked", "false")).lower() == "true":
                self.dialog.set_docked(True)
        self.dialog.show_workspace()

    def restyle_selected_layers(self):
        view = self.iface.layerTreeView()
        layers = view.selectedLayers() if view is not None else []
        if not layers and self.iface.activeLayer() is not None:
            layers = [self.iface.activeLayer()]
        styled = [lyr.name() for lyr in layers if apply_plan_style(lyr) is not None]
        bar = self.iface.messageBar()
        if styled:
            bar.pushMessage(
                APP_NAME, f"Styled {len(styled)} layer(s): {', '.join(styled)}", level=MSG_SUCCESS, duration=4
            )
        else:
            bar.pushMessage(
                APP_NAME,
                "No Flight Planner output layers selected.",
                level=MSG_INFO,
                duration=5,
            )

    def open_processing(self):
        processing.execAlgorithmDialog(f"{PROVIDER_ID}:plan_survey_mission", {})

    def unload(self):
        if self.dialog is not None:
            self.dialog.cleanup()
            with contextlib.suppress(RuntimeError):
                self.dialog.close()
                self.dialog.deleteLater()
            self.dialog = None

        if self.open_action is not None:
            self.iface.removeToolBarIcon(self.open_action)
        for act in self.actions:
            self.iface.removePluginVectorMenu(APP_NAME, act)
            with contextlib.suppress(RuntimeError):
                act.deleteLater()
        self.actions = []
        self.open_action = None
        self.proc_action = None
        self.style_action = None

        if self.provider is not None:
            QgsApplication.processingRegistry().removeProvider(self.provider)
            self.provider = None
