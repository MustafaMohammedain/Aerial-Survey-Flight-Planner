# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Main QGIS plugin class registering the Dock Panel, Web UI dialog, and Processing provider."""

import contextlib

import processing
from qgis.core import QgsApplication
from qgis.PyQt.QtWidgets import QMessageBox

from .core import APP_NAME, PROVIDER_ID
from .processing.provider import AerialSurveyFlightPlannerProvider
from .ui.compat import DOCK_RIGHT, MSG_INFO, MSG_SUCCESS, MSG_WARNING, QAction, log_message, plugin_icon
from .ui.dock_widget import FlightPlannerDockWidget
from .ui.styling import apply_plan_style
from .ui.web_dialog import StandaloneWebDialog, web_ui_status


class AerialSurveyFlightPlannerPlugin:
    """QGIS plugin controller for Aerial Survey Flight Planner."""

    def __init__(self, iface):
        self.iface = iface
        self.actions = []
        self.dock_action = None
        self.web_action = None
        self.proc_action = None
        self.style_action = None
        self.dock = None
        self.web_dialog = None
        self.provider = None

    def initProcessing(self):
        self.provider = AerialSurveyFlightPlannerProvider()
        QgsApplication.processingRegistry().addProvider(self.provider)

    def initGui(self):
        self.initProcessing()
        win = self.iface.mainWindow()

        self.dock_action = QAction(plugin_icon(), "Flight Planner Panel", win)
        self.dock_action.setCheckable(True)
        self.dock_action.setToolTip(
            f"{APP_NAME} — Open Dock Panel (Blocks, GCPs, QC & D-RTK)"
        )
        self.dock_action.triggered.connect(self.toggle_dock)

        self.web_action = QAction(plugin_icon(), "Standalone Web UI", win)
        self.web_action.setToolTip(
            "Open the embedded Standalone Web UI synced with QGIS layers"
        )
        self.web_action.triggered.connect(self.open_web_ui)

        self.proc_action = QAction(plugin_icon(), "Processing Tool (Batch / Modeler)...", win)
        self.proc_action.setToolTip(
            "Open the Processing Toolbox algorithm dialog"
        )
        self.proc_action.triggered.connect(self.open_processing)

        self.style_action = QAction(plugin_icon(), "Apply Plan Styling to Selected Layer(s)", win)
        self.style_action.setToolTip(
            "Re-apply the built-in Flight Planner symbology & labels to plan output layers "
            "(blocks, GCP/QC points, D-RTK bases, coverage, flight lines)"
        )
        self.style_action.triggered.connect(self.restyle_selected_layers)

        self.actions = [self.dock_action, self.web_action, self.proc_action, self.style_action]
        self.iface.addToolBarIcon(self.dock_action)
        for act in self.actions:
            self.iface.addPluginToVectorMenu(APP_NAME, act)

    def _ensure_dock(self):
        if self.dock is None:
            self.dock = FlightPlannerDockWidget(self.iface, self.iface.mainWindow())
            self.dock.openWebUiRequested.connect(self.open_web_ui)
            self.dock.openProcessingRequested.connect(self.open_processing)
            if self.dock_action is not None:
                self.dock.visibilityChanged.connect(self.dock_action.setChecked)
            self.iface.addDockWidget(DOCK_RIGHT, self.dock)
        return self.dock

    def toggle_dock(self, checked=None):
        dock = self._ensure_dock()
        show = (not dock.isVisible()) if checked is None else bool(checked)
        dock.setVisible(show)
        if show:
            dock.raise_()

    def open_web_ui(self):
        ok, reason = web_ui_status()
        if not ok:
            QMessageBox.information(
                self.iface.mainWindow(),
                APP_NAME,
                "The embedded Standalone Web UI requires PyQt WebEngine (QtWebEngineWidgets) "
                "initialized by QGIS at startup.\n\n"
                f"Detail: {reason}\n\n"
                "You can continue using the native Dock Panel or launch the desktop app directly.",
            )
            return

        if self.web_dialog is not None:
            with contextlib.suppress(RuntimeError):
                self.web_dialog.close()
                self.web_dialog.deleteLater()
            self.web_dialog = None

        dock = self._ensure_dock()
        try:
            self.web_dialog = StandaloneWebDialog(
                self.iface,
                layer_getter=dock.current_layer_spec,
                crs_getter=dock.current_target_crs,
                parent=self.iface.mainWindow(),
            )
            self.web_dialog.planSyncedToQgis.connect(dock.sync_from_web_ui)
            self.web_dialog.show()
            self.web_dialog.raise_()
        except Exception as exc:
            self.web_dialog = None
            log_message(f"Standalone Web UI could not start: {exc}", MSG_WARNING)
            QMessageBox.warning(
                self.iface.mainWindow(),
                APP_NAME,
                "Could not open the embedded Standalone Web UI in this QGIS session.\n\n"
                f"Detail: {exc}\n\n"
                "You can continue using the native Dock Panel directly.",
            )

    def restyle_selected_layers(self):
        view = self.iface.layerTreeView()
        layers = view.selectedLayers() if view is not None else []
        if not layers and self.iface.activeLayer() is not None:
            layers = [self.iface.activeLayer()]
        styled = [lyr.name() for lyr in layers if apply_plan_style(lyr) is not None]
        bar = self.iface.messageBar()
        if styled:
            bar.pushMessage(APP_NAME, f"Styled {len(styled)} layer(s): {', '.join(styled)}", level=MSG_SUCCESS, duration=4)
        else:
            bar.pushMessage(
                APP_NAME,
                "No Flight Planner output layers selected (select blocks, control points, bases, coverage or flight lines).",
                level=MSG_INFO,
                duration=5,
            )

    def open_processing(self):
        processing.execAlgorithmDialog(f"{PROVIDER_ID}:plan_survey_mission", {})

    def unload(self):
        if self.web_dialog is not None:
            with contextlib.suppress(RuntimeError):
                self.web_dialog.close()
                self.web_dialog.deleteLater()
            self.web_dialog = None

        if self.dock is not None:
            self.dock.cleanup()
            with contextlib.suppress(RuntimeError):
                self.iface.removeDockWidget(self.dock)
                self.dock.deleteLater()
            self.dock = None

        if self.dock_action is not None:
            self.iface.removeToolBarIcon(self.dock_action)
        for act in self.actions:
            self.iface.removePluginVectorMenu(APP_NAME, act)
            with contextlib.suppress(RuntimeError):
                act.deleteLater()
        self.actions = []
        self.dock_action = None
        self.web_action = None
        self.proc_action = None
        self.style_action = None

        if self.provider is not None:
            QgsApplication.processingRegistry().removeProvider(self.provider)
            self.provider = None
