# SPDX-License-Identifier: GPL-2.0-or-later
# Copyright (c) 2026 Mustafa Mohammedain
"""Native Qt5/Qt6 non-modal workspace dialog for Aerial Survey Flight Planner inside QGIS."""

import contextlib
import os
import traceback

from qgis.core import (
    QgsApplication,
    QgsCoordinateReferenceSystem,
    QgsCoordinateTransform,
    QgsProject,
    QgsProviderRegistry,
    QgsRasterLayer,
    QgsRectangle,
    QgsSettings,
    QgsTask,
    QgsVectorLayer,
    QgsWkbTypes,
)
from qgis.gui import QgsFieldComboBox, QgsMapLayerComboBox
from qgis.PyQt.QtCore import QUrl, pyqtSignal
from qgis.PyQt.QtGui import QColor, QDesktopServices
from qgis.PyQt.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDockWidget,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QInputDialog,
    QLabel,
    QLineEdit,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QRadioButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from ..core import APP_NAME, __version__, crs as crsmod, overlap as overlap_mod, wpml, writers
from ..core.engine import (
    CAMERAS,
    DEFAULTS,
    CancelledError,
    flight_params,
    plan as run_engine_plan,
)
from .compat import (
    ALIGN_LEFT,
    ALIGN_RIGHT,
    DOCK_LEFT,
    DOCK_RIGHT,
    GEOM_LINE,
    GEOM_POLYGON,
    HEADER_RESIZE_CONTENTS,
    HEADER_STRETCH,
    LAYER_FILTER_POLY_LINE,
    LAYER_FILTER_RASTER,
    MSG_INFO,
    MSG_SUCCESS,
    MSG_WARNING,
    NO_EDIT_TRIGGERS,
    ORIENT_HORIZONTAL,
    ORIENT_VERTICAL,
    SELECT_ROWS,
    SINGLE_SELECTION,
    USER_ROLE,
    WINDOW_STAYS_ON_TOP,
    log_message,
    plugin_icon,
)
from .layer_io import (
    extract_layer_features,
    load_overlap_analysis_to_qgis,
    load_plan_to_qgis,
    make_qgis_dem_sampler,
    pt_to_qgs,
    rings_to_qgs_poly,
)
from .map_tools import PointPickMapTool

_SETTINGS_PREFIX = "aerial_survey_flight_planner/"
_AOI_FILE_FILTER = (
    "Vector / Survey AOI (*.gpkg *.shp *.geojson *.json *.kml *.kmz *.gpx *.fgb *.tab *.sqlite);;"
    "All files (*.*)"
)
_MODE_OPTIONS = (
    ("target", "Target (closest equal-area count)"),
    ("min", "Minimum (every block >= size)"),
    ("max", "Maximum (every block <= size)"),
)
_CAMERA_KEYS = ("p1_35", "p1_24", "p1_50", "m3e", "m4e", "p4r")
_APART_OPTIONS = (
    ("auto", "Auto (scales from size & GCP count)"),
    ("fixed", "Fixed (minimum metres below)"),
)
_FINISH_OPTIONS = (
    ("goHome", "Return to Home (RTH)"),
    ("hover", "Hover at final waypoint"),
    ("autoLand", "Auto-land at final waypoint"),
    ("gotoFirstWaypoint", "Fly to first waypoint"),
)
_CSV_LAYOUTS = (
    ("standard", "Standard (Name, Type, E, N, lat, lon)"),
    ("full", "Full (all columns + segments)"),
    ("simple", "Simple (Name, E, N, lat, lon)"),
)


class PlanMissionTask(QgsTask):
    """Background QGIS task executing pure-Python survey planning without blocking UI."""

    planCompleted = pyqtSignal(object)
    planFailed = pyqtSignal(str)

    def __init__(self, features, params, pins):
        super().__init__("Aerial Survey Flight Planner", QgsTask.Flag.CanCancel)
        self._features = features
        self._params = dict(params)
        self._pins = list(pins)
        self.result = None
        self.error = None
        self.was_cancelled = False

    def run(self):
        try:
            def on_progress(done, total):
                if total > 0:
                    self.setProgress(100.0 * done / total)

            self.result = run_engine_plan(
                self._features,
                self._params,
                pins=self._pins,
                progress=on_progress,
                cancel_check=self.isCanceled,
            )
            return True
        except CancelledError:
            self.was_cancelled = True
            return False
        except Exception as exc:
            log_message(traceback.format_exc(), MSG_WARNING)
            self.error = str(exc)
            return False

    def finished(self, ok):
        if ok and self.result is not None:
            self.planCompleted.emit(self.result)
        elif self.was_cancelled or self.isCanceled():
            self.planFailed.emit("Planning cancelled.")
        else:
            self.planFailed.emit(self.error or "Planning failed.")


class OverlapAnalysisTask(QgsTask):
    """Background QGIS task computing camera footprints, overlap grid, and GSD raster."""

    analysisCompleted = pyqtSignal(object)
    analysisFailed = pyqtSignal(str)

    def __init__(self, stations, cam, cell_m, bounds_polys, dem_sampler, ground_z, compute_rasters=True):
        super().__init__("Flight Planner — Overlap & GSD", QgsTask.Flag.CanCancel)
        self._stations = stations
        self._cam = dict(cam)
        self._cell_m = cell_m
        self._bounds_polys = bounds_polys
        self._dem_sampler = dem_sampler
        self._ground_z = ground_z
        self._compute_rasters = bool(compute_rasters)
        self.result = None
        self.error = None

    def run(self):
        try:
            self.result = overlap_mod.compute_overlap_grid(
                self._stations,
                self._cam,
                cell_m=self._cell_m,
                bounds_polys=self._bounds_polys,
                dem_sampler=self._dem_sampler,
                ground_z=self._ground_z,
                compute_rasters=self._compute_rasters,
                progress=lambda pct: self.setProgress(float(pct)),
                cancel_check=self.isCanceled,
            )
            return True
        except Exception as exc:
            log_message(traceback.format_exc(), MSG_WARNING)
            self.error = str(exc)
            return False

    def finished(self, ok):
        if ok and self.result is not None:
            self.analysisCompleted.emit(self.result)
        else:
            self.analysisFailed.emit(self.error or "Overlap analysis failed.")


class FlightPlannerDialog(QDialog):
    """Spacious split-pane native PyQt5/PyQt6 workspace dialog modeled on Raster Shifter."""

    openProcessingRequested = pyqtSignal()

    def __init__(self, iface, parent=None):
        super().__init__(parent or (iface.mainWindow() if iface else None))
        self.iface = iface
        self.setWindowTitle(f"{APP_NAME} v{__version__}")
        self.setWindowIcon(plugin_icon())
        self.resize(1160, 760)
        self.setMinimumSize(900, 580)

        self._plan = None
        self._plan_params = dict(DEFAULTS)
        self._target_crs = None
        self._group_name = "Aerial Survey Plan"
        self._pins = []
        self._pin_seq = 0
        self._reviewed = set()
        self._seg_filter = "all"
        self._pt_filter = "all"
        self._sel_seg_id = None
        self._active_task = None
        self._overlap_task = None
        self._map_tool = None
        self._prev_map_tool = None
        self._export_prefix_edited = False
        self._crs_rec = crsmod.recommend_crs(57.0, 22.0)
        self._dock = None
        self._is_docked = False
        self._pinned_on_top = False

        self._build_ui()
        self._load_settings()
        self._populate_crs_combos(57.0, 22.0)
        self._update_flight_readout()
        self._sync_wpml_aircraft()
        self._refresh_layer_fields()

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------
    def _build_ui(self):
        self._outer_layout = QVBoxLayout(self)
        self._outer_layout.setContentsMargins(0, 0, 0, 0)
        self._body = QWidget(self)
        self._outer_layout.addWidget(self._body)

        root = QVBoxLayout(self._body)
        root.setContentsMargins(10, 10, 10, 10)
        root.setSpacing(8)

        # Header row (Raster Shifter style + Pin-on-top & Dock/Float controls)
        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        subtitle = QLabel(
            "Partition survey AOIs or corridors into compact flight blocks, place GCP/QC & D-RTK control, "
            "export DJI WPML .kmz missions, and check actual overlap & GSD."
        )
        subtitle.setStyleSheet("color: palette(placeholderText);")
        subtitle.setWordWrap(True)
        self.pinBtn = QPushButton("Pin on top")
        self.pinBtn.setCheckable(True)
        self.pinBtn.setToolTip("Keep floating window above QGIS and other windows")
        self.dockBtn = QPushButton("Dock")
        self.dockBtn.setToolTip("Dock panel into QGIS side pane (or undock back to floating window)")
        self.procBtn = QPushButton("Processing…")
        self.procBtn.setToolTip("Open the Processing Toolbox algorithm (for Batch / Model Designer)")
        hdr.addWidget(subtitle, 1)
        hdr.addWidget(self.pinBtn)
        hdr.addWidget(self.dockBtn)
        hdr.addWidget(self.procBtn)
        root.addLayout(hdr)

        # Live summary banner
        self.summaryLbl = QLabel("Choose a polygon or route layer and click Plan Survey.")
        self.summaryLbl.setWordWrap(True)
        self.summaryLbl.setFrameShape(QFrame.Shape.StyledPanel)
        self.summaryLbl.setContentsMargins(8, 5, 8, 5)
        root.addWidget(self.summaryLbl)

        # Main split pane: Setup (left) | Results / Overlap / Export (right)
        self.splitter = QSplitter(ORIENT_HORIZONTAL)
        self.splitter.addWidget(self._build_setup_pane())
        self.splitter.addWidget(self._build_results_pane())
        self.splitter.setStretchFactor(0, 5)
        self.splitter.setStretchFactor(1, 7)
        root.addWidget(self.splitter, 1)

        # Bottom footer (Raster Shifter style)
        footer = QHBoxLayout()
        footer.setSpacing(8)
        self.progressBar = QProgressBar()
        self.progressBar.setRange(0, 100)
        self.progressBar.setVisible(False)
        self.resetBtn = QPushButton("Reset")
        self.resetBtn.setToolTip("Reset planning parameters to defaults")
        self.cancelBtn = QPushButton("Cancel")
        self.cancelBtn.setVisible(False)
        self.planBtn = QPushButton("Plan Survey")
        self.planBtn.setDefault(True)
        self.planBtn.setMinimumWidth(130)
        self.planBtn.setStyleSheet("font-weight: 600; padding: 5px 14px;")
        self.closeBtn = QPushButton("Close")

        footer.addWidget(self.resetBtn)
        footer.addWidget(self.progressBar, 1)
        footer.addStretch(1)
        footer.addWidget(self.cancelBtn)
        footer.addWidget(self.planBtn)
        footer.addWidget(self.closeBtn)
        root.addLayout(footer)

        self.pinBtn.toggled.connect(self._set_pinned_on_top)
        self.dockBtn.clicked.connect(self.toggle_dock)
        self.procBtn.clicked.connect(self.openProcessingRequested.emit)
        self.resetBtn.clicked.connect(self._reset_defaults)
        self.planBtn.clicked.connect(self.run_plan)
        self.cancelBtn.clicked.connect(self._cancel_plan)
        self.closeBtn.clicked.connect(self.close)

    def _build_setup_pane(self):
        self.setupTabs = QTabWidget()

        # ==================== BASIC TAB ====================
        basic_scroll = QScrollArea()
        basic_scroll.setWidgetResizable(True)
        basic_scroll.setFrameShape(QFrame.Shape.NoFrame)
        basic_body = QWidget()
        basic_lay = QVBoxLayout(basic_body)
        basic_lay.setContentsMargins(6, 8, 6, 6)
        basic_lay.setSpacing(8)

        # --- Input AOI (strictly NO CRS/Regional CRS here) ---
        aoi_box = QGroupBox("Input AOI")
        aoi_form = QFormLayout(aoi_box)
        aoi_form.setSpacing(6)
        layer_row = QHBoxLayout()
        layer_row.setSpacing(4)
        self.layerCombo = QgsMapLayerComboBox()
        self.layerCombo.setFilters(LAYER_FILTER_POLY_LINE)
        self.browseLayerBtn = QToolButton()
        self.browseLayerBtn.setText("…")
        self.browseLayerBtn.setFixedWidth(30)
        self.browseLayerBtn.setToolTip(
            "Open a polygon or route file from disk (GPKG, SHP, KML/KMZ, GeoJSON…)"
        )
        self.zoomLayerBtn = QPushButton("Zoom")
        self.zoomLayerBtn.setFixedWidth(56)
        layer_row.addWidget(self.layerCombo, 1)
        layer_row.addWidget(self.browseLayerBtn)
        layer_row.addWidget(self.zoomLayerBtn)
        aoi_form.addRow("Layer:", layer_row)

        self.selectedOnlyChk = QCheckBox("Selected features only")
        aoi_form.addRow("", self.selectedOnlyChk)
        basic_lay.addWidget(aoi_box)

        # --- Blocks & Control (essential controls only) ---
        blk_box = QGroupBox("Blocks & Control")
        blk_form = QFormLayout(blk_box)
        blk_form.setSpacing(6)
        self.areaSpin = self._dbl_spin(0.01, 500.0, DEFAULTS["area"], 2, 0.1)
        self.overlapSpin = self._dbl_spin(0.0, 500.0, DEFAULTS["overlap"], 1, 5.0)
        self.minGcpSpin = self._int_spin(0, 50, DEFAULTS["minGcp"])
        self.minQcSpin = self._int_spin(0, 50, DEFAULTS["minQc"])
        self.sharedChk = QCheckBox("Share GCPs between neighbours")
        self.sharedChk.setChecked(DEFAULTS["shared"])
        self.basesChk = QCheckBox("Place D-RTK base stations")
        self.basesChk.setChecked(DEFAULTS["bases"])

        blk_form.addRow("Segment size (km²):", self.areaSpin)
        blk_form.addRow("Overlap (m):", self.overlapSpin)
        blk_form.addRow("GCPs per block:", self.minGcpSpin)
        blk_form.addRow("QC per block:", self.minQcSpin)
        blk_form.addRow("", self.sharedChk)
        blk_form.addRow("", self.basesChk)
        basic_lay.addWidget(blk_box)

        # --- Camera & Flight (essential controls + live readout) ---
        fl_box = QGroupBox("Camera & Flight")
        fl_form = QFormLayout(fl_box)
        fl_form.setSpacing(6)
        self.cameraCombo = QComboBox()
        for key in _CAMERA_KEYS:
            self.cameraCombo.addItem(CAMERAS[key]["label"], key)
        self.altSpin = self._dbl_spin(10.0, 1500.0, DEFAULTS["alt"], 0, 10.0)
        self.flightReadoutLbl = QLabel("")
        self.flightReadoutLbl.setWordWrap(True)
        self.flightReadoutLbl.setStyleSheet("color: palette(placeholderText); font-size: 11px;")
        fl_form.addRow("Camera:", self.cameraCombo)
        fl_form.addRow("Altitude (m AGL):", self.altSpin)
        fl_form.addRow(self.flightReadoutLbl)
        basic_lay.addWidget(fl_box)

        basic_lay.addStretch(1)
        basic_scroll.setWidget(basic_body)
        self.setupTabs.addTab(basic_scroll, "Basic")

        # ==================== ADVANCED TAB ====================
        adv_scroll = QScrollArea()
        adv_scroll.setWidgetResizable(True)
        adv_scroll.setFrameShape(QFrame.Shape.NoFrame)
        adv_body = QWidget()
        adv_lay = QVBoxLayout(adv_body)
        adv_lay.setContentsMargins(6, 8, 6, 6)
        adv_lay.setSpacing(8)

        # --- AOI & Segmentation ---
        seg_adv_box = QGroupBox("AOI & Segmentation")
        seg_adv_f = QFormLayout(seg_adv_box)
        seg_adv_f.setSpacing(5)
        self.nameFieldCombo = QgsFieldComboBox()
        self.nameFieldCombo.setAllowEmptyFieldName(True)
        self.modeCombo = QComboBox()
        for key, label in _MODE_OPTIONS:
            self.modeCombo.addItem(label, key)
        self.maxLenSpin = self._dbl_spin(50.0, 50000.0, DEFAULTS["maxLen"], 0, 100.0)
        self.autoAngleChk = QCheckBox("Auto-optimal cut direction")
        self.autoAngleChk.setChecked(True)
        self.fixedAngleSpin = self._dbl_spin(0.0, 180.0, DEFAULTS["angle"], 1, 5.0)
        self.zonesChk = QCheckBox("Decompose bent shapes into zones")
        self.zonesChk.setChecked(DEFAULTS["zones"])
        self.alignChk = QCheckBox("Line up cuts (4-way junctions)")
        self.alignChk.setChecked(DEFAULTS["align"])
        self.offcutSpin = self._dbl_spin(0.0, 99.0, DEFAULTS["offcut"], 0, 5.0)
        self.regularChk = QCheckBox("Regularise jagged outlines (exp.)")
        self.regularChk.setChecked(DEFAULTS["regular"])
        self.regTolSpin = self._dbl_spin(5.0, 1000.0, DEFAULTS["regTol"], 0, 10.0)

        seg_adv_f.addRow("Name field:", self.nameFieldCombo)
        seg_adv_f.addRow("Sizing rule:", self.modeCombo)
        seg_adv_f.addRow("Longest side (m):", self.maxLenSpin)
        seg_adv_f.addRow("", self.autoAngleChk)
        seg_adv_f.addRow("Fixed azimuth (°):", self.fixedAngleSpin)
        seg_adv_f.addRow("", self.zonesChk)
        seg_adv_f.addRow("", self.alignChk)
        seg_adv_f.addRow("Join offcuts < (%):", self.offcutSpin)
        seg_adv_f.addRow("", self.regularChk)
        seg_adv_f.addRow("Max move-out (m):", self.regTolSpin)
        adv_lay.addWidget(seg_adv_box)

        # --- Control, RTK & Corridors ---
        ctl_adv_box = QGroupBox("Control, RTK & Corridors")
        ctl_adv_f = QFormLayout(ctl_adv_box)
        ctl_adv_f.setSpacing(5)
        self.centerGcpChk = QCheckBox("Anchor GCP in centre (compact 4+)")
        self.centerGcpChk.setChecked(DEFAULTS["centerGcp"])
        self.sharedEdgeSpin = self._int_spin(0, 9, DEFAULTS["sharedPerEdge"])
        self.gcpDensitySpin = self._dbl_spin(0.0, 100.0, DEFAULTS["density"], 1, 0.5)
        self.qcRatioSpin = self._int_spin(0, 50, DEFAULTS["qcRatio"])
        self.qcDensitySpin = self._dbl_spin(0.0, 100.0, DEFAULTS["qcDensity"], 1, 0.5)
        self.apartModeCombo = QComboBox()
        for key, label in _APART_OPTIONS:
            self.apartModeCombo.addItem(label, key)
        self.apartSpin = self._dbl_spin(0.0, 5000.0, DEFAULTS["gcpApart"], 0, 50.0)
        self.insetSpin = self._dbl_spin(0.0, 1000.0, DEFAULTS["inset"], 0, 10.0)
        self.baseRangeSpin = self._dbl_spin(0.1, 50.0, DEFAULTS["baseRange"], 1, 0.5)
        self.corridorWidthSpin = self._dbl_spin(1.0, 5000.0, DEFAULTS["corridorWidth"], 0, 20.0)
        self.corridorSpacingSpin = self._dbl_spin(20.0, 10000.0, DEFAULTS["gcpSpacing"], 0, 50.0)
        self.corridorBendSpin = self._dbl_spin(1.0, 180.0, DEFAULTS["bend"], 0, 5.0)

        ctl_adv_f.addRow("", self.centerGcpChk)
        ctl_adv_f.addRow("Shared / common edge:", self.sharedEdgeSpin)
        ctl_adv_f.addRow("Min GCP / km²:", self.gcpDensitySpin)
        ctl_adv_f.addRow("1 QC per N GCPs:", self.qcRatioSpin)
        ctl_adv_f.addRow("Min QC / km²:", self.qcDensitySpin)
        ctl_adv_f.addRow("Min GCP spacing:", self.apartModeCombo)
        ctl_adv_f.addRow("Fixed spacing (m):", self.apartSpin)
        ctl_adv_f.addRow("Edge inset (m):", self.insetSpin)
        ctl_adv_f.addRow("D-RTK range (km):", self.baseRangeSpin)
        ctl_adv_f.addRow("Corridor width (m):", self.corridorWidthSpin)
        ctl_adv_f.addRow("Corridor GCP step (m):", self.corridorSpacingSpin)
        ctl_adv_f.addRow("Bend extra GCP (°):", self.corridorBendSpin)
        adv_lay.addWidget(ctl_adv_box)

        # --- Flight & Map Layers ---
        fl_adv_box = QGroupBox("Flight & Map Layers")
        fl_adv_f = QFormLayout(fl_adv_box)
        fl_adv_f.setSpacing(5)
        self.frontSpin = self._dbl_spin(0.0, 95.0, DEFAULTS["front"], 0, 5.0)
        self.sideSpin = self._dbl_spin(0.0, 95.0, DEFAULTS["side"], 0, 5.0)
        self.speedSpin = self._dbl_spin(1.0, 30.0, DEFAULTS["speed"], 1, 1.0)
        self.turnSpin = self._dbl_spin(0.0, 60.0, DEFAULTS["turn"], 1, 1.0)
        self.overheadSpin = self._dbl_spin(0.0, 30.0, DEFAULTS["overhead"], 1, 0.5)
        self.loadLinesChk = QCheckBox("Preview flight lines")
        self.loadLinesChk.setChecked(True)
        self.loadCoresChk = QCheckBox("Core cuts (no overlap)")
        self.loadCoresChk.setChecked(False)

        fl_adv_f.addRow("Front overlap (%):", self.frontSpin)
        fl_adv_f.addRow("Side overlap (%):", self.sideSpin)
        fl_adv_f.addRow("Max speed (m/s):", self.speedSpin)
        fl_adv_f.addRow("Turn time (s):", self.turnSpin)
        fl_adv_f.addRow("Overhead (min):", self.overheadSpin)
        fl_adv_f.addRow("", self.loadLinesChk)
        fl_adv_f.addRow("", self.loadCoresChk)
        adv_lay.addWidget(fl_adv_box)

        adv_reset_row = QHBoxLayout()
        adv_reset_row.addStretch(1)
        self.resetAdvBtn = QPushButton("Reset advanced to defaults")
        self.resetAdvBtn.clicked.connect(self._reset_advanced)
        adv_reset_row.addWidget(self.resetAdvBtn)
        adv_lay.addLayout(adv_reset_row)
        adv_lay.addStretch(1)

        adv_scroll.setWidget(adv_body)
        self.setupTabs.addTab(adv_scroll, "Advanced")

        # Signal wiring
        self.layerCombo.layerChanged.connect(self._on_layer_changed)
        self.browseLayerBtn.clicked.connect(self._browse_input_file)
        self.zoomLayerBtn.clicked.connect(self._zoom_to_input_layer)
        self.autoAngleChk.toggled.connect(lambda on: self.fixedAngleSpin.setEnabled(not on))
        self.regularChk.toggled.connect(self.regTolSpin.setEnabled)
        self.sharedChk.toggled.connect(self.sharedEdgeSpin.setEnabled)
        self.apartModeCombo.currentIndexChanged.connect(
            lambda _: self.apartSpin.setEnabled(self.apartModeCombo.currentData() == "fixed")
        )
        self.basesChk.toggled.connect(self.baseRangeSpin.setEnabled)
        self.cameraCombo.currentIndexChanged.connect(self._sync_wpml_aircraft)
        for sig in (
            self.cameraCombo.currentIndexChanged,
            self.altSpin.valueChanged,
            self.frontSpin.valueChanged,
            self.sideSpin.valueChanged,
            self.speedSpin.valueChanged,
        ):
            sig.connect(self._update_flight_readout)

        for sig in (
            self.nameFieldCombo.fieldChanged,
            self.modeCombo.currentIndexChanged,
            self.maxLenSpin.valueChanged,
            self.autoAngleChk.toggled,
            self.fixedAngleSpin.valueChanged,
            self.zonesChk.toggled,
            self.alignChk.toggled,
            self.offcutSpin.valueChanged,
            self.regularChk.toggled,
            self.regTolSpin.valueChanged,
            self.centerGcpChk.toggled,
            self.sharedEdgeSpin.valueChanged,
            self.gcpDensitySpin.valueChanged,
            self.qcRatioSpin.valueChanged,
            self.qcDensitySpin.valueChanged,
            self.apartModeCombo.currentIndexChanged,
            self.apartSpin.valueChanged,
            self.insetSpin.valueChanged,
            self.baseRangeSpin.valueChanged,
            self.corridorWidthSpin.valueChanged,
            self.corridorSpacingSpin.valueChanged,
            self.corridorBendSpin.valueChanged,
            self.frontSpin.valueChanged,
            self.sideSpin.valueChanged,
            self.speedSpin.valueChanged,
            self.turnSpin.valueChanged,
            self.overheadSpin.valueChanged,
            self.loadLinesChk.toggled,
            self.loadCoresChk.toggled,
        ):
            sig.connect(self._update_advanced_badge)

        self.fixedAngleSpin.setEnabled(False)
        self.regTolSpin.setEnabled(False)
        self.apartSpin.setEnabled(False)
        self._update_advanced_badge()
        return self.setupTabs

    # ------------------------------------------------------------------
    # Dock / Float & Pin-on-Top
    # ------------------------------------------------------------------
    def is_docked(self):
        return bool(self._is_docked)

    def _set_pinned_on_top(self, on):
        on = bool(on)
        self._pinned_on_top = on
        self.pinBtn.blockSignals(True)
        self.pinBtn.setChecked(on)
        self.pinBtn.setText("Pinned" if on else "Pin on top")
        self.pinBtn.blockSignals(False)
        if not self._is_docked:
            was_visible = self.isVisible()
            geo = self.geometry()
            self.setWindowFlag(WINDOW_STAYS_ON_TOP, on)
            if was_visible:
                self.show()
                self.setGeometry(geo)
                self.raise_()
        QgsSettings().setValue(_SETTINGS_PREFIX + "pinned_on_top", on)

    def toggle_dock(self):
        self.set_docked(not self._is_docked)

    def set_docked(self, docked):
        docked = bool(docked)
        if self.iface is None or docked == self._is_docked:
            return
        if docked:
            if self._dock is None:
                self._dock = QDockWidget(f"{APP_NAME} v{__version__}", self.iface.mainWindow())
                self._dock.setObjectName("AerialSurveyFlightPlannerDock")
                self._dock.setAllowedAreas(DOCK_LEFT | DOCK_RIGHT)
            self._outer_layout.removeWidget(self._body)
            self._dock.setWidget(self._body)
            self.hide()
            self.iface.addDockWidget(DOCK_RIGHT, self._dock)
            self._dock.setFloating(False)
            self._dock.show()
            self._dock.raise_()
            self.splitter.setOrientation(ORIENT_VERTICAL)
            self.dockBtn.setText("Float")
            self.pinBtn.setVisible(False)
            self.closeBtn.setVisible(False)
            self._is_docked = True
        else:
            if self._dock is not None:
                self._dock.setWidget(None)
                self._dock.hide()
                self.iface.removeDockWidget(self._dock)
            self._outer_layout.addWidget(self._body)
            self._body.show()
            self.splitter.setOrientation(ORIENT_HORIZONTAL)
            self.dockBtn.setText("Dock")
            self.pinBtn.setVisible(True)
            self.closeBtn.setVisible(True)
            self._is_docked = False
            self.setWindowFlag(WINDOW_STAYS_ON_TOP, self._pinned_on_top)
            self.show()
            self.raise_()
            self.activateWindow()
        QgsSettings().setValue(_SETTINGS_PREFIX + "docked", self._is_docked)

    def show_workspace(self):
        if self._is_docked and self._dock is not None:
            self._dock.show()
            self._dock.raise_()
        elif self.isMinimized():
            self.showNormal()
            self.raise_()
            self.activateWindow()
        else:
            self.show()
            self.raise_()
            self.activateWindow()

    def _build_results_pane(self):
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_segments_tab(), "Segments")
        self.tabs.addTab(self._build_points_tab(), "Points")
        self.tabs.addTab(self._build_overlap_tab(), "Overlap & EO Check")
        self.tabs.addTab(self._build_export_tab(), "Export / WPML")
        return self.tabs

    def _build_segments_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(6)

        bar = QHBoxLayout()
        bar.setSpacing(4)
        self.segFilterBtns = {}
        for key, label in (("all", "All"), ("check", "To check"), ("open", "To review")):
            btn = QPushButton(label)
            btn.setCheckable(True)
            btn.setChecked(key == "all")
            btn.clicked.connect(lambda _, k=key: self._set_seg_filter(k))
            self.segFilterBtns[key] = btn
            bar.addWidget(btn)
        bar.addStretch(1)
        self.rvProgLbl = QLabel("0 / 0 reviewed")
        bar.addWidget(self.rvProgLbl)
        lay.addLayout(bar)

        self.segSearchEdit = QLineEdit()
        self.segSearchEdit.setPlaceholderText("Filter segments by name…")
        self.segSearchEdit.textChanged.connect(self._render_segments_table)
        lay.addWidget(self.segSearchEdit)

        self.segTable = QTableWidget(0, 7)
        self.segTable.setHorizontalHeaderLabels(["Name", "km²", "GCP", "QC", "Lines", "Min", "Status"])
        self.segTable.setSelectionBehavior(SELECT_ROWS)
        self.segTable.setSelectionMode(SINGLE_SELECTION)
        self.segTable.setEditTriggers(NO_EDIT_TRIGGERS)
        self.segTable.verticalHeader().setVisible(False)
        hdr = self.segTable.horizontalHeader()
        hdr.setSectionResizeMode(0, HEADER_STRETCH)
        for col in range(1, 7):
            hdr.setSectionResizeMode(col, HEADER_RESIZE_CONTENTS)
        self.segTable.itemSelectionChanged.connect(self._on_segment_selected)
        lay.addWidget(self.segTable, 1)

        detail_box = QGroupBox("Selected Segment")
        dlay = QHBoxLayout(detail_box)
        dlay.setSpacing(8)
        self.segDetailLbl = QLabel("Click a segment row to zoom & flash on the QGIS map.")
        self.segDetailLbl.setWordWrap(True)
        self.markReviewedBtn = QPushButton("Mark reviewed")
        self.markReviewedBtn.setEnabled(False)
        self.markReviewedBtn.clicked.connect(self._toggle_selected_reviewed)
        dlay.addWidget(self.segDetailLbl, 1)
        dlay.addWidget(self.markReviewedBtn)
        lay.addWidget(detail_box)
        return w

    def _build_points_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(6)

        pin_bar = QHBoxLayout()
        pin_bar.setSpacing(6)
        self.addGcpBtn = QPushButton("+ Pick GCP on Map")
        self.addGcpBtn.setCheckable(True)
        self.addQcBtn = QPushButton("+ Pick QC on Map")
        self.addQcBtn.setCheckable(True)
        self.clearPinsBtn = QPushButton("Clear pins (0)")
        self.clearPinsBtn.setEnabled(False)
        self.addGcpBtn.toggled.connect(lambda on: self._toggle_pick_tool("gcp", on))
        self.addQcBtn.toggled.connect(lambda on: self._toggle_pick_tool("qc", on))
        self.clearPinsBtn.clicked.connect(self._clear_manual_pins)
        pin_bar.addWidget(self.addGcpBtn)
        pin_bar.addWidget(self.addQcBtn)
        pin_bar.addStretch(1)
        pin_bar.addWidget(self.clearPinsBtn)
        lay.addLayout(pin_bar)

        bar = QHBoxLayout()
        bar.setSpacing(4)
        self.ptFilterBtns = {}
        for key, label in (("all", "All"), ("gcp", "GCP"), ("qc", "QC"), ("base", "Base")):
            btn = QPushButton(label)
            btn.setCheckable(True)
            btn.setChecked(key == "all")
            btn.clicked.connect(lambda _, k=key: self._set_pt_filter(k))
            self.ptFilterBtns[key] = btn
            bar.addWidget(btn)
        bar.addStretch(1)
        self.ptCrsCombo = QComboBox()
        self.ptCrsCombo.currentIndexChanged.connect(self._on_pt_crs_changed)
        self.copyPtsBtn = QPushButton("Copy")
        self.copyPtsBtn.setToolTip("Copy filtered points table to clipboard (tab-separated for Excel)")
        self.copyPtsBtn.clicked.connect(self._copy_points_table)
        bar.addWidget(self.ptCrsCombo)
        bar.addWidget(self.copyPtsBtn)
        lay.addLayout(bar)

        self.ptSearchEdit = QLineEdit()
        self.ptSearchEdit.setPlaceholderText("Filter points by name or segment…")
        self.ptSearchEdit.textChanged.connect(self._render_points_table)
        lay.addWidget(self.ptSearchEdit)

        self.ptTable = QTableWidget(0, 7)
        self.ptTable.setHorizontalHeaderLabels(["Name", "Type", "Easting", "Northing", "Lat", "Lon", "Segments"])
        self.ptTable.setSelectionBehavior(SELECT_ROWS)
        self.ptTable.setSelectionMode(SINGLE_SELECTION)
        self.ptTable.setEditTriggers(NO_EDIT_TRIGGERS)
        self.ptTable.verticalHeader().setVisible(False)
        hdr = self.ptTable.horizontalHeader()
        for col in range(6):
            hdr.setSectionResizeMode(col, HEADER_RESIZE_CONTENTS)
        hdr.setSectionResizeMode(6, HEADER_STRETCH)
        self.ptTable.itemSelectionChanged.connect(self._on_point_selected)
        lay.addWidget(self.ptTable, 1)
        return w

    def _build_overlap_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)

        mode_box = QGroupBox("Analysis Source")
        mode_lay = QHBoxLayout(mode_box)
        self.ovPreRadio = QRadioButton("Pre-flight simulation (from planned segments)")
        self.ovPostRadio = QRadioButton("Post-flight EO CSV check (camera positions & attitudes)")
        self.ovPreRadio.setChecked(True)
        mode_lay.addWidget(self.ovPreRadio)
        mode_lay.addWidget(self.ovPostRadio)
        lay.addWidget(mode_box)

        self.eoGroup = QGroupBox("Post-Flight Exterior Orientation (EO) CSV")
        eo_form = QFormLayout(self.eoGroup)
        eo_row = QHBoxLayout()
        self.eoFileEdit = QLineEdit()
        self.eoFileEdit.setPlaceholderText("Select EO CSV/TSV file (Image, Lat/Lon or E/N, Alt, Yaw, Pitch, Roll)…")
        self.eoBrowseBtn = QPushButton("Browse…")
        eo_row.addWidget(self.eoFileEdit, 1)
        eo_row.addWidget(self.eoBrowseBtn)
        eo_form.addRow("EO file:", eo_row)

        self.eoCrsCombo = QComboBox()
        self.eoCrsCombo.addItem("WGS 84 (lat/lon)", "wgs84-geo")
        self.eoCrsCombo.addItem("PSD93 / UTM 40N (EPSG:3440)", "psd93-utm40")
        self.eoCrsCombo.addItem("ONGD17 / UTM 40N (EPSG:9296)", "ongd17-utm40")
        self.eoCrsCombo.addItem("WGS 84 / UTM (auto zone)", "wgs84-utm")
        self.eoGroundZSpin = self._dbl_spin(-500.0, 5000.0, 0.0, 1, 10.0)
        eo_form.addRow("EO coordinates:", self.eoCrsCombo)
        eo_form.addRow("Ground Z (m, if no DEM):", self.eoGroundZSpin)
        self.eoGroup.setVisible(False)
        lay.addWidget(self.eoGroup)

        opts_box = QGroupBox("Terrain & Output Layers")
        opts_form = QFormLayout(opts_box)
        self.demCombo = QgsMapLayerComboBox()
        self.demCombo.setFilters(LAYER_FILTER_RASTER)
        self.demCombo.setAllowEmptyLayer(True, "None (flat ground)")
        self.ovCellSpin = self._dbl_spin(0.0, 200.0, 0.0, 1, 2.0)
        self.ovCellSpin.setSpecialValueText("Auto")
        self.ovTerrainFollowChk = QCheckBox("Simulate terrain-following AGL (when DEM is set)")
        self.ovSelectedSegChk = QCheckBox("Selected segment only (pre-flight)")
        self.ovCentersChk = QCheckBox("Projection centres (camera station points)")
        self.ovCentersChk.setChecked(True)

        fp_row = QHBoxLayout()
        self.ovFootprintsChk = QCheckBox("Camera footprints (vector polygons)")
        self.ovFootprintsChk.setChecked(False)
        self.ovFpStrideSpin = self._int_spin(1, 50, 1)
        self.ovFpStrideSpin.setPrefix("every ")
        self.ovFpStrideSpin.setSuffix(" photo(s)")
        self.ovFpStrideSpin.setEnabled(False)
        self.ovFootprintsChk.toggled.connect(self.ovFpStrideSpin.setEnabled)
        fp_row.addWidget(self.ovFootprintsChk)
        fp_row.addWidget(self.ovFpStrideSpin)
        fp_row.addStretch(1)

        self.ovHeatmapChk = QCheckBox("Overlap count heatmap (GeoTIFF)")
        self.ovHeatmapChk.setChecked(True)
        self.ovGsdChk = QCheckBox("Actual GSD raster in cm/px (GeoTIFF)")
        self.ovGsdChk.setChecked(True)

        opts_form.addRow("Optional DEM:", self.demCombo)
        opts_form.addRow("Grid cell size (m):", self.ovCellSpin)
        opts_form.addRow("", self.ovTerrainFollowChk)
        opts_form.addRow("", self.ovSelectedSegChk)
        opts_form.addRow("", self.ovCentersChk)
        opts_form.addRow("", fp_row)
        opts_form.addRow("", self.ovHeatmapChk)
        opts_form.addRow("", self.ovGsdChk)
        lay.addWidget(opts_box)

        kpi_box = QGroupBox("Coverage & GSD Summary")
        kpi_lay = QVBoxLayout(kpi_box)
        self.ovKpiLbl = QLabel("Run Overlap & GSD analysis to inspect actual coverage, overlap gaps, and GSD range.")
        self.ovKpiLbl.setWordWrap(True)
        kpi_lay.addWidget(self.ovKpiLbl)
        lay.addWidget(kpi_box)

        btn_row = QHBoxLayout()
        btn_row.addStretch(1)
        self.ovRunBtn = QPushButton("Compute & Load to QGIS")
        self.ovRunBtn.setStyleSheet("font-weight: 600; padding: 5px 14px;")
        btn_row.addWidget(self.ovRunBtn)
        lay.addLayout(btn_row)
        lay.addStretch(1)

        self.ovPreRadio.toggled.connect(lambda on: self.eoGroup.setVisible(not on))
        self.eoBrowseBtn.clicked.connect(self._browse_eo_file)
        self.ovRunBtn.clicked.connect(self._run_overlap_analysis)
        return w

    def _build_export_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(8, 8, 8, 8)
        lay.setSpacing(8)

        form = QFormLayout()
        form.setSpacing(6)
        folder_row = QHBoxLayout()
        self.exFolderEdit = QLineEdit()
        self.exFolderEdit.setPlaceholderText("Choose export folder…")
        self.exBrowseBtn = QPushButton("Browse…")
        self.exBrowseBtn.clicked.connect(self._browse_export_folder)
        folder_row.addWidget(self.exFolderEdit, 1)
        folder_row.addWidget(self.exBrowseBtn)
        form.addRow("Folder:", folder_row)

        self.exPrefixEdit = QLineEdit("flight_plan")
        self.exPrefixEdit.textEdited.connect(self._on_prefix_edited)
        form.addRow("File prefix:", self.exPrefixEdit)

        self.exCrsCombo = QComboBox()
        self.exCrsHintLbl = QLabel("")
        self.exCrsHintLbl.setStyleSheet("color: palette(placeholderText); font-size: 11px;")
        form.addRow("Output Grid CRS:", self.exCrsCombo)
        form.addRow("", self.exCrsHintLbl)

        self.exLayoutCombo = QComboBox()
        for key, label in _CSV_LAYOUTS:
            self.exLayoutCombo.addItem(label, key)
        form.addRow("CSV layout:", self.exLayoutCombo)
        lay.addLayout(form)

        writes_box = QGroupBox("Write Mission & Survey Files")
        wlay = QVBoxLayout(writes_box)
        wlay.setSpacing(5)

        self.outWpmlChk = QCheckBox("DJI WPML Waypoint Missions (.kmz) — executable in Pilot 2 / FlightHub 2")
        self.outWpmlChk.setChecked(True)
        wlay.addWidget(self.outWpmlChk)

        wpml_sub = QFormLayout()
        wpml_sub.setContentsMargins(20, 2, 0, 4)
        self.wpmlAircraftCombo = QComboBox()
        for key, info in wpml.WPML_DRONES.items():
            self.wpmlAircraftCombo.addItem(info["label"], key)
        self.wpmlPitchSpin = self._dbl_spin(-90.0, 0.0, -90.0, 0, 5.0)
        self.wpmlFinishCombo = QComboBox()
        for key, label in _FINISH_OPTIONS:
            self.wpmlFinishCombo.addItem(label, key)
        wpml_sub.addRow("Aircraft / Payload:", self.wpmlAircraftCombo)
        wpml_sub.addRow("Gimbal pitch (°):", self.wpmlPitchSpin)
        wpml_sub.addRow("On finish:", self.wpmlFinishCombo)
        wlay.addLayout(wpml_sub)

        self.wpmlNoteLbl = QLabel("")
        self.wpmlNoteLbl.setWordWrap(True)
        self.wpmlNoteLbl.setStyleSheet("color: #b45309; font-size: 11px;")
        self.wpmlNoteLbl.setVisible(False)
        wlay.addWidget(self.wpmlNoteLbl)

        self.outSegsChk = QCheckBox("Segment AOI Polygons for DJI Pilot 2 (StandardKML)")
        self.outSegsChk.setChecked(True)
        self.outCsvChk = QCheckBox("Control points CSV (WGS 84 + Output Grid CRS)")
        self.outCsvChk.setChecked(True)
        self.outKmlChk = QCheckBox("Control points KML")
        self.outKmlChk.setChecked(True)
        self.outSummaryChk = QCheckBox("Segments summary CSV")
        self.outSettingsChk = QCheckBox("Plan settings JSON")
        for chk in (self.outSegsChk, self.outCsvChk, self.outKmlChk, self.outSummaryChk, self.outSettingsChk):
            wlay.addWidget(chk)
        lay.addWidget(writes_box)

        btn_row = QHBoxLayout()
        self.exportGoBtn = QPushButton("Export Plan")
        self.exportGoBtn.setEnabled(False)
        self.exportGoBtn.setStyleSheet("font-weight: 600; padding: 5px 14px;")
        self.exportGoBtn.clicked.connect(self._do_export)
        self.openFolderBtn = QPushButton("Open Folder")
        self.openFolderBtn.clicked.connect(self._open_export_folder)
        btn_row.addWidget(self.exportGoBtn, 1)
        btn_row.addWidget(self.openFolderBtn)
        lay.addLayout(btn_row)

        self.exResultLbl = QLabel("")
        self.exResultLbl.setWordWrap(True)
        lay.addWidget(self.exResultLbl)
        lay.addStretch(1)
        return w

    # ------------------------------------------------------------------
    # Helpers, CRS Recommendations & Parameters
    # ------------------------------------------------------------------
    @staticmethod
    def _dbl_spin(lo, hi, val, decimals, step):
        sb = QDoubleSpinBox()
        sb.setRange(lo, hi)
        sb.setDecimals(decimals)
        sb.setSingleStep(step)
        sb.setValue(float(val))
        return sb

    @staticmethod
    def _int_spin(lo, hi, val):
        sb = QSpinBox()
        sb.setRange(lo, hi)
        sb.setValue(int(val))
        return sb

    def _populate_crs_combos(self, lon, lat):
        rec = crsmod.recommend_crs(lon, lat)
        self._crs_rec = rec
        self.exCrsHintLbl.setText(f"Top 3 recommended for {rec['region']}")

        for combo in (self.exCrsCombo, self.ptCrsCombo):
            prev = combo.currentData()
            combo.blockSignals(True)
            combo.clear()
            for item in rec["top"]:
                combo.addItem(f"★ {item['label']}", item["key"])
            for item in rec["others"]:
                combo.addItem(item["label"], item["key"])
            if prev:
                idx = combo.findData(prev)
                if idx >= 0:
                    combo.setCurrentIndex(idx)
            combo.blockSignals(False)

    def _sync_wpml_aircraft(self):
        cam = self.cameraCombo.currentData() or "p1_35"
        target = wpml.default_wpml_aircraft(cam)
        idx = self.wpmlAircraftCombo.findData(target)
        if idx >= 0:
            self.wpmlAircraftCombo.setCurrentIndex(idx)
        is_p4r = cam == "p4r"
        self.wpmlNoteLbl.setVisible(is_p4r)
        if is_p4r:
            self.wpmlNoteLbl.setText(
                "Note: Phantom 4 RTK uses legacy DJI GS RTK; WPML .kmz targets M350/M300+P1, M3E, and M4E."
            )

    def collect_params(self):
        return {
            "area": self.areaSpin.value(),
            "mode": self.modeCombo.currentData() or "target",
            "overlap": self.overlapSpin.value(),
            "minGcp": self.minGcpSpin.value(),
            "minQc": self.minQcSpin.value(),
            "shared": self.sharedChk.isChecked(),
            "sharedPerEdge": self.sharedEdgeSpin.value(),
            "centerGcp": self.centerGcpChk.isChecked(),
            "density": self.gcpDensitySpin.value(),
            "qcRatio": self.qcRatioSpin.value(),
            "qcDensity": self.qcDensitySpin.value(),
            "gcpApartMode": self.apartModeCombo.currentData() or "auto",
            "gcpApart": self.apartSpin.value(),
            "inset": self.insetSpin.value(),
            "maxLen": self.maxLenSpin.value(),
            "angleMode": "auto" if self.autoAngleChk.isChecked() else "fixed",
            "angle": self.fixedAngleSpin.value(),
            "zones": self.zonesChk.isChecked(),
            "align": self.alignChk.isChecked(),
            "offcut": self.offcutSpin.value(),
            "regular": self.regularChk.isChecked(),
            "regTol": self.regTolSpin.value(),
            "bases": self.basesChk.isChecked(),
            "baseRange": self.baseRangeSpin.value(),
            "corridorWidth": self.corridorWidthSpin.value(),
            "gcpSpacing": self.corridorSpacingSpin.value(),
            "bend": self.corridorBendSpin.value(),
            "camera": self.cameraCombo.currentData() or "p1_35",
            "alt": self.altSpin.value(),
            "front": self.frontSpin.value(),
            "side": self.sideSpin.value(),
            "speed": self.speedSpin.value(),
            "turn": self.turnSpin.value(),
            "overhead": self.overheadSpin.value(),
        }

    def current_layer_spec(self):
        return (
            self.layerCombo.currentLayer(),
            self.selectedOnlyChk.isChecked(),
            self.nameFieldCombo.currentField(),
        )

    def _update_flight_readout(self):
        fp = flight_params({
            "camera": self.cameraCombo.currentData() or "p1_35",
            "alt": self.altSpin.value(),
            "front": self.frontSpin.value(),
            "side": self.sideSpin.value(),
            "speed": self.speedSpin.value(),
        })
        self.flightReadoutLbl.setText(
            f"GSD {fp['gsd']:.2f} cm/px · Swath {fp['across']:.0f}×{fp['along']:.0f} m · "
            f"Lines {fp['lineSp']:.1f} m · Shots {fp['shotSp']:.1f} m · {fp['speed']:.1f} m/s"
        )

    def _refresh_layer_fields(self):
        layer = self.layerCombo.currentLayer()
        self.nameFieldCombo.setLayer(layer if isinstance(layer, QgsVectorLayer) else None)

    def _on_layer_changed(self, layer):
        self._refresh_layer_fields()
        if isinstance(layer, QgsVectorLayer) and not self._export_prefix_edited:
            self.exPrefixEdit.setText(writers.safe_name(layer.name(), "flight_plan"))

    def _on_prefix_edited(self):
        self._export_prefix_edited = True

    def _browse_input_file(self):
        st = QgsSettings()
        start_dir = st.value(_SETTINGS_PREFIX + "last_aoi_dir", "") or ""
        path, _ = QFileDialog.getOpenFileName(
            self, "Open AOI Polygon or Route File", start_dir, _AOI_FILE_FILTER
        )
        if not path:
            return
        st.setValue(_SETTINGS_PREFIX + "last_aoi_dir", os.path.dirname(path))

        base_name = os.path.splitext(os.path.basename(path))[0]
        matches = []
        with contextlib.suppress(Exception):
            sublayers = QgsProviderRegistry.instance().querySublayers(path)
            for sl in sublayers:
                if QgsWkbTypes.geometryType(sl.wkbType()) in (GEOM_POLYGON, GEOM_LINE):
                    matches.append((sl.name() or base_name, sl.uri(), sl.providerKey() or "ogr"))

        if len(matches) > 1:
            names = [m[0] for m in matches]
            chosen, ok = QInputDialog.getItem(
                self,
                APP_NAME,
                "This file contains multiple polygon/line layers. Choose one:",
                names,
                0,
                False,
            )
            if not ok:
                return
            layer_name, uri, provider = matches[names.index(chosen)]
        elif len(matches) == 1:
            layer_name, uri, provider = matches[0]
        else:
            layer_name, uri, provider = base_name, path, "ogr"

        norm_uri = os.path.normcase(os.path.normpath(uri))
        existing = None
        for lyr in QgsProject.instance().mapLayers().values():
            if isinstance(lyr, QgsVectorLayer) and os.path.normcase(os.path.normpath(lyr.source())) == norm_uri:
                existing = lyr
                break

        if existing is not None:
            vl = existing
        else:
            vl = QgsVectorLayer(uri, layer_name, provider)
            if not vl.isValid():
                QMessageBox.warning(self, APP_NAME, f"Could not open vector file:\n{path}")
                return
            if vl.geometryType() not in (GEOM_POLYGON, GEOM_LINE):
                QMessageBox.warning(
                    self,
                    APP_NAME,
                    f"The selected file does not contain polygon or line features:\n{path}",
                )
                return
            QgsProject.instance().addMapLayer(vl)

        self.layerCombo.setLayer(vl)
        self._on_layer_changed(vl)
        self._zoom_to_input_layer()

    def _has_custom_advanced(self):
        return (
            bool(self.nameFieldCombo.currentField())
            or self.modeCombo.currentIndex() != 0
            or abs(self.maxLenSpin.value() - DEFAULTS["maxLen"]) > 1e-6
            or not self.autoAngleChk.isChecked()
            or abs(self.fixedAngleSpin.value() - DEFAULTS["angle"]) > 1e-6
            or self.zonesChk.isChecked() != bool(DEFAULTS["zones"])
            or self.alignChk.isChecked() != bool(DEFAULTS["align"])
            or abs(self.offcutSpin.value() - DEFAULTS["offcut"]) > 1e-6
            or self.regularChk.isChecked() != bool(DEFAULTS["regular"])
            or abs(self.regTolSpin.value() - DEFAULTS["regTol"]) > 1e-6
            or self.centerGcpChk.isChecked() != bool(DEFAULTS["centerGcp"])
            or self.sharedEdgeSpin.value() != int(DEFAULTS["sharedPerEdge"])
            or abs(self.gcpDensitySpin.value() - DEFAULTS["density"]) > 1e-6
            or self.qcRatioSpin.value() != int(DEFAULTS["qcRatio"])
            or abs(self.qcDensitySpin.value() - DEFAULTS["qcDensity"]) > 1e-6
            or self.apartModeCombo.currentIndex() != 0
            or abs(self.apartSpin.value() - DEFAULTS["gcpApart"]) > 1e-6
            or abs(self.insetSpin.value() - DEFAULTS["inset"]) > 1e-6
            or abs(self.baseRangeSpin.value() - DEFAULTS["baseRange"]) > 1e-6
            or abs(self.corridorWidthSpin.value() - DEFAULTS["corridorWidth"]) > 1e-6
            or abs(self.corridorSpacingSpin.value() - DEFAULTS["gcpSpacing"]) > 1e-6
            or abs(self.corridorBendSpin.value() - DEFAULTS["bend"]) > 1e-6
            or abs(self.frontSpin.value() - DEFAULTS["front"]) > 1e-6
            or abs(self.sideSpin.value() - DEFAULTS["side"]) > 1e-6
            or abs(self.speedSpin.value() - DEFAULTS["speed"]) > 1e-6
            or abs(self.turnSpin.value() - DEFAULTS["turn"]) > 1e-6
            or abs(self.overheadSpin.value() - DEFAULTS["overhead"]) > 1e-6
            or not self.loadLinesChk.isChecked()
            or self.loadCoresChk.isChecked()
        )

    def _update_advanced_badge(self, *_):
        if hasattr(self, "setupTabs"):
            self.setupTabs.setTabText(1, "Advanced •" if self._has_custom_advanced() else "Advanced")

    def _reset_advanced(self):
        self.nameFieldCombo.setField("")
        self.modeCombo.setCurrentIndex(0)
        self.maxLenSpin.setValue(DEFAULTS["maxLen"])
        self.autoAngleChk.setChecked(True)
        self.fixedAngleSpin.setValue(DEFAULTS["angle"])
        self.zonesChk.setChecked(DEFAULTS["zones"])
        self.alignChk.setChecked(DEFAULTS["align"])
        self.offcutSpin.setValue(DEFAULTS["offcut"])
        self.regularChk.setChecked(DEFAULTS["regular"])
        self.regTolSpin.setValue(DEFAULTS["regTol"])
        self.centerGcpChk.setChecked(DEFAULTS["centerGcp"])
        self.sharedEdgeSpin.setValue(DEFAULTS["sharedPerEdge"])
        self.gcpDensitySpin.setValue(DEFAULTS["density"])
        self.qcRatioSpin.setValue(DEFAULTS["qcRatio"])
        self.qcDensitySpin.setValue(DEFAULTS["qcDensity"])
        self.apartModeCombo.setCurrentIndex(0)
        self.apartSpin.setValue(DEFAULTS["gcpApart"])
        self.insetSpin.setValue(DEFAULTS["inset"])
        self.baseRangeSpin.setValue(DEFAULTS["baseRange"])
        self.corridorWidthSpin.setValue(DEFAULTS["corridorWidth"])
        self.corridorSpacingSpin.setValue(DEFAULTS["gcpSpacing"])
        self.corridorBendSpin.setValue(DEFAULTS["bend"])
        self.frontSpin.setValue(DEFAULTS["front"])
        self.sideSpin.setValue(DEFAULTS["side"])
        self.speedSpin.setValue(DEFAULTS["speed"])
        self.turnSpin.setValue(DEFAULTS["turn"])
        self.overheadSpin.setValue(DEFAULTS["overhead"])
        self.loadLinesChk.setChecked(True)
        self.loadCoresChk.setChecked(False)
        self._update_advanced_badge()

    def _zoom_to_input_layer(self):
        layer = self.layerCombo.currentLayer()
        canvas = self.iface.mapCanvas() if self.iface else None
        if not isinstance(layer, QgsVectorLayer) or canvas is None:
            return
        ext = layer.boundingBoxOfSelected() if (self.selectedOnlyChk.isChecked() and layer.selectedFeatureCount() > 0) else layer.extent()
        if ext.isEmpty():
            return
        map_crs = canvas.mapSettings().destinationCrs()
        if layer.crs().isValid() and map_crs.isValid() and layer.crs() != map_crs:
            tx = QgsCoordinateTransform(layer.crs(), map_crs, QgsProject.instance().transformContext())
            ext = tx.transformBoundingBox(ext)
        ext.scale(1.15)
        canvas.setExtent(ext)
        canvas.refresh()

    def _reset_defaults(self):
        self.areaSpin.setValue(DEFAULTS["area"])
        self.overlapSpin.setValue(DEFAULTS["overlap"])
        self.minGcpSpin.setValue(DEFAULTS["minGcp"])
        self.minQcSpin.setValue(DEFAULTS["minQc"])
        self.sharedChk.setChecked(DEFAULTS["shared"])
        self.basesChk.setChecked(DEFAULTS["bases"])
        self.cameraCombo.setCurrentIndex(0)
        self.altSpin.setValue(DEFAULTS["alt"])
        self._reset_advanced()

    def _load_settings(self):
        st = QgsSettings()
        self.areaSpin.setValue(float(st.value(_SETTINGS_PREFIX + "area", DEFAULTS["area"])))
        self.overlapSpin.setValue(float(st.value(_SETTINGS_PREFIX + "overlap", DEFAULTS["overlap"])))
        self.minGcpSpin.setValue(int(st.value(_SETTINGS_PREFIX + "minGcp", DEFAULTS["minGcp"])))
        self.minQcSpin.setValue(int(st.value(_SETTINGS_PREFIX + "minQc", DEFAULTS["minQc"])))
        self.altSpin.setValue(float(st.value(_SETTINGS_PREFIX + "alt", DEFAULTS["alt"])))
        folder = st.value(_SETTINGS_PREFIX + "export_folder", "")
        if isinstance(folder, str) and folder:
            self.exFolderEdit.setText(folder)
        pinned = str(st.value(_SETTINGS_PREFIX + "pinned_on_top", "false")).lower() == "true"
        if pinned:
            self._set_pinned_on_top(True)

    def _save_settings(self):
        st = QgsSettings()
        st.setValue(_SETTINGS_PREFIX + "area", self.areaSpin.value())
        st.setValue(_SETTINGS_PREFIX + "overlap", self.overlapSpin.value())
        st.setValue(_SETTINGS_PREFIX + "minGcp", self.minGcpSpin.value())
        st.setValue(_SETTINGS_PREFIX + "minQc", self.minQcSpin.value())
        st.setValue(_SETTINGS_PREFIX + "alt", self.altSpin.value())
        if self.exFolderEdit.text().strip():
            st.setValue(_SETTINGS_PREFIX + "export_folder", self.exFolderEdit.text().strip())

    # ------------------------------------------------------------------
    # Planning Execution
    # ------------------------------------------------------------------
    def run_plan(self):
        if self._active_task is not None:
            return
        layer, sel_only, name_field = self.current_layer_spec()
        if not isinstance(layer, QgsVectorLayer):
            QMessageBox.information(self, "No AOI Layer", "Select a polygon or line layer first.")
            return

        features, src_crs, warnings = extract_layer_features(
            layer, selected_only=sel_only, name_field=name_field
        )
        if not features:
            QMessageBox.warning(
                self,
                "Empty Selection",
                "\n".join(warnings) if warnings else "No valid polygons or lines found in the layer.",
            )
            return

        # Compute centroid for Output CRS Top-3 recommendations (shown only in Export/Points)
        lons, lats = [], []
        for f in features:
            for part in f.get("parts") or ():
                pts = part[0] if f["geom"] == "polygon" else part
                for pt in pts:
                    lons.append(pt[0])
                    lats.append(pt[1])
        if lons and lats:
            self._populate_crs_combos(sum(lons) / len(lons), sum(lats) / len(lats))

        params = self.collect_params()
        self._save_settings()
        self._plan_params = params
        self._target_crs = src_crs if (src_crs is not None and src_crs.isValid()) else QgsProject.instance().crs()
        self._group_name = f"{layer.name()} — Flight Plan"

        self._set_busy(True)
        task = PlanMissionTask(features, params, self._pins)
        task.progressChanged.connect(lambda p: self.progressBar.setValue(int(p)))
        task.planCompleted.connect(self._on_plan_completed)
        task.planFailed.connect(self._on_plan_failed)
        self._active_task = task
        QgsApplication.taskManager().addTask(task)

    def _cancel_plan(self):
        if self._active_task is not None:
            self._active_task.cancel()

    def _set_busy(self, on):
        self.planBtn.setEnabled(not on)
        self.resetBtn.setEnabled(not on)
        self.cancelBtn.setVisible(on)
        self.progressBar.setVisible(on)
        if not on:
            self.progressBar.setValue(0)

    def _on_plan_failed(self, msg):
        self._active_task = None
        self._set_busy(False)
        if msg and msg != "Planning cancelled.":
            QMessageBox.warning(self, "Planning Failed", msg)

    def _on_plan_completed(self, result):
        self._active_task = None
        self._set_busy(False)
        grid_key = self.exCrsCombo.currentData() or self.ptCrsCombo.currentData() or "psd93-utm40"
        load_plan_to_qgis(
            result,
            self._plan_params,
            grid_key=grid_key,
            target_crs=self._target_crs,
            group_name=self._group_name,
            include_cores=self.loadCoresChk.isChecked(),
            include_lines=self.loadLinesChk.isChecked(),
        )
        self.apply_plan(result, self._plan_params, grid_key, self._target_crs)
        if self.iface:
            st = result.get("stats") or {}
            self.iface.messageBar().pushMessage(
                "Flight Planner",
                f"Planned {st.get('segments', 0)} segments, {st.get('gcp', 0)} GCP ({st.get('sharedGcp', 0)} shared), "
                f"{st.get('qc', 0)} QC, {st.get('bases', 0)} bases.",
                level=MSG_SUCCESS,
                duration=4,
            )

    def apply_plan(self, result, params, grid_key="psd93-utm40", target_crs=None):
        self._plan = result
        self._plan_params = dict(params or DEFAULTS)
        if target_crs is not None:
            self._target_crs = target_crs

        for combo in (self.ptCrsCombo, self.exCrsCombo):
            idx = combo.findData(grid_key)
            if idx >= 0:
                combo.blockSignals(True)
                combo.setCurrentIndex(idx)
                combo.blockSignals(False)

        st = result.get("stats") or {}
        warn_count = st.get("flagged", 0)
        warn_txt = f" · {warn_count} to check" if warn_count else ""
        self.summaryLbl.setText(
            f"<b>{st.get('segments', 0)}</b> blocks ({st.get('area', 0.0) / 1e6:.2f} km²) · "
            f"<b>{st.get('gcp', 0)}</b> GCP ({st.get('sharedGcp', 0)} shared) · "
            f"<b>{st.get('qc', 0)}</b> QC · <b>{st.get('bases', 0)}</b> bases · "
            f"{st.get('minutes', 0.0):.0f} min · {st.get('gsd', 0.0):.2f} cm GSD{warn_txt}"
        )
        self.exportGoBtn.setEnabled(bool(result.get("segments")))
        self._render_segments_table()
        self._render_points_table()

    # ------------------------------------------------------------------
    # Segments Tab
    # ------------------------------------------------------------------
    def _set_seg_filter(self, key):
        self._seg_filter = key
        for k, btn in self.segFilterBtns.items():
            btn.setChecked(k == key)
        self._render_segments_table()

    def _render_segments_table(self):
        segs = (self._plan or {}).get("segments") or []
        q = self.segSearchEdit.text().strip().lower()
        rev_count = sum(1 for s in segs if s["name"] in self._reviewed)
        self.rvProgLbl.setText(f"{rev_count} / {len(segs)} reviewed")

        rows = []
        for s in segs:
            has_flag = any(fl[0] in ("err", "warn") for fl in (s.get("flags") or ()))
            is_rev = s["name"] in self._reviewed
            if self._seg_filter == "check" and not has_flag:
                continue
            if self._seg_filter == "open" and is_rev:
                continue
            if q and q not in s["name"].lower():
                continue
            rows.append(s)

        self.segTable.setRowCount(len(rows))
        for r_idx, s in enumerate(rows):
            has_err = any(fl[0] == "err" for fl in (s.get("flags") or ()))
            has_warn = any(fl[0] == "warn" for fl in (s.get("flags") or ()))
            status = "Check" if (has_err or has_warn) else ("Done" if s["name"] in self._reviewed else "Open")
            est = s.get("est") or {}
            vals = (
                s["name"],
                f"{s['area'] / 1e6:.3f}",
                str(s["gcp"]),
                str(s["qc"]),
                str(est.get("lines", 0)),
                f"{est.get('minutes', 0.0):.0f}",
                status,
            )
            for c_idx, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                if c_idx == 0:
                    item.setData(USER_ROLE, s)
                item.setTextAlignment(ALIGN_RIGHT if c_idx in (1, 2, 3, 4, 5) else ALIGN_LEFT)
                self.segTable.setItem(r_idx, c_idx, item)

    def _on_segment_selected(self):
        items = self.segTable.selectedItems()
        if not items:
            self.markReviewedBtn.setEnabled(False)
            return
        seg = items[0].data(USER_ROLE)
        if not isinstance(seg, dict):
            return
        self._sel_seg_id = seg["name"]
        self.markReviewedBtn.setEnabled(True)
        is_rev = seg["name"] in self._reviewed
        self.markReviewedBtn.setText("Unmark reviewed" if is_rev else "Mark reviewed")

        est = seg["est"]
        flags_txt = "; ".join(t for _, t in (seg.get("flags") or ()))
        self.segDetailLbl.setText(
            f"<b>{seg['name']}</b> · {seg['dims'][0]:.0f}×{seg['dims'][1]:.0f} m · "
            f"course {est['course']:.0f}° · {est['lines']} lines · {est['photos']} photos · "
            f"base {seg.get('station') or '—'}"
            + (f"<br><i>{flags_txt}</i>" if flags_txt else "")
        )
        self._zoom_and_flash_segment(seg)

    def _toggle_selected_reviewed(self):
        if not self._sel_seg_id:
            return
        if self._sel_seg_id in self._reviewed:
            self._reviewed.remove(self._sel_seg_id)
        else:
            self._reviewed.add(self._sel_seg_id)
        is_rev = self._sel_seg_id in self._reviewed
        self.markReviewedBtn.setText("Unmark reviewed" if is_rev else "Mark reviewed")
        self._render_segments_table()

    def _zoom_and_flash_segment(self, seg):
        canvas = self.iface.mapCanvas() if self.iface else None
        if canvas is None or not seg.get("fly"):
            return
        map_crs = canvas.mapSettings().destinationCrs()
        wgs = QgsCoordinateReferenceSystem("EPSG:4326")
        tx = QgsCoordinateTransform(wgs, map_crs, QgsProject.instance().transformContext()) if map_crs.isValid() else None
        geom = rings_to_qgs_poly(seg["fly"], tx)
        rect = geom.boundingBox()
        rect.scale(1.25)
        canvas.setExtent(rect)
        canvas.refresh()
        if hasattr(canvas, "flashGeometries"):
            canvas.flashGeometries([geom], map_crs, QColor("#2563eb"), 450)

    # ------------------------------------------------------------------
    # Points Tab & Canvas Pin Tool
    # ------------------------------------------------------------------
    def _toggle_pick_tool(self, kind, on):
        canvas = self.iface.mapCanvas() if self.iface else None
        if on:
            other = self.addQcBtn if kind == "gcp" else self.addGcpBtn
            other.blockSignals(True)
            other.setChecked(False)
            other.blockSignals(False)
            if canvas is None:
                return
            if self._map_tool is None:
                self._prev_map_tool = canvas.mapTool()
                self._map_tool = PointPickMapTool(canvas, kind)
                self._map_tool.pointPicked.connect(self._on_canvas_point_picked)
                self._map_tool.cancelled.connect(self._deactivate_pick_tool)
            else:
                self._map_tool.set_kind(kind)
            canvas.setMapTool(self._map_tool)
        elif not self.addGcpBtn.isChecked() and not self.addQcBtn.isChecked():
            self._deactivate_pick_tool()

    def _deactivate_pick_tool(self):
        for btn in (self.addGcpBtn, self.addQcBtn):
            btn.blockSignals(True)
            btn.setChecked(False)
            btn.blockSignals(False)
        canvas = self.iface.mapCanvas() if self.iface else None
        if canvas is not None and self._map_tool is not None and canvas.mapTool() is self._map_tool:
            if self._prev_map_tool is not None:
                canvas.setMapTool(self._prev_map_tool)
            else:
                canvas.unsetMapTool(self._map_tool)

    def _on_canvas_point_picked(self, lon, lat, kind):
        self._pin_seq += 1
        self._pins.append({"id": f"pin-{self._pin_seq}", "kind": kind, "lon": lon, "lat": lat})
        self._update_pin_badge()
        self.run_plan()

    def _clear_manual_pins(self):
        self._pins = []
        self._update_pin_badge()
        if self._plan is not None:
            self.run_plan()

    def _update_pin_badge(self):
        n = len(self._pins)
        self.clearPinsBtn.setText(f"Clear pins ({n})")
        self.clearPinsBtn.setEnabled(n > 0)

    def _set_pt_filter(self, key):
        self._pt_filter = key
        for k, btn in self.ptFilterBtns.items():
            btn.setChecked(k == key)
        self._render_points_table()

    def _on_pt_crs_changed(self):
        self._render_points_table()

    def _filtered_points_rows(self):
        P = self._plan or {}
        segs = P.get("segments") or []
        if not segs:
            return []
        seg_name_by_id = {s["id"]: s["name"] for s in segs}
        pts = [dict(p) for p in (P.get("points") or [])] + [dict(b, kind="base") for b in (P.get("bases") or [])]
        grid_key = self.ptCrsCombo.currentData() or "psd93-utm40"
        first_pt = segs[0]["fly"][0][0]
        grid_crs = crsmod.export_crs(grid_key, first_pt[0], first_pt[1])
        q = self.ptSearchEdit.text().strip().lower()

        rows = []
        for p in pts:
            kind = p["kind"]
            if self._pt_filter != "all" and kind != self._pt_filter:
                continue
            seg_names = " ".join(seg_name_by_id[i] for i in (p.get("segs") or ()) if i in seg_name_by_id)
            if q and q not in p["name"].lower() and q not in seg_names.lower():
                continue
            e_val, n_val = grid_crs.from_wgs84(p["lon"], p["lat"])
            rows.append((
                p,
                p["name"],
                writers.TYPE_LABEL.get(kind, kind),
                f"{e_val:.3f}",
                f"{n_val:.3f}",
                f"{p['lat']:.7f}",
                f"{p['lon']:.7f}",
                seg_names,
            ))
        return rows

    def _render_points_table(self):
        rows = self._filtered_points_rows()
        self.ptTable.setRowCount(len(rows))
        for r_idx, row in enumerate(rows):
            pt_obj = row[0]
            for c_idx, txt in enumerate(row[1:]):
                item = QTableWidgetItem(txt)
                if c_idx == 0:
                    item.setData(USER_ROLE, pt_obj)
                item.setTextAlignment(ALIGN_RIGHT if c_idx in (2, 3, 4, 5) else ALIGN_LEFT)
                self.ptTable.setItem(r_idx, c_idx, item)

    def _on_point_selected(self):
        items = self.ptTable.selectedItems()
        if not items:
            return
        pt_obj = items[0].data(USER_ROLE)
        if not isinstance(pt_obj, dict):
            return
        canvas = self.iface.mapCanvas() if self.iface else None
        if canvas is None:
            return
        map_crs = canvas.mapSettings().destinationCrs()
        wgs = QgsCoordinateReferenceSystem("EPSG:4326")
        tx = QgsCoordinateTransform(wgs, map_crs, QgsProject.instance().transformContext()) if map_crs.isValid() else None
        geom = pt_to_qgs(pt_obj["lon"], pt_obj["lat"], tx)
        pt = geom.asPoint()
        cur = canvas.extent()
        half_w = min(cur.width() * 0.5, 450.0 if (map_crs.isValid() and not map_crs.isGeographic()) else 0.004)
        half_h = min(cur.height() * 0.5, 450.0 if (map_crs.isValid() and not map_crs.isGeographic()) else 0.004)
        canvas.setExtent(QgsRectangle(pt.x() - half_w, pt.y() - half_h, pt.x() + half_w, pt.y() + half_h))
        canvas.refresh()
        if hasattr(canvas, "flashGeometries"):
            canvas.flashGeometries([geom], map_crs, QColor("#dc2626"), 450)

    def _copy_points_table(self):
        rows = self._filtered_points_rows()
        if not rows:
            return
        lines = ["Name\tType\tEasting\tNorthing\tLat\tLon\tSegments"]
        for row in rows:
            lines.append("\t".join(row[1:]))
        QApplication.clipboard().setText("\n".join(lines))
        if self.iface:
            self.iface.messageBar().pushMessage(
                "Flight Planner", f"Copied {len(rows)} control point rows.", level=MSG_INFO, duration=2
            )

    # ------------------------------------------------------------------
    # Overlap & Post-flight EO Check Tab
    # ------------------------------------------------------------------
    def _browse_eo_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "Open Post-Flight EO CSV", "", "CSV / Text files (*.csv *.txt *.tsv);;All files (*.*)"
        )
        if path:
            self.eoFileEdit.setText(path)

    def _run_overlap_analysis(self):
        if self._overlap_task is not None:
            return
        params = self.collect_params()
        cam = wpml.camera_of(params)
        dem_layer = self.demCombo.currentLayer()
        dem_sampler = make_qgis_dem_sampler(dem_layer) if isinstance(dem_layer, QgsRasterLayer) else None
        ground_z = self.eoGroundZSpin.value() if self.ovPostRadio.isChecked() else 0.0

        bounds_polys = None
        if self._plan and self._plan.get("segments"):
            bounds_polys = [s["fly"] for s in self._plan["segments"] if s.get("fly")]

        if self.ovPostRadio.isChecked():
            eo_path = self.eoFileEdit.text().strip()
            if not eo_path or not os.path.isfile(eo_path):
                QMessageBox.information(self, "No EO File", "Choose a valid post-flight EO CSV file first.")
                return
            with open(eo_path, encoding="utf-8", errors="replace") as fh:
                txt = fh.read()
            parsed = overlap_mod.parse_eo_csv(
                txt,
                crs_key=self.eoCrsCombo.currentData() or "wgs84-geo",
                default_alt=params["alt"],
                ground_z=ground_z,
            )
            stations = parsed["stations"]
            if not stations:
                QMessageBox.warning(self, "EO Parse Failed", "\n".join(parsed["warnings"]) or "No valid EO stations found.")
                return
        else:
            if not self._plan or not self._plan.get("segments"):
                QMessageBox.information(self, "No Plan Yet", "Run Plan Survey first before running pre-flight overlap.")
                return
            segs_in = self._plan["segments"]
            if self.ovSelectedSegChk.isChecked() and self._sel_seg_id:
                picked = [s for s in segs_in if s["name"] == self._sel_seg_id]
                if picked:
                    segs_in = picked
                    bounds_polys = [s["fly"] for s in picked if s.get("fly")]
            stations = overlap_mod.generate_preflight_stations(
                segs_in,
                params,
                dem_sampler=dem_sampler,
                terrain_follow=self.ovTerrainFollowChk.isChecked(),
            )

        cell_m = self.ovCellSpin.value() if self.ovCellSpin.value() > 0 else None
        compute_rasters = self.ovHeatmapChk.isChecked() or self.ovGsdChk.isChecked()
        self.ovRunBtn.setEnabled(False)
        self.progressBar.setVisible(True)
        task = OverlapAnalysisTask(stations, cam, cell_m, bounds_polys, dem_sampler, ground_z, compute_rasters=compute_rasters)
        task.progressChanged.connect(lambda p: self.progressBar.setValue(int(p)))
        task.analysisCompleted.connect(self._on_overlap_completed)
        task.analysisFailed.connect(self._on_overlap_failed)
        self._overlap_task = task
        QgsApplication.taskManager().addTask(task)

    def _on_overlap_failed(self, msg):
        self._overlap_task = None
        self.ovRunBtn.setEnabled(True)
        self.progressBar.setVisible(False)
        self.progressBar.setValue(0)
        QMessageBox.warning(self, "Overlap Analysis Failed", msg)

    def _on_overlap_completed(self, analysis):
        self._overlap_task = None
        self.ovRunBtn.setEnabled(True)
        self.progressBar.setVisible(False)
        self.progressBar.setValue(0)

        st = analysis["stats"]
        if st.get("width", 0) > 0:
            self.ovKpiLbl.setText(
                f"<b>{st['stations']}</b> stations · Grid {st['width']}×{st['height']} ({st['cell_m']:.1f} m) · "
                f"Mean overlap: <b>{st['mean_overlap']:.1f}</b> imgs (min {st['min_overlap']}, max {st['max_overlap']})<br>"
                f"Coverage ≥3 imgs: <b>{st['pct_ge_3']:.1f}%</b> · ≥5 imgs: <b>{st['pct_ge_5']:.1f}%</b> · "
                f"GSD: <b>{st['gsd_min_cm']:.2f}–{st['gsd_max_cm']:.2f} cm/px</b> (mean {st['gsd_mean_cm']:.2f})"
            )
        else:
            self.ovKpiLbl.setText(
                f"<b>{st['stations']}</b> camera stations · "
                f"GSD: <b>{st['gsd_min_cm']:.2f}–{st['gsd_max_cm']:.2f} cm/px</b> (mean {st['gsd_mean_cm']:.2f})"
            )
        out_dir = self.exFolderEdit.text().strip()
        prefix = self.exPrefixEdit.text().strip() or "flight_plan"
        load_overlap_analysis_to_qgis(
            analysis,
            target_crs=self._target_crs,
            group_name=self._group_name,
            load_centers=self.ovCentersChk.isChecked(),
            load_footprints=self.ovFootprintsChk.isChecked(),
            footprint_stride=self.ovFpStrideSpin.value(),
            load_overlap=self.ovHeatmapChk.isChecked(),
            load_gsd=self.ovGsdChk.isChecked(),
            out_dir=out_dir if os.path.isdir(out_dir) else None,
            prefix=prefix,
        )
        if self.iface:
            self.iface.messageBar().pushMessage(
                "Flight Planner",
                f"Loaded overlap & GSD layers ({st['stations']} stations, mean {st['mean_overlap']:.1f} imgs).",
                level=MSG_SUCCESS,
                duration=4,
            )

    # ------------------------------------------------------------------
    # Export / WPML Tab
    # ------------------------------------------------------------------
    def _browse_export_folder(self):
        folder = QFileDialog.getExistingDirectory(self, "Choose export folder", self.exFolderEdit.text().strip())
        if folder:
            self.exFolderEdit.setText(folder)
            self._save_settings()

    def _open_export_folder(self):
        folder = self.exFolderEdit.text().strip()
        if folder and os.path.isdir(folder):
            QDesktopServices.openUrl(QUrl.fromLocalFile(folder))
        else:
            QMessageBox.information(self, "No Folder", "Choose an existing folder first.")

    def _do_export(self):
        if not self._plan or not self._plan.get("segments"):
            return
        folder = self.exFolderEdit.text().strip()
        if not folder:
            self._browse_export_folder()
            folder = self.exFolderEdit.text().strip()
            if not folder:
                return
        prefix = self.exPrefixEdit.text().strip() or "flight_plan"
        payload = {
            "folder": folder,
            "name": prefix,
            "crs": self.exCrsCombo.currentData() or "psd93-utm40",
            "csvLayout": self.exLayoutCombo.currentData() or "standard",
            "outputs": {
                "wpmlKmz": self.outWpmlChk.isChecked(),
                "segments": self.outSegsChk.isChecked(),
                "pointsCsv": self.outCsvChk.isChecked(),
                "pointsKml": self.outKmlChk.isChecked(),
                "summary": self.outSummaryChk.isChecked(),
                "settings": self.outSettingsChk.isChecked(),
            },
            "wpml": {
                "aircraft": self.wpmlAircraftCombo.currentData() or "m350_p1",
                "gimbalPitch": self.wpmlPitchSpin.value(),
                "finishAction": self.wpmlFinishCombo.currentData() or "goHome",
            },
            "params": self._plan_params,
            "segments": self._plan["segments"],
            "points": self._plan["points"],
            "bases": self._plan.get("bases") or [],
        }
        try:
            res = writers.export_plan(payload, overwrite=False)
            if res.get("exists"):
                n = len(res["exists"])
                ans = QMessageBox.question(
                    self,
                    "Replace Existing Export?",
                    f"{n} file(s) already exist in:\n{res['folder']}\n\nOverwrite them?",
                )
                if ans != QMessageBox.StandardButton.Yes:
                    return
                res = writers.export_plan(payload, overwrite=True)
            self._save_settings()
            self.exResultLbl.setText(f"Wrote {len(res['written'])} file(s) to {res['folder']}")
        except writers.ExportError as exc:
            self.exResultLbl.setText(f"Export failed: {exc}")
            QMessageBox.warning(self, "Export Failed", str(exc))

    def closeEvent(self, event):
        self._deactivate_pick_tool()
        super().closeEvent(event)

    def cleanup(self):
        self._deactivate_pick_tool()
        if self._active_task is not None:
            with contextlib.suppress(RuntimeError):
                self._active_task.cancel()
            self._active_task = None
        if self._overlap_task is not None:
            with contextlib.suppress(RuntimeError):
                self._overlap_task.cancel()
            self._overlap_task = None
        if self._dock is not None:
            if self._is_docked:
                with contextlib.suppress(RuntimeError):
                    self._dock.setWidget(None)
                    self._outer_layout.addWidget(self._body)
                self._is_docked = False
            if self.iface is not None:
                with contextlib.suppress(RuntimeError):
                    self.iface.removeDockWidget(self._dock)
            with contextlib.suppress(RuntimeError):
                self._dock.close()
                self._dock.deleteLater()
            self._dock = None
