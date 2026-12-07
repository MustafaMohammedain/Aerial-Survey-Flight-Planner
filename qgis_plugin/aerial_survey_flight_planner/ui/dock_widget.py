# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Mustafa Mohammedain
"""Option 1 — Native QGIS Dock Panel modeled on the standalone Flight Planner UI."""

import contextlib
import os
import traceback

from qgis.core import (
    QgsApplication,
    QgsCoordinateReferenceSystem,
    QgsCoordinateTransform,
    QgsProject,
    QgsRectangle,
    QgsSettings,
    QgsTask,
    QgsVectorLayer,
)
from qgis.gui import QgsCollapsibleGroupBox, QgsFieldComboBox, QgsMapLayerComboBox
from qgis.PyQt.QtCore import QSize, QUrl, pyqtSignal
from qgis.PyQt.QtGui import QColor, QDesktopServices
from qgis.PyQt.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDockWidget,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QMessageBox,
    QProgressBar,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QTableWidget,
    QTableWidgetItem,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..core import __version__, crs as crsmod, writers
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
    HEADER_RESIZE_CONTENTS,
    HEADER_STRETCH,
    LAYER_FILTER_POLY_LINE,
    MSG_INFO,
    MSG_SUCCESS,
    MSG_WARNING,
    NO_EDIT_TRIGGERS,
    SELECT_ROWS,
    SINGLE_SELECTION,
    USER_ROLE,
    log_message,
    plugin_icon,
)
from .layer_io import extract_layer_features, load_plan_to_qgis, pt_to_qgs, rings_to_qgs_poly
from .map_tools import PointPickMapTool

_SETTINGS_PREFIX = "aerial_survey_flight_planner/"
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
_GRID_OPTIONS = (
    ("psd93-utm40", "PSD93 / UTM 40N (EPSG:3440)"),
    ("psd93-utm39", "PSD93 / UTM 39N (EPSG:3439)"),
    ("wgs84-utm", "WGS 84 / UTM (auto zone)"),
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
        super().__init__("Aerial Survey Flight Planner", QgsTask.CanCancel)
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


class FlightPlannerDockWidget(QDockWidget):
    """Dockable panel mirroring the standalone Flight Planner setup, tables, and export."""

    openWebUiRequested = pyqtSignal()
    openProcessingRequested = pyqtSignal()

    def __init__(self, iface, parent=None):
        super().__init__("Aerial Survey Flight Planner", parent or (iface.mainWindow() if iface else None))
        self.setObjectName("AerialSurveyFlightPlannerDock")
        self.iface = iface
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
        self._map_tool = None
        self._prev_map_tool = None
        self._export_prefix_edited = False

        self._build_ui()
        self._load_settings()
        self._update_flight_readout()
        self._refresh_layer_fields()

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------
    def _build_ui(self):
        container = QWidget(self)
        root = QVBoxLayout(container)
        root.setContentsMargins(8, 8, 8, 8)
        root.setSpacing(6)

        # Header row
        hdr = QHBoxLayout()
        hdr.setSpacing(6)
        icon_lbl = QLabel()
        ic = plugin_icon()
        if not ic.isNull():
            icon_lbl.setPixmap(ic.pixmap(QSize(20, 20)))
        title_lbl = QLabel(f"<b>Flight Planner</b> <small>v{__version__}</small>")
        self.webUiBtn = QPushButton("Web UI")
        self.webUiBtn.setToolTip("Open the embedded Standalone Web UI synced with QGIS layers")
        self.procBtn = QPushButton("Processing...")
        self.procBtn.setToolTip("Open the Processing Toolbox algorithm (for Batch / Model Designer)")
        hdr.addWidget(icon_lbl)
        hdr.addWidget(title_lbl, 1)
        hdr.addWidget(self.webUiBtn)
        hdr.addWidget(self.procBtn)
        root.addLayout(hdr)

        # Live summary banner
        self.summaryLbl = QLabel("Choose a polygon or route layer and click Plan Survey.")
        self.summaryLbl.setWordWrap(True)
        self.summaryLbl.setFrameShape(QFrame.Shape.StyledPanel if hasattr(QFrame, "Shape") else QFrame.StyledPanel)
        self.summaryLbl.setContentsMargins(6, 4, 6, 4)
        root.addWidget(self.summaryLbl)

        # Main Tabs
        self.tabs = QTabWidget()
        self.tabs.addTab(self._build_setup_tab(), "Setup")
        self.tabs.addTab(self._build_segments_tab(), "Segments")
        self.tabs.addTab(self._build_points_tab(), "Points")
        self.tabs.addTab(self._build_export_tab(), "Export")
        root.addWidget(self.tabs, 1)

        # Bottom Action Footer
        self.progressBar = QProgressBar()
        self.progressBar.setRange(0, 100)
        self.progressBar.setVisible(False)
        self.progressBar.setFixedHeight(10)
        root.addWidget(self.progressBar)

        foot = QHBoxLayout()
        foot.setSpacing(6)
        self.resetBtn = QPushButton("Reset")
        self.resetBtn.setToolTip("Reset planning parameters to defaults")
        self.cancelBtn = QPushButton("Cancel")
        self.cancelBtn.setVisible(False)
        self.planBtn = QPushButton("Plan Survey")
        self.planBtn.setDefault(True)
        self.planBtn.setStyleSheet("font-weight: 600; padding: 5px 12px;")
        foot.addWidget(self.resetBtn)
        foot.addStretch(1)
        foot.addWidget(self.cancelBtn)
        foot.addWidget(self.planBtn)
        root.addLayout(foot)

        self.setWidget(container)

        # Connections
        self.webUiBtn.clicked.connect(self.openWebUiRequested.emit)
        self.procBtn.clicked.connect(self.openProcessingRequested.emit)
        self.resetBtn.clicked.connect(self._reset_defaults)
        self.planBtn.clicked.connect(self.run_plan)
        self.cancelBtn.clicked.connect(self._cancel_plan)

    def _build_setup_tab(self):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame if hasattr(QFrame, "Shape") else QFrame.NoFrame)

        body = QWidget()
        lay = QVBoxLayout(body)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.setSpacing(8)

        # --- Area of Interest ---
        aoi_box = QGroupBox("Area of interest")
        aoi_form = QFormLayout(aoi_box)
        aoi_form.setSpacing(5)
        layer_row = QHBoxLayout()
        self.layerCombo = QgsMapLayerComboBox()
        self.layerCombo.setFilters(LAYER_FILTER_POLY_LINE)
        self.zoomLayerBtn = QPushButton("Zoom")
        self.zoomLayerBtn.setFixedWidth(54)
        layer_row.addWidget(self.layerCombo, 1)
        layer_row.addWidget(self.zoomLayerBtn)
        aoi_form.addRow("Layer", layer_row)

        self.selectedOnlyChk = QCheckBox("Selected features only")
        aoi_form.addRow("", self.selectedOnlyChk)

        self.nameFieldCombo = QgsFieldComboBox()
        self.nameFieldCombo.setAllowEmptyFieldName(True)
        aoi_form.addRow("Name field", self.nameFieldCombo)
        lay.addWidget(aoi_box)

        # --- Segments ---
        seg_box = QgsCollapsibleGroupBox("Segments")
        seg_form = QFormLayout(seg_box)
        seg_form.setSpacing(5)
        self.areaSpin = self._dbl_spin(0.01, 500.0, DEFAULTS["area"], 2, 0.1)
        self.modeCombo = QComboBox()
        for key, label in _MODE_OPTIONS:
            self.modeCombo.addItem(label, key)
        self.overlapSpin = self._dbl_spin(0.0, 500.0, DEFAULTS["overlap"], 1, 5.0)
        seg_form.addRow("Segment size (km²)", self.areaSpin)
        seg_form.addRow("Sizing rule", self.modeCombo)
        seg_form.addRow("Overlap (m)", self.overlapSpin)

        seg_adv = QgsCollapsibleGroupBox("Advanced")
        seg_adv.setCollapsed(True)
        seg_adv_f = QFormLayout(seg_adv)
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
        seg_adv_f.addRow("Longest side (m)", self.maxLenSpin)
        seg_adv_f.addRow("", self.autoAngleChk)
        seg_adv_f.addRow("Fixed azimuth (°)", self.fixedAngleSpin)
        seg_adv_f.addRow("", self.zonesChk)
        seg_adv_f.addRow("", self.alignChk)
        seg_adv_f.addRow("Join offcuts < (%)", self.offcutSpin)
        seg_adv_f.addRow("", self.regularChk)
        seg_adv_f.addRow("Max move-out (m)", self.regTolSpin)
        seg_form.addRow(seg_adv)
        lay.addWidget(seg_box)

        # --- Ground Control ---
        ctl_box = QgsCollapsibleGroupBox("Ground control")
        ctl_form = QFormLayout(ctl_box)
        ctl_form.setSpacing(5)
        self.minGcpSpin = self._int_spin(0, 50, DEFAULTS["minGcp"])
        self.minQcSpin = self._int_spin(0, 50, DEFAULTS["minQc"])
        self.sharedChk = QCheckBox("Share GCPs between neighbours")
        self.sharedChk.setChecked(DEFAULTS["shared"])
        ctl_form.addRow("GCPs per segment", self.minGcpSpin)
        ctl_form.addRow("QC points per segment", self.minQcSpin)
        ctl_form.addRow("", self.sharedChk)

        ctl_adv = QgsCollapsibleGroupBox("Advanced")
        ctl_adv.setCollapsed(True)
        ctl_adv_f = QFormLayout(ctl_adv)
        self.sharedEdgeSpin = self._int_spin(0, 9, DEFAULTS["sharedPerEdge"])
        self.centerGcpChk = QCheckBox("Anchor GCP in centre (compact 4+)")
        self.centerGcpChk.setChecked(DEFAULTS["centerGcp"])
        self.gcpDensitySpin = self._dbl_spin(0.0, 100.0, DEFAULTS["density"], 1, 0.5)
        self.qcRatioSpin = self._int_spin(0, 50, DEFAULTS["qcRatio"])
        self.qcDensitySpin = self._dbl_spin(0.0, 100.0, DEFAULTS["qcDensity"], 1, 0.5)
        self.apartModeCombo = QComboBox()
        for key, label in _APART_OPTIONS:
            self.apartModeCombo.addItem(label, key)
        self.apartSpin = self._dbl_spin(0.0, 5000.0, DEFAULTS["gcpApart"], 0, 50.0)
        self.insetSpin = self._dbl_spin(0.0, 1000.0, DEFAULTS["inset"], 0, 10.0)
        self.corridorWidthSpin = self._dbl_spin(1.0, 5000.0, DEFAULTS["corridorWidth"], 0, 20.0)
        self.corridorSpacingSpin = self._dbl_spin(20.0, 10000.0, DEFAULTS["gcpSpacing"], 0, 50.0)
        self.corridorBendSpin = self._dbl_spin(1.0, 180.0, DEFAULTS["bend"], 0, 5.0)
        ctl_adv_f.addRow("Shared / common edge", self.sharedEdgeSpin)
        ctl_adv_f.addRow("", self.centerGcpChk)
        ctl_adv_f.addRow("Min GCP / km² (0=off)", self.gcpDensitySpin)
        ctl_adv_f.addRow("1 QC per N GCPs (0=off)", self.qcRatioSpin)
        ctl_adv_f.addRow("Min QC / km² (0=off)", self.qcDensitySpin)
        ctl_adv_f.addRow("Min GCP spacing", self.apartModeCombo)
        ctl_adv_f.addRow("Fixed spacing (m)", self.apartSpin)
        ctl_adv_f.addRow("Edge inset (m)", self.insetSpin)
        ctl_adv_f.addRow("Corridor width (m)", self.corridorWidthSpin)
        ctl_adv_f.addRow("Corridor GCP step (m)", self.corridorSpacingSpin)
        ctl_adv_f.addRow("Bend extra GCP (°)", self.corridorBendSpin)
        ctl_form.addRow(ctl_adv)
        lay.addWidget(ctl_box)

        # --- RTK Base ---
        base_box = QgsCollapsibleGroupBox("RTK base")
        base_form = QFormLayout(base_box)
        base_form.setSpacing(5)
        self.basesChk = QCheckBox("Place D-RTK base stations")
        self.basesChk.setChecked(DEFAULTS["bases"])
        self.baseRangeSpin = self._dbl_spin(0.1, 50.0, DEFAULTS["baseRange"], 1, 0.5)
        base_form.addRow("", self.basesChk)
        base_form.addRow("Base range (km)", self.baseRangeSpin)
        lay.addWidget(base_box)

        # --- Flight Check ---
        fl_box = QgsCollapsibleGroupBox("Flight check")
        fl_form = QFormLayout(fl_box)
        fl_form.setSpacing(5)
        self.cameraCombo = QComboBox()
        for key in _CAMERA_KEYS:
            self.cameraCombo.addItem(CAMERAS[key]["label"], key)
        self.altSpin = self._dbl_spin(10.0, 1500.0, DEFAULTS["alt"], 0, 10.0)
        self.flightReadoutLbl = QLabel("")
        self.flightReadoutLbl.setWordWrap(True)
        fl_form.addRow("Camera", self.cameraCombo)
        fl_form.addRow("Altitude (m AGL)", self.altSpin)
        fl_form.addRow(self.flightReadoutLbl)

        fl_adv = QgsCollapsibleGroupBox("Advanced")
        fl_adv.setCollapsed(True)
        fl_adv_f = QFormLayout(fl_adv)
        self.frontSpin = self._dbl_spin(0.0, 95.0, DEFAULTS["front"], 0, 5.0)
        self.sideSpin = self._dbl_spin(0.0, 95.0, DEFAULTS["side"], 0, 5.0)
        self.speedSpin = self._dbl_spin(1.0, 30.0, DEFAULTS["speed"], 1, 1.0)
        self.turnSpin = self._dbl_spin(0.0, 60.0, DEFAULTS["turn"], 1, 1.0)
        self.overheadSpin = self._dbl_spin(0.0, 30.0, DEFAULTS["overhead"], 1, 0.5)
        fl_adv_f.addRow("Front overlap (%)", self.frontSpin)
        fl_adv_f.addRow("Side overlap (%)", self.sideSpin)
        fl_adv_f.addRow("Max speed (m/s)", self.speedSpin)
        fl_adv_f.addRow("Turn time (s)", self.turnSpin)
        fl_adv_f.addRow("Overhead (min)", self.overheadSpin)
        fl_form.addRow(fl_adv)
        lay.addWidget(fl_box)

        # --- Output Layers ---
        out_box = QGroupBox("QGIS map layers")
        out_lay = QHBoxLayout(out_box)
        self.loadLinesChk = QCheckBox("Preview flight lines")
        self.loadLinesChk.setChecked(True)
        self.loadCoresChk = QCheckBox("Core cuts (no overlap)")
        self.loadCoresChk.setChecked(False)
        out_lay.addWidget(self.loadLinesChk)
        out_lay.addWidget(self.loadCoresChk)
        lay.addWidget(out_box)

        lay.addStretch(1)
        scroll.setWidget(body)

        # Setup signal wiring
        self.layerCombo.layerChanged.connect(self._on_layer_changed)
        self.zoomLayerBtn.clicked.connect(self._zoom_to_input_layer)
        self.autoAngleChk.toggled.connect(lambda on: self.fixedAngleSpin.setEnabled(not on))
        self.regularChk.toggled.connect(self.regTolSpin.setEnabled)
        self.sharedChk.toggled.connect(self.sharedEdgeSpin.setEnabled)
        self.apartModeCombo.currentIndexChanged.connect(
            lambda _: self.apartSpin.setEnabled(self.apartModeCombo.currentData() == "fixed")
        )
        self.basesChk.toggled.connect(self.baseRangeSpin.setEnabled)
        for sig in (
            self.cameraCombo.currentIndexChanged,
            self.altSpin.valueChanged,
            self.frontSpin.valueChanged,
            self.sideSpin.valueChanged,
            self.speedSpin.valueChanged,
        ):
            sig.connect(self._update_flight_readout)

        self.fixedAngleSpin.setEnabled(False)
        self.regTolSpin.setEnabled(False)
        self.apartSpin.setEnabled(False)

        return scroll

    def _build_segments_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(4, 6, 4, 4)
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
        self.segSearchEdit.setPlaceholderText("Filter segments by name...")
        self.segSearchEdit.textChanged.connect(self._render_segments_table)
        lay.addWidget(self.segSearchEdit)

        self.segTable = QTableWidget(0, 6)
        self.segTable.setHorizontalHeaderLabels(["Name", "km²", "GCP", "QC", "Min", "Status"])
        self.segTable.setSelectionBehavior(SELECT_ROWS)
        self.segTable.setSelectionMode(SINGLE_SELECTION)
        self.segTable.setEditTriggers(NO_EDIT_TRIGGERS)
        hdr = self.segTable.horizontalHeader()
        hdr.setSectionResizeMode(0, HEADER_STRETCH)
        for col in range(1, 6):
            hdr.setSectionResizeMode(col, HEADER_RESIZE_CONTENTS)
        self.segTable.itemSelectionChanged.connect(self._on_segment_selected)
        lay.addWidget(self.segTable, 1)

        detail_box = QGroupBox("Selected segment")
        dlay = QVBoxLayout(detail_box)
        dlay.setSpacing(4)
        self.segDetailLbl = QLabel("Click a segment row to zoom & inspect on the map.")
        self.segDetailLbl.setWordWrap(True)
        self.markReviewedBtn = QPushButton("Mark reviewed")
        self.markReviewedBtn.setEnabled(False)
        self.markReviewedBtn.clicked.connect(self._toggle_selected_reviewed)
        dlay.addWidget(self.segDetailLbl)
        dlay.addWidget(self.markReviewedBtn)
        lay.addWidget(detail_box)
        return w

    def _build_points_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(4, 6, 4, 4)
        lay.setSpacing(6)

        # Manual canvas pin tools
        pin_bar = QHBoxLayout()
        pin_bar.setSpacing(4)
        self.addGcpBtn = QPushButton("+ Add GCP")
        self.addGcpBtn.setCheckable(True)
        self.addQcBtn = QPushButton("+ Add QC")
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

        # Filter + CRS + Copy bar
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
        for key, label in _GRID_OPTIONS:
            self.ptCrsCombo.addItem(label, key)
        self.ptCrsCombo.currentIndexChanged.connect(self._on_pt_crs_changed)
        self.copyPtsBtn = QPushButton("Copy")
        self.copyPtsBtn.setToolTip("Copy filtered points table to clipboard (tab-separated for Excel)")
        self.copyPtsBtn.clicked.connect(self._copy_points_table)
        bar.addWidget(self.ptCrsCombo)
        bar.addWidget(self.copyPtsBtn)
        lay.addLayout(bar)

        self.ptSearchEdit = QLineEdit()
        self.ptSearchEdit.setPlaceholderText("Filter points by name or segment...")
        self.ptSearchEdit.textChanged.connect(self._render_points_table)
        lay.addWidget(self.ptSearchEdit)

        self.ptTable = QTableWidget(0, 7)
        self.ptTable.setHorizontalHeaderLabels(["Name", "Type", "Easting", "Northing", "Lat", "Lon", "Segments"])
        self.ptTable.setSelectionBehavior(SELECT_ROWS)
        self.ptTable.setSelectionMode(SINGLE_SELECTION)
        self.ptTable.setEditTriggers(NO_EDIT_TRIGGERS)
        hdr = self.ptTable.horizontalHeader()
        for col in range(6):
            hdr.setSectionResizeMode(col, HEADER_RESIZE_CONTENTS)
        hdr.setSectionResizeMode(6, HEADER_STRETCH)
        self.ptTable.itemSelectionChanged.connect(self._on_point_selected)
        lay.addWidget(self.ptTable, 1)
        return w

    def _build_export_tab(self):
        w = QWidget()
        lay = QVBoxLayout(w)
        lay.setContentsMargins(6, 8, 6, 6)
        lay.setSpacing(8)

        form = QFormLayout()
        folder_row = QHBoxLayout()
        self.exFolderEdit = QLineEdit()
        self.exFolderEdit.setPlaceholderText("Choose export folder...")
        self.exBrowseBtn = QPushButton("Browse...")
        self.exBrowseBtn.clicked.connect(self._browse_export_folder)
        folder_row.addWidget(self.exFolderEdit, 1)
        folder_row.addWidget(self.exBrowseBtn)
        form.addRow("Folder", folder_row)

        self.exPrefixEdit = QLineEdit("flight_plan")
        self.exPrefixEdit.textEdited.connect(self._on_prefix_edited)
        form.addRow("File prefix", self.exPrefixEdit)

        self.exCrsCombo = QComboBox()
        for key, label in _GRID_OPTIONS:
            self.exCrsCombo.addItem(label, key)
        form.addRow("Grid CRS", self.exCrsCombo)

        self.exLayoutCombo = QComboBox()
        for key, label in _CSV_LAYOUTS:
            self.exLayoutCombo.addItem(label, key)
        form.addRow("CSV layout", self.exLayoutCombo)
        lay.addLayout(form)

        writes_box = QGroupBox("Write files")
        wlay = QVBoxLayout(writes_box)
        self.outSegsChk = QCheckBox("Segments for DJI Pilot 2 (StandardKML)")
        self.outSegsChk.setChecked(True)
        self.outCsvChk = QCheckBox("Control points CSV")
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
    # Widget Helpers & Parameters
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

    def current_target_crs(self):
        layer = self.layerCombo.currentLayer()
        if isinstance(layer, QgsVectorLayer) and layer.crs().isValid():
            return layer.crs()
        return QgsProject.instance().crs()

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
        self.modeCombo.setCurrentIndex(0)
        self.overlapSpin.setValue(DEFAULTS["overlap"])
        self.minGcpSpin.setValue(DEFAULTS["minGcp"])
        self.minQcSpin.setValue(DEFAULTS["minQc"])
        self.sharedChk.setChecked(DEFAULTS["shared"])
        self.sharedEdgeSpin.setValue(DEFAULTS["sharedPerEdge"])
        self.centerGcpChk.setChecked(DEFAULTS["centerGcp"])
        self.gcpDensitySpin.setValue(DEFAULTS["density"])
        self.qcRatioSpin.setValue(DEFAULTS["qcRatio"])
        self.qcDensitySpin.setValue(DEFAULTS["qcDensity"])
        self.apartModeCombo.setCurrentIndex(0)
        self.apartSpin.setValue(DEFAULTS["gcpApart"])
        self.insetSpin.setValue(DEFAULTS["inset"])
        self.maxLenSpin.setValue(DEFAULTS["maxLen"])
        self.autoAngleChk.setChecked(True)
        self.fixedAngleSpin.setValue(DEFAULTS["angle"])
        self.zonesChk.setChecked(DEFAULTS["zones"])
        self.alignChk.setChecked(DEFAULTS["align"])
        self.offcutSpin.setValue(DEFAULTS["offcut"])
        self.regularChk.setChecked(DEFAULTS["regular"])
        self.regTolSpin.setValue(DEFAULTS["regTol"])
        self.basesChk.setChecked(DEFAULTS["bases"])
        self.baseRangeSpin.setValue(DEFAULTS["baseRange"])
        self.corridorWidthSpin.setValue(DEFAULTS["corridorWidth"])
        self.corridorSpacingSpin.setValue(DEFAULTS["gcpSpacing"])
        self.corridorBendSpin.setValue(DEFAULTS["bend"])
        self.cameraCombo.setCurrentIndex(0)
        self.altSpin.setValue(DEFAULTS["alt"])
        self.frontSpin.setValue(DEFAULTS["front"])
        self.sideSpin.setValue(DEFAULTS["side"])
        self.speedSpin.setValue(DEFAULTS["speed"])
        self.turnSpin.setValue(DEFAULTS["turn"])
        self.overheadSpin.setValue(DEFAULTS["overhead"])

    # ------------------------------------------------------------------
    # Settings Persistence
    # ------------------------------------------------------------------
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
            QMessageBox.information(
                self, "No AOI Layer", "Select a polygon or line layer first."
            )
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
        grid_key = self.ptCrsCombo.currentData() or "psd93-utm40"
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
        """Populate Segments, Points, Export and summary from any plan (Dock or Web UI sync)."""
        self._plan = result
        self._plan_params = dict(params or DEFAULTS)
        if target_crs is not None:
            self._target_crs = target_crs

        # Keep Grid CRS synced
        for idx in range(self.ptCrsCombo.count()):
            if self.ptCrsCombo.itemData(idx) == grid_key:
                self.ptCrsCombo.blockSignals(True)
                self.ptCrsCombo.setCurrentIndex(idx)
                self.ptCrsCombo.blockSignals(False)
                break
        for idx in range(self.exCrsCombo.count()):
            if self.exCrsCombo.itemData(idx) == grid_key:
                self.exCrsCombo.setCurrentIndex(idx)
                break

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

    def sync_from_web_ui(self, result, params, grid_key, name):
        """Slot called when StandaloneWebDialog pushes a plan into QGIS."""
        if name and not self._export_prefix_edited:
            self.exPrefixEdit.setText(writers.safe_name(name, "flight_plan"))
        self.apply_plan(result, params, grid_key, self.current_target_crs())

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
            vals = (
                s["name"],
                f"{s['area'] / 1e6:.3f}",
                str(s["gcp"]),
                str(s["qc"]),
                f"{s['est']['minutes']:.0f}",
                status,
            )
            for c_idx, txt in enumerate(vals):
                item = QTableWidgetItem(txt)
                if c_idx == 0:
                    item.setData(USER_ROLE, s)
                if c_idx in (1, 2, 3, 4):
                    item.setTextAlignment(ALIGN_RIGHT)
                else:
                    item.setTextAlignment(ALIGN_LEFT)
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
                if c_idx in (2, 3, 4, 5):
                    item.setTextAlignment(ALIGN_RIGHT)
                else:
                    item.setTextAlignment(ALIGN_LEFT)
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
    # Export Tab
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
                "segments": self.outSegsChk.isChecked(),
                "pointsCsv": self.outCsvChk.isChecked(),
                "pointsKml": self.outKmlChk.isChecked(),
                "summary": self.outSummaryChk.isChecked(),
                "settings": self.outSettingsChk.isChecked(),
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
                yes_val = getattr(QMessageBox.StandardButton, "Yes", getattr(QMessageBox, "Yes", None))
                if ans != yes_val:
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
