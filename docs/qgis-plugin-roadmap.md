# Roadmap: Aerial Survey Flight Planner as a QGIS Plugin

This document assesses what is required to bring **Aerial Survey Flight Planner**'s block segmentation, automated GCP/QC/D-RTK placement, and DJI Pilot 2 `StandardKML` export directly inside **QGIS 3.44 LTR** and **QGIS 4.x (Qt6)**.

---

## 1. Target QGIS Support & Repository Standards

- **Supported QGIS Versions:** `qgisMinimumVersion=3.22` and `qgisMaximumVersion=4.99` (covering **QGIS 3.44 LTR** and **QGIS 4.x / Qt6** with a single release; note that `supportsQt6` is deprecated/ignored in QGIS 4 metadata and `qgisMaximumVersion >= 4.0` marks a plugin QGIS 4 ready).
- **Qt5 / Qt6 Compatibility:** Any UI code must import exclusively through `qgis.PyQt` (using enum scopes cleanly rather than legacy unscoped PyQt5 enum shortcuts). Processing-only algorithms require no custom Qt dialogs at all.
- **License Compatibility:** The project's [GNU General Public License v3.0](../LICENSE) (`GPL-3.0-or-later`) is compatible with QGIS (GPLv2+) and satisfies `plugins.qgis.org` requirements (`LICENSE` included at the plugin zip root).
- **Automated `plugins.qgis.org` Checks:** Uploads are scanned with **Bandit**, **detect-secrets**, **Flake8**, file/binary checks, and **pyqgis4-checker** — meaning the plugin package must contain pure source files, zero local desktop HTTP server/`urllib` plumbing, and no embedded binaries.

---

## 2. Codebase Reuse Audit

A large share of the codebase is already pure Python or has an exact pure-Python counterpart:

| Component | Current Location | Status for QGIS Plugin |
|---|---|---|
| **Geodesy & Projections** | [`flightplanner/geodesy.py`](../flightplanner/geodesy.py), [`flightplanner/crs.py`](../flightplanner/crs.py) | **Ready (Pure Python)** — Ellipsoids, ECEF, 7-parameter PSD93 Helmert transform, UTM forward/inverse (`EPSG:326xx/327xx`, `3439/3440`). |
| **Input / Export Writers** | [`flightplanner/readers.py`](../flightplanner/readers.py), [`flightplanner/writers.py`](../flightplanner/writers.py) | **Ready (Pure Python)** — Byte-clean DJI Pilot 2 `StandardKML`, Control Points KML/CSV, GeoJSON. Inside QGIS, vector inputs come from `QgsProcessingFeatureSource` directly. |
| **2D Equal-Area Polygon Engine** | `engine.js` (`cutAtArea`, `balanceStrip`, `shiftChordToExactArea`, `alignCuts`, `snapVertices`, `zonesOf`) | **Already ported to Pure Python** in sibling plugin [`Divide Polygon`](https://github.com/MustafaMohammedain/divide-polygon). |
| **GCP, QC, RTK & Corridor Logic** | [`flightplanner/web/engine.js`](../flightplanner/web/engine.js) (~900 LOC remaining) | **Needs Python port** — `placeControl` (perimeter framing, shared edges & junctions, auto spacing, shape-dependent center anchor, QC inside hull), `placeBases` (Welzl MEC D-RTK siting), `planCorridor`, `regularise`, `estimateFlight` & `flightLines`. |
| **Desktop Web UI & Server** | [`flightplanner/app.py`](../flightplanner/app.py), `flightplanner/web/` | **Not needed in QGIS plugin** — replaced natively by QGIS map canvas, Processing Toolbox dialogs, symbology, basemaps, and Model Designer. |

---

## 3. Architecture Options

### Option A — Native Pure-Python QGIS Plugin *(Recommended for `plugins.qgis.org`)*
- **`QgsProcessingProvider` + Native Multi-Output Algorithms:**
  - Accepts any polygon or route `QgsVectorLayer` directly from QGIS (with optional selected features only).
  - Emits native memory/file QGIS vector layers styled automatically via QML:
    1. **Flight Blocks** (with overlap, flown area, dimensions, flight minutes, GCP/QC counts)
    2. **Core Segment Cuts** (exact zero-overlap partitioning)
    3. **GCPs & QC Check Points** (with coordinates in WGS 84 + target UTM/PSD93 grid)
    4. **D-RTK Base Stations** (+ optional range buffer rings)
    5. **Preview Flight Lines** (optional camera spacing & orientation lines)
  - Optional output folder to write DJI Pilot 2 `Segments for DJI Pilot 2/*.kml` (`StandardKML`) and controller CSV/KML files in the same run.
- **Interactive Panel *(Phase 5)*:** Optional Qt5/Qt6 dock panel (`QgsTask` background worker + QGIS vertex/point edit sync) for interactive review checklists inside QGIS.
- **Pros:** Zero localhost server, works offline on Windows/macOS/Linux, chains natively in QGIS Graphical Modeler & Batch Processing, passes `plugins.qgis.org` automated security checks cleanly.

### Option B — Quick QGIS-to-Desktop Bridge *(Rapid Prototype Only)*
- Small QGIS toolbar button that exports the active layer to a temporary GeoJSON, launches `Flight Planner.pyw <temp.geojson>`, and loads exported layers back into QGIS.
- **Pros:** Zero porting effort (~80 lines of PyQGIS).
- **Cons:** Windows/Edge-dependent desktop coupling makes it unsuitable as a standalone cross-platform `plugins.qgis.org` plugin.

---

## 4. Phased Implementation Plan

| Phase | Scope | Deliverable |
|---|---|---|
| **1. Port Control & Corridor Core** | Port `placeControl`, `placeBases`, `planCorridor`, `regularise`, and `estimateFlight` from `engine.js` into a pure-Python core module, verified 1:1 against `tests/test_engine.mjs`. | `core/` shared Python planning engine |
| **2. QGIS Processing Provider** | Add `plugin.py`, `provider.py`, and Processing algorithms (*Plan Survey Area (Blocks + GCPs)*, *Plan Corridor Mission*, *Export DJI Pilot 2 StandardKML*). | Full CLI / GUI / Modeler support |
| **3. Local QGIS 3.44 & 4.x Testing** | Test headless via local OSGeo4W `qgis_process` (`Qt6` / QGIS 4) and interactively on QGIS 3.44 LTR with `qgis.PyQt` + memory layers + QML styles. | Verified cross-version test suite |
| **4. Static & Security Checks** | Run `bandit`, `detect-secrets`, `flake8`, and `pyqgis4-checker` cleanly before zipping `dist/aerial_survey_flight_planner.zip`. | 0 blocking findings on upload |
| **5. Dock Panel & Map Tool *(Optional)*** | Native PyQt dock widget with segment review filter (`To check`, `To review`), drag/edit point sync, and `QgsTask` planning. | Interactive QGIS dock workflow |

---

## 5. Draft `metadata.txt`

```ini
[general]
name=Aerial Survey Flight Planner
qgisMinimumVersion=3.22
qgisMaximumVersion=4.99
description=Split UAV survey AOIs into compact flight blocks with automated GCPs, QC points, D-RTK bases, and DJI Pilot 2 KML export.
about=Analytical equal-area polygon and corridor mission planner for UAV photogrammetry.
    Partitions complex AOIs (with concave bend zones, aligned 4-way cuts, and inter-block overlap),
    places perimeter-framing GCPs, interior QC check points, and D-RTK base stations, estimates flight times,
    and optionally exports DJI Pilot 2 StandardKML polygons and controller CSV/KML coordinate lists.
version=0.1.0
author=Mustafa Mohammedain
homepage=https://github.com/MustafaMohammedain/aerial-survey-flight-planner
repository=https://github.com/MustafaMohammedain/aerial-survey-flight-planner
tracker=https://github.com/MustafaMohammedain/aerial-survey-flight-planner/issues
category=Vector
hasProcessingProvider=yes
tags=uav,drone,photogrammetry,flight planner,gcp,dji pilot 2,kml,rtk,polygon divider,survey
icon=icon.png
experimental=True
```
