<p align="center">
  <img src="flightplanner/web/icon.svg" alt="Aerial Survey Flight Planner logo" width="96" height="96" />
</p>

<h1 align="center">Aerial Survey Flight Planner</h1>

<p align="center">
  <b>Plan UAV photogrammetry missions from one engine — equal-area flight blocks, automated GCP/QC &amp; D-RTK networks, DJI WPML <code>.kmz</code> missions, and overlap/GSD checks</b><br/>
  Bend-zone decomposition · 4-way aligned cuts · Shared edge &amp; junction GCPs · Top-3 Regional Output CRS · Zero external dependencies
</p>

<p align="center">
  <img src="https://img.shields.io/badge/QGIS-3.22%2B%20%7C%204.x-589632?style=flat-square&logo=qgis&logoColor=white" alt="QGIS 3.22+ and 4.x" />
  <img src="https://img.shields.io/badge/Qt-Qt5%20%7C%20Qt6-41CD52?style=flat-square&logo=qt&logoColor=white" alt="Qt5 and Qt6" />
  <img src="https://img.shields.io/badge/Dependencies-Pure%20Python-2563eb?style=flat-square&logo=python&logoColor=white" alt="Pure Python — Zero External Deps" />
  <img src="https://img.shields.io/badge/Export-DJI%20WPML%20.kmz%20%26%20StandardKML-fa1228?style=flat-square" alt="DJI WPML .kmz & StandardKML" />
  <img src="https://img.shields.io/badge/RustGIS-Plugin%20v1.1.0-0f766e?style=flat-square" alt="RustGIS Plugin" />
  <img src="https://img.shields.io/badge/License-MIT%20%2F%20GPL--2.0%2B-6b7280?style=flat-square" alt="License MIT / GPL-2.0+" />
</p>

<p align="center">
  <a href="#key-features">Features</a> ·
  <a href="#use-in-qgis">Use in QGIS</a> ·
  <a href="#standalone-desktop-app">Desktop App</a> ·
  <a href="#rustgis-plugin">RustGIS Plugin</a> ·
  <a href="#exports--output-crs">Exports &amp; CRSs</a> ·
  <a href="#overlap-gsd--eo-check">Overlap &amp; EO Check</a> ·
  <a href="#project-layout">Project Layout</a> ·
  <a href="CHANGELOG.md">Changelog</a> ·
  <a href="ROADMAP.md">Roadmap</a>
</p>

---

**Aerial Survey Flight Planner** is available in three forms from a single repository:

1. **QGIS Plugin** (`v0.3.0`, QGIS 3.22+ & 4.x / Qt5 & Qt6) — zero external dependencies, fast native floating split-pane workspace (`FlightPlannerDialog`, no WebEngine) + Processing Toolbox algorithm + auto-styled vector & raster layers.
2. **Standalone Desktop App** (`v1.1.0`) — zero-install local web workspace (`Flight Planner.pyw`) in Microsoft Edge / Chrome app mode.
3. **RustGIS Plugin** (`v1.1.0`) — pure-Python process plugin (`.rgplugin`) for RustGIS Desktop and `rustgis-cli`.

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/preview-dark.png" />
    <source media="(prefers-color-scheme: light)" srcset="docs/images/preview-light.png" />
    <img src="docs/images/preview-light.png" alt="Aerial Survey Flight Planner showing a segmented multi-block AOI with bend zones, aligned cuts, shared GCPs, QC points, D-RTK bases, and flight-time estimates" width="100%" />
  </picture>
</p>

## Why Aerial Survey Flight Planner?

Large UAV photogrammetry areas of interest (AOIs) rarely come as tidy rectangles — and splitting polygons by hand in GIS often produces elongated slivers, misaligned block corners that double the required ground control, or unvalidated KMLs.

**Aerial Survey Flight Planner** pairs an **analytical equal-area geometry engine** (identical in Python and JS) with automated control placement, native **DJI WPML `.kmz`** mission generation, and pre/post-flight **overlap & GSD diagnostics**:

- Cuts complex concave shapes, holed parcels, multi-part AOIs, and linear corridors into compact, balanced flight blocks with exact inter-block overlap.
- Automatically lays out perimeter-framing **GCPs**, interior **QC check points**, and **D-RTK base stations** — with shared edge/junction points and shape-dependent center anchoring.
- Exports executable **DJI WPML `.kmz`** waypoint missions (`wpmz/template.kml` + `wpmz/waylines.wpml`) alongside **DJI Pilot 2 `StandardKML`** block polygons and controller CSV/KML lists.
- Simulates or verifies **camera projection centres**, **footprints**, **overlap heatmaps**, and **actual GSD rasters** (with optional DEM terrain sampling or post-flight EO CSVs).

---

## Key Features

### Flight Block & Corridor Segmentation
- **Analytical Equal-Area Engine:** Evaluates exact half-plane areas without tessellation bloat, using active-slab pruning, safeguarded secant/bisection root finding, and local metric frames (safe across the antimeridian `±180°`).
- **Concave Bend Zones:** Detects reflex corners on L-, T-, U-, and dog-leg shapes and splits them along exact-area shifted chords (`zones`) so each arm rotates to its own optimal flight orientation.
- **Strip Balancing & Vertex Snapping:** Transfers surplus slabs across multi-component concave strips (`balanceStrip`) and snaps cut vertices back onto original AOI boundaries to eliminate sub-millimetre seams.
- **Lined-Up 4-Way Cuts:** Aligns nearby cut ends across neighbouring strips (`align`) so four blocks share one corner junction GCP instead of placing two close corners apart.
- **Exact Inter-Block Overlap:** Expands flight polygons cleanly into neighbouring cuts (`overlap / 2` per side) while keeping core area accounting exact and respecting interior holes and outer AOI boundaries.
- **Corridor / Route Planning:** Buffers polylines to swath width, splits into max-length sorties with overlap, places alternating zig-zag GCPs, and reinforces sharp bends.
- **Regularise Outlines *(Optional)*:** Outward-only notch filling and edge straightening (guaranteed zero area loss inside the original AOI).

### Automated Ground Control & D-RTK Siting
- **Per-Segment Count Primary:** Set **GCPs per segment** and **QC points per segment** directly, with optional per-km² density and ratio floors under **Advanced**.
- **Shared Edge & Junction GCPs:** Shared points placed inside block overlaps automatically count toward every adjacent block, sharply reducing field survey effort.
- **Shape-Dependent Center Anchor:** Anchors one GCP near the block interior on compact `4+` GCP blocks ($L / W \le 2.5$) to suppress vertical doming/bowling, while automatically skipping narrow/elongated shapes where an interior point would crowd perimeter points.
- **Dynamic Auto Spacing:** Scales minimum GCP separation dynamically from segment size and GCP count (with fixed-metre override in **Advanced**).
- **Interior QC Check Points:** Placed strictly inside each segment's GCP convex hull (testing interpolation, never extrapolation), maximizing clearance from GCPs and boundaries.
- **D-RTK Base Station Siting:** Computes minimal base locations (Welzl minimum enclosing circle) covering all active blocks within your configured radio/RTK range.
- **Camera & Flight Check:** Built-in presets (`Zenmuse P1 35/24/50 mm`, `Mavic 3 Enterprise`, `Matrice 4E`, `Phantom 4 RTK`, plus `Custom`), live GSD, line/shot spacing, speed cap, and per-segment sortie-time estimates.

### Native DJI WPML `.kmz` & Location-Aware Top-3 Regional CRS
- **Executable DJI WPML `.kmz` Missions:** Packages `wpmz/template.kml` and `wpmz/waylines.wpml` (WPML v1.0.2) with `gimbalRotate` pitch control, `finishAction`, and per-pass `multipleDistance` `takePhoto` action groups for **Matrice 350 RTK + P1**, **Matrice 300 RTK + P1**, **Mavic 3 Enterprise**, and **Matrice 4E**.
- **Top-3 Regional Output CRS:** Offline centroid-based lookup surfaces the top 3 local coordinate systems **strictly on Export & Points tables** (keeping Input AOI uncluttered):
  - **Oman:** **PSD93 / UTM** (`EPSG:3440` / `3439`), **ONGD17 / UTM** (`EPSG:9296` / `9295` / `9297`), and **WGS 84 / UTM** *(also recognizes ONGD14 `EPSG:7375` / `7374` on read)*.
  - **Europe / North America / Australia / Global:** Automatically surfaces **ETRS89 UTM**, **NAD83 UTM**, **GDA2020 MGA**, and local + neighbouring **WGS 84 UTM** zones.

---

## Use in QGIS

The QGIS plugin (`v0.3.0`) uses **zero external Python packages** and runs natively on **QGIS 3.22+ (Qt5)** and **QGIS 4.x (Qt6)** without WebEngine overhead.

### Launch

- **Upper Toolbar Icon:** Click **Aerial Survey Flight Planner…** in the QGIS **Plugins** toolbar to open the non-modal split-pane workspace (`FlightPlannerDialog`).
- **Menu:** Open **Vector → Aerial Survey Flight Planner**.
- **Processing Toolbox:** Expand **Aerial Survey Flight Planner → Plan Survey Mission** (`aerial_survey_flight_planner:plan_survey_mission`) for Batch Processing, Graphical Modeler, and PyQGIS scripts.

### Install

- **From QGIS Plugin Manager** *(once published)*: **Plugins → Manage and Install Plugins…**, search **Aerial Survey Flight Planner**, and click **Install Plugin**.
- **From a local ZIP:** **Plugins → Manage and Install Plugins… → Install from ZIP**, choose `dist/aerial_survey_flight_planner.zip`, and click **Install Plugin**.
- **Build & install from source:**

```bash
# Validate (strict) and build dist/aerial_survey_flight_planner.zip
python tools/build_qgis_plugin.py --strict

# Build and install directly into detected local QGIS 3 / QGIS 4 profile(s)
python tools/build_qgis_plugin.py --install
```

### PyQGIS / Processing Toolbox

```python
import processing

result = processing.run(
    "aerial_survey_flight_planner:plan_survey_mission",
    {
        "INPUT": "survey_aoi.gpkg",
        "SEGMENT_AREA_KM2": 0.8,
        "SIZE_RULE": 0,           # 0 = Target, 1 = Min, 2 = Max
        "OVERLAP_M": 20.0,
        "GCPS_PER_SEG": 3,
        "QCS_PER_SEG": 1,
        "SHARED_GCPS": True,
        "PLACE_BASES": True,
        "CAMERA": 0,              # 0 = Zenmuse P1 35 mm
        "ALTITUDE_M": 100.0,
        "GRID_CRS": 1,            # 0 = PSD93 40N, 1 = ONGD17 40N, 2 = PSD93 39N, ...
        "EXPORT_FOLDER": "D:/Exports/Mission_01",
        "EXPORT_WPML": True,
        "APPLY_STYLE": True,
        "OUTPUT_BLOCKS": "memory:",
        "OUTPUT_POINTS": "memory:",
    },
)
```

---

## Standalone Desktop App

Requires **Python 3.8+** (standard library only — zero `pip` packages required) and Microsoft Edge or Google Chrome on Windows.

Double-click [`Flight Planner.pyw`](Flight%20Planner.pyw), or run from a terminal:

```bash
python "Flight Planner.pyw"
python "Flight Planner.pyw" path/to/survey_aoi.kml
```

*(Only one instance runs at a time; launching another passes its files straight to the open window. State and settings persist in `%APPDATA%\Flight Planner`.)*

### Supported Input Formats
| Format | Notes |
|---|---|
| **KML / KMZ** | Polygons (with holes & MultiGeometries) and LineStrings; smart `<Document>` / `<Folder>` / filename fallback |
| **Shapefile** (`.shp` / `.zip`) | Reads `.prj` CRS (WGS 84, UTM, PSD93, ONGD17/14, ETRS89, NAD83, GDA2020) and `.dbf` name attributes |
| **GeoPackage** (`.gpkg`) & **GeoJSON** | Polygons, MultiPolygons, LineStrings |
| **GPX** | Tracks & routes planned as corridors |
| **CSV** (`.csv` / `.txt`) | Auto-detects lon/lat or projected Easting/Northing |

### Keyboard Shortcuts (Desktop App)
| Shortcut | Action |
|---|---|
| `Ctrl+O` / `Ctrl+S` | Open files / Export plan |
| `G` / `Q` | Click map to add a GCP or QC point |
| `M` | Toggle distance & area measurement tool |
| `F` | Zoom to fit plan |
| `]` / `[` / `R` | Next segment / Previous segment / Mark reviewed & advance |
| `←` `↑` `↓` `→` | Nudge selected point by `1 m` (hold `Shift` for `10 m`) |
| `Del` / `Esc` | Remove selected point / Cancel active mode |
| `Ctrl+Z` / `Ctrl+Y` | Undo / Redo point edits |

---

## RustGIS Plugin

A self-contained pure-Python process plugin (`rustgis_plugin/`) for **RustGIS Desktop** and **`rustgis-cli`**, supporting `plan-active-layer`, `inspect-aoi`, `export-last-plan` (including **DJI WPML `.kmz`** and **ONGD17** / **PSD93** / **WGS 84 UTM**), `plan-survey-mission`, `plan-corridor`, and `flight-check`.

```bash
python tools/build_rustgis_plugin.py
```

See [rustgis_plugin/README.md](rustgis_plugin/README.md) for full command & tool documentation.

---

## Exports & Output CRS

| Output | Default | Description |
|---|:---:|---|
| **DJI WPML Waypoint Missions (`.kmz`)** | On | `WPML Missions for DJI Pilot 2/<name>.kmz` — executable `wpmz/template.kml` + `wpmz/waylines.wpml` for DJI Pilot 2 / FlightHub 2 |
| **Segment KMLs (`StandardKML`)** | On | `Segments for DJI Pilot 2/<name>.kml` — one flight polygon per file with CRLF line endings |
| **Control points CSV** | On | `<plan> - control points.csv` — **Full**, **Standard** (`Name, Type, E, N, lat, lon`), or **Simple** columns |
| **Control points KML** | On | `<plan> - control points.kml` — carries both WGS 84 lat/lon and Output Grid Easting/Northing |
| **Segments CSV** | Optional | `<plan> - segments.csv` — flown area, dimensions, cut azimuth, flight time, GCP/QC counts, and base ID |
| **GeoJSON** | Optional | `<plan> - segments.geojson` and `<plan> - control points.geojson` |
| **Overlap & GSD GeoTIFFs** | On demand | `<plan> - overlap_count.tif` (`UInt16`) and `<plan> - actual_gsd_cm.tif` (`Float32`) in local UTM EPSG |
| **Plan settings JSON** | Optional | `<plan> - plan settings.json` parameter snapshot |

---

## Overlap, GSD & EO Check

Available in both the QGIS **Overlap & EO Check** tab and the Desktop **Flight check** / **Layers** menu:

- **Pre-flight Simulation:** Generates simulated camera exposure stations along planned survey passes (with optional **QGIS DEM** terrain sampling or terrain-following AGL toggle, plus a **Selected segment only** option).
- **Post-flight EO CSV Check:** Parses Exterior Orientation CSV/TSV files (`Image, Lat/Lon or E/N, Alt, Yaw, Pitch, Roll` — auto-normalizing DJI `-90°` gimbal pitch) and projects 3D camera rays onto flat ground or a DEM.
- **Fast Visualization & GeoTIFFs:**
  - **Projection centres:** Lightweight point markers (`id, segment, line, shot, z_m, agl_m, gsd_cm, yaw, pitch, roll`).
  - **Camera footprints:** Outline-only in QGIS (with configurable `every N photo(s)` stride and spatial index) and viewport-culled / adaptive-stride in the Desktop canvas.
  - **Overlap heatmap & Actual GSD rasters:** Color-ramped `UInt16` image-count and `Float32` GSD (`cm/px`) GeoTIFFs with coverage KPIs (`mean overlap`, `≥3` / `≥5` image coverage %, `GSD min/mean/max`).

---

## How It Works

1. **Local Metric Projection:** Each AOI part projects into an unwrapped conformal Transverse Mercator frame centred on the part (`engine.js` / `core/engine.py`).
2. **Zone Decomposition:** Reflex corners trigger exact-area shifted chords (`chordSplitAt` + `shiftChordToExactArea`), keeping zones only when they outperform a single cut orientation.
3. **Orientation Search & Balanced Cutting:** Searches every `6°` plus minimum-bounding-rectangle axes, refines to `1°`, slices strips by area proportion with `cutAtArea`, balances concave multi-component strips via `balanceStrip`, aligns adjacent cuts, absorbs small offcuts, halves over-length pieces, and snaps output vertices.
4. **Control Point Placement:** Locks user pins first, fills shared edge/junction GCPs (respecting `apart` spacing), places perimeter + shape-dependent interior center-anchor GCPs, then places QC check points inside the resulting GCP frame and computes minimal D-RTK bases.
5. **WPML & Overlap Analysis:** Generates boustrophedon mapping passes with `0.5 × along` lead-in/lead-out for WPML `.kmz` missions, and projects 3D camera frustum rays to ground/DEM cells for overlap & GSD verification.

---

## Project Layout

```text
Flight Planner/
├── Flight Planner.pyw                        # Desktop app launcher (Edge/Chrome app mode)
├── CHANGELOG.md                              # Release changelog
├── ROADMAP.md                                # Development roadmap
├── flightplanner/                            # Desktop app & shared pure-Python core
│   ├── app.py                                # Local HTTP server, dialogs & lifecycle
│   ├── crs.py                                # CRSs, PSD93 Helmert, ONGD17 & recommend_crs()
│   ├── geodesy.py                            # Ellipsoids, ECEF, Helmert & Krueger TM
│   ├── overlap.py                            # Pre/post-flight EO overlap, GSD & GeoTIFFs
│   ├── readers.py                            # KML, KMZ, SHP, GeoJSON, GPKG, GPX & CSV readers
│   ├── wpml.py                               # DJI WPML v1.0.2 .kmz mission generator
│   ├── writers.py                            # WPML .kmz, StandardKML, CSV, GeoJSON writers
│   └── web/                                  # Desktop web UI (engine.js, app.js, worker.js, CSS/HTML)
├── qgis_plugin/aerial_survey_flight_planner/ # Zero-dependency QGIS 3.22+ & 4.x plugin
│   ├── core/                                 # Pure-Python engine, CRS, WPML, overlap, writers
│   ├── processing/                           # QgsProcessingProvider & PlanSurveyMissionAlgorithm
│   ├── ui/                                   # Native Qt5/Qt6 FlightPlannerDialog, layer_io, styling
│   ├── plugin.py                             # Toolbar, Vector menu & Processing registration
│   ├── metadata.txt                          # QGIS Plugin Repository metadata (v0.3.0)
│   ├── LICENSE                               # GNU GPL v2.0+
│   └── README.md                             # Bundled plugin documentation
├── rustgis_plugin/                           # RustGIS Desktop & CLI process plugin (v1.1.0)
├── tools/
│   ├── build_qgis_plugin.py                  # QGIS plugin validator, ZIP builder & installer
│   └── build_rustgis_plugin.py               # RustGIS .rgplugin builder & validator
└── tests/
    ├── test_engine.mjs                       # JS engine, CRS, footprint & overlap tests (Node)
    ├── test_engine_robustness.py             # Degenerate geometry & JS/Python parity tests
    ├── test_flightplanner.py                 # CRS, readers, writers, WPML & overlap tests
    ├── test_qgis_plugin.py                   # QGIS core, WPML, overlap & ZIP build tests
    ├── test_qgis_styling.py                  # QGIS colour & styling tests
    └── test_rustgis_plugin.py                # RustGIS plugin & manifest tests
```

---

## Running Tests

Requires **Python 3.8+** and **Node.js**:

```bash
node --test tests/test_engine.mjs
python -B -m unittest tests.test_qgis_plugin tests.test_qgis_styling tests.test_rustgis_plugin tests.test_engine_robustness -v
python -B -m unittest tests.test_flightplanner.TestRegionalCrsWpmlAndOverlap tests.test_flightplanner.TestCrs -v
```

---

## License & Author

- **License:** [MIT License](LICENSE) for the repository, Desktop App, and RustGIS plugin; [GNU GPL v2.0 or later](qgis_plugin/aerial_survey_flight_planner/LICENSE) (`GPL-2.0-or-later`) for the QGIS plugin under `qgis_plugin/aerial_survey_flight_planner/`.
- **Author:** [Mustafa Mohammedain](https://github.com/MustafaMohammedain)
