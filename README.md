<p align="center">
  <img src="flightplanner/web/icon.svg" alt="Aerial Survey Flight Planner logo" width="96" height="96" />
</p>

<h1 align="center">Aerial Survey Flight Planner</h1>

<p align="center">
  <b>Split large UAV survey AOIs into compact, flyable blocks — with automated GCPs, QC check points, D-RTK bases, and DJI Pilot 2 StandardKML export</b><br/>
  Bend-zone decomposition · 4-way aligned cuts · Shared edge &amp; junction GCPs · Interactive review &amp; drag-editing · Zero external dependencies
</p>

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.8%2B-3776AB?style=flat-square&logo=python&logoColor=white" alt="Python 3.8+" />
  <img src="https://img.shields.io/badge/Dependencies-Zero-10b981?style=flat-square" alt="Zero Dependencies" />
  <img src="https://img.shields.io/badge/UI-Edge%20Web%20App-0078D7?style=flat-square" alt="Edge Web App" />
  <img src="https://img.shields.io/badge/Export-DJI%20Pilot%202%20KML-fa1228?style=flat-square" alt="DJI Pilot 2 KML" />
  <img src="https://img.shields.io/badge/License-MIT-6b7280?style=flat-square" alt="MIT License" />
</p>

<p align="center">
  <a href="#key-features">Key Features</a> ·
  <a href="#quick-start">Quick Start</a> ·
  <a href="#parameters">Parameters</a> ·
  <a href="#how-it-works">How It Works</a> ·
  <a href="#exports">Exports</a> ·
  <a href="CHANGELOG.md">Changelog</a> ·
  <a href="ROADMAP.md">Roadmap</a> ·
  <a href="docs/qgis-plugin-roadmap.md">QGIS Plugin Roadmap</a>
</p>

---

<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/images/preview-dark.png" />
    <source media="(prefers-color-scheme: light)" srcset="docs/images/preview-light.png" />
    <img src="docs/images/preview-light.png" alt="Aerial Survey Flight Planner UI showing a segmented multi-block AOI with bend zones, aligned cuts, shared GCPs, QC points, D-RTK bases, and flight-time estimates" width="100%" />
  </picture>
</p>

## Why Aerial Survey Flight Planner?

Large UAV photogrammetry areas of interest (AOIs) rarely come as tidy rectangles — and splitting polygons by hand in GIS often produces elongated slivers, misaligned block corners that double the number of required ground control points, or unvalidated KMLs.

**Aerial Survey Flight Planner** pairs an **analytical pure-JS segmentation engine** (running in a background Web Worker) with a **zero-dependency Python desktop server & Edge app window**:

- Cuts complex concave shapes, multi-part AOIs, and corridors into balanced flight blocks respecting target area, maximum block length, bend zones, and inter-block overlap.
- Automatically lays out perimeter-framing **GCPs**, interior **check (QC) points**, and **D-RTK base stations** — with full interactive click/drag editing and segment-by-segment review.
- Exports byte-clean **StandardKML** polygons ready to load straight into **DJI Pilot 2**, alongside clean controller CSV/KML coordinate lists.

---

## Key Features

### Geometry & Flight Block Segmentation
- **Analytical Equal-Area Engine:** Evaluates exact half-plane areas without tessellation bloat, using active-slab pruning, safeguarded secant/bisection root finding, and local metric frames (safe across the antimeridian `±180°`).
- **Concave Bend Zones:** Detects reflex corners on L-, T-, U-, and dog-leg shapes and splits them along exact-area shifted chords (`zones`) so each arm can rotate to its own optimal flight orientation.
- **Strip Balancing & Vertex Snapping:** Transfers surplus slabs across multi-component concave strips (`balanceStrip`) and snaps cut vertices back onto original AOI boundaries to avoid sub-millimetre seams.
- **Lined-Up 4-Way Cuts:** Aligns nearby cut ends across neighboring strips (`align`) so four blocks share one corner junction GCP instead of placing two close corners apart.
- **Exact Inter-Block Overlap:** Expands flight polygons cleanly into neighboring cuts (`overlap / 2` per side) while keeping core area accounting exact and respecting interior holes and outer AOI boundaries.
- **Corridor / Route Planning:** Buffers polylines to swath width, splits into max-length sorties with overlap, places alternating zig-zag GCPs, and reinforces sharp bends.
- **Regularise Outlines *(Optional)*:** Outward-only notch filling and edge straightening (guaranteed zero area loss inside the original AOI).

### Automated Control Points (GCP / QC) & RTK Siting
- **Per-Segment Count Primary:** Set **GCPs per segment** and **QC points per segment** directly, with optional per-km² density and ratio floors tucked under **Advanced**.
- **Shared Edge & Junction GCPs:** Shared points placed inside block overlaps automatically count toward every adjacent block, sharply reducing field survey points.
- **Center Anchor GCP *(Advanced)*:** Anchors one GCP near the block interior on multi-point blocks to help prevent photogrammetric vertical doming/bowling while keeping perimeter framing intact.
- **Dynamic Auto Spacing:** Scales minimum GCP separation dynamically from segment size and GCP count (with fixed-metre override in **Advanced**).
- **Interior QC Check Points:** Placed strictly inside each segment's GCP convex hull (testing interpolation, never extrapolation), maximizing clearance from GCPs and boundaries.
- **D-RTK Base Station Siting:** Computes minimal base locations covering all active blocks within your configured radio/RTK range.
- **Flight Check Preview:** Built-in camera presets (`Zenmuse P1 35 mm`, `Mavic 3 Enterprise`, `Matrice 4E`, `Phantom 4 RTK`, plus `Custom`), live GSD, line spacing, speed cap, and per-segment flight-time estimates.

### Interactive Review & Clean Exports
- **Visual Map Workspace:** Drag points to reposition (seeing live segment membership), add/remove/convert GCP ↔ QC, type exact WGS 84 or projected coordinates, nudge with arrow keys (`1 m` / `10 m`), measure distances/areas, and undo/redo (`Ctrl+Z` / `Ctrl+Y`).
- **Basemaps:** Esri World Imagery, Imagery + Relief (World Hillshade), World Topographic, OpenTopoMap, OpenStreetMap Streets, or None *(offline)*.
- **Segment Review Checklist:** Step through segments (`]` / `[` / `R`), filter (`All`, `To check`, `To review`, `Edited`), and persist per-file edits, excluded features, and review marks automatically.
- **Clean Controller Outputs:** No noisy `"Placed: by hand"` / `"automatic"` metadata leaked into CSV/KML exports.

---

## Quick Start

### Requirements
- **Windows 10 / 11** with Microsoft Edge *(or Google Chrome)* installed
- **Python 3.8+** *(standard library only — zero `pip` packages required)*

### Launch
Double-click [`Flight Planner.pyw`](Flight%20Planner.pyw), or run from a terminal:

```bash
python "Flight Planner.pyw"
```

Open files using **Open** (`Ctrl+O`), drag-and-drop onto the window, or pass file paths directly as CLI arguments:

```bash
python "Flight Planner.pyw" path/to/survey_aoi.kml
```

*(Only one instance runs at a time; launching another passes its files straight to the open window. Loaded state and settings persist in `%APPDATA%\Flight Planner`.)*

### Supported Input Formats
| Format | Notes |
|---|---|
| **KML / KMZ** | Polygons (with holes & MultiGeometries) and LineStrings; smart `<Document>` / `<Folder>` / filename fallback when placemarks use generic names (`Untitled Polygon`, etc.) |
| **Shapefile** (`.shp` / `.zip`) | Reads `.prj` CRS and `.dbf` name attributes |
| **GeoPackage** (`.gpkg`) & **GeoJSON** | Polygons, MultiPolygons, LineStrings |
| **GPX** | Tracks & routes planned as corridors |
| **CSV** (`.csv` / `.txt`) | Auto-detects lon/lat or projected Easting/Northing (switchable between `PSD93 / UTM 39N–40N` and `WGS 84 / UTM 39N–40N`) |

---

## Parameters

The left panel folds cleanly with live summaries in each header. Essential controls stay visible while fine-tuning options sit inside collapsible **Advanced** drawers:

| Section | Visible Controls | Under **Advanced** |
|---|---|---|
| **Area of interest** | Enable/disable parts, per-feature cut azimuth override, **All / None / Clear** | — |
| **Segments** | Target **Segment size** (`km²`), sizing rule (**Min / Target / Max**), **Overlap between segments** (`m`), Route swath width | **Longest side** (`2 km`), **Cut direction** (`Auto` / `Fixed °`), **Zones for bent areas**, **Line up the cuts**, **Join offcuts** (`%`), **Regularise outlines** (`m` outward tolerance) |
| **Ground control** | **GCPs per segment**, **QC points per segment**, **Share GCPs between segments**, Route GCP spacing | **Shared GCPs per common edge**, **Anchor GCP in centre**, **GCP density floor** (`per km²`), **One QC per N GCPs**, **QC density floor** (`per km²`), **Min GCP spacing** (`Auto / Fixed m`), **Edge inset** (`m`), Route bend extra GCP angle |
| **RTK base** | Toggle D-RTK base placement & **Range** (`km`) | — |
| **Flight check** | **Camera** preset (or custom sensor), **Flight altitude** (`m`), live GSD / line spacing / speed readout | **Front overlap** (`%`), **Side overlap** (`%`), **Max speed** (`m/s`), **Turn time** (`s`), **Take-off/landing overhead** (`min`) |

---

## Exports

The **Export** tab writes selected deliverables to your chosen folder (always prompting before overwriting existing files):

| Output | Default | Description |
|---|:---:|---|
| **Segment KMLs for DJI Pilot 2** | On | `Segments for DJI Pilot 2/<name>.kml` — one flight polygon per file in crisp `StandardKML` format with CRLF line endings |
| **Control points CSV** | On | `<plan> - control points.csv` — choose **Full**, **Standard** (`Name, Type, E, N, lat, lon`), or **Simple** (`Name, E, N, lat, lon`) columns |
| **Control points KML** | On | `<plan> - control points.kml` — controller-ready KML carrying both WGS 84 lat/lon and grid Easting/Northing |
| **Segments CSV** | Optional | `<plan> - segments.csv` — flown area, dimensions, cut azimuth, flight time, GCP/QC counts, and base ID per segment |
| **GeoJSON** | Optional | `<plan> - segments.geojson` and `<plan> - control points.geojson` for QGIS / GIS |
| **Plan settings** | Optional | `<plan> - plan settings.json` snapshot for reproducibility |

Supported output grids: **PSD93 / UTM 40N** (`EPSG:3440`), **PSD93 / UTM 39N** (`EPSG:3439`), and **WGS 84 / UTM** (auto-zoned N/S).

---

## How It Works

1. **Local Metric Projection:** Each AOI part projects into an unwrapped conformal Transverse Mercator frame centred on the part (`engine.js`).
2. **Zone Decomposition:** Reflex corners trigger exact-area shifted chords (`chordSplitAt` + `shiftChordToExactArea`), keeping zones only when they outperform a single cut orientation.
3. **Orientation Search & Balanced Cutting:** Searches every `6°` plus minimum-bounding-rectangle axes, refines to `1°`, slices strips by area proportion with `cutAtArea`, balances concave multi-component strips via `balanceStrip`, aligns adjacent cuts, absorbs small offcuts, halves over-length pieces, and snaps output vertices.
4. **Control Point Placement:** Locks user pins first, fills shared edge/junction GCPs (respecting `apart` spacing), places perimeter + optional interior center-anchor GCPs via farthest-first / k-centre / boundary sliding (`settle`), then places QC check points inside the resulting GCP frame.
5. **Flight Estimation & Base Siting:** Computes GSD, line spacing, turn overhead, and minimum D-RTK base positions covering every segment centroid within range.

---

## Reviewing & Keyboard Shortcuts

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

## Project Structure

```
Flight Planner.pyw              Desktop launcher (Windows Edge app window)
CHANGELOG.md                    Release changelog (v1.1 upgrades & fixes)
ROADMAP.md                      Development plan & QGIS plugin comparison notes
flightplanner/
  app.py                        Local HTTP server (127.0.0.1, token-auth), file dialogs & export
  crs.py                        Supported CRSs & 7-parameter PSD93 Helmert datum transform
  geodesy.py                    Ellipsoids, ECEF, Helmert & Krueger Transverse Mercator
  readers.py                    KML, KMZ, Shapefile, GeoJSON, GeoPackage, GPX & CSV readers
  writers.py                    DJI Pilot 2 StandardKML, Control Points KML/CSV, GeoJSON writers
  web/
    engine.js                   Pure-JS segmentation, GCP/QC/base & flight estimation engine
    worker.js                   Web Worker runner
    app.js, app.css, index.html Interactive canvas map, review UI & dark/light themes
    icon.svg                    Brand logo
tests/
  test_engine.mjs               JS planning engine tests (Node test runner)
  test_flightplanner.py         Python CRS, reader, server & StandardKML writer tests
```

---

## Running Tests

Requires **Node.js** and **Python 3.8+**:

```bash
node --test tests/test_engine.mjs
python -B -m unittest discover -s tests -v
```

---

## License & Author

- **License:** [MIT License](LICENSE) (the QGIS plugin under `qgis_plugin/aerial_survey_flight_planner/` is licensed under [GPL-2.0-or-later](qgis_plugin/aerial_survey_flight_planner/LICENSE) for QGIS compatibility)
- **Author:** [Mustafa Mohammedain](https://github.com/MustafaMohammedain)
