# Changelog — Flight Planner

## v1.1.0 — Desktop App, QGIS Plugin v0.3.0, RustGIS Plugin v1.1.0 (2026-12-16)

### QGIS Plugin v0.3.0 (Native Dockable/Pinnable Workspace, Web UI Removed)
- **Removed Chromium Web UI & old narrow dock:** Deleted `ui/web_dialog.py`, `ui/dock_widget.py`, and `qgis_plugin/aerial_survey_flight_planner/web/` (reducing the plugin ZIP from WebEngine-coupled assets to a lightweight `~177 KB` pure-Python/PyQt package).
- **New `FlightPlannerDialog` (`ui/dialog.py`):** Spacious Raster-Shifter-style split-pane window (`QSplitter` with Setup on the left and `Segments`, `Points`, `Overlap & EO Check`, and `Export / WPML` tabs on the right), with **Dock / Float** side-panel docking, **Pin on top**, `Basic` / `Advanced` Setup tabs (with modified badge & reset), direct disk AOI file browser (`…` supporting GPKG, SHP, GeoJSON, KML/KMZ, GPX, FGB, TAB), and Output Grid CRS placed exclusively on Export and Points tables.
- **Scale-adaptive QGIS symbology & labels (`ui/styling.py`):** Proportional `@map_scale` marker sizes, airier block fills, prioritized 2-tier block labels, and scale-gated GCP/QC labels (`<= 1:20,000`) so overview maps stay clean and readable.
- **Processing Toolbox updates (`processing/algorithm.py`):** Simplified primary parameters to the 7 essential fields (moving secondary options under `Advanced`), added `ONGD17 / UTM zone 40N (EPSG:9296)` and `ONGD17 / UTM zone 39N (EPSG:9295)` to `GRID_CRS`, and added `EXPORT_WPML` (default `True` when `EXPORT_FOLDER` is set).

### Location-Aware Top-3 Regional Output CRS (`crs.py`, `engine.js`, `app.js`, `dialog.py`, `rustgis_plugin`)
- Added `GRS80`, **ONGD17** (`EPSG:9296` / `9295` / `9297`), **ONGD14** read/export (`EPSG:7375` / `7374`), **ETRS89 UTM** (`25828–25838`), **NAD83 UTM** (`26901–26923`), and **GDA2020 MGA** (`7849–7856`).
- Added offline centroid-based `recommend_crs()` / `recommendCrs()` surfacing the top 3 regional grids on Export & Points selectors (e.g., Oman: **PSD93 UTM**, **ONGD17 UTM**, **WGS 84 UTM**).

### Native DJI WPML `.kmz` Waypoint Mission Export (`wpml.py`, `writers.py`)
- Added pure-Python WPML v1.0.2 `.kmz` archive generation (`wpmz/template.kml` + `wpmz/waylines.wpml`) with `gimbalRotate` pitch control, `finishAction`, and per-pass `multipleDistance` `takePhoto` action groups for **Matrice 350 RTK + P1**, **Matrice 300 RTK + P1**, **Mavic 3 Enterprise**, and **Matrice 4E**.

### Actual Overlap Heatmap, GSD Raster, Camera Footprints & Projection Centres (`overlap.py`, `engine.js`, `app.js`, `dialog.py`)
- **Pre-flight & Post-flight EO Check:** Pure-Python 3D ray-to-ground footprint projection, optional QGIS DEM terrain sampling, post-flight EO CSV parser (WGS 84 or projected E/N with automatic DJI `-90°` gimbal pitch normalization), and uncompressed GeoTIFF writers (`UInt16` overlap count and `Float32` actual GSD in `cm/px`).
- **Performance & Projection Centres:** Added lightweight **Projection centres** layer in both QGIS and the Desktop web canvas, outline-only QGIS footprints with `every N photo(s)` stride and spatial indexing, `compute_rasters=False` fast path, reusable local TM frames, and viewport-culled / adaptive-stride canvas rendering.

## QGIS plugin v0.2.1 (2026-12-07)

0.2.0 was blocked by the plugins.qgis.org scan; this version addresses everything it reported, with no behaviour change.

- **Security scan (Bandit B406)**: `core/writers.py` no longer imports `xml.sax.saxutils.escape`; a local `escape()` gives identical output. The plugin only writes KML and never parses XML.
- **Qt6 compatibility**: scoped enums `QgsTask.Flag.CanCancel`, `QFrame.Shape.StyledPanel`, `QFrame.Shape.NoFrame` and `QMessageBox.StandardButton.Yes` (also valid on QGIS 3 / PyQt5).
- **Code quality (flake8)**: 23 lambda assignments in `core/engine.py` became nested functions, and an ambiguous `l` in `core/geometry.py` was renamed.
- Friendlier plugin description and "about" text on plugins.qgis.org.

## v1.0.1 — desktop app, QGIS plugin 0.2.0, RustGIS plugin 1.0.1 (2026-12-07)

### Engine fixes (desktop `engine.js` and plugin `core/engine.py`)
- **Python crash on tiny or flat polygons** (`min() iterable argument is empty` in `assess`): the Python port now treats "no GCPs yet" as an infinite gap, exactly as `engine.js` does.
- **Self-crossing outlines hung the planner**: a bowtie / figure-eight AOI ran for 80 s in JS (minutes in Python) and produced dozens of nonsense blocks. Both engines now detect crossing edges with a fast x-sweep (20,000 vertices in ~0.02 s) and report `outline crosses itself; fix the geometry first`.
- **Zero-area polygons** (collinear or under 1 m²) are reported instead of yielding an empty block.
- **Desktop vs QGIS/RustGIS plans drifted apart on large AOIs** (e.g. 125 vs 115 blocks): equal-area twin offcuts were ordered by last-bit float noise, which differs between V8 and CPython. `absorb` now breaks ties deterministically (relative tolerance `TIE = 1e-9`) in both engines. Python's skip set also holds the pieces themselves, so a reused `id()` can no longer skip the wrong piece.

### Other
- Versions: desktop 1.0.1 (`BUILD` date bumped so a running older server is replaced), RustGIS plugin 1.0.1 (rebuilt with the fixed engine), QGIS plugin 0.2.0.
- New **Plane + Frustum** logo for the desktop app and QGIS plugin; the previous Plane + Path logo is kept in `docs/assets/icon-plane-path.svg`.
- QGIS `metadata.txt` email set; unused imports removed from the RustGIS entry point.
- New tests: `tests/test_engine_robustness.py` (degenerate inputs and a Python/JS parity case) and `tests/test_qgis_styling.py`.

## QGIS plugin v0.2.0 — styling and plugin fixes (2026-12-07)

### Fixes
- **Processing outputs were never auto-styled**: QGIS runs algorithms on a temporary clone and deletes it before loading results; the post-processors only lived on that clone, so their Python side was garbage-collected and QGIS fell back to random default symbols. Post-processors are now kept alive at module level (`PlanLayerPostProcessor.create`).
- **Orphaned layers on re-plan**: Re-running a plan removed the old layer-tree group but left its memory layers registered in the project. They are now removed with the group.
- **Unwanted temp exports from the Processing dialog**: The optional export folder no longer defaults to a temporary folder, so DJI/controller files are only written when a folder is chosen.
- **QGIS 4 readiness**: The layer picker uses `Qgis.LayerFilters` where available (the `QgsMapLayerProxyModel.Filter` overload is deprecated since 3.34); the saved-style call uses the non-deprecated `saveDefaultStyle(categories)` form with a fallback for older versions.
- Corridor flight lines in Processing are guarded against segments without a route line (matching the dock path).

### Built-in auto-styling
- Colours now match the Web UI and controller KML: adjacency-coloured flight blocks (same greedy colouring as `app.js`, so touching blocks never share a colour), **red GCP triangles** (with a ring when shared between segments), **cyan QC targets**, **amber D-RTK squares**.
- Block labels: name, area (km²) and flight minutes, placed inside the polygon clear of markers; blocks with checks get a **red dashed outline** and a ⚠ prefix.
- New **D-RTK coverage** layer (ground circle at the configured base range), hidden by default in the dock; optional `OUTPUT_COVERAGE` in Processing.
- Styles are **saved with file outputs**: inside the GeoPackage as its default style, or as a `.qml` sidecar for Shapefiles, so outputs reopen styled.
- New Vector-menu action **Apply Plan Styling to Selected Layer(s)** (auto-detects the layer role from its fields) and a Processing option to turn auto-styling off.
- New fields: `color` on blocks/cores and `seg_count` on control points.

## v1.1 (2026-12-05)

### Segmentation Engine (Ported from Divide Polygon & Hardened)
- **Active-slab `cutAtArea` & allocation-free `areaBelow`**: Uses active-edge bucketing, periodic slab pruning, safeguarded secant/bisection root finding, and monotone `loU`/`loV` tightening for faster and tighter equal-area cuts.
- **Concave multi-component strip balancing (`balanceStrip`) & opposite sweep**: Hands surplus area slabs forward across concave bays (e.g., E/U-shaped polygons) and tests `ang + Math.PI` opposite sweep directions when components unbalance.
- **Bend-zone exact-area chord shifting (`shiftChordToExactArea`)**: Evaluates both unshifted and exact-area-shifted bend chords across top zone candidates, with an early `zonesOf` short-circuit when `w0 < 0.08 * A`.
- **Vertex snapping (`snapVertices`)**: Snaps cut/overlap segment vertices against original AOI coordinates via a spatial hash to eliminate tiny rotation seams.
- **Strip-indexed `alignCuts` & adaptive coarsening**: Speeds up 4-way cut alignment and scales angle-search granularity cleanly for very high segment counts (`N > 120` / `N > 400`).
- **Numerical & global projection safety**: Added antimeridian (`±180°`) longitude unwrapping in `partFrame`, TM pole/`atanh` clamping, and 6-iteration inverse projection in both `flightplanner/web/engine.js` and `flightplanner/geodesy.py`. Removed dead `splitStrips`/`allocate` helpers and scaled geometric tolerances relative to polygon span.

### Control Points (GCP / QC) & Naming Fixes
- **Fixed runaway 12-GCP bug on thin/acute polygons (`AOI-2-01`)**: Computed geometrically reachable `cornerFloor(i)` per block, settled points before testing completion, kept strict spacing on extra points beyond `need`, and stopped adding points once improvement drops below 8%.
- **Fixed unshared cross-segment GCP repulsion**: When `Share GCPs between segments` is off, segments no longer repel neighbors' independent corner GCPs inward.
- **Fixed narrow-block inset & QC starvation**: `insC` only reserves neighbor overlap margin when an adjacent segment exists; `sharedSites` uses narrow-block inset clamping; QC placement includes a 3rd fallback relaxing `edgeMin` to `geo[i].ins`.
- **Center Anchor GCP (`centerGcp: true` default)**: Anchors one GCP deep in the interior center for blocks with **4+ GCPs** (when space permits without breaking perimeter framing) to suppress photogrammetric vertical doming/bowling.
- **Dynamic Auto GCP Spacing (`gcpApartMode: 'auto'` default)**: Automatically scales minimum GCP separation from median segment area and target GCP count, plus per-block width/area scaling; manual fixed distance remains under **Advanced**.
- **GCPs per segment primary**: `GCPs per segment` (`3` default) and `QC points per segment` (`1` default) now drive point placement directly; area density (`per km²`) moved to **Advanced** (`0` by default). Automatic `schema: 2` settings migration preserves user preferences cleanly.
- **Corridor manual pin scoping**: Manual GCPs placed in unshared corridor overlaps belong to a single segment only.
- **Converted-then-deleted point handling & naming**: Preserves `origKind` so deleting a converted auto point never respawns the old point; suppresses moved-from positions by `kind`; keeps already-numbered single segments (`AOI-1-01`) without appending `-01`.

### Readers, Exports & UI
- **KML name fallback (`readers.py`)**: Generic names (`Untitled Polygon`, `Untitled Path`, etc.) now fall back to attribute name, `<Document>`/`<Folder>` name, or file stem.
- **Clean export attributes (`writers.py`, `app.js`)**: Removed `"Placed"` / `"by hand"` / `"automatic"` columns/attributes from Control Points KML, Control Points CSV, and clipboard copy.
- **Optional GeoJSON & Standard CSV**: GeoJSON, Segments CSV, and Plan settings are now optional (unchecked by default); added **`Standard (Name, Type, E, N, lat, lon)`** CSV export layout.
- **Simplified UI**: Moved advanced tuning options into collapsible **Advanced** drawers under **Ground control** and **Flight check**; added a **Clear** button next to `All / None` to unload AOIs cleanly; fixed map label truncation on single segments, unused pin layer filtering, concave label placement (`interiorPoint`), and `Flight check` header wrapping; auto-filled parent project folder/name for multi-file folder loads.
- **Brand logo (`web/icon.svg`)**: Redesigned to a flat `64×64` cool silver (`#b6c0cb`) & signature crimson (`#fa1228`) `Plane + Path` vector matching sibling GeoTools utilities.
