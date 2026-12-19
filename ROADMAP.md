# Roadmap & Development Plan — Aerial Survey Flight Planner

This file tracks the prioritized engineering roadmap, pending enhancements, and explicit scope boundaries for **Aerial Survey Flight Planner**.

---

## Completed Recently

1. **Shape-Dependent Central GCP (`engine.js`, `core/engine.py`)** — Done.
2. **Location-Aware Top-3 Regional CRS (`crs.py`, `engine.js`, `app.js`, `dialog.py`)** — Done (surfacing **PSD93**, **ONGD17 `EPSG:9296`/`9295`**, and **WGS 84 UTM** in Oman, plus ETRS89/NAD83/GDA2020/global UTM on Export & Points).
3. **Native DJI WPML `.kmz` Waypoint Mission Export (`wpml.py`, `writers.py`)** — Done (`wpmz/template.kml` + `wpmz/waylines.wpml` for Pilot 2 & FlightHub 2).
4. **Actual Overlap Heatmap & GSD Raster / Camera Footprints (`overlap.py`, `dialog.py`, `app.js`)** — Done (pre-flight simulation with optional DEM + post-flight EO CSV check).
5. **Unified GNU GPL v3.0 License (`GPL-3.0-or-later`)** — Done (single copyleft license across repository, Desktop App, QGIS plugin, and RustGIS plugin).

---

## Next Up (Development Plan)

### Phase 1 — Surface-Conforming Missions & Pre-Flight Safety

1. **Polygon-Clipped / Notch-Safe Waylines (`wpml.py`)**
   - Clip every scanline strictly to true polygon boundaries and interior holes (paired entry/exit intersections) so waylines never bridge concave notches or excluded voids.
   - Fix QGIS finish-action mapping (`"hover"` → `"noAction"`) to match WPML v1.0.2 expectations.

2. **DEM Surface-Conforming Waylines (`wpml.py`, `dialog.py`)**
   - Reuse the offline QGIS DEM sampler (`make_qgis_dem_sampler`) to embed per-waypoint elevation profiles directly inside exported `.kmz` missions.
   - Add adaptive vertical simplification (Douglas–Peucker in Z) so flat areas stay lean while slopes hug the terrain closely.
   - Include NoData void guards (never drop a waypoint to `0` or `-9999` on missing cells) and an explicit **DEM vertical datum** selector (`EGM96 / MSL` vs `WGS 84 Ellipsoid`).
   - Support `EGM96` mode for DJI Pilot 2 (works without uploading a separate DEM onto the controller), `relativeToStartPoint` relative mode, and optional onboard `aboveGroundLevel` mode.

3. **Pre-Flight Safety & Kinematics Checks (`dialog.py`, `engine.js`, `app.js`)**
   - Low-AGL clearance warnings (`< 30 m AGL` or negative height relative to takeoff).
   - Target-GSD → altitude solver and shutter motion-blur pixel estimate.
   - Per-segment endurance and waypoint-cap alerts in the **Segments** table.

### Phase 2 — Fleet Profiles, Multi-Pass Patterns & Multi-Part Sorties

4. **Unified Aircraft & Sensor Registry (`wpml.py`, `engine.js`)**
   - Centralize sensor dimensions, focal length, resolution, shutter interval, speed cap, endurance, waypoint limit, and WPML identifiers — prioritizing widely used mapping fleets:
     - **Enterprise (DJI Pilot 2 / FlightHub 2):** Matrice 350/300 RTK + Zenmuse P1 & Zenmuse L2, Matrice 4E / 4T, Mavic 3E / 3T / 3M, Matrice 30 / 30T *(plus Phantom 4 RTK for camera check & `StandardKML`)*.
     - **Common Compact / Prosumer (DJI Fly WPML):** DJI Mini 4 Pro, DJI Air 3 / 3S, DJI Mavic 3 / Classic / Pro — routed through a dedicated `dji_fly` WPML writer path without disturbing enterprise Pilot 2 exports.

5. **Multi-Pass Survey Patterns (under `Advanced`)**
   - Expose a single **Flight pattern** dropdown under **Advanced** (keeping **Basic** uncluttered):
     - **2D Nadir Grid** *(default)*
     - **Orthogonal Double-Grid (90° second pass)** — for 3D reconstructions, steep quarries, stockpiles, and LiDAR.
     - **5-Direction 3D Grid (Nadir + 4 Tilted Passes)** — for dense 3D urban and structural modeling.

6. **Trigger Modes & Automatic Multi-Part Sortie Export**
   - Default to **Distance-Interval** (`multipleDistance`) for Pilot 2 aircraft.
   - Expose **Per-Exposure Waypoint** and **Timed-Interval Advisory** trigger options only when a DJI Fly aircraft is selected.
   - Automatically split a segment's exported `.kmz` into sequential parts (`_part1.kmz`, `_part2.kmz`) whenever waypoint count exceeds firmware caps (e.g., ~199 on DJI Fly) or duration exceeds usable battery endurance.

### Phase 3 — Endurance-Budget Sizing & Canvas Sketching

7. **Endurance-Budget Block Sizing (with Optional Safety Reserve Margin)**
   - Optional helper that computes target **Segment size (km²)** from the selected aircraft's battery time:
     - `usable_min = endurance_min × (1 − reserve_pct) − transit_overhead_min`
   - Includes an **optional** configurable **RTH / wind / battery-aging reserve margin** (e.g., `25–30%` preset, or `0%` / disabled) plus takeoff, climb/transit, and landing overhead — so pilots entering their own real-world sortie time don't double-deduct a reserve, while those starting from nominal spec-sheet endurance can enable it.

8. **Quick Canvas AOI Sketch Tool (QGIS Plugin)**
   - Lightweight **Draw** button beside the file picker in **Input AOI** (`QgsRubberBand`) to sketch a temporary memory polygon directly on the QGIS canvas without pre-creating a scratch layer.

---

## Pending Ideas & Polish

1. **Outer AOI Boundary Buffer / Margin (`engine.js`, `app.js`)**
   - Currently `Overlap between segments` expands internal cuts between adjacent segments only; the outer AOI perimeter remains exact (unless `Regularise outlines` expands concave notches outward).
   - Add an optional **Outer boundary margin (m)** setting under **Segments → Advanced** to preserve sidelap/end-lap along outer AOI boundaries.
2. **Custom XYZ Basemap / Offline Fallback (`app.js`)**
   - Optional user-supplied XYZ tile template URL or API key setting for high-volume commercial deployments beyond Esri/OSM fair-use public endpoints.
3. **Optional Divide Polygon Modes (`mode: count`, `layout: strips`)**
   - Expose fixed block-count splitting (`N` equal-area blocks regardless of target area) and 1D parallel strip slicing under **Segments → Advanced**.
4. **Product Naming (`Aerial Survey Flight Planner`)**
   - Currently using `Aerial Survey Flight Planner` for the window title, documentation, and repository branding with compact `Flight Planner` in the app top bar. Expand or unify package/folder naming if desired later.
5. **Logo Variation Backup (`B. Plane + Path`)**
   - Currently using **B+. Plane + Frustum** (`flightplanner/web/icon.svg`, source in [`docs/assets/icon-plane-frustum.svg`](docs/assets/icon-plane-frustum.svg)).
   - The previous **B. Plane + Path** logo is kept in [`docs/assets/icon-plane-path.svg`](docs/assets/icon-plane-path.svg) if you ever switch back.
6. **QGIS Plugin Port Notes (3.44 LTR & 4.x / Qt6)**
   - See [docs/qgis-plugin-roadmap.md](docs/qgis-plugin-roadmap.md) for the pure-Python core port audit, `QgsProcessingProvider` design, local OSGeo4W QGIS 4 testing plan, and `metadata.txt` notes.

---

## Explicitly Out of Scope (Design Guardrails)

- **No hosted cloud accounts or third-party mission sync:** Staying 100% local, offline, and zero-dependency protects enterprise/government survey data privacy and avoids ongoing hosting maintenance.
- **No direct USB/MTP/ADB controller pushing:** Avoids fragile OS-specific drivers and preserves zero-dependency compliance for `plugins.qgis.org`.
- **No single-object inspection/media modes (Orbit / 360° Panorama):** Outside ASFP's core multi-block photogrammetry, corridor, and ground-control planning scope.

---

## Existing Unique Strengths

- Compact 2D equal-area AOI segmentation with exact concave strip balancing (`balanceStrip`) and exact-area bend zones.
- 4-way aligned cuts, regularised outlines, and seam-free snapped vertices.
- Automated GCP + QC + interior Center Anchor + shared-edge/junction GCPs + D-RTK base siting with interactive review & editing.
- Pre-flight & post-flight EO overlap heatmaps, actual GSD rasters, projection centres, and camera footprints.
- Zero-install standalone execution, QGIS plugin, and RustGIS plugin under `GPL-3.0-or-later`, with native `StandardKML` / DJI WPML `.kmz` exports and built-in regional CRS recommendations (**PSD93**, **ONGD17**, and global UTM).
