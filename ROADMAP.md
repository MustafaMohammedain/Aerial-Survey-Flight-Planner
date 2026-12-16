# Roadmap & Development Plan — Aerial Survey Flight Planner

This file tracks the prioritized development plan, pending enhancements, and the deferred competitive comparison against QGIS flight-planner plugins for future discussion.

---

## Completed Recently

1. **Shape-Dependent Central GCP (`engine.js`, `core/engine.py`)** — Done.
2. **Location-Aware Top-3 Regional CRS (`crs.py`, `engine.js`, `app.js`, `dialog.py`)** — Done (surfacing **PSD93**, **ONGD17 `EPSG:9296`/`9295`**, and **WGS 84 UTM** in Oman, plus ETRS89/NAD83/GDA2020/global UTM on Export & Points).
3. **Native DJI WPML `.kmz` Waypoint Mission Export (`wpml.py`, `writers.py`)** — Done (`wpmz/template.kml` + `wpmz/waylines.wpml` for Pilot 2 & FlightHub 2).
4. **Actual Overlap Heatmap & GSD Raster / Camera Footprints (`overlap.py`, `dialog.py`, `app.js`)** — Done (pre-flight simulation with optional DEM + post-flight EO CSV check).

---

## Next Up (Development Plan)

---

## Pending Ideas & Polish

3. **Product Naming (`Aerial Survey Flight Planner`)**
   - Currently using `Aerial Survey Flight Planner` for the window title, documentation, and repository branding with compact `Flight Planner` in the app top bar. Expand or unify package/folder naming if desired later.
4. **Logo Variation Backup (`B. Plane + Path`)**
   - Currently using **B+. Plane + Frustum** (`flightplanner/web/icon.svg`, source in [`docs/assets/icon-plane-frustum.svg`](docs/assets/icon-plane-frustum.svg)).
   - The previous **B. Plane + Path** logo is kept in [`docs/assets/icon-plane-path.svg`](docs/assets/icon-plane-path.svg) if you ever switch back.
5. **Outer AOI Boundary Buffer / Margin (`engine.js`, `app.js`)**
   - Currently `Overlap between segments` expands internal cuts between adjacent segments only; the outer AOI perimeter remains exact (unless `Regularise outlines` expands concave notches outward).
   - Add an optional **Outer boundary margin (m)** setting under **Segments → Advanced** to preserve sidelap/end-lap along outer AOI boundaries.
6. **Custom XYZ Basemap / Offline Fallback (`app.js`)**
   - Optional user-supplied XYZ tile template URL or API key setting for high-volume commercial deployments beyond Esri/OSM fair-use public endpoints.
7. **Optional Divide Polygon Modes (`mode: count`, `layout: strips`)**
   - Expose fixed block-count splitting (`N` equal-area blocks regardless of target area) and 1D parallel strip slicing under **Segments → Advanced**.
8. **QGIS Plugin Port (3.44 LTR & 4.x / Qt6)**
   - See [docs/qgis-plugin-roadmap.md](docs/qgis-plugin-roadmap.md) for the pure-Python core port audit, `QgsProcessingProvider` design, local OSGeo4W QGIS 4 testing plan, and `metadata.txt` draft.

---

## Deferred Discussion: Remaining Capabilities from QGIS Flight-Planner Gap Analysis

*Remaining items from `https://plugins.qgis.org/?q=flight+planner` (`FlyPath`, `GeoFlight Planner`, `GeoLogic Flight Planner`, `Flight Planner – Refactored`, `GeoFly QGIS`, `GeoCad UAV Toolkit`, `Generate KMZ Mission for DJI FlightHub 2`):*

| Capability in QGIS Flight Planners | Status / Seen In | Potential Value for Aerial Survey Flight Planner |
|---|---|---|
| **Native DJI WPML `.kmz` waypoint mission export** | **Implemented (v1.1.0 / QGIS v0.3.0)** | Pilots can fly pre-computed lines, altitudes, gimbal pitch & shutter triggers directly in Pilot 2 / FlightHub 2. |
| **Actual overlap heatmap & GSD raster / camera footprints & projection centres** (pre-flight & post-flight EO check) | **Implemented (v1.1.0 / QGIS v0.3.0)** | Visualizes real overlap gaps, GSD variation on DEM slopes, and post-flight EO coverage. |
| **DEM / online elevation Terrain Following** | Pending (`FlyPath`, `GeoFlight`, `GeoLogic`) | **Very High** — maintains constant AGL and uniform GSD over hills, wadis, and quarries inside WPML `.kmz` exports. |
| **Multi-battery mission splitting** | Pending (`FlyPath`, `GeoCad`) | **High** — splits long sorties cleanly into battery-sized sub-missions with RTH reserve. |
| **Additional mission geometries** (Double-Grid / Smart Oblique 3D, Orbit/POI, Vertical Facade) | Pending (`FlyPath`, `GeoFlight`) | **Medium–High** — useful for 3D stockpiles, towers, cliffs, and vertical infrastructure. |
| **Motion-blur / shutter-interval speed calculator & target-GSD → altitude solver** | Pending (`GeoFlight`, `FlyPath`) | **Easy win** — enter target GSD (e.g., `2.0 cm`) to auto-solve altitude and warn on motion blur. |
| **Obstacle / NFZ / Max-endurance safety checks** | Pending (`GeoFly`, `GeoCad`) | **Medium** — warns when flight lines intersect restricted zones or exceed endurance. |

### Existing Unique Strengths
- Compact 2D equal-area AOI segmentation with exact concave strip balancing (`balanceStrip`) and exact-area bend zones.
- 4-way aligned cuts, regularised outlines, and seam-free snapped vertices.
- Automated GCP + QC + interior Center Anchor + shared-edge/junction GCPs + D-RTK base siting with interactive review & editing.
- Zero-install standalone execution with native `StandardKML` export for DJI Pilot 2 and Oman PSD93/UTM built-in.
