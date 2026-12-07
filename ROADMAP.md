# Roadmap & Development Plan — Aerial Survey Flight Planner

This file tracks the prioritized development plan, pending enhancements, and the deferred competitive comparison against QGIS flight-planner plugins for future discussion.

---

## Next Up (Development Plan)

1. **Shape-Dependent Central GCP (`engine.js`)**
   - Keep `Anchor GCP in centre` smart and geometry-aware: even when toggled **On**, automatically skip central anchoring on elongated or narrow polygons (e.g., aspect ratio $L / W > 2.5$ or narrow waist where a center GCP crowds perimeter side points, such as thin diamonds) while anchoring compact polygons ($L / W \le 2.5$) where interior anti-doming control strengthens the photogrammetric block.
2. **Location-Aware Top-3 Regional CRS (`crs.py`, `engine.js`, `app.js`)**
   - Offline centroid-based bounding-box and datum lookup (zero network/API cost) surfacing the **top 3 local CRSs** for the loaded AOI's region at the top of the CRS selector:
     - *Example (Oman)*: **WGS 84 / UTM 40N** (`EPSG:32640`), **PSD93 / UTM 40N** (`EPSG:3440`), and **ONGD14 / UTM 40N** (`EPSG:9300`) — plus neighboring Zone 39N where appropriate, and global local WGS 84 UTM + `EPSG:4326` fallback everywhere else.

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

## Deferred Discussion: QGIS Flight-Planner Plugins Gap Analysis

*For future comparison against plugins on `https://plugins.qgis.org/?q=flight+planner` (`FlyPath`, `GeoFlight Planner`, `GeoLogic Flight Planner`, `Flight Planner – Refactored`, `GeoFly QGIS`, `GeoCad UAV Toolkit`, `Generate KMZ Mission for DJI FlightHub 2`):*

| Capability in QGIS Flight Planners | Seen In | Potential Value for Aerial Survey Flight Planner |
|---|---|---|
| **Native DJI WPML `.kmz` waypoint mission export** (executable directly in DJI Pilot 2 / FlightHub 2, not only AOI polygons) | FlyPath, GeoLogic, FlightHub 2 KMZ | **Very High** — pilots can fly pre-computed lines, altitudes, gimbal pitch & triggers directly. |
| **DEM / online elevation Terrain Following** | FlyPath, GeoFlight, GeoLogic, Flight Planner Refactored | **Very High** — maintains constant AGL and uniform GSD over hills, wadis, and quarries. |
| **Multi-battery mission splitting** | FlyPath, GeoCad | **High** — splits long sorties cleanly into battery-sized sub-missions with RTH reserve. |
| **Additional mission geometries** (Double-Grid / Smart Oblique 3D, Orbit/POI, Vertical Facade) | FlyPath, GeoFlight | **Medium–High** — useful for 3D stockpiles, towers, cliffs, and vertical infrastructure. |
| **Actual overlap heatmap & GSD raster / camera footprints** (pre-flight & post-flight EO check) | Flight Planner Refactored, GeoCad | **Medium** — visualizes real overlap gaps on sloped terrain prior to launch. |
| **Motion-blur / shutter-interval speed calculator & target-GSD → altitude solver** | GeoFlight, FlyPath | **Easy win** — enter target GSD (e.g., `2.0 cm`) to auto-solve altitude and warn on motion blur. |
| **Obstacle / NFZ / Max-endurance safety checks** | GeoFly, GeoCad | **Medium** — warns when flight lines intersect restricted zones or exceed endurance. |

### Existing Unique Strengths
- Compact 2D equal-area AOI segmentation with exact concave strip balancing (`balanceStrip`) and exact-area bend zones.
- 4-way aligned cuts, regularised outlines, and seam-free snapped vertices.
- Automated GCP + QC + interior Center Anchor + shared-edge/junction GCPs + D-RTK base siting with interactive review & editing.
- Zero-install standalone execution with native `StandardKML` export for DJI Pilot 2 and Oman PSD93/UTM built-in.
