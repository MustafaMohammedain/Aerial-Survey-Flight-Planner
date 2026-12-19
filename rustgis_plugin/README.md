# Aerial Survey Flight Planner for RustGIS

Split large UAV photogrammetry AOIs and linear routes into compact, equal-area flyable blocks — with automated **GCPs**, **QC check points**, **D-RTK base stations**, flight-time/GSD estimation, and **DJI Pilot 2 `StandardKML`** export directly inside **RustGIS Desktop** and **`rustgis-cli`**.

> **Note:** Aerial Survey Flight Planner is a pure-Python process plugin (`runtime: "process"`, *Not sandboxed*) using **100% Python standard library** — zero external `pip` packages are needed. It runs on RustGIS Desktop and `rustgis-cli`, not in the browser app.

## Key Features

- **Analytical Equal-Area Segmentation:** Cuts concave, multi-part, and holed polygons into balanced flight blocks using bend-zone decomposition (`zones`), concave strip balancing (`balanceStrip`), 4-way aligned cuts (`align_cuts`), and exact inter-block overlap (`overlap_m`).
- **Linear Corridor / Route Planning:** Buffers route polylines to swath width, splits into max-length sorties with overlap, places alternating zig-zag GCPs, and reinforces sharp bends.
- **Automated Control Networks:** Places shared edge/junction GCPs, shape-dependent interior center-anchor GCPs (preventing vertical doming on compact 4+ GCP blocks while skipping elongated shapes), interior QC check points inside the GCP convex hull, and Welzl minimum-enclosing-circle D-RTK base stations.
- **Built-in Camera & Flight Check:** Presets for `Zenmuse P1` (`35 mm`, `24 mm`, `50 mm`), `Mavic 3 Enterprise`, `Matrice 4E`, and `Phantom 4 RTK` (plus custom focal length / sensor width / pixel width) with GSD, line/photo spacing, speed cap, and sortie-time estimates.
- **DJI Pilot 2 & Survey Crew Exports:** Writes executable **DJI WPML `.kmz`** missions (`WPML Missions for DJI Pilot 2/*.kmz`), byte-clean `StandardKML` segment polygons (`Segments for DJI Pilot 2/*.kml` with CRLF line endings), and controller CSVs/KMLs with both WGS 84 lat/lon and **PSD93 / UTM**, **ONGD17 / UTM (`EPSG:9296`/`9295`)**, or **WGS 84 / UTM** coordinates.

## Ribbon Tab, Commands & Tools

The **Aerial Survey Flight Planner** ribbon tab provides:

### Map Workflow (Interactive Commands)
- **Plan Active AOI** (`plan-active-layer`) — Plan flight blocks, GCPs, QC points, D-RTK bases, and preview flight lines from the active (or selected) vector layer, add auto-styled & labeled layers to the map, and optionally export DJI Pilot 2 KMLs.
- **Inspect AOI Layer** (`inspect-aoi`) — Report feature/selection counts, geometry breakdown, total area / route length, WGS 84 bounding box, estimated block count, and recommended local UTM / PSD93 grid CRS.
- **Export DJI KML & CSV** (`export-last-plan`) — Export the latest planned mission to a folder (or a temporary exports folder if left blank) as DJI WPML `.kmz`, DJI Pilot 2 `StandardKML`, Control Points CSV/KML, Segments CSV, GeoJSON, and Plan Settings JSON.
- **Reload Last Plan** (`add-last-plan-layers`) — Reload layers from the latest computed flight plan onto the map.

### Planning Tools (`Tools › Plugins › Aerial Survey Flight Planner`)
- **Plan Survey Mission** (`plan-survey-mission`) — Full polygon & route planning tool with 31 parameters covering segmentation, GCP/QC rules, D-RTK bases, camera/GSD, grid CRS, and optional folder export.
- **Plan Corridor / Route** (`plan-corridor`) — Dedicated linear corridor mission planner with swath width, zig-zag GCP spacing, and bend-angle reinforcement.
- **Plan Mission from File** (`plan-from-file`) — Read KML, KMZ, Shapefile (`.shp` / `.zip`), GeoJSON, GeoPackage, GPX, or CSV directly from disk and emit planned layers + exports.

### Flight Check
- **Flight Calculator** (`flight-calculator`) — Quick camera GSD, ground footprint, line/shot spacing, speed cap, and nominal `1 km²` sortie calculator.
- **Flight Check & GSD Calculator** (`tool:flight-check`) — Non-destructive GSD, block count, and sortie-time estimator for any vector AOI layer.

## Safety Guard

A built-in `max_blocks` pre-flight check (default `500`, `0` up to `2000`) prevents accidentally slicing continental-scale layers into millions of polygons; if exceeded, it reports the area and recommended `segment_area_km2` cleanly without hanging.

## Permissions

- `files`: Read local AOI files (`Plan Mission from File`) and write DJI Pilot 2 `StandardKML`, CSV, KML, and GeoJSON deliverables.
- `edit`: Add planned Flight Blocks, Control Points, D-RTK Bases, Core Cuts, and Flight Lines layers to the active RustGIS map (`host.addLayer`), apply symbology/labels, and zoom to the result.

## License

GNU General Public License v3.0 or later (`GPL-3.0-or-later`).
