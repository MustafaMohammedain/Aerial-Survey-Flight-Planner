# Aerial Survey Flight Planner for QGIS

Split large UAV photogrammetry AOIs and linear routes into compact, equal-area flight blocks — with automated **GCPs**, **QC check points**, **D-RTK base stations**, **DJI WPML `.kmz`** waypoint missions, **StandardKML** polygons, and **overlap / GSD / EO checks** directly inside **QGIS 3.22+ (Qt5)** and **QGIS 4.x (Qt6)**.

## How to Open

- **Upper Toolbar:** Click the **Aerial Survey Flight Planner…** icon in the QGIS **Plugins** toolbar to open the non-modal split-pane workspace dialog.
- **Menu:** Open **Vector → Aerial Survey Flight Planner**.
- **Processing Toolbox:** Expand **Aerial Survey Flight Planner → Plan Survey Mission** (`aerial_survey_flight_planner:plan_survey_mission`) to run in the Toolbox, Graphical Modeler, Batch Runner, or PyQGIS scripts.

## Key Features

- **Native Split-Pane Workspace:** Fast, zero-WebEngine PyQt5/PyQt6 dialog with **Dock / Float** side-panel docking, **Pin on top**, **Basic / Advanced** Setup tabs, a direct disk AOI file browser (`…`), and **Segments**, **Points**, **Overlap & EO Check**, and **Export / WPML** tabs on the right while keeping the QGIS map canvas interactive.
- **Smart Flight Blocks & Corridors:** Analytical equal-area 2D segmentation with concave bend zones, exact strip balancing, 4-way aligned cuts, inter-block overlap, and corridor swath planning.
- **Automated Control Networks:** Shared edge/junction GCPs, shape-dependent center anchor on compact `4+` GCP blocks, interior QC check points, interactive map pin picking, and D-RTK base siting.
- **Native DJI WPML `.kmz` & StandardKML Export:** Writes executable `WPML Missions for DJI Pilot 2/*.kmz` (`wpmz/template.kml` + `wpmz/waylines.wpml` for M350/M300+P1, M3E, M4E) alongside `Segments for DJI Pilot 2/*.kml` and controller CSV/KML files.
- **Location-Aware Top-3 Output CRS:** Automatically recommends the top 3 local coordinate systems worldwide on **Export** and **Points** tables (**WGS 84 UTM**, **ETRS89**, **NAD83**, **GDA2020**, and regional datums).
- **Pre-Flight & Post-Flight Overlap / GSD Check:** Generates lightweight **Projection centres**, outline-only **Camera footprints** (with stride & selected-segment options), and color-ramped **Overlap heatmap** (`UInt16`) + **Actual GSD** (`Float32`) GeoTIFFs with optional QGIS DEM terrain sampling or post-flight EO CSVs.
- **Auto-Styled Map Outputs:** Adjacency-coloured blocks, red GCP triangles (ringed when shared), cyan QC targets, amber D-RTK squares, scale-adaptive `@map_scale` marker sizing, scale-gated control-point labels, and persistent GeoPackage/QML styles.

## Requirements

- **QGIS 3.22 or newer** (compatible with QGIS 3.x and QGIS 4.x).
- **No external Python packages required** — 100% pure Python + QGIS built-in PyQt.

## Source & License

- Homepage & Source: https://github.com/MustafaMohammedain/aerial-survey-flight-planner
- License: GNU General Public License v3.0 or later (`GPL-3.0-or-later`). See [LICENSE](LICENSE).
