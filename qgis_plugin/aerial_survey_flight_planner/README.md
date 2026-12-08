# Aerial Survey Flight Planner — QGIS Plugin

Split large UAV photogrammetry AOIs and corridors into compact flight blocks with automated GCPs, QC check points, D-RTK base stations, flight-time estimates, and DJI Pilot 2 `StandardKML` export directly inside **QGIS 3.22+ (Qt5)** and **QGIS 4.x (Qt6)**.

## Usage
- Open **Processing Toolbox → Aerial Survey Flight Planner → Plan Survey Mission (Blocks, GCPs, QC & D-RTK)** (or click the **Plugins toolbar** / **Vector → Aerial Survey Flight Planner** menu entry).
- Select any polygon or line layer (in any CRS), set **Segment size (km²)**, **Overlap (m)**, **GCPs / QC points per segment**, and **Camera / Flight altitude**.
- Outputs generated as native QGIS vector layers:
  - **Flight blocks (with overlap)**
  - **Control points (GCP & QC)** *(with both WGS 84 lat/lon and grid Easting/Northing)*
  - **D-RTK base stations** *(optional)*
  - **Core segment cuts** *(optional)*
  - **Preview flight lines** *(optional)*
  - **D-RTK coverage** *(optional range circles)*
- Every output is **styled automatically** to match the Web UI: adjacency-coloured blocks labelled with area, GCP/QC counts and flight minutes (red dashed outline on blocks with checks), red GCP triangles (ringed when shared), cyan QC targets, amber D-RTK squares. GeoPackage outputs store the style inside the file (Shapefiles get a `.qml`), so they reopen styled. Turn it off under **Advanced Parameters → Apply built-in styling**.
- To restyle saved outputs later, select them and use **Vector → Aerial Survey Flight Planner → Apply Plan Styling to Selected Layer(s)**.
- Set **Export folder** under **Advanced Parameters** to also write `Segments for DJI Pilot 2/*.kml` and controller CSV/KML files.

## Source & License
- Homepage & Source: https://github.com/MustafaMohammedain/aerial-survey-flight-planner
- License: GPL-2.0-or-later (GNU General Public License v2.0 or later)
