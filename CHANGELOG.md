# Changelog — Flight Planner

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
