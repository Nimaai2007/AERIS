# AERIS — Autonomous Emergency Route Intelligence System

AERIS is an academic emergency-route intelligence prototype for demonstrating A*, D* Lite, vehicle capability reasoning and safe-stop selection on a local OpenStreetMap-derived road network or, in v4, an Overture Transportation-derived network.

## Road network architecture

```text
Overture Transportation
   Segment + Connector
          ↓
Local graph build
          ↓
Directed connector graph + real segment geometry
          ↓
A* initial route
          ↓
Dynamic event
          ↓
D* Lite incremental repair
          ↓
Emergency / safe-stop intelligence
          ↓
Leaflet map
```

Overture Transportation models road segments with LineString centerline geometry and connector references that define physical connectivity. Segment orientation is defined from the first geometry coordinate toward the last, while access restrictions can scope usable travel by heading and travel mode. AERIS imports those segment and connector features locally and builds its routing graph from them. (https://docs.overturemaps.org/guides/transportation/segments-and-connectors/)

## First run

On Windows, double-click `run.bat`. It creates a virtual environment if necessary, installs the required packages, downloads a bounded Coimbatore Overture Transportation extract, builds the local network, and starts the AERIS server.

The official Overture Python client supports bounding-box downloads and GeoJSON/GeoJSONSeq/GeoParquet output, and it uses Overture's catalog to target the latest release. (https://docs.overturemaps.org/getting-data/overturemaps-py/)

The first run needs internet access for the Overture download. After `data/overture_nodes.csv` and `data/overture_roads.csv` exist, A* and D* Lite operate on the local graph. The Leaflet basemap still needs internet access unless you configure a separate local tile source.

## Generated local network

`data/overture_nodes.csv` contains connector nodes. `data/overture_roads.csv` contains directed road edges with:

- Overture segment ID
- source and target connector IDs
- road class/subclass
- road name
- forward/backward heading
- speed estimate
- width estimate
- real local segment geometry
- retained prohibited-transition data

Overture's documentation explicitly defines connectors as routing decision points and says physical connectivity is determined through shared connector references rather than merely overlapping geometry. (https://docs.overturemaps.org/guides/transportation/segments-and-connectors/)

## Safe stops

AERIS keeps safe stops as a separate controlled dataset. The existing detailed CSV format is supported, and the engine also accepts the simple future format:

```csv
safe_spot_name,safe_spot_type,lat,lon
```

AERIS snaps each safe spot to the nearest local routing connector and evaluates reachability, route deviation and vehicle-specific constraints.

## Dynamic routing

A* is the initial search algorithm. D* Lite reuses its incremental search state when road costs change because of blockage, traffic spikes or hazards. Overture also models explicit prohibited transitions/turn restrictions. The importer preserves those records in the local edge data; the current AERIS graph router uses connector connectivity and directional access, while the stored transition records provide the basis for a future edge-state turn-restriction layer. (https://docs.overturemaps.org/schema/reference/transportation/segment/)

## Attribution

Overture Transportation publishes source information with its features, including source dataset and license metadata where available. OpenStreetMap contributors are displayed for the Leaflet basemap. AERIS stores the raw Overture extract metadata under `data/overture/` when the importer runs.

## Important

This is an academic decision-support prototype, not a safety-certified navigation or autonomous-driving system. The Overture import is a point-in-time local snapshot and should be refreshed when current road conditions matter.
