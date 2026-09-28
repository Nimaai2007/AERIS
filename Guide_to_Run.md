# AERIS v4 — Run Guide

1. Install Python 3.11+.
2. Double-click `run.bat`.
3. On the first run, AERIS installs the Overture client and downloads the Coimbatore transportation `segment` and `connector` extracts.
4. AERIS builds `data/overture_nodes.csv` and `data/overture_roads.csv`.
5. The server starts at `http://127.0.0.1:8000/`.

The Overture Python client officially supports bounding-box downloads and GeoJSONSeq/GeoParquet output. (https://docs.overturemaps.org/getting-data/overturemaps-py/)

AERIS's graph is local after import. `segment` LineString geometry supplies the road shape, and `connectors` establish physical network connectivity. The first coordinate of a segment is its start and the last is its end, giving AERIS a meaningful segment orientation. (https://docs.overturemaps.org/guides/transportation/segments-and-connectors/)

The UI workflow is:

```text
Generate A* route
      ↓
Drag 🚑 along the blue route
      ↓
Trigger a vehicle failure
      ↓
AERIS ranks safe-stop candidates
      ↓
Orange emergency route to the selected safe stop
```

Dynamic event buttons update a directed graph edge and call D* Lite for incremental replanning.
