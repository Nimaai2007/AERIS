from pathlib import Path
from typing import Optional
from fastapi import FastAPI, HTTPException
from fastapi.middleware.cors import CORSMiddleware
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field
from .aeirs_engine.engine import AEIRSEngine, FailureType, nearest_node

BASE = Path(__file__).resolve().parents[1]
engine = AEIRSEngine(BASE / 'data')
app = FastAPI(title='AERIS - Autonomous Emergency Route Intelligence System', version='5.0.0')
app.add_middleware(CORSMiddleware, allow_origins=['*'], allow_methods=['*'], allow_headers=['*'])

# ── request / response models ──────────────────────────────────────
class Point(BaseModel):
    lat: float
    lon: float

class RouteRequest(BaseModel):
    start: Point
    destination: Point

class PositionRequest(BaseModel):
    lat: float
    lon: float
    speed_kph: float = Field(50, ge=0, le=160)

class EmergencyRequest(BaseModel):
    failure: str
    speed_kph: float = Field(50, ge=0, le=160)
    current_lat: Optional[float] = None
    current_lon: Optional[float] = None
    time_period: str = 'midday'

class DynamicEventEdge(BaseModel):
    source: str
    target: str

class DynamicUpdateRequest(BaseModel):
    event_type: str = Field(..., description="ROAD_BLOCKED | TRAFFIC_SPIKE | HAZARD_DETECTED | ROAD_REOPENED")
    edge: DynamicEventEdge
    current_lat: Optional[float] = None
    current_lon: Optional[float] = None
    time_period: str = 'midday'
    severity_multiplier: float = 2.5

# ── module-level route state ───────────────────────────────────────
LAST_ROUTE: Optional[dict] = None

# ── endpoints ──────────────────────────────────────────────────────
@app.get('/api/health')
def health():
    return {'status':'ok','product':'AERIS','version':'5.0.0','data_mode':'local Overture Transportation graph' if engine.using_overture else 'legacy CSV','network':engine.road_network_stats()}

@app.get('/api/locations')
def locations():
    return [{'id':r['location_id'],'name':r['name'],'lat':float(r['lat']),'lon':float(r['lon'])} for r in engine.landmarks]

@app.get('/api/road-network')
def road_network():
    return {'provider':'Overture Maps Foundation','storage':'local','using_overture':engine.using_overture,**engine.road_network_stats()}

@app.get('/api/safe_stops')
def safe_stops():
    return [{
        'id': s.id, 'label': s.label, 'lat': s.lat, 'lon': s.lon,
        'kind': s.kind, 'tier': s.tier, 'near_node': s.near_node,
        'base_safety': s.base_safety, 'clearance_m': s.clearance_m,
        'width_m': s.width_m
    } for s in engine.stops]

@app.post('/api/route')
def route(req: RouteRequest):
    global LAST_ROUTE
    try:
        LAST_ROUTE = engine.normal_route(
            req.start.lat, req.start.lon,
            req.destination.lat, req.destination.lon)
        LAST_ROUTE['requested_start'] = {'lat': req.start.lat, 'lon': req.start.lon}
        LAST_ROUTE['requested_destination'] = {'lat': req.destination.lat, 'lon': req.destination.lon}
        return LAST_ROUTE
    except ValueError as e:
        raise HTTPException(400, str(e))

@app.post('/api/emergency')
def emergency(req: EmergencyRequest):
    global LAST_ROUTE
    if LAST_ROUTE is None:
        raise HTTPException(400, 'Create a normal route before triggering an emergency.')
    try:
        f = FailureType(req.failure)
    except ValueError:
        raise HTTPException(400, 'Unknown failure type.')

    if req.current_lat is not None and req.current_lon is not None:
        # Snap the dragged vehicle to the nearest point on the active AERIS route,
        # then use that route node as the graph search origin. This prevents a
        # nearby parallel road from becoming an accidental starting edge.
        idx = engine._nearest_route_index(
            req.current_lat, req.current_lon, LAST_ROUTE['node_ids']
        )
        node = engine.nodes[LAST_ROUTE['node_ids'][idx]]
    else:
        node = engine.nodes[LAST_ROUTE['node_ids'][0]]
        idx = 0

    result = engine.emergency(node.id, req.speed_kph, f,
                              LAST_ROUTE['node_ids'], idx, req.time_period)
    result['vehicle_position'] = {'lat': node.lat, 'lon': node.lon, 'node_id': node.id, 'name': node.name}
    result['current_route_index'] = idx
    result['current_route_node'] = node.id
    remaining_ids=LAST_ROUTE['node_ids'][idx:]
    result['remaining_route']=remaining_ids
    if result.get('safe_stop') and len(result['safe_stop'].get('path',[]))>=2:
        eroute=engine._route_json(result['safe_stop']['path'],0.0,algorithm='Emergency A*')
        result['emergency_route']=eroute
    else:
        result['emergency_route']={'geometry':[],'node_ids':[],'road_geometry_available':False}
    return result

@app.get('/api/emergency/status')
def emergency_status():
    return {
        'route_active': LAST_ROUTE is not None,
        'route_nodes': len(LAST_ROUTE['node_ids']) if LAST_ROUTE else 0,
    }

@app.post('/api/routing/update')
def dynamic_update(req: DynamicUpdateRequest):
    global LAST_ROUTE
    if LAST_ROUTE is None:
        raise HTTPException(400, 'No active route to update. Plan an initial route first.')

    if req.current_lat is not None and req.current_lon is not None:
        node = nearest_node(req.current_lat, req.current_lon, engine.nodes)
    else:
        node = engine.nodes[LAST_ROUTE['node_ids'][0]]

    result = engine.replan_dynamic(
        current_node_id=node.id,
        event_type=req.event_type,
        source=req.edge.source,
        target=req.edge.target,
        time_period=req.time_period,
        multiplier=req.severity_multiplier
    )

    if result.get('replanned'):
        LAST_ROUTE = result

    result['current_vehicle_node'] = {
        'id': node.id,
        'name': node.name,
        'lat': node.lat,
        'lon': node.lon
    }
    return result

@app.get('/api/benchmark/compare')
def benchmark_compare(
    start: str = 'gandhipuram',
    destination: str = 'airport',
    blocked_source: str = 'hope_college',
    blocked_target: str = 'peelamedu'
):
    try:
        start_landmark = next((r for r in engine.landmarks if r.get('location_id') == start), None)
        dest_landmark = next((r for r in engine.landmarks if r.get('location_id') == destination), None)
        if start_landmark is None or dest_landmark is None:
            raise ValueError('Benchmark landmark not found.')
        start_id = nearest_node(float(start_landmark['lat']), float(start_landmark['lon']), engine.nodes).id
        dest_id = nearest_node(float(dest_landmark['lat']), float(dest_landmark['lon']), engine.nodes).id
        # Pick an actual edge close to the requested benchmark road pair when possible.
        src_landmark = next((r for r in engine.landmarks if r.get('location_id') == blocked_source), None)
        dst_landmark = next((r for r in engine.landmarks if r.get('location_id') == blocked_target), None)
        if src_landmark and dst_landmark:
            source_id = nearest_node(float(src_landmark['lat']), float(src_landmark['lon']), engine.nodes).id
            target_id = nearest_node(float(dst_landmark['lat']), float(dst_landmark['lon']), engine.nodes).id
            if not any(e.target == target_id for e in engine.graph.get(source_id, [])):
                source_id, target_id = engine.graph[start_id][0].source, engine.graph[start_id][0].target
        else:
            source_id, target_id = engine.graph[start_id][0].source, engine.graph[start_id][0].target
        return engine.compare_astar_vs_dstar(start_id, dest_id, [(source_id, target_id, 'ROAD_BLOCKED')])
    except Exception as e:
        raise HTTPException(500, f"Benchmark error: {str(e)}")

# ── static frontend ───────────────────────────────────────────────
app.mount('/', StaticFiles(directory=str(BASE / 'frontend'), html=True), name='frontend')
