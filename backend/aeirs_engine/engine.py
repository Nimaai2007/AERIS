import csv, math, time, json, threading
from collections import defaultdict
from heapq import heappush, heappop
from .models import *

from .dstar_lite import DStarLite
from .graph_adapter import AerisGraphAdapter

FAILURE_LABELS={
 FailureType.BRAKE:'Brake degradation',FailureType.STEERING:'Steering degradation',FailureType.ENGINE:'Engine failure',FailureType.TRACTION:'Traction loss',FailureType.OVERHEATING:'Overheating',FailureType.TIRE:'Tire-related problem',FailureType.ELECTRICAL:'Electrical failure'}

# ── region centroids for auto-assignment ───────────────────────────
_REGION_CENTROIDS = {
    'central':  (11.005, 76.960),
    'east':     (11.015, 77.015),
    'north':    (11.045, 76.995),
    'southwest':(10.975, 76.940),
}

# ── base mapping (known nodes); new nodes auto-assigned ────────────
_BASE_NODE_REGION = {
    'gandhipuram': 'central', 'rathinapuri': 'central',
    'sivananda_colony': 'central', 'saibaba_colony': 'central',
    'saibaba_junction': 'central', 'rs_puram': 'central',
    'town_hall': 'central', 'ukkadam': 'central',
    'sungam': 'central', 'sungam_jn': 'central',
    'race_course': 'central', 'lancaster': 'central',
    'avanashi_road_jn': 'east', 'hope_college': 'east',
    'peelamedu': 'east', 'airport': 'east',
    'singanallur': 'east', 'ramanathapuram': 'east',
    'sowripalayam': 'east',
    'ganapathy': 'north', 'vilankurichi': 'north', 'sitra': 'north',
    'karumbukkadai': 'southwest', 'kuniyamuthur': 'southwest',
    'perur_bypass': 'southwest',
}

# ── road-type speed factor for edge cost preference ────────────────
_ROAD_TYPE_PREFERENCE = {
    'trunk': 0.85,       # prefer trunk roads (lowest cost multiplier)
    'primary': 1.0,
    'secondary': 1.15,
    'residential': 1.35,
}

# ── helpers ────────────────────────────────────────────────────────
def haversine(a, b):
    """Spherical great-circle distance in metres."""
    lat1, lon1 = a; lat2, lon2 = b; R = 6371000
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1); dl = math.radians(lon2 - lon1)
    x = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R * math.asin(math.sqrt(x))

def nearest_node(lat, lon, nodes):
    """Find the graph node closest to a given coordinate."""
    return min(nodes.values(), key=lambda n: haversine((lat, lon), (n.lat, n.lon)))

def _point_to_segment_distance(px, py, ax, ay, bx, by):
    """Minimum distance from point P to line-segment AB (all in metres-scale coords).
    Uses orthogonal projection; if the projection falls outside AB, returns
    distance to the closer endpoint."""
    dx, dy = bx - ax, by - ay
    len_sq = dx * dx + dy * dy
    if len_sq < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / len_sq))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    return math.hypot(px - proj_x, py - proj_y)

def project_distance_to_route(lat, lon, route, nodes):
    """Minimum distance (metres) from a point to any edge of the route polyline.
    Uses proper point-to-line-segment projection instead of only node-to-node."""
    if len(route) < 2:
        if route:
            n = nodes[route[0]]
            return haversine((lat, lon), (n.lat, n.lon))
        return math.inf
    # Convert lat/lon to approximate local metres for projection
    ref_lat = lat
    m_per_deg_lat = 111_320.0
    m_per_deg_lon = 111_320.0 * math.cos(math.radians(ref_lat))
    px = (lon - nodes[route[0]].lon) * m_per_deg_lon
    py = (lat - nodes[route[0]].lat) * m_per_deg_lat
    origin_lon = nodes[route[0]].lon
    origin_lat = nodes[route[0]].lat

    best = math.inf
    for i in range(len(route) - 1):
        na, nb = nodes[route[i]], nodes[route[i + 1]]
        ax = (na.lon - origin_lon) * m_per_deg_lon
        ay = (na.lat - origin_lat) * m_per_deg_lat
        bx = (nb.lon - origin_lon) * m_per_deg_lon
        by = (nb.lat - origin_lat) * m_per_deg_lat
        d = _point_to_segment_distance(px, py, ax, ay, bx, by)
        if d < best:
            best = d
    return best

def _assign_region(node_id, lat, lon):
    """Auto-assign a traffic region to a node based on proximity to region centroids."""
    if node_id in _BASE_NODE_REGION:
        return _BASE_NODE_REGION[node_id]
    best_region = 'central'
    best_dist = math.inf
    for region, (clat, clon) in _REGION_CENTROIDS.items():
        d = haversine((lat, lon), (clat, clon))
        if d < best_dist:
            best_dist = d
            best_region = region
    return best_region


class AEIRSEngine:
    def __init__(self, data_dir):
        self.nodes = {}
        self.graph = defaultdict(list)
        self.stops = []
        self.hazards = []
        self.traffic = {}
        self.node_region = {}  # auto-assigned

        # Human-friendly landmarks stay separate from the routing graph.
        self.landmarks=[]
        with open(data_dir / 'locations.csv', encoding='utf-8') as f:
            self.landmarks=list(csv.DictReader(f))

        node_file=data_dir/'overture_nodes.csv'
        road_file=data_dir/'overture_roads.csv'
        self.using_overture=node_file.exists() and road_file.exists()
        if self.using_overture:
            with open(node_file,encoding='utf-8') as f:
                for r in csv.DictReader(f):
                    self.nodes[r['node_id']]=Node(r['node_id'],'',float(r['lat']),float(r['lon']))
            with open(road_file,encoding='utf-8') as f:
                for r in csv.DictReader(f):
                    if r['source'] not in self.nodes or r['target'] not in self.nodes: continue
                    try: geom=tuple(tuple(float(v) for v in p) for p in json.loads(r.get('geometry','[]')))
                    except Exception: geom=()
                    self.graph[r['source']].append(Edge(
                        r['source'], r['target'], float(r['distance_m']), float(r.get('speed_limit_kph',30)),
                        float(r.get('slope_percent',0)), float(r.get('curvature',0)), float(r.get('traffic',0.35)),
                        float(r.get('pedestrian_risk',0.25)), float(r.get('width_m',7)), r.get('road_type','unknown'),
                        str(r.get('blocked','False')).lower()=='true', geom,
                        r.get('overture_segment_id',''), r.get('road_name',''), r.get('heading','forward'), r.get('subclass','')
                    ))
        else:
            with open(data_dir / 'locations.csv', encoding='utf-8') as f:
                for r in csv.DictReader(f):
                    node=Node(r['location_id'],r['name'],float(r['lat']),float(r['lon']));self.nodes[node.id]=node
            with open(data_dir / 'roads.csv', encoding='utf-8') as f:
                for r in csv.DictReader(f):
                    self.graph[r['source']].append(Edge(r['source'],r['target'],float(r['distance_m']),float(r['speed_limit_kph']),float(r['slope_percent']),float(r['curvature']),float(r['traffic']),float(r['pedestrian_risk']),float(r['width_m']),r['road_type'],r['blocked'].lower()=='true'))

        for nid,node in self.nodes.items(): self.node_region[nid]=_assign_region(nid,node.lat,node.lon)

        # Load safe stops. Supports both the original detailed schema and the
        # simple user-maintained schema: safe_spot_name,safe_spot_type,lat,lon.
        with open(data_dir / 'safe_stops.csv', encoding='utf-8') as f:
            rows = list(csv.DictReader(f))
        type_defaults = {
            'emergency refuge': (.97,'A',60,10), 'emergency bay': (.98,'A',60,10),
            'service area': (.93,'A',55,9), 'rest area': (.90,'A',50,9),
            'dedicated parking': (.90,'A',50,9), 'hospital emergency area': (.97,'A',55,10),
            'lay-by': (.82,'B',40,8), 'wide shoulder': (.74,'B',35,7),
            'bus bay': (.68,'B',30,7), 'loading area': (.65,'C',28,7),
            'roadside pull-off': (.62,'C',28,6), 'other': (.55,'C',25,6),
        }
        for i, r in enumerate(rows):
            simple = 'safe_spot_name' in r
            if simple:
                label = (r.get('safe_spot_name') or f'Safe Spot {i+1}').strip()
                kind = (r.get('safe_spot_type') or 'other').strip()
                key = kind.lower()
                base,tier,clearance,width = type_defaults.get(key,type_defaults['other'])
                sid = 'stop_' + ''.join(ch.lower() if ch.isalnum() else '_' for ch in label).strip('_')
                near = nearest_node(float(r['lat']),float(r['lon']),self.nodes).id
                self.stops.append(Stop(sid,label,float(r['lat']),float(r['lon']),kind,tier,clearance,width,base,0.0,'medium',True,near))
            else:
                lat,lon=float(r['lat']),float(r['lon'])
                near=r.get('near_node') or ''
                if near not in self.nodes: near=nearest_node(lat,lon,self.nodes).id
                self.stops.append(Stop(
                    r['stop_id'], r['label'], lat, lon, r.get('kind','other'), r.get('tier','C'),
                    float(r.get('clearance_m',40)), float(r.get('width_m',7)), float(r.get('base_safety',0.7)),
                    float(r.get('slope_percent',0)), r.get('traffic_band','medium'),
                    str(r.get('route_access','true')).lower() == 'true', near
                ))

        # Load hazards
        with open(data_dir / 'hazards.csv', encoding='utf-8') as f:
            self.hazards = list(csv.DictReader(f))

        # Load traffic profiles
        with open(data_dir / 'traffic_profiles.csv', encoding='utf-8') as f:
            for r in csv.DictReader(f):
                self.traffic[(r['region_id'], r['time_period'])] = float(r['congestion'])

        self._time_period = 'midday'
        self.graph_adapter = None
        self.dstar = None
        self.last_path = None
        self.last_destination = None
        self.last_profile = None
        self.active_emergency_stop = None
        # D* Lite maintains mutable incremental-search state.  Serialize
        # dynamic updates so concurrent browser requests cannot corrupt the
        # priority queue or g/rhs state.
        self._dynamic_lock = threading.RLock()

    # ── public API ─────────────────────────────────────────────────
    def normal_route(self, start_lat, start_lon, dest_lat, dest_lon, time_period='midday'):
        s = nearest_node(start_lat, start_lon, self.nodes)
        d = nearest_node(dest_lat, dest_lon, self.nodes)
        self._time_period = time_period
        profile = {
            'braking': 1.0, 'steering': 1.0, 'traction': 1.0,
            'acceleration': 1.0, 'max_downhill': 99, 'max_curvature': 99
        }
        # Initial planning via A*
        path, cost = self._astar(s.id, d.id, profile, None)
        if not path:
            raise ValueError('No local route exists between the selected locations.')

        # Initialize D* Lite with the road network and baseline search tree
        self.graph_adapter = AerisGraphAdapter(self.nodes, self.graph, self._edge_cost, haversine, profile)
        self.dstar = DStarLite(
            self.graph_adapter.get_successors,
            self.graph_adapter.get_predecessors,
            self.graph_adapter.get_edge_cost,
            self.graph_adapter.heuristic
        )
        self.dstar.initialize(s.id, d.id)
        self.dstar.compute_shortest_path()
        self.last_path = list(path)
        self.last_destination = d.id
        self.last_profile = profile
        self.active_emergency_stop = None

        return self._route_json(path, cost, algorithm='A*')

    def emergency(self, current_node_id, speed_kph, failure, original_route,
                  current_route_index=0, time_period='midday'):
        self._time_period = time_period
        profile = FAILURE_PROFILES[failure]
        remaining = original_route[max(0, current_route_index):]
        capability = self._capability(speed_kph, profile)
        candidates = []
        rejected = {}

        # Safe stops are allowed to sit on connected side roads. We therefore
        # search the complete directed Overture graph rather than restricting
        # the search to the original route's node set.
        allowed = None
        candidate_rows = []
        for stop in self.stops:
            route_dev = project_distance_to_route(stop.lat, stop.lon, remaining, self.nodes)
            if route_dev > 1000:
                rejected[stop.id] = f'Too far from the original route ({route_dev:.0f} m > 1000 m).'
                continue
            if not stop.route_access:
                rejected[stop.id] = 'Route access is not available.'
                continue
            if stop.clearance_m < capability['stopping_distance_m']:
                rejected[stop.id] = (
                    f"Insufficient stopping clearance ({stop.clearance_m:.0f} m < "
                    f"{capability['stopping_distance_m']:.0f} m required).")
                continue
            if -stop.slope_percent > profile['max_downhill']:
                rejected[stop.id] = 'Stopping area has excessive downhill slope.'
                continue
            candidate_rows.append((stop, route_dev))

        # One graph search per emergency event finds paths to all viable stops.
        # This is substantially faster than running A* separately for every stop
        # and avoids repeated full-network scans on the 50k-node Overture graph.
        target_nodes = {stop.near_node for stop, _ in candidate_rows}
        multi_paths = self._multi_target_paths(current_node_id, target_nodes, profile)
        for stop, route_dev in candidate_rows:
            found = multi_paths.get(stop.near_node)
            if not found:
                rejected[stop.id] = 'Unreachable under current vehicle capability.'
                continue
            path, cost = found
            route_distance = sum(self._edge_distance(a, b) for a, b in zip(path, path[1:]))
            score = self._score_candidate(stop, route_distance, route_dev, failure, profile, time_period)
            candidates.append((score, stop, path, route_distance, route_dev, self._traffic_for_stop(stop, time_period)))

        if not candidates:
            return {
                'status': 'critical',
                'failure': FAILURE_LABELS[failure],
                'safe_stop': None,
                'candidates': [],
                'rejected': rejected,
                'message': 'No suitable reachable stop remains near the current route position.',
            }

        candidates.sort(key=lambda x: x[0], reverse=True)
        best = candidates[0]
        reason = self._reason(best, failure, capability)

        # Keep D* Lite lazy: it will be initialized when a dynamic event actually
        # occurs. This prevents a second large graph search on every failure click.
        self.graph_adapter = None
        self.dstar = None
        self.last_path = list(best[2])
        self.last_destination = best[1].near_node
        self.last_profile = profile
        self.active_emergency_stop = best[1]

        return {
            'status': 'emergency',
            'failure': FAILURE_LABELS[failure],
            'safe_stop': {
                'id': best[1].id, 'label': best[1].label,
                'lat': best[1].lat, 'lon': best[1].lon,
                'tier': best[1].tier, 'kind': best[1].kind,
                'distance_m': round(best[3]),
                'route_deviation_m': round(best[4]),
                'score': round(best[0], 1),
                'reason': reason,
                'path': list(best[2]),
            },
            'alternatives': [
                {'id': s.id, 'label': s.label, 'tier': s.tier,
                 'lat': s.lat, 'lon': s.lon, 'near_node': s.near_node,
                 'kind': s.kind, 'score': round(sc, 1), 'distance_m': round(dist),
                 'route_deviation_m': round(dev), 'status': 'candidate', 'path': list(p)}
                for sc, s, p, dist, dev, tr in candidates[:8]
            ],
            'rejected': rejected,
            'capability': capability,
            'message': 'Emergency routing selected the safest reachable stopping point.',
        }

    def _multi_target_paths(self, start, targets, profile):
        """Run one Dijkstra-style search to obtain paths to multiple safe-stop targets.

        Edge costs are the same failure-aware AERIS costs used by A*. The search
        stops once every viable target has been settled, avoiding one full search
        per safe spot.
        """
        import heapq
        if start in targets:
            targets = set(targets)
            remaining = set(targets)
            remaining.discard(start)
            if not remaining:
                return {start: ([start], 0.0)}
        remaining = set(targets)
        dist = {start: 0.0}
        prev = {}
        pq = [(0.0, start)]
        settled = set()
        found = {}
        while pq and remaining:
            du, u = heapq.heappop(pq)
            if u in settled or du > dist.get(u, math.inf) + 1e-9:
                continue
            settled.add(u)
            if u in remaining:
                path = [u]
                while path[-1] != start:
                    parent = prev.get(path[-1])
                    if parent is None:
                        path = []
                        break
                    path.append(parent)
                if path:
                    path.reverse()
                    found[u] = (path, du)
                    remaining.remove(u)
                    if not remaining:
                        break
            for edge in self.graph.get(u, []):
                cost = self._edge_cost(edge, profile)
                if math.isinf(cost):
                    continue
                nd = du + cost
                if nd < dist.get(edge.target, math.inf):
                    dist[edge.target] = nd
                    prev[edge.target] = u
                    heapq.heappush(pq, (nd, edge.target))
        return found

    # ── scoring ────────────────────────────────────────────────────
    def _score_candidate(self, stop, route_distance, route_dev,
                         failure, profile, time_period):
        """Normalized multi-factor scoring.

        Components (all normalised to 0-1, then weighted):
          - Safety:    35%  (base_safety of the stop)
          - Distance:  25%  (closer is better; capped at 8000 m)
          - Deviation: 20%  (less deviation from route is better; capped at 350 m)
          - Traffic:   10%  (lower traffic is better)
          - Tier:      10%  (A=1.0, B=0.6, C=0.2)
        """
        # Safety component (already 0-1)
        c_safety = stop.base_safety

        # Distance component (inverse; closer = higher score)
        c_distance = max(0.0, 1.0 - route_distance / 8000.0)

        # Deviation component (inverse; less deviation = higher score)
        c_deviation = max(0.0, 1.0 - route_dev / 350.0)

        # Traffic component (inverse; less traffic = higher score)
        traffic = self._traffic_for_stop(stop, time_period)
        c_traffic = 1.0 - min(traffic, 1.0)

        # Tier component
        tier_map = {'A': 1.0, 'B': 0.6, 'C': 0.2}
        c_tier = tier_map.get(stop.tier, 0.4)

        # Failure-specific adjustments
        bonus = 0.0
        if failure == FailureType.BRAKE:
            # Penalise downhill stops for brake failure
            if stop.slope_percent < -1.0:
                bonus -= 0.05
            if stop.clearance_m > 50:
                bonus += 0.03
        elif failure == FailureType.STEERING:
            if stop.width_m > 9:
                bonus += 0.03
        elif failure == FailureType.TIRE:
            if stop.width_m > 8:
                bonus += 0.02

        # Proximity bonus: stops within 500m get a boost
        if route_distance < 500:
            bonus += 0.05
        elif route_distance < 1000:
            bonus += 0.02

        # Weighted combination → score on 0-100 scale
        raw = (0.35 * c_safety + 0.25 * c_distance + 0.20 * c_deviation
               + 0.10 * c_traffic + 0.10 * c_tier + bonus)
        return round(max(0, min(100, raw * 100)), 1)

    # ── internals ──────────────────────────────────────────────────
    def _capability(self, speed, profile):
        a = 7.0 * max(profile['braking'] * profile['traction'], 0.08)
        v = speed / 3.6
        return {
            'braking': profile['braking'],
            'steering': profile['steering'],
            'traction': profile['traction'],
            'acceleration': profile['acceleration'],
            'stopping_distance_m': round(v * v / (2 * a) + 12, 1),
            'max_downhill_percent': profile['max_downhill'],
            'max_curvature': profile['max_curvature'],
        }

    def _region_congestion(self, node_id):
        """Look up congestion for a node based on its region and current time period."""
        region = self.node_region.get(node_id, 'central')
        return self.traffic.get((region, self._time_period), 0.5)

    def _astar(self, start, target, profile, allowed):
        """A* search with priority queue, Haversine heuristic, and road-type preference."""
        if start == target:
            return [start], 0
        # Tie-breaking counter to ensure stable heap ordering
        counter = 0
        q = [(0, counter, start)]
        g = {start: 0}
        prev = {}

        while q:
            _, _, u = heappop(q)
            if u == target:
                break
            for e in self.graph.get(u, []):
                if allowed is not None and e.target not in allowed:
                    continue
                c = self._edge_cost(e, profile)
                if math.isinf(c):
                    continue
                ng = g[u] + c
                if ng < g.get(e.target, math.inf):
                    g[e.target] = ng
                    prev[e.target] = u
                    h = haversine(
                        (self.nodes[e.target].lat, self.nodes[e.target].lon),
                        (self.nodes[target].lat, self.nodes[target].lon))
                    counter += 1
                    heappush(q, (ng + h, counter, e.target))

        if target not in g:
            return [], math.inf
        path = [target]
        while path[-1] != start:
            path.append(prev[path[-1]])
        return path[::-1], g[target]

    def _edge_cost(self, e, p):
        """Dynamic edge cost with road-type preference and failure-specific penalties."""
        if e.blocked:
            return math.inf
        if abs(e.slope_percent) > 8:
            return math.inf
        if -e.slope_percent > p['max_downhill'] or e.curvature > p['max_curvature']:
            return math.inf

        # Time-of-day regional congestion
        regional_congestion = self._region_congestion(e.source)
        # Blend: 40% edge-level, 60% regional time-aware
        effective_traffic = 0.4 * e.traffic + 0.6 * regional_congestion

        # Road-type preference multiplier
        road_pref = _ROAD_TYPE_PREFERENCE.get(e.road_type, 1.0)

        # Failure-specific risk calculation
        risk = (effective_traffic * 3.0
                + e.pedestrian_risk * 2.0
                + e.curvature * (2.0 - p['steering']))
        risk += max(0, -e.slope_percent) / 10.0 * (1.5 - p['braking'])
        risk += max(0, 3.2 - e.width_m) * 0.8
        if p['acceleration'] < 0.6 and e.slope_percent > 2:
            risk += 1.5
        if p['traction'] < 0.6 and e.slope_percent > 2:
            risk += 1.2

        return e.distance_m * road_pref * (1.0 + risk)

    def _edge_distance(self, a, b):
        for e in self.graph[a]:
            if e.target == b:
                return e.distance_m
        return 0

    def _traffic_for_stop(self, stop, time_period):
        """Traffic at a stop: blend its static band with regional time-aware congestion."""
        band = {'low': 0.2, 'medium': 0.5, 'high': 0.8}.get(stop.traffic_band, 0.5)
        region = self.node_region.get(stop.near_node, 'central')
        regional = self.traffic.get((region, time_period), 0.5)
        return 0.4 * band + 0.6 * regional

    def route_geometry(self,path):
        points=[];details=[]
        for a,b in zip(path,path[1:]):
            e=next((e for e in self.graph.get(a,[]) if e.target==b),None)
            if not e: continue
            if e.geometry:
                g=[list(p) for p in e.geometry]
            elif self.using_overture:
                continue
            else:
                g=[[self.nodes[a].lat,self.nodes[a].lon],[self.nodes[b].lat,self.nodes[b].lon]]
            if points and points[-1]==g[0]: points.extend(g[1:])
            else: points.extend(g)
            details.append({'source':a,'target':b,'overture_segment_id':e.overture_segment_id,'road_name':e.road_name,'heading':e.heading,'road_type':e.road_type,'distance_m':e.distance_m})
        return points,details

    def road_network_stats(self):
        edges=[e for es in self.graph.values() for e in es]
        return {'nodes':len(self.nodes),'directed_edges':len(edges),'geometry_edges':sum(bool(e.geometry) for e in edges),'overture_segments':len({e.overture_segment_id for e in edges if e.overture_segment_id}),'oneway_or_heading_edges':sum(1 for e in edges if e.heading in ('forward','backward'))}

    def _route_json(self, path, cost, algorithm='A*'):
        coords = [
            {'lat': self.nodes[n].lat, 'lon': self.nodes[n].lon,
             'node_id': n, 'name': self.nodes[n].name}
            for n in path
        ]
        dist = sum(self._edge_distance(a, b) for a, b in zip(path, path[1:]))
        geometry,edge_details=self.route_geometry(path)
        return {
            'node_ids': path, 'coordinates': coords, 'geometry': geometry, 'edge_details': edge_details,
            'distance_m': round(dist), 'cost': round(cost, 1), 'start': coords[0], 'destination': coords[-1],
            'algorithm': algorithm, 'geometry_source':'Overture Transportation (local)' if self.using_overture else 'legacy local graph',
            'road_geometry_available': bool(self.using_overture and len(geometry)>=2),
        }

    def replan_dynamic(self, current_node_id, event_type, source, target,
                       time_period='midday', multiplier=2.5):
        """
        Incrementally replan path using D* Lite from current vehicle position.
        Handles dynamic events (ROAD_BLOCKED, TRAFFIC_SPIKE, HAZARD_DETECTED, ROAD_REOPENED).
        """
        with self._dynamic_lock:
            return self._replan_dynamic_locked(
                current_node_id, event_type, source, target, time_period, multiplier
            )

    def _replan_dynamic_locked(self, current_node_id, event_type, source, target,
                               time_period='midday', multiplier=2.5):
        self._time_period = time_period
        if self.graph_adapter is None or self.dstar is None:
            profile = self.last_profile or {
                'braking': 1.0, 'steering': 1.0, 'traction': 1.0,
                'acceleration': 1.0, 'max_downhill': 99, 'max_curvature': 99
            }
            self.graph_adapter = AerisGraphAdapter(self.nodes, self.graph, self._edge_cost, haversine, profile)
            self.dstar = DStarLite(
                self.graph_adapter.get_successors,
                self.graph_adapter.get_predecessors,
                self.graph_adapter.get_edge_cost,
                self.graph_adapter.heuristic
            )
            if self.last_destination:
                self.dstar.initialize(current_node_id, self.last_destination)
                self.dstar.compute_shortest_path()

        # Step 1: Apply dynamic event to graph
        changed_edges = self.graph_adapter.apply_event(
            event_type, source, target, bidirectional=True, multiplier=multiplier
        )

        # Step 2: D* Lite incremental replan from current node
        new_path, new_cost, _ = self.dstar.replan(current_node_id, changed_edges)

        # Step 3: Check if route exists
        if not new_path or math.isinf(new_cost):
            if self.active_emergency_stop:
                return {
                    'algorithm': 'D* Lite',
                    'replanned': False,
                    'status': 'TARGET_UNREACHABLE',
                    'reason': event_type,
                    'fallback_required': True,
                    'message': f"Safe stop {self.active_emergency_stop.label} is unreachable due to {event_type}. Safe-stop re-evaluation recommended.",
                    'changed_edges': [{'source': u, 'target': v, 'new_cost': None if math.isinf(c) else round(c, 2), 'blocked': math.isinf(c)} for u, v, c in changed_edges],
                    'diagnostics': self.dstar.get_diagnostics(),
                }
            return {
                'algorithm': 'D* Lite',
                'replanned': False,
                'status': 'NO_ROUTE_AVAILABLE',
                'reason': event_type,
                'message': f"Destination unreachable due to {event_type}.",
                'changed_edges': [{'source': u, 'target': v, 'new_cost': None if math.isinf(c) else round(c, 2), 'blocked': math.isinf(c)} for u, v, c in changed_edges],
                'diagnostics': self.dstar.get_diagnostics(),
            }

        route_changed = (new_path != self.last_path)
        previous_path = list(self.last_path) if self.last_path else []
        self.last_path = list(new_path)

        res = self._route_json(new_path, new_cost, algorithm='D* Lite')
        res.update({
            'replanned': route_changed,
            'reason': event_type if route_changed else 'NO_SIGNIFICANT_CHANGE',
            'previous_route': previous_path,
            'new_route': new_path,
            'changed_edges': [{'source': u, 'target': v, 'new_cost': None if math.isinf(c) else round(c, 2), 'blocked': math.isinf(c)} for u, v, c in changed_edges],
            'diagnostics': self.dstar.get_diagnostics(),
        })
        return res

    def compare_astar_vs_dstar(self, start_id, goal_id, edge_changes=None, profile=None):
        """
        Benchmark comparison between A* and D* Lite in static and dynamic settings.
        """
        profile = profile or {
            'braking': 1.0, 'steering': 1.0, 'traction': 1.0,
            'acceleration': 1.0, 'max_downhill': 99, 'max_curvature': 99
        }
        adapter = AerisGraphAdapter(self.nodes, self.graph, self._edge_cost, haversine, profile)
        dstar = DStarLite(
            adapter.get_successors, adapter.get_predecessors,
            adapter.get_edge_cost, adapter.heuristic
        )

        # 1. Static run
        t0 = time.perf_counter()
        astar_path, astar_cost = self._astar(start_id, goal_id, profile, None)
        astar_static_time = (time.perf_counter() - t0) * 1000

        t0 = time.perf_counter()
        dstar_path, dstar_cost = dstar.plan_initial(start_id, goal_id)
        dstar_static_time = (time.perf_counter() - t0) * 1000

        # 2. Dynamic changes
        dstar_changed = []
        if edge_changes:
            for u, v, ev in edge_changes:
                changed = adapter.apply_event(ev, u, v)
                dstar_changed.extend(changed)

        # A* from scratch
        t0 = time.perf_counter()
        astar_dyn_nodes = 0
        q = [(0, 0, start_id)]
        g = {start_id: 0}
        prev = {}
        counter = 0
        while q:
            astar_dyn_nodes += 1
            _, _, u = heappop(q)
            if u == goal_id:
                break
            for v, cost in adapter.get_successors(u):
                if math.isinf(cost):
                    continue
                ng = g[u] + cost
                if ng < g.get(v, math.inf):
                    g[v] = ng
                    prev[v] = u
                    h = adapter.heuristic(v, goal_id)
                    counter += 1
                    heappush(q, (ng + h, counter, v))
        astar_dyn_time = (time.perf_counter() - t0) * 1000
        astar_dyn_cost = g.get(goal_id, math.inf)

        # D* Lite incremental replan
        t0 = time.perf_counter()
        dstar_dyn_path, dstar_dyn_cost, _ = dstar.replan(start_id, dstar_changed)
        dstar_dyn_time = (time.perf_counter() - t0) * 1000

        return {
            'static': {
                'astar': {'time_ms': round(astar_static_time, 3), 'cost': round(astar_cost, 2), 'path_len': len(astar_path)},
                'dstar': {'time_ms': round(dstar_static_time, 3), 'cost': round(dstar_cost, 2), 'path_len': len(dstar_path)},
                'costs_match': math.isclose(astar_cost, dstar_cost, rel_tol=1e-3),
            },
            'dynamic': {
                'astar_from_scratch': {
                    'time_ms': round(astar_dyn_time, 3),
                    'cost': round(astar_dyn_cost, 2),
                    'nodes_expanded': astar_dyn_nodes,
                },
                'dstar_incremental': {
                    'time_ms': round(dstar_dyn_time, 3),
                    'cost': round(dstar_dyn_cost, 2),
                    'nodes_expanded': dstar.diagnostics['nodes_expanded'],
                    'vertices_updated': dstar.diagnostics['vertices_updated'],
                    'queue_operations': dstar.diagnostics['queue_operations'],
                },
                'costs_match': math.isclose(astar_dyn_cost, dstar_dyn_cost, rel_tol=1e-3),
            }
        }

    def _reason(self, best, failure, cap):
        score, stop, path, dist, dev, traffic = best
        reasons = []
        if stop.tier == 'A':
            reasons.append('Tier A stopping area with strong clearance and safety')
        elif stop.tier == 'B':
            reasons.append('Tier B stopping area acceptable for the current failure')
        if stop.clearance_m >= cap['stopping_distance_m']:
            reasons.append(
                f"Stopping clearance {stop.clearance_m:.0f} m exceeds "
                f"required {cap['stopping_distance_m']:.0f} m")
        if stop.slope_percent >= -cap['max_downhill_percent']:
            reasons.append('Slope is within the vehicle capability limit')
        if traffic < 0.6:
            reasons.append('Traffic profile is low/moderate for this time period')
        reasons.append(f"Only {dev:.0f} m deviation from the original route")
        reasons.append(f"Route distance to stop: {dist:.0f} m")
        if failure == FailureType.BRAKE:
            reasons.append('Brake degradation favors low downhill exposure and high clearance')
        elif failure == FailureType.STEERING:
            reasons.append('Steering degradation favors lower-curvature access')
        elif failure == FailureType.ENGINE:
            reasons.append('Engine failure favors reachable, low-load stopping locations')
        elif failure == FailureType.TRACTION:
            reasons.append('Traction loss favors gentle slope and lower curvature')
        elif failure == FailureType.OVERHEATING:
            reasons.append('Overheating favors short, low-congestion stopping options')
        elif failure == FailureType.TIRE:
            reasons.append('Tire problem favors wide, low-speed stopping space')
        elif failure == FailureType.ELECTRICAL:
            reasons.append('Electrical failure favors accessible, low-risk stopping areas')
        return reasons

    def _nearest_route_index(self, lat, lon, path):
        return min(range(len(path)),
                   key=lambda i: haversine(
                       (lat, lon),
                       (self.nodes[path[i]].lat, self.nodes[path[i]].lon)))
