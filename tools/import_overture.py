from __future__ import annotations
import csv, json, math, os, shutil, subprocess, sys, time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

BASE = Path(__file__).resolve().parents[1]
DATA = BASE / 'data'
RAW = DATA / 'overture'
RAW.mkdir(parents=True, exist_ok=True)

# Coimbatore service area. West, South, East, North.
BBOX = (76.900, 10.960, 77.085, 11.070)
SEGMENTS_RAW = RAW / 'transportation_segments.geojsonseq'
CONNECTORS_RAW = RAW / 'transportation_connectors.geojsonseq'

DEFAULT_SPEED = {
    'motorway': 90, 'trunk': 70, 'primary': 55, 'secondary': 45, 'tertiary': 35,
    'unclassified': 30, 'residential': 30, 'living_street': 20, 'service': 15,
}
EXCLUDED_CLASSES = {
    'footway', 'sidewalk', 'crosswalk', 'pedestrian', 'steps', 'path', 'cycleway',
    'bridleway', 'corridor', 'track'
}


def as_obj(v: Any) -> Any:
    if v is None:
        return None
    if hasattr(v, 'item') and not isinstance(v, (dict, list, tuple, str, bytes)):
        try:
            v = v.item()
        except Exception:
            pass
    if isinstance(v, str):
        try:
            return json.loads(v)
        except Exception:
            return v
    return v


def seq(v: Any) -> list[Any]:
    v = as_obj(v)
    if v is None:
        return []
    if isinstance(v, (list, tuple)):
        return list(v)
    try:
        return list(v)
    except Exception:
        return []


def getd(v: Any, key: str, default=None):
    v = as_obj(v)
    return v.get(key, default) if isinstance(v, dict) else default


def hav(a: tuple[float, float], b: tuple[float, float]) -> float:
    lat1, lon1 = a
    lat2, lon2 = b
    r = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = math.radians(lat2 - lat1), math.radians(lon2 - lon1)
    x = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(x))


def interpolate(coords_latlon: list[tuple[float, float]], at: float) -> tuple[float, float]:
    at = max(0.0, min(1.0, float(at)))
    if len(coords_latlon) == 1:
        return coords_latlon[0]
    lengths = [0.0]
    for a, b in zip(coords_latlon, coords_latlon[1:]):
        lengths.append(lengths[-1] + hav(a, b))
    total = lengths[-1]
    if total <= 0:
        return coords_latlon[0]
    target = total * at
    for i in range(1, len(lengths)):
        if target <= lengths[i]:
            span = lengths[i] - lengths[i - 1]
            t = (target - lengths[i - 1]) / span if span else 0.0
            a, b = coords_latlon[i - 1], coords_latlon[i]
            return (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)
    return coords_latlon[-1]


def subgeom(coords_latlon: list[tuple[float, float]], at_a: float, at_b: float) -> list[list[float]]:
    """Extract a geometry range using Overture's normalized connector positions."""
    a, b = max(0.0, min(1.0, at_a)), max(0.0, min(1.0, at_b))
    if b <= a:
        return []
    lengths = [0.0]
    for x, y in zip(coords_latlon, coords_latlon[1:]):
        lengths.append(lengths[-1] + hav(x, y))
    total = lengths[-1]
    if total <= 0:
        return []
    start_m, end_m = total * a, total * b

    result = [interpolate(coords_latlon, a)]
    for idx in range(1, len(coords_latlon) - 1):
        if start_m < lengths[idx] < end_m:
            result.append(coords_latlon[idx])
    result.append(interpolate(coords_latlon, b))
    return [[float(lat), float(lon)] for lat, lon in result]


def polyline_length(g: list[list[float]]) -> float:
    return sum(hav((a[0], a[1]), (b[0], b[1])) for a, b in zip(g, g[1:]))


def run_overture_download(feature_type: str, out_path: Path) -> None:
    executable = shutil.which('overturemaps')
    if not executable:
        candidate = Path(sys.executable).with_name('overturemaps.exe')
        if candidate.exists():
            executable = str(candidate)
    if executable:
        cmd = [
            executable, 'download',
            f'--bbox={BBOX[0]},{BBOX[1]},{BBOX[2]},{BBOX[3]}',
            '-f', 'geojsonseq', '--type', feature_type, '-o', str(out_path)
        ]
    else:
        cmd = [
            sys.executable, '-m', 'overturemaps', 'download',
            f'--bbox={BBOX[0]},{BBOX[1]},{BBOX[2]},{BBOX[3]}',
            '-f', 'geojsonseq', '--type', feature_type, '-o', str(out_path)
        ]
    print('Downloading Overture Transportation', feature_type, 'data…')
    subprocess.run(cmd, cwd=str(BASE), check=True)


def load_seq(path: Path):
    with path.open(encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                yield json.loads(line)
            except json.JSONDecodeError:
                continue


def names_primary(props: dict[str, Any]) -> str:
    names = as_obj(props.get('names')) or {}
    return str(getd(names, 'primary', '') or '')


def speed_kph(props: dict[str, Any], road_class: str) -> float:
    best = float(DEFAULT_SPEED.get(road_class, 30))
    for rule in seq(props.get('speed_limits')):
        mx = getd(rule, 'max_speed')
        value = getd(mx, 'value')
        unit = str(getd(mx, 'unit', 'km/h') or '').lower()
        try:
            n = float(value)
        except (TypeError, ValueError):
            continue
        if 'mph' in unit:
            n *= 1.609344
        if 1 <= n <= 180:
            best = min(best, n)
    return best


def width_m(props: dict[str, Any]) -> float:
    values = []
    for rule in seq(props.get('width_rules')):
        value = getd(rule, 'value')
        try:
            n = float(value)
        except (TypeError, ValueError):
            continue
        if n > 0:
            values.append(n)
    return min(values) if values else 7.0


def direction_allowed(props: dict[str, Any], heading: str) -> bool:
    """Conservative vehicle access interpretation for a heading."""
    for rule in seq(props.get('access_restrictions')):
        if getd(rule, 'access_type', '') != 'denied':
            continue
        when = getd(rule, 'when', {}) or {}
        modes = {str(x) for x in seq(getd(when, 'mode', []))}
        if modes and not modes.intersection({'car', 'vehicle', 'motor_vehicle', 'bus', 'truck'}):
            continue
        # Do not turn a vehicle-dimension restriction (height/weight/etc.) into
        # a blanket denial because the current AERIS vehicle profile does not
        # carry physical dimensions yet. Directional access rules are safe to apply.
        vehicle_scope = seq(getd(when, 'vehicle', []))
        rule_heading = getd(when, 'heading')
        if vehicle_scope and rule_heading is None:
            continue
        if rule_heading is None or str(rule_heading) == heading:
            return False
    return True


def main() -> None:
    if not SEGMENTS_RAW.exists():
        run_overture_download('segment', SEGMENTS_RAW)
    if not CONNECTORS_RAW.exists():
        run_overture_download('connector', CONNECTORS_RAW)

    # Connector coordinates are authoritative when present. Segment connector
    # references also contain normalized positions, so we can deterministically
    # recover a connector coordinate if the connector extract omits one.
    connectors: dict[str, tuple[float, float]] = {}
    connector_features = 0
    for feat in load_seq(CONNECTORS_RAW):
        props = feat.get('properties') or {}
        cid = str(props.get('id') or feat.get('id') or '')
        geom = feat.get('geometry') or {}
        c = geom.get('coordinates') if isinstance(geom, dict) else None
        if cid and isinstance(c, (list, tuple)) and len(c) >= 2:
            connectors[cid] = (float(c[1]), float(c[0]))
            connector_features += 1

    rows = []
    nodes: dict[str, dict[str, Any]] = {}
    segment_to_edges: dict[str, list[dict[str, Any]]] = {}
    used_segments = 0
    turn_restriction_count = 0

    for feat in load_seq(SEGMENTS_RAW):
        props = feat.get('properties') or {}
        if str(props.get('subtype', '')).lower() != 'road':
            continue
        road_class = str(props.get('class') or 'unknown').lower()
        if road_class in EXCLUDED_CLASSES:
            continue
        geom = feat.get('geometry') or {}
        raw_coords = geom.get('coordinates') if isinstance(geom, dict) else None
        if not isinstance(raw_coords, list) or len(raw_coords) < 2:
            continue
        # GeoJSON is lon,lat; AERIS stores lat,lon.
        coords = [(float(p[1]), float(p[0])) for p in raw_coords if len(p) >= 2]
        if len(coords) < 2:
            continue

        sid = str(props.get('id') or feat.get('id') or '')
        if not sid:
            continue
        refs = []
        for item in seq(props.get('connectors')):
            cid = getd(item, 'connector_id')
            at = getd(item, 'at')
            if cid is None:
                continue
            try:
                at_f = max(0.0, min(1.0, float(at)))
            except (TypeError, ValueError):
                continue
            refs.append((str(cid), at_f))
        if len(refs) < 2:
            continue
        refs.sort(key=lambda x: x[1])
        # Collapse duplicate connector references while retaining geometry order.
        clean = []
        for ref in refs:
            if not clean or clean[-1][0] != ref[0] or abs(clean[-1][1] - ref[1]) > 1e-9:
                clean.append(ref)
        if len(clean) < 2:
            continue

        class_speed = speed_kph(props, road_class)
        width = width_m(props)
        road_name = names_primary(props)
        subclass = str(props.get('subclass') or '')
        road_restrictions = seq(props.get('prohibited_transitions'))
        turn_restriction_count += len(road_restrictions)
        segment_to_edges.setdefault(sid, [])
        used_segments += 1

        for cid, at in clean:
            if cid not in connectors:
                lat, lon = interpolate(coords, at)
                connectors[cid] = (lat, lon)
            nodes[cid] = {'node_id': cid, 'lat': connectors[cid][0], 'lon': connectors[cid][1]}

        for (c1, at1), (c2, at2) in zip(clean, clean[1:]):
            if c1 == c2 or at2 <= at1:
                continue
            forward_geom = subgeom(coords, at1, at2)
            if len(forward_geom) < 2:
                continue
            distance = polyline_length(forward_geom)
            base = {
                'edge_id': f'{sid}:{c1}:{c2}:f',
                'overture_segment_id': sid,
                'source': c1,
                'target': c2,
                'distance_m': round(distance, 2),
                'speed_limit_kph': round(class_speed, 2),
                'slope_percent': 0.0,
                'curvature': 0.0,
                'traffic': 0.30 if road_class in {'motorway', 'trunk', 'primary'} else 0.35,
                'pedestrian_risk': 0.12 if road_class in {'motorway', 'trunk'} else 0.28,
                'width_m': round(width, 2),
                'road_type': road_class,
                'road_name': road_name,
                'heading': 'forward',
                'subclass': subclass,
                'blocked': False,
                'geometry': json.dumps(forward_geom, separators=(',', ':')),
                'prohibited_transitions': json.dumps(road_restrictions, separators=(',', ':')),
            }
            if direction_allowed(props, 'forward'):
                rows.append(base)
                segment_to_edges[sid].append(base)
            if direction_allowed(props, 'backward'):
                reverse = dict(base)
                reverse['edge_id'] = f'{sid}:{c2}:{c1}:b'
                reverse['source'], reverse['target'] = c2, c1
                reverse['heading'] = 'backward'
                reverse['geometry'] = json.dumps(list(reversed(forward_geom)), separators=(',', ':'))
                rows.append(reverse)
                segment_to_edges[sid].append(reverse)

    # Deterministic output ordering makes generated repositories easy to diff.
    rows.sort(key=lambda r: (r['source'], r['target'], r['edge_id']))
    node_rows = sorted(nodes.values(), key=lambda r: r['node_id'])

    with (DATA / 'overture_nodes.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=['node_id', 'lat', 'lon'])
        writer.writeheader(); writer.writerows(node_rows)

    cols = [
        'edge_id','overture_segment_id','source','target','distance_m','speed_limit_kph',
        'slope_percent','curvature','traffic','pedestrian_risk','width_m','road_type',
        'road_name','heading','subclass','blocked','geometry','prohibited_transitions'
    ]
    with (DATA / 'overture_roads.csv').open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=cols); writer.writeheader(); writer.writerows(rows)

    meta = {
        'provider': 'Overture Maps Foundation',
        'theme': 'transportation',
        'types': ['segment', 'connector'],
        'bbox': BBOX,
        'segments_used': used_segments,
        'connector_features': connector_features,
        'graph_nodes': len(node_rows),
        'directed_edges': len(rows),
        'segments_with_transition_restrictions': turn_restriction_count,
        'generated_utc': datetime.now(timezone.utc).isoformat(),
        'attribution': 'Overture Maps Foundation; source information is retained in raw Overture data.',
        'note': 'AERIS uses connector-based topology and Overture segment orientation. Explicit prohibited transitions are retained in the edge dataset for transition-aware routing extensions.'
    }
    (RAW / 'metadata.json').write_text(json.dumps(meta, indent=2), encoding='utf-8')
    print(json.dumps(meta, indent=2))


if __name__ == '__main__':
    main()
