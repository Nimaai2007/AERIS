from pathlib import Path
from backend.aeirs_engine.engine import AEIRSEngine

ROOT=Path(__file__).resolve().parents[1]

def test_engine_normal_route_initializes_dstar(engine):
    r=engine.normal_route(11.0168,76.9558,11.03,77.043)
    assert r['algorithm']=='A*';assert engine.dstar is not None;assert engine.last_destination==r['node_ids'][-1]

def test_engine_dynamic_road_blockage(engine):
    r=engine.normal_route(11.0168,76.9558,11.03,77.043);u,v=r['node_ids'][1:3]
    out=engine.replan_dynamic(u,'ROAD_BLOCKED',u,v)
    assert out['algorithm']=='D* Lite';assert out['replanned'] is True
    assert (u,v) not in set(zip(out['node_ids'],out['node_ids'][1:]));assert out['diagnostics']['vertices_updated']>0

def test_benchmark_resolves_landmarks_to_graph_nodes(engine):
    start=next(x for x in engine.landmarks if x['location_id']=='gandhipuram');goal=next(x for x in engine.landmarks if x['location_id']=='airport')
    s=engine.normal_route(float(start['lat']),float(start['lon']),float(goal['lat']),float(goal['lon']))
    assert s['distance_m']>0

def test_benchmark_compare_cost_parity():
    from backend.main import benchmark_compare
    r = benchmark_compare()
    assert r['static']['costs_match'] is True
    assert r['dynamic']['costs_match'] is True

