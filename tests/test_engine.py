from pathlib import Path
from backend.aeirs_engine.engine import AEIRSEngine, FailureType

ROOT=Path(__file__).resolve().parents[1]

def test_route(engine):
    r=engine.normal_route(11.0168,76.9558,11.03,77.043)
    assert r['distance_m']>0
    assert r['algorithm']=='A*'
    assert len(r['node_ids'])>1
    assert 'geometry' in r

def test_brake_emergency(engine):
    r=engine.normal_route(11.0168,76.9558,11.03,77.043)
    out=engine.emergency(r['node_ids'][0],40,FailureType.BRAKE,r['node_ids'],0)
    assert out['safe_stop'] is not None


def test_simple_safe_stop_csv_schema(tmp_path):
    import shutil
    src=ROOT/'data'
    for name in ['locations.csv','roads.csv','hazards.csv','traffic_profiles.csv','elevation.csv','road_restrictions.csv']:
        shutil.copy(src/name,tmp_path/name)
    (tmp_path/'safe_stops.csv').write_text('safe_spot_name,safe_spot_type,lat,lon\nTest Emergency Bay,Emergency Bay,11.022,76.968\n',encoding='utf-8')
    e=AEIRSEngine(tmp_path)
    assert len(e.stops)==1 and e.stops[0].label=='Test Emergency Bay'


def test_emergency_full_graph_reachability(engine):
    r=engine.normal_route(11.0168,76.9558,11.03,77.043)
    for failure in [FailureType.BRAKE, FailureType.STEERING, FailureType.ENGINE, FailureType.TRACTION, FailureType.OVERHEATING, FailureType.TIRE, FailureType.ELECTRICAL]:
        out=engine.emergency(r['node_ids'][0],40,failure,r['node_ids'],0)
        assert out['safe_stop'] is not None, (failure, out['rejected'])
        assert len(out['safe_stop']['path']) >= 2
