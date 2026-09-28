import csv, json
from pathlib import Path
import tools.import_overture as mod


def write_common_data(dst: Path):
    src=Path(__file__).resolve().parents[1]/'data'
    for name in ['locations.csv','safe_stops.csv','hazards.csv','traffic_profiles.csv','elevation.csv','road_restrictions.csv']:
        (dst/name).write_text((src/name).read_text(encoding='utf-8'),encoding='utf-8')


def test_build_connector_graph_and_direction(tmp_path):
    osm_dir=tmp_path/'overture';osm_dir.mkdir()
    mod.DATA=tmp_path;mod.RAW=osm_dir;mod.SEGMENTS_RAW=osm_dir/'transportation_segments.geojsonseq';mod.CONNECTORS_RAW=osm_dir/'transportation_connectors.geojsonseq'
    # Simulate geojsonseq output from Overture.
    segments=[
      {'type':'Feature','id':'seg1','properties':{'id':'seg1','subtype':'road','class':'primary','names':{'primary':'Main'},'connectors':[{'connector_id':'c1','at':0},{'connector_id':'c2','at':1}]},'geometry':{'type':'LineString','coordinates':[[77.0,11.0],[77.002,11.001]]}},
      {'type':'Feature','id':'seg2','properties':{'id':'seg2','subtype':'road','class':'secondary','names':{'primary':'Cross'},'connectors':[{'connector_id':'c2','at':0},{'connector_id':'c3','at':1}],'access_restrictions':[{'access_type':'denied','when':{'heading':'backward','mode':['car']}}]},'geometry':{'type':'LineString','coordinates':[[77.002,11.001],[77.003,11.003]]}},
    ]
    connectors=[
      {'type':'Feature','id':'c1','properties':{'id':'c1'},'geometry':{'type':'Point','coordinates':[77.0,11.0]}},
      {'type':'Feature','id':'c2','properties':{'id':'c2'},'geometry':{'type':'Point','coordinates':[77.002,11.001]}},
      {'type':'Feature','id':'c3','properties':{'id':'c3'},'geometry':{'type':'Point','coordinates':[77.003,11.003]}},
    ]
    (osm_dir/'transportation_segments.geojsonseq').write_text('\n'.join(json.dumps(x) for x in segments),encoding='utf-8')
    (osm_dir/'transportation_connectors.geojsonseq').write_text('\n'.join(json.dumps(x) for x in connectors),encoding='utf-8')
    write_common_data(tmp_path)
    mod.main()
    edges=list(csv.DictReader((tmp_path/'overture_roads.csv').open(encoding='utf-8')))
    pairs={(x['source'],x['target']) for x in edges}
    assert ('c1','c2') in pairs
    assert ('c2','c1') in pairs
    assert ('c2','c3') in pairs
    assert ('c3','c2') not in pairs
    assert all(len(json.loads(x['geometry']))>=2 for x in edges)
