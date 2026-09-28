from dataclasses import dataclass
from enum import Enum

class FailureType(str, Enum):
    NONE="none"
    BRAKE="brake_degradation"
    STEERING="steering_degradation"
    ENGINE="engine_failure"
    TRACTION="traction_loss"
    OVERHEATING="overheating"
    TIRE="tire_problem"
    ELECTRICAL="electrical_failure"

@dataclass(frozen=True)
class Node:
    id: str
    name: str
    lat: float
    lon: float

@dataclass(frozen=True)
class Edge:
    source: str
    target: str
    distance_m: float
    speed_limit_kph: float
    slope_percent: float
    curvature: float
    traffic: float
    pedestrian_risk: float
    width_m: float
    road_type: str
    blocked: bool
    geometry: tuple = ()
    overture_segment_id: str = ""
    road_name: str = ""
    heading: str = "forward"
    subclass: str = ""

@dataclass(frozen=True)
class Stop:
    id: str
    label: str
    lat: float
    lon: float
    kind: str
    tier: str
    clearance_m: float
    width_m: float
    base_safety: float
    slope_percent: float
    traffic_band: str
    route_access: bool
    near_node: str

@dataclass(frozen=True)
class VehicleState:
    node_id: str
    lat: float
    lon: float
    speed_kph: float
    heading_degrees: float = 0.0

FAILURE_PROFILES={
    FailureType.BRAKE:{'braking':0.35,'steering':0.95,'traction':0.85,'acceleration':0.95,'max_downhill':3.5,'max_curvature':0.80},
    FailureType.STEERING:{'braking':0.95,'steering':0.35,'traction':0.85,'acceleration':0.95,'max_downhill':7.0,'max_curvature':0.30},
    FailureType.ENGINE:{'braking':0.95,'steering':0.95,'traction':0.85,'acceleration':0.30,'max_downhill':8.0,'max_curvature':0.85},
    FailureType.TRACTION:{'braking':0.75,'steering':0.75,'traction':0.30,'acceleration':0.55,'max_downhill':3.0,'max_curvature':0.45},
    FailureType.OVERHEATING:{'braking':0.95,'steering':0.95,'traction':0.90,'acceleration':0.65,'max_downhill':8.0,'max_curvature':0.90},
    FailureType.TIRE:{'braking':0.65,'steering':0.55,'traction':0.45,'acceleration':0.65,'max_downhill':4.0,'max_curvature':0.35},
    FailureType.ELECTRICAL:{'braking':0.90,'steering':0.85,'traction':0.80,'acceleration':0.55,'max_downhill':7.0,'max_curvature':0.75},
}
