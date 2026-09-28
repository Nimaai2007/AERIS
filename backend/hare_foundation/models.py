"""Core, dependency-free domain objects for the AERIS decision engine."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Mapping


class ComponentStatus(str, Enum):
    NORMAL = "normal"
    WARNING = "warning"
    DEGRADED = "degraded"
    CRITICAL = "critical"
    FAILED = "failed"


class FailureLevel(str, Enum):
    NORMAL = "normal"
    DEGRADED = "degraded"
    CRITICAL = "critical"
    UNCONTROLLED = "uncontrolled"


@dataclass(frozen=True)
class VehicleState:
    """A normalized input from a simulator, CAN/OBD adapter, or data file."""

    position: str
    speed_kph: float
    heading_degrees: float = 0.0
    engine: ComponentStatus = ComponentStatus.NORMAL
    brakes: ComponentStatus = ComponentStatus.NORMAL
    steering: ComponentStatus = ComponentStatus.NORMAL
    traction: ComponentStatus = ComponentStatus.NORMAL
    timestamp: float = 0.0


@dataclass(frozen=True)
class CapabilityEnvelope:
    acceleration: float
    braking: float
    steering: float
    traction: float
    level: FailureLevel
    stopping_distance_m: float


@dataclass(frozen=True)
class RoadEdge:
    """Directed road segment. All risk values are normalized to 0..1."""

    source: str
    target: str
    distance_m: float
    speed_limit_kph: float
    slope_percent: float = 0.0
    curvature: float = 0.0
    traffic: float = 0.0
    pedestrian_risk: float = 0.0
    width_m: float = 3.5
    blocked: bool = False


@dataclass(frozen=True)
class SafeSpot:
    node_id: str
    label: str
    clearance_m: float
    base_safety: float
    kind: str = "shoulder"


@dataclass(frozen=True)
class Hazard:
    id: str
    x: float
    y: float
    risk: float
    kind: str = "obstacle"


@dataclass(frozen=True)
class RoutePlan:
    outcome: FailureLevel
    target: SafeSpot | None
    path: tuple[str, ...]
    total_cost: float | None
    reachable_spots: tuple[str, ...]
    rejected_spots: Mapping[str, str] = field(default_factory=dict)
    explanation: str = ""
