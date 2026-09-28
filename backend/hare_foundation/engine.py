"""Failure-aware emergency route planning: capability -> reachability -> A*."""

from __future__ import annotations

from collections import defaultdict
from heapq import heappop, heappush
from math import inf
from typing import Iterable

from .models import (
    CapabilityEnvelope, ComponentStatus, FailureLevel, RoadEdge, RoutePlan,
    SafeSpot, VehicleState,
)


_STATUS_CAPABILITY = {
    ComponentStatus.NORMAL: 1.0,
    ComponentStatus.WARNING: 0.85,
    ComponentStatus.DEGRADED: 0.60,
    ComponentStatus.CRITICAL: 0.28,
    ComponentStatus.FAILED: 0.05,
}


class AerisEngine:
    """Plans the safest *physically attainable* emergency stopping route."""

    def __init__(self, edges: Iterable[RoadEdge], safe_spots: Iterable[SafeSpot]) -> None:
        self._graph: dict[str, list[RoadEdge]] = defaultdict(list)
        for edge in edges:
            self._graph[edge.source].append(edge)
        self._safe_spots = {spot.node_id: spot for spot in safe_spots}

    @staticmethod
    def estimate_capability(state: VehicleState) -> CapabilityEnvelope:
        acceleration = _STATUS_CAPABILITY[state.engine]
        braking = _STATUS_CAPABILITY[state.brakes]
        steering = _STATUS_CAPABILITY[state.steering]
        traction = _STATUS_CAPABILITY[state.traction]
        if braking < 0.30 and steering < 0.30 and traction < 0.30:
            level = FailureLevel.UNCONTROLLED
        elif min(braking, steering, traction) < 0.30:
            level = FailureLevel.CRITICAL
        elif min(acceleration, braking, steering, traction) < 0.85:
            level = FailureLevel.DEGRADED
        else:
            level = FailureLevel.NORMAL

        # Conservative demonstrator model: 0.05 prevents division by zero.
        base_braking_mps2 = 7.0 * max(braking * traction, 0.05)
        speed_mps = state.speed_kph / 3.6
        stopping_distance = speed_mps**2 / (2 * base_braking_mps2) + 12.0
        return CapabilityEnvelope(
            acceleration, braking, steering, traction, level, stopping_distance
        )

    @staticmethod
    def edge_cost(edge: RoadEdge, capability: CapabilityEnvelope) -> float:
        if edge.blocked:
            return inf
        # Reject manoeuvres that remaining steering/traction cannot support.
        if edge.curvature > capability.steering * capability.traction:
            return inf
        if edge.slope_percent < -4 and capability.braking < 0.60:
            return inf

        speed_factor = max(edge.speed_limit_kph / 50.0, 0.4)
        risk = (
            edge.traffic * 3.0
            + edge.pedestrian_risk * 3.0
            + edge.curvature * (2.0 - capability.steering)
            + max(-edge.slope_percent, 0) / 10.0 * (1.5 - capability.braking)
            + max(0, 3.2 - edge.width_m) * 0.8
            + speed_factor * (1.0 - capability.braking)
        )
        return edge.distance_m * (1.0 + risk)

    def plan(self, state: VehicleState) -> RoutePlan:
        capability = self.estimate_capability(state)
        if capability.level is FailureLevel.UNCONTROLLED:
            return RoutePlan(
                outcome=FailureLevel.UNCONTROLLED, target=None, path=(state.position,),
                total_cost=None, reachable_spots=(),
                explanation="No safe route guaranteed: remaining braking, steering, and traction are insufficient.",
            )

        distances, previous = self._a_star_to_all(state.position, capability)
        candidates: list[tuple[float, SafeSpot]] = []
        rejected: dict[str, str] = {}
        for node_id, spot in self._safe_spots.items():
            travel_cost = distances.get(node_id, inf)
            if travel_cost == inf:
                rejected[spot.label] = "not reachable under current control limits"
            elif spot.clearance_m < capability.stopping_distance_m * 0.65:
                rejected[spot.label] = "insufficient stopping clearance"
            else:
                # High base safety should lower selection cost.
                candidates.append((travel_cost - spot.base_safety * 100.0, spot))

        if not candidates:
            return RoutePlan(
                outcome=FailureLevel.CRITICAL, target=None, path=(state.position,),
                total_cost=None, reachable_spots=(), rejected_spots=rejected,
                explanation="No sufficiently safe stopping area is reachable; enter least-risk response mode.",
            )

        total_cost, target = min(candidates, key=lambda item: item[0])
        path = self._reconstruct(previous, state.position, target.node_id)
        # The plan is safe/reachable, but it must still report the actual
        # vehicle condition that caused emergency routing.
        outcome = capability.level
        return RoutePlan(
            outcome=outcome, target=target, path=path, total_cost=round(total_cost, 2),
            reachable_spots=tuple(spot.label for _, spot in candidates),
            rejected_spots=rejected,
            explanation=f"Route selected after evaluating remaining {capability.level.value} controllability.",
        )

    def _a_star_to_all(self, start: str, capability: CapabilityEnvelope) -> tuple[dict[str, float], dict[str, str]]:
        distances: dict[str, float] = {start: 0.0}
        previous: dict[str, str] = {}
        queue: list[tuple[float, str]] = [(0.0, start)]
        while queue:
            cost, node = heappop(queue)
            if cost != distances.get(node):
                continue
            for edge in self._graph.get(node, []):
                candidate = cost + self.edge_cost(edge, capability)
                if candidate < distances.get(edge.target, inf):
                    distances[edge.target] = candidate
                    previous[edge.target] = node
                    heappush(queue, (candidate, edge.target))
        return distances, previous

    @staticmethod
    def _reconstruct(previous: dict[str, str], start: str, target: str) -> tuple[str, ...]:
        path = [target]
        while path[-1] != start:
            path.append(previous[path[-1]])
        return tuple(reversed(path))
