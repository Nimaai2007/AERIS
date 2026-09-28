"""
Road Graph Adapter for D* Lite Replanning.
Bridges AERIS road network (nodes, multi-factor edge costs, vehicle capabilities)
with the D* Lite graph callbacks and dynamic event management.
"""

from __future__ import annotations

import math
from collections import defaultdict
from typing import Any, Callable, Dict, List, Optional, Set, Tuple


class AerisGraphAdapter:
    """
    Adapter that interfaces AERIS engine road network with D* Lite.
    Maintains:
      - Forward adjacency (successors)
      - Reverse adjacency (predecessors)
      - Dynamic edge overrides (blockages, traffic spikes, hazards)
      - Dynamic edge cost evaluation using AERIS multi-factor model
    """

    def __init__(
        self,
        nodes: Dict[str, Any],
        graph: Dict[str, List[Any]],
        edge_cost_fn: Callable[[Any, Dict[str, float]], float],
        haversine_fn: Callable[[Tuple[float, float], Tuple[float, float]], float],
        vehicle_profile: Optional[Dict[str, float]] = None,
    ) -> None:
        self.nodes = nodes
        self.raw_graph = graph
        self.edge_cost_fn = edge_cost_fn
        self.haversine_fn = haversine_fn
        self.vehicle_profile = vehicle_profile or {
            "braking": 1.0,
            "steering": 1.0,
            "traction": 1.0,
            "acceleration": 1.0,
            "max_downhill": 99.0,
            "max_curvature": 99.0,
        }

        # Build forward lookup: (u, v) -> edge
        self.forward_edges: Dict[Tuple[str, str], Any] = {}
        # Reverse adjacency: target -> list of source nodes
        self.reverse_adj: Dict[str, List[str]] = defaultdict(list)
        # Forward adjacency: source -> list of target nodes
        self.forward_adj: Dict[str, List[str]] = defaultdict(list)

        # Dynamic state overrides: (u, v) -> dict(blocked=bool, traffic_mult=float, hazard_penalty=float)
        self.edge_overrides: Dict[Tuple[str, str], Dict[str, Any]] = {}

        self._build_indexes()

    def _build_indexes(self) -> None:
        self.forward_edges.clear()
        self.reverse_adj.clear()
        self.forward_adj.clear()

        forward_adj_set = defaultdict(set)
        reverse_adj_set = defaultdict(set)

        for u, edges in self.raw_graph.items():
            for e in edges:
                v = e.target
                existing = self.forward_edges.get((u, v))
                if existing is None:
                    self.forward_edges[(u, v)] = e
                else:
                    curr_cost = self.edge_cost_fn(e, self.vehicle_profile)
                    prev_cost = self.edge_cost_fn(existing, self.vehicle_profile)
                    if curr_cost < prev_cost:
                        self.forward_edges[(u, v)] = e

                forward_adj_set[u].add(v)
                reverse_adj_set[v].add(u)

        for u, targets in forward_adj_set.items():
            self.forward_adj[u] = list(targets)
        for v, sources in reverse_adj_set.items():
            self.reverse_adj[v] = list(sources)

    def set_vehicle_profile(self, profile: Dict[str, float]) -> None:
        """Update active vehicle capability profile."""
        self.vehicle_profile = profile
        self._build_indexes()

    def get_edge(self, u: str, v: str) -> Optional[Any]:
        return self.forward_edges.get((u, v))

    def get_edge_cost(self, u: str, v: str) -> float:
        """
        Evaluate edge cost from u to v incorporating base attributes,
        vehicle profile, and any dynamic overrides (traffic, hazard, blockages).
        """
        edge = self.forward_edges.get((u, v))
        if edge is None:
            return math.inf

        override = self.edge_overrides.get((u, v), {})
        if override.get("blocked", False) or getattr(edge, "blocked", False):
            return math.inf

        base_cost = self.edge_cost_fn(edge, self.vehicle_profile)
        if math.isinf(base_cost):
            return math.inf

        # Apply dynamic traffic multiplier
        traffic_mult = override.get("traffic_multiplier", 1.0)
        # Apply dynamic hazard penalty
        hazard_penalty = override.get("hazard_penalty", 0.0)

        effective_cost = (base_cost * traffic_mult) + hazard_penalty
        return max(0.01, effective_cost)

    def get_successors(self, u: str) -> List[Tuple[str, float]]:
        """Return list of (target_node, directed_cost) for outgoing edges from u."""
        res: List[Tuple[str, float]] = []
        for v in self.forward_adj.get(u, []):
            cost = self.get_edge_cost(u, v)
            res.append((v, cost))
        return res

    def get_predecessors(self, v: str) -> List[Tuple[str, float]]:
        """Return list of (source_node, directed_cost) for incoming edges to v."""
        res: List[Tuple[str, float]] = []
        for u in self.reverse_adj.get(v, []):
            cost = self.get_edge_cost(u, v)
            res.append((u, cost))
        return res

    def heuristic(self, u: str, v: str) -> float:
        """Consistent Haversine distance heuristic between node u and node v."""
        if u not in self.nodes or v not in self.nodes:
            return 0.0
        n1, n2 = self.nodes[u], self.nodes[v]
        return self.haversine_fn((n1.lat, n1.lon), (n2.lat, n2.lon))

    def apply_event(
        self,
        event_type: str,
        source: str,
        target: str,
        bidirectional: bool = True,
        multiplier: float = 2.5,
    ) -> List[Tuple[str, str, float]]:
        """
        Apply a dynamic event to an edge (or bidirectional pair).
        Supported events:
          - ROAD_BLOCKED: set cost to inf
          - TRAFFIC_SPIKE: multiply edge cost
          - HAZARD_DETECTED: add significant hazard risk
          - ROAD_REOPENED: clear all overrides

        Returns list of (u, v, new_cost) for changed edges.
        """
        pairs = [(source, target)]
        if bidirectional and (target, source) in self.forward_edges:
            pairs.append((target, source))

        changed: List[Tuple[str, str, float]] = []

        for u, v in pairs:
            if (u, v) not in self.forward_edges:
                continue

            old_cost = self.get_edge_cost(u, v)
            override = self.edge_overrides.setdefault((u, v), {})

            if event_type == "ROAD_BLOCKED":
                override["blocked"] = True
            elif event_type == "TRAFFIC_SPIKE":
                override["traffic_multiplier"] = max(2.0, multiplier)
            elif event_type == "HAZARD_DETECTED":
                override["hazard_penalty"] = max(1000.0, old_cost * multiplier)
            elif event_type in ("ROAD_REOPENED", "NORMAL"):
                self.edge_overrides.pop((u, v), None)

            new_cost = self.get_edge_cost(u, v)
            if not math.isclose(old_cost, new_cost, abs_tol=1e-5):
                changed.append((u, v, new_cost))

        return changed
