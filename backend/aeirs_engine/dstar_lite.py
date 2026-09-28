"""
D* Lite Incremental Path Planning Algorithm
Based on Sven Koenig & Maxim Likhachev (AAAI 2002)

D* Lite provides efficient incremental replanning in dynamic environments
by reusing search trees from previous iterations rather than planning from scratch.
"""

from __future__ import annotations

import heapq
import math
import time
from typing import Any, Callable, Dict, List, Optional, Set, Tuple


class PriorityQueue:
    """
    Min-heap priority queue supporting O(log N) insert, update, and remove operations,
    using an index table for O(1) membership and key lookups.
    Keys are pairs (k1, k2) compared lexicographically.
    """

    def __init__(self) -> None:
        self._heap: List[List[Any]] = []
        # maps vertex -> heap entry [k1, k2, counter, vertex, valid]
        self._entry_finder: Dict[Any, List[Any]] = {}
        self._counter: int = 0
        self.operations: int = 0

    def insert(self, vertex: Any, key: Tuple[float, float]) -> None:
        """Insert or update a vertex with a new key."""
        if vertex in self._entry_finder:
            self.remove(vertex)
        self._counter += 1
        self.operations += 1
        entry = [key[0], key[1], self._counter, vertex, True]
        self._entry_finder[vertex] = entry
        heapq.heappush(self._heap, entry)

    def remove(self, vertex: Any) -> None:
        """Mark an existing vertex as removed (lazy deletion)."""
        if vertex in self._entry_finder:
            self.operations += 1
            entry = self._entry_finder.pop(vertex)
            entry[4] = False  # mark invalid

    def pop(self) -> Tuple[Any, Tuple[float, float]]:
        """Remove and return the vertex with the smallest key (vertex, key)."""
        while self._heap:
            self.operations += 1
            entry = heapq.heappop(self._heap)
            k1, k2, _, vertex, valid = entry
            if valid:
                # Remove only this entry from the active-entry table.  A
                # concurrent/stale update may already have removed or replaced
                # the vertex, so never use a bare `del` here.
                if self._entry_finder.get(vertex) is entry:
                    self._entry_finder.pop(vertex, None)
                return vertex, (k1, k2)
        raise IndexError("pop from empty PriorityQueue")

    def top_key(self) -> Tuple[float, float]:
        """Return the minimum key in the queue without removing it, or (inf, inf) if empty."""
        while self._heap:
            if self._heap[0][4]:  # valid
                return self._heap[0][0], self._heap[0][1]
            heapq.heappop(self._heap)
        return (math.inf, math.inf)

    def contains(self, vertex: Any) -> bool:
        return vertex in self._entry_finder

    def __len__(self) -> int:
        return len(self._entry_finder)

    def is_empty(self) -> bool:
        return len(self._entry_finder) == 0


class DStarLite:
    """
    D* Lite incremental path planning algorithm.
    Searches backwards from goal to start so that key modifiers (km) allow
    efficient replanning as the vehicle (start node) moves toward the goal.
    """

    def __init__(
        self,
        get_successors: Callable[[Any], List[Tuple[Any, float]]],
        get_predecessors: Callable[[Any], List[Tuple[Any, float]]],
        get_edge_cost: Callable[[Any, Any], float],
        heuristic: Callable[[Any, Any], float],
    ) -> None:
        """
        Initialize D* Lite with graph callback functions.

        Args:
            get_successors: Returns list of (target, edge_cost) for a node.
            get_predecessors: Returns list of (source, edge_cost) for a node.
            get_edge_cost: Returns the directed cost c(u, v).
            heuristic: Consistent heuristic h(u, v).
        """
        self.get_successors = get_successors
        self.get_predecessors = get_predecessors
        self.get_edge_cost = get_edge_cost
        self.heuristic = heuristic

        # Core D* Lite state variables
        self.g: Dict[Any, float] = {}
        self.rhs: Dict[Any, float] = {}
        self.km: float = 0.0
        self.queue = PriorityQueue()

        self.start: Any = None
        self.goal: Any = None
        self.last_start: Any = None

        # Instrumentation & Academic Diagnostics
        self.diagnostics: Dict[str, Any] = {
            "algorithm": "D* Lite",
            "nodes_expanded": 0,
            "vertices_updated": 0,
            "queue_operations": 0,
            "replan_time_ms": 0.0,
            "changed_edges_count": 0,
            "replan_required": False,
        }

    # ── Helpers for g and rhs ──────────────────────────────────────────

    def get_g(self, u: Any) -> float:
        return self.g.get(u, math.inf)

    def get_rhs(self, u: Any) -> float:
        return self.rhs.get(u, math.inf)

    def set_g(self, u: Any, val: float) -> None:
        self.g[u] = val

    def set_rhs(self, u: Any, val: float) -> None:
        self.rhs[u] = val

    # ── Core D* Lite Equations ────────────────────────────────────────

    def calculate_key(self, u: Any) -> Tuple[float, float]:
        """
        k(u) = [k1(u), k2(u)]
        k1(u) = min(g(u), rhs(u)) + h(start, u) + km
        k2(u) = min(g(u), rhs(u))
        """
        min_g_rhs = min(self.get_g(u), self.get_rhs(u))
        if min_g_rhs == math.inf:
            return (math.inf, math.inf)
        h = self.heuristic(self.start, u) if self.start is not None else 0.0
        return (min_g_rhs + h + self.km, min_g_rhs)

    @staticmethod
    def key_less_than(k1: Tuple[float, float], k2: Tuple[float, float]) -> bool:
        """Lexicographical comparison k1 < k2."""
        if k1[0] < k2[0] - 1e-9:
            return True
        if abs(k1[0] - k2[0]) <= 1e-9 and k1[1] < k2[1] - 1e-9:
            return True
        return False

    def initialize(self, start: Any, goal: Any) -> None:
        """
        Initializes D* Lite from scratch.
        Sets g(s) = rhs(s) = inf for all s, rhs(goal) = 0.
        Inserts goal into queue.
        """
        self.queue = PriorityQueue()
        self.km = 0.0
        self.g.clear()
        self.rhs.clear()

        self.start = start
        self.goal = goal
        self.last_start = start

        self.set_rhs(self.goal, 0.0)
        self.queue.insert(self.goal, self.calculate_key(self.goal))

        self.diagnostics = {
            "algorithm": "D* Lite",
            "nodes_expanded": 0,
            "vertices_updated": 0,
            "queue_operations": 0,
            "replan_time_ms": 0.0,
            "changed_edges_count": 0,
            "replan_required": False,
        }

    def update_vertex(self, u: Any) -> None:
        """
        Updates the one-step lookahead cost rhs(u) and the open list membership.
        rhs(u) = min_{s' in Succ(u)} (c(u, s') + g(s')) if u != goal.
        """
        self.diagnostics["vertices_updated"] += 1
        if u != self.goal:
            min_rhs = math.inf
            for s_prime, cost in self.get_successors(u):
                if not math.isinf(cost):
                    cand = cost + self.get_g(s_prime)
                    if cand < min_rhs:
                        min_rhs = cand
            self.set_rhs(u, min_rhs)

        if self.queue.contains(u):
            self.queue.remove(u)

        if not math.isclose(self.get_g(u), self.get_rhs(u), abs_tol=1e-9):
            self.queue.insert(u, self.calculate_key(u))

    def compute_shortest_path(self) -> None:
        """
        Incrementally computes the shortest path by popping inconsistent vertices
        from the priority queue until start is consistent and queue.top_key >= key(start).
        """
        while (
            self.key_less_than(self.queue.top_key(), self.calculate_key(self.start))
            or not math.isclose(self.get_rhs(self.start), self.get_g(self.start), abs_tol=1e-9)
        ):
            if self.queue.is_empty():
                break

            k_old = self.queue.top_key()
            u, _ = self.queue.pop()
            self.diagnostics["nodes_expanded"] += 1
            k_new = self.calculate_key(u)

            if self.key_less_than(k_old, k_new):
                # Key increased; re-insert with new key
                self.queue.insert(u, k_new)
            elif self.get_g(u) > self.get_rhs(u):
                # Overconsistent: path cost decreased
                self.set_g(u, self.get_rhs(u))
                for p, _ in self.get_predecessors(u):
                    self.update_vertex(p)
            else:
                # Underconsistent: path cost increased or obstacle appeared
                self.set_g(u, math.inf)
                self.update_vertex(u)
                for p, _ in self.get_predecessors(u):
                    self.update_vertex(p)

    def update_edge(self, u: Any, v: Any, new_cost: float) -> None:
        """
        Notify D* Lite of an edge cost change c(u, v).
        Updates rhs(u) and the priority queue.
        """
        # rhs(u) depends on c(u, v) + g(v)
        self.update_vertex(u)

    def update_start(self, new_start: Any) -> None:
        """
        Notify D* Lite that the vehicle has moved to new_start.
        Updates km by adding h(last_start, new_start).
        """
        if new_start != self.start:
            if self.last_start is not None:
                self.km += self.heuristic(self.last_start, new_start)
            self.last_start = new_start
            self.start = new_start

    def plan_initial(self, start: Any, goal: Any) -> Tuple[List[Any], float]:
        """
        Initial run of D* Lite from start to goal.
        Produces mathematically optimal path matching A*.
        """
        t0 = time.perf_counter()
        self.initialize(start, goal)
        self.compute_shortest_path()
        path, cost = self.reconstruct_path()
        self.diagnostics["replan_time_ms"] = round((time.perf_counter() - t0) * 1000, 3)
        self.diagnostics["queue_operations"] = self.queue.operations
        return path, cost

    def replan(
        self,
        current_node: Any,
        changed_edges: Optional[List[Tuple[Any, Any, float]]] = None,
    ) -> Tuple[List[Any], float, bool]:
        """
        Perform incremental replanning after dynamic changes and/or vehicle movement.

        Args:
            current_node: Current graph position of the vehicle.
            changed_edges: Optional list of (u, v, new_cost) for edges whose cost changed.

        Returns:
            Tuple of (new_path, new_cost, route_changed)
        """
        t0 = time.perf_counter()
        self.diagnostics["nodes_expanded"] = 0
        self.diagnostics["vertices_updated"] = 0
        self.diagnostics["changed_edges_count"] = len(changed_edges) if changed_edges else 0

        # Step 1: Update start position and km
        if current_node != self.start:
            self.update_start(current_node)

        # Step 2: Update vertices affected by changed edges
        if changed_edges:
            for u, v, _ in changed_edges:
                self.update_edge(u, v, self.get_edge_cost(u, v))

        # Step 3: Incremental search propagation
        self.compute_shortest_path()

        # Step 4: Reconstruct new shortest path
        new_path, new_cost = self.reconstruct_path()
        self.diagnostics["replan_time_ms"] = round((time.perf_counter() - t0) * 1000, 3)
        self.diagnostics["queue_operations"] = self.queue.operations

        return new_path, new_cost, True

    def reconstruct_path(self) -> Tuple[List[Any], float]:
        """
        Reconstruct shortest path from start to goal by greedily following
        argmin_{s' in Succ(u)} (c(u, s') + g(s')).
        """
        if self.start is None or self.goal is None:
            return [], math.inf
        if math.isinf(self.get_g(self.start)) and math.isinf(self.get_rhs(self.start)):
            return [], math.inf

        path = [self.start]
        curr = self.start
        visited = {curr}
        total_cost = 0.0

        while curr != self.goal:
            successors = self.get_successors(curr)
            if not successors:
                return [], math.inf

            best_next = None
            min_val = math.inf
            best_edge_cost = math.inf

            for s_prime, edge_cost in successors:
                if math.isinf(edge_cost):
                    continue
                cand = edge_cost + self.get_g(s_prime)
                if cand < min_val:
                    min_val = cand
                    best_next = s_prime
                    best_edge_cost = edge_cost

            if best_next is None or math.isinf(min_val):
                return [], math.inf

            if best_next in visited:
                # Cycle detected (disconnected or oscillating graph)
                return [], math.inf

            total_cost += best_edge_cost
            curr = best_next
            visited.add(curr)
            path.append(curr)

        return path, round(total_cost, 2)

    def get_diagnostics(self) -> Dict[str, Any]:
        """Return diagnostic metrics for academic evaluation and UI display."""
        return {
            **self.diagnostics,
            "km": round(self.km, 4),
            "open_list_size": len(self.queue),
            "start": self.start,
            "goal": self.goal,
        }
