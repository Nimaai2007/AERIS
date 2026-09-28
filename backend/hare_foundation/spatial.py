"""A small KD-tree used to query nearby hazards without external packages."""

from __future__ import annotations

from dataclasses import dataclass
from math import hypot
from typing import Iterable

from .models import Hazard


@dataclass
class _Node:
    hazard: Hazard
    axis: int
    left: _Node | None = None
    right: _Node | None = None


class HazardIndex:
    def __init__(self, hazards: Iterable[Hazard] = ()) -> None:
        self._root = self._build(list(hazards), 0)

    def _build(self, points: list[Hazard], depth: int) -> _Node | None:
        if not points:
            return None
        axis = depth % 2
        points.sort(key=lambda item: (item.x, item.y)[axis])
        middle = len(points) // 2
        return _Node(
            points[middle], axis,
            self._build(points[:middle], depth + 1),
            self._build(points[middle + 1 :], depth + 1),
        )

    def within(self, x: float, y: float, radius_m: float) -> list[Hazard]:
        found: list[Hazard] = []

        def visit(node: _Node | None) -> None:
            if node is None:
                return
            point = node.hazard
            if hypot(point.x - x, point.y - y) <= radius_m:
                found.append(point)
            pivot = (x, y)[node.axis]
            value = (point.x, point.y)[node.axis]
            if pivot - radius_m <= value:
                visit(node.left)
            if pivot + radius_m >= value:
                visit(node.right)

        visit(self._root)
        return found
