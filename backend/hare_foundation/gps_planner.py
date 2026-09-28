"""GPS-driven safe-route planner built on OSRM, OSM/Overpass, and OpenTopoData."""

from __future__ import annotations

from math import atan2, degrees
from typing import Iterable

from .engine import AerisEngine
from .geo_models import GPSPoint, GPSRoutePlan, RouteMetrics
from .geo_services import ElevationClient, ExternalServiceError, OSRMClient, OverpassClient, TrafficClient, haversine_m
from .models import FailureLevel, VehicleState


class GPSSafetyPlanner:
    def __init__(self, *, router: OSRMClient | None = None, elevation: ElevationClient | None = None,
                 osm: OverpassClient | None = None, traffic: TrafficClient | None = None) -> None:
        self.router = router or OSRMClient()
        self.elevation = elevation or ElevationClient()
        self.osm = osm or OverpassClient()
        self.traffic = traffic or TrafficClient()

    def plan(self, state: VehicleState, start: GPSPoint, destination: GPSPoint | None = None) -> GPSRoutePlan:
        capability = AerisEngine.estimate_capability(state)
        if capability.level is FailureLevel.UNCONTROLLED:
            return GPSRoutePlan("uncontrolled", None, None, (), None, 0,
                                "No safe route guaranteed: braking, steering, and traction are insufficient.")

        targets = [("Requested destination", destination)] if destination else self._nearby_safe_stops(start)
        if not targets:
            return GPSRoutePlan("critical", None, None, (), None, 0,
                                "No OSM parking, rest area, or service-area candidate was found nearby.")

        candidates: list[tuple[float, str, GPSPoint, tuple[GPSPoint, ...], RouteMetrics]] = []
        alternatives = 0
        provider_errors: list[str] = []
        for label, target in targets:
            try:
                routes = self.router.routes(start, target)
            except (ExternalServiceError, RuntimeError) as error:
                provider_errors.append(str(error))
                continue
            alternatives += len(routes)
            for route in routes:
                geometry = tuple(GPSPoint(lat=lat, lon=lon) for lon, lat in route["geometry"]["coordinates"])
                try:
                    metrics = self._measure_route(geometry, route, capability)
                except (ExternalServiceError, RuntimeError) as error:
                    provider_errors.append(str(error))
                    continue
                if metrics.max_downhill_percent > 4.0 and capability.braking < 0.60:
                    continue
                cost = 100.0 - metrics.safety_score + metrics.distance_m / 10_000
                candidates.append((cost, label, target, geometry, metrics))

        if not candidates:
            if provider_errors:
                return GPSRoutePlan("critical", None, None, (), None, alternatives,
                                    "Unable to complete safe-route scoring because a map-data provider was unavailable. " + provider_errors[0])
            return GPSRoutePlan("critical", None, None, (), None, alternatives,
                                "Routes exist, but none are physically suitable for the vehicle's remaining capability.")
        _, label, target, geometry, metrics = min(candidates, key=lambda item: item[0])
        return GPSRoutePlan(capability.level.value, target, label, geometry, metrics, alternatives,
                            f"Selected the lowest-risk route from {alternatives} route alternative(s).")

    def _nearby_safe_stops(self, start: GPSPoint) -> list[tuple[str, GPSPoint]]:
        # A 3 km search square; route only the nearest six candidates to respect public APIs.
        delta = 3 / 111.0
        stops = self.osm.safe_stops(start.lat - delta, start.lon - delta, start.lat + delta, start.lon + delta)
        return sorted(stops, key=lambda item: haversine_m(start, item[1]))[:6]

    def _measure_route(self, geometry: tuple[GPSPoint, ...], route: dict, capability) -> RouteMetrics:
        sampled = self._sample(geometry, 45)
        elevations = self.elevation.elevations(sampled)
        slopes = self._slopes(sampled, elevations)
        south, west, north, east = self._bounds(geometry, 0.0015)
        pedestrian_points = self.osm.pedestrian_features(south, west, north, east)
        nearby_pedestrians = sum(self._near_route(point, geometry, 35) for point in pedestrian_points)
        pedestrian_risk = min(1.0, nearby_pedestrians / max(6, len(geometry) / 8))
        traffic_observations = [self.traffic.observe(point) for point in self._sample(geometry, 6)]
        traffic_risk = sum(item.congestion for item in traffic_observations) / len(traffic_observations)
        traffic_source = "TomTom live" if all(item.source == "TomTom live" for item in traffic_observations) else traffic_observations[0].source
        curvature = self._curvature_risk(geometry)
        max_slope = max((abs(slope) for slope in slopes), default=0.0)
        max_downhill = max((-slope for slope in slopes), default=0.0)
        slope_risk = min(1.0, max_slope / 12.0) * (1.5 - capability.braking / 2)
        score = max(0.0, min(100.0, 100 - (slope_risk * 35 + pedestrian_risk * 30 + traffic_risk * 25 + curvature * 10)))
        return RouteMetrics(float(route["distance"]), float(route["duration"]), round(max_slope, 2), round(max_downhill, 2),
                            nearby_pedestrians, round(pedestrian_risk, 3), round(traffic_risk, 3), traffic_source,
                            round(curvature, 3), round(score, 2))

    @staticmethod
    def _sample(points: tuple[GPSPoint, ...], maximum: int) -> list[GPSPoint]:
        if len(points) <= maximum:
            return list(points)
        step = (len(points) - 1) / (maximum - 1)
        return [points[round(index * step)] for index in range(maximum)]

    @staticmethod
    def _slopes(points: Iterable[GPSPoint], elevations: Iterable[float | None]) -> list[float]:
        pairs = list(zip(points, elevations))
        slopes: list[float] = []
        for (first, first_elevation), (second, second_elevation) in zip(pairs, pairs[1:]):
            distance = haversine_m(first, second)
            if distance > 2 and first_elevation is not None and second_elevation is not None:
                slopes.append((second_elevation - first_elevation) / distance * 100)
        return slopes

    @staticmethod
    def _bounds(points: tuple[GPSPoint, ...], margin: float) -> tuple[float, float, float, float]:
        return min(point.lat for point in points) - margin, min(point.lon for point in points) - margin, max(point.lat for point in points) + margin, max(point.lon for point in points) + margin

    @staticmethod
    def _near_route(point: GPSPoint, route: tuple[GPSPoint, ...], radius_m: float) -> bool:
        return min(haversine_m(point, route_point) for route_point in route) <= radius_m

    @staticmethod
    def _curvature_risk(points: tuple[GPSPoint, ...]) -> float:
        if len(points) < 3:
            return 0.0
        sharp_turns = 0
        for first, middle, last in zip(points, points[1:], points[2:]):
            a = atan2(middle.lat - first.lat, middle.lon - first.lon)
            b = atan2(last.lat - middle.lat, last.lon - middle.lon)
            turn = abs((degrees(b - a) + 180) % 360 - 180)
            sharp_turns += turn > 35
        return min(1.0, sharp_turns / max(1, len(points) / 12))
