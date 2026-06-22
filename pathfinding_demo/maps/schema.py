from __future__ import annotations

from dataclasses import dataclass

from shapely.geometry import MultiPolygon, Polygon
from shapely.ops import unary_union

from pathfinding_demo.geometry.primitives import Point


@dataclass(frozen=True)
class MapDefinition:
    id: str
    name: str
    width: int
    height: int
    obstacles: tuple[tuple[Point, ...], ...]
    suggested_start: Point
    suggested_goal: Point
    grid_cell_size: int = 20
    max_radius: int = 28

    @property
    def bounds(self) -> Polygon:
        return Polygon([(0, 0), (self.width, 0), (self.width, self.height), (0, self.height)])

    @property
    def obstacle_geometry(self):
        return unary_union([Polygon(points) for points in self.obstacles])


@dataclass
class ConfigurationSpace:
    map_def: MapDefinition
    radius: float
    walkable: Polygon | MultiPolygon
    blocked: object
    expanded_obstacles: object

    def contains(self, point: Point) -> bool:
        from shapely.geometry import Point as ShapelyPoint

        return self.walkable.covers(ShapelyPoint(point))


def build_configuration_space(map_def: MapDefinition, radius: float) -> ConfigurationSpace:
    inner = map_def.bounds.buffer(-radius, join_style="mitre")
    expanded = map_def.obstacle_geometry.buffer(radius, quad_segs=2, join_style="round")
    walkable = inner.difference(expanded).buffer(0)
    blocked = map_def.bounds.difference(walkable)
    return ConfigurationSpace(map_def, radius, walkable, blocked, expanded)

