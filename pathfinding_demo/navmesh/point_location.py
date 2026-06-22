from __future__ import annotations

from dataclasses import dataclass
from math import floor

from pathfinding_demo.geometry.primitives import Point, point_in_triangle
from pathfinding_demo.navmesh.builder import NavMesh


@dataclass
class SectorPointLocator:
    mesh: NavMesh
    width: float
    height: float
    sectors_x: int = 10
    sectors_y: int = 8

    def __post_init__(self):
        self.seeds: dict[tuple[int, int], int] = {}
        for sy in range(self.sectors_y):
            for sx in range(self.sectors_x):
                center = (
                    (sx + 0.5) * self.width / self.sectors_x,
                    (sy + 0.5) * self.height / self.sectors_y,
                )
                found = self.mesh.locate_linear(center)
                if found is not None:
                    self.seeds[(sx, sy)] = found

    def _sector(self, point: Point):
        sx = max(0, min(self.sectors_x - 1, floor(point[0] / self.width * self.sectors_x)))
        sy = max(0, min(self.sectors_y - 1, floor(point[1] / self.height * self.sectors_y)))
        return sx, sy

    def locate(self, point: Point) -> int | None:
        sector = self._sector(point)
        seed = self.seeds.get(sector)
        if seed is not None:
            found = self._walk(seed, point)
            if found is not None:
                return found
        return self.mesh.locate_linear(point)

    def _walk(self, triangle_id: int, point: Point) -> int | None:
        visited: set[int] = set()
        current = triangle_id
        while current not in visited:
            visited.add(current)
            triangle = self.mesh.triangles[current]
            if point_in_triangle(point, triangle.vertices):
                return current
            best = None
            best_distance = float("inf")
            for neighbour in triangle.neighbours.values():
                if neighbour in visited:
                    continue
                centroid = self.mesh.triangles[neighbour].centroid
                value = (centroid[0] - point[0]) ** 2 + (centroid[1] - point[1]) ** 2
                if value < best_distance:
                    best, best_distance = neighbour, value
            if best is None:
                return None
            current = best
        return None

