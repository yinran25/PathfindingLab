from __future__ import annotations

import os
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

from shapely.geometry import Point as ShapelyPoint

from pathfinding_demo.geometry.primitives import Point, Segment
from pathfinding_demo.maps.schema import ConfigurationSpace

PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_TRI_SRC = PROJECT_ROOT / "third_party" / "tri" / "src"
TRI_SRC = Path(os.environ.get("TRI_SRC", DEFAULT_TRI_SRC)).expanduser().resolve()
if TRI_SRC.is_dir() and str(TRI_SRC) not in sys.path:
    sys.path.insert(0, str(TRI_SRC))

try:
    from tri.delaunay import ToPointsAndSegments, triangulate  # noqa: E402
    from tri.delaunay.tds import ccw, cw  # noqa: E402
except ImportError as exc:
    raise ImportError(
        "缺少 CDT 依赖 tri。请在项目根目录执行：\n"
        "  git clone https://github.com/bmmeijers/tri.git third_party/tri\n"
        "也可以设置环境变量 TRI_SRC，使其指向 tri 仓库中的 src 目录。"
    ) from exc


@dataclass
class NavTriangle:
    id: int
    vertices: tuple[Point, Point, Point]
    source: object
    centroid: Point
    neighbours: dict[int, int] = field(default_factory=dict)
    portals: dict[int, Segment] = field(default_factory=dict)


@dataclass
class NavMesh:
    triangles: dict[int, NavTriangle]
    preprocessing_ms: float

    def locate_linear(self, point: Point) -> int | None:
        from pathfinding_demo.geometry.primitives import point_in_triangle

        for triangle in self.triangles.values():
            if point_in_triangle(point, triangle.vertices):
                return triangle.id
        return None


def _polygon_components(geometry):
    if geometry.is_empty:
        return []
    if geometry.geom_type == "Polygon":
        return [geometry]
    return [
        item
        for item in getattr(geometry, "geoms", ())
        if item.geom_type == "Polygon" and not item.is_empty
    ]


def _clean_ring(coords) -> list[Point]:
    points = [(round(float(x), 6), round(float(y), 6)) for x, y in coords]
    out: list[Point] = []
    for point in points:
        if not out or point != out[-1]:
            out.append(point)
    if out and out[0] != out[-1]:
        out.append(out[0])
    return out


def build_navmesh(config: ConfigurationSpace) -> NavMesh:
    tick = time.perf_counter()
    if config.walkable.is_empty:
        return NavMesh({}, (time.perf_counter() - tick) * 1000)
    helper = ToPointsAndSegments()
    simplified = config.walkable.simplify(0.08, preserve_topology=True)
    for polygon in _polygon_components(simplified):
        rings = [_clean_ring(polygon.exterior.coords)]
        rings.extend(_clean_ring(interior.coords) for interior in polygon.interiors)
        rings = [ring for ring in rings if len(ring) >= 4]
        if not rings:
            continue
        helper.add_polygon(rings)
    if len(helper.points) < 3:
        return NavMesh({}, (time.perf_counter() - tick) * 1000)
    raw = triangulate(helper.points, helper.infos or None, helper.segments)
    active_sources = []
    for triangle in raw.triangles:
        if not triangle.is_finite:
            continue
        vertices = tuple((float(v.x), float(v.y)) for v in triangle.vertices)
        centroid = (
            sum(point[0] for point in vertices) / 3.0,
            sum(point[1] for point in vertices) / 3.0,
        )
        if config.walkable.covers(ShapelyPoint(centroid)):
            active_sources.append((centroid, vertices, triangle))
    active_sources.sort(key=lambda item: (round(item[0][1], 6), round(item[0][0], 6), item[1]))
    source_to_id = {id(item[2]): index for index, item in enumerate(active_sources)}
    triangles: dict[int, NavTriangle] = {}
    for index, (centroid, vertices, source) in enumerate(active_sources):
        triangles[index] = NavTriangle(index, vertices, source, centroid)
    for triangle in triangles.values():
        source = triangle.source
        for side in range(3):
            neighbour = source.neighbours[side]
            neighbour_id = source_to_id.get(id(neighbour))
            if neighbour_id is None or source.constrained[side]:
                continue
            start = source.vertices[ccw(side)]
            end = source.vertices[cw(side)]
            portal = ((float(start.x), float(start.y)), (float(end.x), float(end.y)))
            triangle.neighbours[side] = neighbour_id
            triangle.portals[neighbour_id] = portal
    return NavMesh(triangles, (time.perf_counter() - tick) * 1000)
