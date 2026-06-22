from __future__ import annotations

from math import hypot
from typing import Iterable

Point = tuple[float, float]
Segment = tuple[Point, Point]
EPS = 1e-8


def orient(a: Point, b: Point, c: Point) -> float:
    """向量ab与ac的叉乘"""
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def same_point(a: Point, b: Point, eps: float = EPS) -> bool:
    return abs(a[0] - b[0]) <= eps and abs(a[1] - b[1]) <= eps


def distance(a: Point, b: Point) -> float:
    return hypot(a[0] - b[0], a[1] - b[1])


def point_segment_distance(p: Point, segment: Segment) -> float:
    a, b = segment
    dx, dy = b[0] - a[0], b[1] - a[1]
    denom = dx * dx + dy * dy
    if denom <= EPS:
        return distance(p, a)
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / denom))
    return distance(p, (a[0] + t * dx, a[1] + t * dy))


def on_segment(p: Point, segment: Segment) -> bool:
    a, b = segment
    return (
        abs(orient(a, b, p)) <= EPS
        and min(a[0], b[0]) - EPS <= p[0] <= max(a[0], b[0]) + EPS
        and min(a[1], b[1]) - EPS <= p[1] <= max(a[1], b[1]) + EPS
    )


def segments_intersect(first: Segment, second: Segment) -> bool:
    a, b = first
    c, d = second
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    if ((o1 > EPS and o2 < -EPS) or (o1 < -EPS and o2 > EPS)) and (
        (o3 > EPS and o4 < -EPS) or (o3 < -EPS and o4 > EPS)
    ):
        return True
    return (
        (abs(o1) <= EPS and on_segment(c, first))
        or (abs(o2) <= EPS and on_segment(d, first))
        or (abs(o3) <= EPS and on_segment(a, second))
        or (abs(o4) <= EPS and on_segment(b, second))
    )


def segment_distance(first: Segment, second: Segment) -> float:
    if segments_intersect(first, second):
        return 0.0
    return min(
        point_segment_distance(first[0], second),
        point_segment_distance(first[1], second),
        point_segment_distance(second[0], first),
        point_segment_distance(second[1], first),
    )


def point_in_triangle(p: Point, vertices: tuple[Point, Point, Point]) -> bool:
    """判断点是否在三角形内部，采用叉乘的方法，若都为正或都为负，则说明点在三角形内部"""
    a, b, c = vertices
    values = (orient(a, b, p), orient(b, c, p), orient(c, a, p))
    return all(v >= -EPS for v in values) or all(v <= EPS for v in values)


def path_length(points: Iterable[Point]) -> float:
    pts = list(points)
    return sum(distance(a, b) for a, b in zip(pts, pts[1:]))


def simplify_path(points: list[Point]) -> list[Point]:
    clean: list[Point] = []
    for point in points:
        if not clean or not same_point(clean[-1], point):
            clean.append(point)
    if len(clean) < 3:
        return clean
    out = [clean[0]]
    for index in range(1, len(clean) - 1):
        point = clean[index]
        if abs(orient(out[-1], point, clean[index + 1])) > EPS:
            out.append(point)
    out.append(clean[-1])
    return out
