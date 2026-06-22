from __future__ import annotations

from pathfinding_demo.geometry.primitives import EPS, Point, Segment, orient, same_point, simplify_path
from pathfinding_demo.navmesh.builder import NavMesh


def ordered_portal(mesh: NavMesh, current: int, nxt: int) -> Segment:
    a, b = mesh.triangles[current].portals[nxt]
    # tri exposes the side in the orientation expected by the standard
    # string-pulling funnel implementation.
    return a, b


def channel_portals(mesh: NavMesh, channel: list[int], start: Point, goal: Point):
    """提取邻接边的列表"""
    portals: list[Segment] = [(start, start)]
    for current, nxt in zip(channel, channel[1:]):
        portals.append(ordered_portal(mesh, current, nxt))
    portals.append((goal, goal))
    return portals


def funnel_path(mesh: NavMesh, channel: list[int], start: Point, goal: Point) -> list[Point]:
    if not channel or len(channel) == 1:
        return [start, goal]
    portals = channel_portals(mesh, channel, start, goal)
    path = [start]
    apex = start
    left = portals[1][0]
    right = portals[1][1]
    apex_index = left_index = right_index = 1
    index = 2
    while index < len(portals):
        new_left, new_right = portals[index]
        if orient(apex, right, new_right) <= EPS:#若新的右侧点使漏斗口缩小或者不变
            if same_point(apex, right) or orient(apex, left, new_right) > EPS:
                right = new_right
                right_index = index
            else:
                #新的右侧边位于左侧边的左边，说明要将左侧边的点加入到路径之中
                path.append(left)
                apex = left
                apex_index = left_index
                left = right = apex
                left_index = right_index = apex_index
                index = apex_index + 1
                continue
        if orient(apex, left, new_left) >= -EPS:#若新的左侧点使漏斗口缩小或者不变
            if same_point(apex, left) or orient(apex, right, new_left) < -EPS:
                left = new_left
                left_index = index
            else:
                path.append(right)
                apex = right
                apex_index = right_index
                left = right = apex
                left_index = right_index = apex_index
                index = apex_index + 1
                continue
        index += 1
    if not same_point(path[-1], goal):
        path.append(goal)
    return simplify_path(path)
