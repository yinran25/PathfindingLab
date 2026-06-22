from __future__ import annotations

import heapq
import time
from dataclasses import dataclass

from pathfinding_demo.geometry.primitives import Point, Segment, path_length, point_segment_distance, segment_distance
from pathfinding_demo.navmesh.builder import NavMesh
from pathfinding_demo.navmesh.funnel import funnel_path
from pathfinding_demo.navmesh.point_location import SectorPointLocator
from pathfinding_demo.search.events import SearchStep


@dataclass
class TAState:
    id: int
    triangle_id: int
    entry: Segment
    parent: int | None
    g: float
    h: float
    visited: frozenset[int]

    @property
    def f(self):
        return self.g + self.h


def _channel(states: dict[int, TAState], state_id: int) -> list[int]:
    result = []
    while state_id is not None:
        state = states[state_id]
        result.append(state.triangle_id)
        state_id = state.parent
    result.reverse()
    return result


def ta_star_steps(mesh: NavMesh, locator: SectorPointLocator, start: Point, goal: Point):
    start_triangle, goal_triangle = locator.locate(start), locator.locate(goal)
    if start_triangle is None or goal_triangle is None:
        yield SearchStep("TA*", None, finished=True, failure_reason="起点或终点不在导航网格中")
        return
    if start_triangle == goal_triangle:
        path = [start, goal]
        yield SearchStep(
            "TA*", start_triangle, closed_ids={start_triangle}, expanded_count=1, generated_count=1,
            frontier_size=1, candidate_path=path, candidate_cost=path_length(path), finished=True, optimal=True
        )
        return
    states: dict[int, TAState] = {}
    initial = TAState(0, start_triangle, (start, start), None, 0.0, ((start[0]-goal[0])**2+(start[1]-goal[1])**2)**0.5, frozenset({start_triangle}))
    states[0] = initial
    queue = [(initial.f, initial.h, 0, 0)]
    generated, expanded, counter, max_frontier = 1, 0, 0, 1
    best_path = None
    best_cost = float("inf")
    elapsed = 0.0
    closed_triangles: set[int] = set()
    while queue:
        if best_path is not None and queue[0][0] >= best_cost - 1e-8:
            yield SearchStep(
                "TA*", None, closed_ids=set(closed_triangles), frontier_ids={states[item[3]].triangle_id for item in queue},
                expanded_count=expanded, generated_count=generated, frontier_size=max_frontier,
                elapsed_ms=elapsed, candidate_path=best_path, candidate_cost=best_cost, finished=True, optimal=True
            )
            return
        tick = time.perf_counter()
        _, _, _, state_id = heapq.heappop(queue)
        state = states[state_id]
        expanded += 1
        closed_triangles.add(state.triangle_id)
        opened: set[int] = set()
        if state.triangle_id == goal_triangle:
            path = funnel_path(mesh, _channel(states, state_id), start, goal)
            cost = path_length(path)
            if cost < best_cost:
                best_path, best_cost = path, cost
        else:
            triangle = mesh.triangles[state.triangle_id]
            for neighbour_id, portal in triangle.portals.items():
                if neighbour_id in state.visited:
                    continue
                h = point_segment_distance(goal, portal)
                g = max(
                    point_segment_distance(start, portal),
                    state.g + segment_distance(state.entry, portal),
                    state.g + state.h - h,
                )#三个g值估计
                counter += 1
                child = TAState(
                    counter, neighbour_id, portal, state_id, g, h,
                    state.visited | {neighbour_id}
                )
                states[counter] = child
                heapq.heappush(queue, (child.f, child.h, counter, counter))
                opened.add(neighbour_id)
                generated += 1
        max_frontier = max(max_frontier, len(queue))
        elapsed += (time.perf_counter() - tick) * 1000
        yield SearchStep(
            "TA*", state.triangle_id, opened, set(closed_triangles),
            {states[item[3]].triangle_id for item in queue}, expanded, generated,
            max_frontier, elapsed, best_path, None if best_path is None else best_cost
        )
    yield SearchStep(
        "TA*", None, closed_ids=set(closed_triangles), expanded_count=expanded,
        generated_count=generated, frontier_size=max_frontier, elapsed_ms=elapsed,
        candidate_path=best_path, candidate_cost=None if best_path is None else best_cost,
        finished=True, optimal=True, failure_reason=None if best_path else "没有可行路径"
    )

