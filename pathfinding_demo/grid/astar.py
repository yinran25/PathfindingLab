from __future__ import annotations

import heapq
import time
from math import sqrt

from pathfinding_demo.geometry.primitives import Point, path_length
from pathfinding_demo.grid.model import Cell, GridModel
from pathfinding_demo.search.events import SearchStep


def _octile(a: Cell, b: Cell, cell_size: float) -> float:
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return cell_size * (max(dx, dy) + (sqrt(2) - 1) * min(dx, dy))


def _reconstruct(parent: dict[Cell, Cell], current: Cell, grid: GridModel, start: Point, goal: Point):
    cells = [current]
    while current in parent:
        current = parent[current]
        cells.append(current)
    cells.reverse()
    points = [start] + [grid.center(cell) for cell in cells[1:-1]] + [goal]
    return points


def grid_astar_steps(grid: GridModel, start: Point, goal: Point):
    if not grid.config.contains(start) or not grid.config.contains(goal):
        yield SearchStep("Grid A*", None, finished=True, failure_reason="起点或终点不在可行走区域中")
        return
    start_cell, goal_cell = grid.cell_at(start), grid.cell_at(goal)
    if start_cell is None or goal_cell is None:
        yield SearchStep("Grid A*", None, finished=True, failure_reason="起点或终点不在可行走网格中")
        return
    queue: list[tuple[float, float, int, Cell]] = []
    counter = 0
    heapq.heappush(queue, (_octile(start_cell, goal_cell, grid.cell_size), 0.0, counter, start_cell))
    g_score = {start_cell: 0.0}
    parent: dict[Cell, Cell] = {}
    closed: set[Cell] = set()
    generated, expanded, max_frontier = 1, 0, 1
    elapsed = 0.0
    while queue:
        tick = time.perf_counter()
        _, g, _, current = heapq.heappop(queue)
        if current in closed or g > g_score.get(current, float("inf")) + 1e-9:
            continue
        closed.add(current)
        expanded += 1
        opened: set[Cell] = set()
        if current == goal_cell:
            path = _reconstruct(parent, current, grid, start, goal)
            elapsed += (time.perf_counter() - tick) * 1000
            yield SearchStep(
                "Grid A*", current, opened, set(closed), {item[3] for item in queue},
                expanded, generated, len(queue), elapsed, path, path_length(path), True, True
            )
            return
        for nxt in grid.neighbours(current):
            if nxt in closed:
                continue
            diagonal = nxt[0] != current[0] and nxt[1] != current[1]
            tentative = g + grid.cell_size * (sqrt(2) if diagonal else 1.0)
            if tentative + 1e-9 < g_score.get(nxt, float("inf")):
                g_score[nxt] = tentative
                parent[nxt] = current
                counter += 1
                h = _octile(nxt, goal_cell, grid.cell_size)
                heapq.heappush(queue, (tentative + h, tentative, counter, nxt))
                opened.add(nxt)
                generated += 1
        max_frontier = max(max_frontier, len(queue))
        elapsed += (time.perf_counter() - tick) * 1000
        yield SearchStep(
            "Grid A*", current, opened, set(closed), {item[3] for item in queue},
            expanded, generated, max_frontier, elapsed
        )
    yield SearchStep(
        "Grid A*", None, closed_ids=set(closed), expanded_count=expanded,
        generated_count=generated, frontier_size=max_frontier, elapsed_ms=elapsed,
        finished=True, optimal=True, failure_reason="没有可行路径"
    )
