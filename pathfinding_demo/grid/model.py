from __future__ import annotations

from dataclasses import dataclass
from math import ceil

from shapely import prepare
from shapely.geometry import box

from pathfinding_demo.geometry.primitives import Point
from pathfinding_demo.maps.schema import ConfigurationSpace

Cell = tuple[int, int]


@dataclass
class GridModel:
    config: ConfigurationSpace
    cell_size: int
    blocked_area_threshold: float = 0.75

    def __post_init__(self):
        if not 0.0 <= self.blocked_area_threshold <= 1.0:
            raise ValueError("blocked_area_threshold must be between 0 and 1")
        self.cols = ceil(self.config.map_def.width / self.cell_size)
        self.rows = ceil(self.config.map_def.height / self.cell_size)
        self.walkable: set[Cell] = set()
        self.blocked_ratio: dict[Cell, float] = {}
        blocked = self.config.blocked
        # Prepared predicates cheaply reject the many cells that are either
        # completely free or completely blocked. Exact intersection geometry
        # is built only for boundary cells with partial occupancy.
        prepare(blocked)
        for row in range(self.rows):
            for col in range(self.cols):
                x0, y0 = col * self.cell_size, row * self.cell_size
                cell_polygon = box(
                    x0,
                    y0,
                    min(x0 + self.cell_size, self.config.map_def.width),
                    min(y0 + self.cell_size, self.config.map_def.height),
                )
                effective_area = cell_polygon.area
                if effective_area <= 0:
                    continue
                if not blocked.intersects(cell_polygon):
                    occupied_ratio = 0.0
                elif blocked.covers(cell_polygon):
                    occupied_ratio = 1.0
                else:
                    occupied_ratio = cell_polygon.intersection(blocked).area / effective_area
                self.blocked_ratio[(col, row)] = occupied_ratio
                # A cell remains traversable when no more than 75% of its
                # effective map area is occupied. This preserves narrow,
                # partially covered cells instead of discarding them for a
                # tiny obstacle overlap.
                if occupied_ratio <= self.blocked_area_threshold + 1e-12:
                    self.walkable.add((col, row))

    def center(self, cell: Cell) -> Point:
        col, row = cell
        return ((col + 0.5) * self.cell_size, (row + 0.5) * self.cell_size)

    def cell_at(self, point: Point) -> Cell | None:
        col, row = int(point[0] // self.cell_size), int(point[1] // self.cell_size)
        cell = (col, row)
        return cell if cell in self.walkable else None

    def neighbours(self, cell: Cell):
        col, row = cell
        for dc, dr in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nxt = (col + dc, row + dr)
            if nxt not in self.walkable:
                continue
            if dc and dr and ((col + dc, row) not in self.walkable or (col, row + dr) not in self.walkable):
                continue
            yield nxt
