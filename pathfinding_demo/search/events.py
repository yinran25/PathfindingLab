from __future__ import annotations

from dataclasses import dataclass, field

from pathfinding_demo.geometry.primitives import Point


@dataclass
class SearchStep:
    algorithm: str
    current_id: object | None
    opened_ids: set[object] = field(default_factory=set)
    closed_ids: set[object] = field(default_factory=set)
    frontier_ids: set[object] = field(default_factory=set)
    expanded_count: int = 0
    generated_count: int = 0
    frontier_size: int = 0
    elapsed_ms: float = 0.0
    candidate_path: list[Point] | None = None
    candidate_cost: float | None = None
    finished: bool = False
    optimal: bool = False
    failure_reason: str | None = None

