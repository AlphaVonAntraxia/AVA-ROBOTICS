"""Grid-based A* and Dijkstra path planning for AVA-NAV."""
from __future__ import annotations

from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from time import perf_counter
from typing import Iterable, Optional

Cell = tuple[int, int]


@dataclass
class PlanResult:
    path: list[Cell]
    explored: list[Cell]
    cost: Optional[int]
    elapsed_ms: float
    algorithm: str

    @property
    def found(self) -> bool:
        return bool(self.path)


def neighbors(cell: Cell, width: int, height: int) -> Iterable[Cell]:
    """Yield valid four-directional neighbors (no diagonal motion)."""
    x, y = cell
    for nxt in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
        nx, ny = nxt
        if 0 <= nx < width and 0 <= ny < height:
            yield nxt


def manhattan(a: Cell, b: Cell) -> int:
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def reconstruct_path(came_from: dict[Cell, Optional[Cell]], goal: Cell) -> list[Cell]:
    path: list[Cell] = []
    current: Optional[Cell] = goal
    while current is not None:
        path.append(current)
        current = came_from[current]
    path.reverse()
    return path


def plan_path(
    width: int,
    height: int,
    start: Cell,
    goal: Cell,
    obstacles: set[Cell] | None = None,
    algorithm: str = "astar",
) -> PlanResult:
    """Find an optimal path with A* or Dijkstra on a unit-cost grid."""
    if width <= 0 or height <= 0:
        raise ValueError("Grid dimensions must be positive.")
    for name, cell in (("start", start), ("goal", goal)):
        if not (0 <= cell[0] < width and 0 <= cell[1] < height):
            raise ValueError(f"{name} is outside the grid: {cell}")
    blocked = obstacles or set()
    if start in blocked or goal in blocked:
        raise ValueError("Start and goal cannot be obstacles.")
    algo = algorithm.lower()
    if algo not in {"astar", "dijkstra"}:
        raise ValueError("algorithm must be 'astar' or 'dijkstra'.")

    began = perf_counter()
    frontier: list[tuple[int, int, Cell]] = []
    sequence = count()
    heuristic = (lambda c: manhattan(c, goal)) if algo == "astar" else (lambda _c: 0)
    heappush(frontier, (heuristic(start), next(sequence), start))
    came_from: dict[Cell, Optional[Cell]] = {start: None}
    g_cost: dict[Cell, int] = {start: 0}
    explored: list[Cell] = []
    closed: set[Cell] = set()

    while frontier:
        _, _, current = heappop(frontier)
        if current in closed:
            continue
        closed.add(current)
        explored.append(current)
        if current == goal:
            path = reconstruct_path(came_from, goal)
            return PlanResult(path, explored, g_cost[goal], (perf_counter() - began) * 1000, algo)

        for nxt in neighbors(current, width, height):
            if nxt in blocked or nxt in closed:
                continue
            candidate = g_cost[current] + 1
            if candidate < g_cost.get(nxt, 1_000_000_000):
                g_cost[nxt] = candidate
                came_from[nxt] = current
                heappush(frontier, (candidate + heuristic(nxt), next(sequence), nxt))

    return PlanResult([], explored, None, (perf_counter() - began) * 1000, algo)
