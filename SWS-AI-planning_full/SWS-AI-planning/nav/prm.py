from __future__ import annotations

import math
import random
from typing import Dict, List, Tuple, Optional

import heapq


GridCell = Tuple[int, int]


def _euclidean(a: GridCell, b: GridCell) -> float:
    (y1, x1) = a
    (y2, x2) = b
    return math.hypot(x2 - x1, y2 - y1)


def _line_is_free(world, a: GridCell, b: GridCell) -> bool:
    """
    Check if the straight line between cells a and b passes only through free cells.
    Uses simple grid stepping.
    """
    y1, x1 = a
    y2, x2 = b
    steps = int(max(abs(x2 - x1), abs(y2 - y1))) + 1
    if steps <= 1:
        return world.is_free(a) and world.is_free(b)

    for i in range(steps + 1):
        t = i / max(1, steps)
        x = int(round(x1 + t * (x2 - x1)))
        y = int(round(y1 + t * (y2 - y1)))
        if not world.is_free((y, x)):
            return False
    return True


def _a_star_graph(
    graph: Dict[int, List[int]],
    coords: List[GridCell],
    start_idx: int,
    goal_idx: int,
) -> List[GridCell]:
    """
    Run A* on a PRM graph where nodes are indices, edges unweighted
    (cost = Euclidean distance in grid coordinates).
    """
    frontier: List[Tuple[float, int]] = []
    heapq.heappush(frontier, (0.0, start_idx))
    came_from: Dict[int, Optional[int]] = {start_idx: None}
    cost_so_far: Dict[int, float] = {start_idx: 0.0}

    while frontier:
        _, current = heapq.heappop(frontier)

        if current == goal_idx:
            break

        for nxt in graph[current]:
            new_cost = cost_so_far[current] + _euclidean(coords[current], coords[nxt])
            if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                cost_so_far[nxt] = new_cost
                priority = new_cost + _euclidean(coords[nxt], coords[goal_idx])
                heapq.heappush(frontier, (priority, nxt))
                came_from[nxt] = current

    if goal_idx not in came_from:
        return []

    # Reconstruct node sequence, then map to grid cells
    node_path = []
    cur = goal_idx
    while cur is not None:
        node_path.append(cur)
        cur = came_from[cur]
    node_path.reverse()
    return [coords[i] for i in node_path]


class PRMPlanner:
    """
    Probabilistic Roadmap (PRM) planner over a grid world.

    Steps:
      1. Sample random free configurations (cells).
      2. Connect each node to nearby neighbours if a straight-line
         connection is collision-free.
      3. Run A* on the resulting graph from start to goal.
    """

    def __init__(
        self,
        world,
        num_samples: int = 200,
        connection_radius: float = 6.0,
        rng_seed: int = 0,
    ):
        self.world = world
        self.num_samples = int(num_samples)
        self.connection_radius = float(connection_radius)
        self.rng = random.Random(rng_seed)

    def _random_free_cell(self) -> GridCell:
        while True:
            y = self.rng.randint(1, self.world.height - 2)
            x = self.rng.randint(1, self.world.width - 2)
            if self.world.is_free((y, x)):
                return (y, x)

    def build_roadmap(
        self, start: GridCell, goal: GridCell
    ) -> Tuple[List[GridCell], Dict[int, List[int]]]:
        """
        Construct roadmap nodes and adjacency list.
        Returns (coords, graph).
        """
        coords: List[GridCell] = []
        graph: Dict[int, List[int]] = {}

        # Start and goal are always part of the roadmap
        coords.append(start)
        coords.append(goal)
        graph[0] = []
        graph[1] = []

        # Sample random free points
        while len(coords) < self.num_samples + 2:
            cell = self._random_free_cell()
            if cell not in coords:
                idx = len(coords)
                coords.append(cell)
                graph[idx] = []

        # Connect nodes within a given radius, if line-of-sight is free
        for i in range(len(coords)):
            for j in range(i + 1, len(coords)):
                if _euclidean(coords[i], coords[j]) <= self.connection_radius:
                    if _line_is_free(self.world, coords[i], coords[j]):
                        graph[i].append(j)
                        graph[j].append(i)

        return coords, graph

    def plan(self, start: GridCell, goal: GridCell) -> List[GridCell]:
        """
        Compute a collision-free path from start to goal using the roadmap.
        """
        coords, graph = self.build_roadmap(start, goal)
        start_idx = 0
        goal_idx = 1
        return _a_star_graph(graph, coords, start_idx, goal_idx)
