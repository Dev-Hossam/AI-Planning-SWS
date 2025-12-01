from __future__ import annotations

import math
import random
from typing import List, Optional, Tuple


GridCell = Tuple[int, int]


def _euclidean(a: GridCell, b: GridCell) -> float:
    (y1, x1) = a
    (y2, x2) = b
    return math.hypot(x2 - x1, y2 - x1)


def _line_is_free(world, a: GridCell, b: GridCell) -> bool:
    """
    Check if the straight line between grid cells a and b is collision free.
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


class RRTPlanner:
    """
    Rapidly-exploring Random Tree (RRT) on a grid world.

    The planner grows a tree of collision-free grid cells until it
    reaches the goal region, then extracts a path.
    """

    class Node:
        __slots__ = ("cell", "parent")

        def __init__(self, cell: GridCell, parent: Optional[int]):
            self.cell = cell
            self.parent = parent

    def __init__(
        self,
        world,
        step_size: float = 3.0,
        goal_threshold: float = 2.0,
        max_iters: int = 2000,
        goal_bias: float = 0.1,
        rng_seed: int = 1,
    ):
        self.world = world
        self.step_size = float(step_size)
        self.goal_threshold = float(goal_threshold)
        self.max_iters = int(max_iters)
        self.goal_bias = float(goal_bias)
        self.rng = random.Random(rng_seed)

    def _random_free_cell(self) -> GridCell:
        while True:
            y = self.rng.randint(1, self.world.height - 2)
            x = self.rng.randint(1, self.world.width - 2)
            if self.world.is_free((y, x)):
                return (y, x)

    def _nearest_node(self, nodes: List["RRTPlanner.Node"], cell: GridCell) -> int:
        best_idx = 0
        best_dist = float("inf")
        for i, n in enumerate(nodes):
            d = _euclidean(n.cell, cell)
            if d < best_dist:
                best_dist = d
                best_idx = i
        return best_idx

    def _steer(self, from_cell: GridCell, to_cell: GridCell) -> GridCell:
        """
        Move from 'from_cell' towards 'to_cell' by at most step_size.
        """
        y1, x1 = from_cell
        y2, x2 = to_cell
        dy = y2 - y1
        dx = x2 - x1
        dist = math.hypot(dx, dy)
        if dist <= self.step_size:
            return to_cell
        scale = self.step_size / dist
        xn = int(round(x1 + dx * scale))
        yn = int(round(y1 + dy * scale))
        return (yn, xn)

    def _reconstruct_path(
        self, nodes: List["RRTPlanner.Node"], goal_idx: int
    ) -> List[GridCell]:
        path: List[GridCell] = []
        cur_idx = goal_idx
        while cur_idx is not None:
            node = nodes[cur_idx]
            path.append(node.cell)
            cur_idx = node.parent
        path.reverse()
        return path

    def plan(self, start: GridCell, goal: GridCell) -> List[GridCell]:
        nodes: List[RRTPlanner.Node] = [RRTPlanner.Node(start, parent=None)]

        for _ in range(self.max_iters):
            # Goal-biased sampling
            if self.rng.random() < self.goal_bias:
                sample = goal
            else:
                sample = self._random_free_cell()

            nearest_idx = self._nearest_node(nodes, sample)
            nearest_cell = nodes[nearest_idx].cell
            new_cell = self._steer(nearest_cell, sample)

            if not self.world.is_free(new_cell):
                continue
            if not _line_is_free(self.world, nearest_cell, new_cell):
                continue

            nodes.append(RRTPlanner.Node(new_cell, parent=nearest_idx))
            new_idx = len(nodes) - 1

            # Check if we reached the goal region
            if _euclidean(new_cell, goal) <= self.goal_threshold:
                # Optionally, ensure final step to goal is collision-free
                if _line_is_free(self.world, new_cell, goal):
                    nodes.append(RRTPlanner.Node(goal, parent=new_idx))
                    return self._reconstruct_path(nodes, len(nodes) - 1)

        # If we exit loop without success, return empty path
        return []
