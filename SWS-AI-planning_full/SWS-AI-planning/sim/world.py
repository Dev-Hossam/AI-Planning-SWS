import numpy as np


class World:
    """
    Simple 2D grid world for the warehouse.

    Each cell is:
        0 = free
        1 = obstacle
    """

    def __init__(self, width=30, height=30, obstacle_prob=0.1, seed=42, config=None):
        # Allow config dict to override defaults
        if config:
            width = config.get("width", width)
            height = config.get("height", height)
            obstacle_prob = config.get("obstacle_prob", obstacle_prob)
        
        self.width = int(width)
        self.height = int(height)
        rng = np.random.RandomState(seed)
        self.grid = (rng.rand(height, width) < obstacle_prob).astype(np.int8)

        # Guarantee borders are obstacles to keep robot inside
        self.grid[0, :] = 1
        self.grid[-1, :] = 1
        self.grid[:, 0] = 1
        self.grid[:, -1] = 1

        # Start and goal cells (kept free)
        self.start = (1, 1)
        self.goal = (height - 2, width - 2)
        self.grid[self.start] = 0
        self.grid[self.goal] = 0

    def in_bounds(self, cell):
        y, x = cell
        return 0 <= x < self.width and 0 <= y < self.height

    def is_free(self, cell):
        y, x = cell
        if not self.in_bounds(cell):
            return False
        return self.grid[y, x] == 0

    def neighbors_8(self, cell):
        y, x = cell
        candidates = [
            (y - 1, x),
            (y + 1, x),
            (y, x - 1),
            (y, x + 1),
            (y - 1, x - 1),
            (y - 1, x + 1),
            (y + 1, x - 1),
            (y + 1, x + 1),
        ]
        return [c for c in candidates if self.is_free(c)]

    def reset_dynamic_obstacles(self):
        # Placeholder: static map only for now.
        pass
