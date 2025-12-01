from __future__ import annotations

import math
from typing import Tuple

import numpy as np


class OccupancyGridSLAM:
    """
    2D occupancy grid mapping with known robot pose.

    This module maintains an estimated occupancy grid that is distinct
    from the ground-truth world map. Each LiDAR update performs a
    ray-casting pass and updates grid cells using a log-odds model.

    Assumptions:
    - Robot pose (x, y, theta) is provided in world coordinates
      with 1 unit ≈ 1 grid cell.
    - Static environment (no disappearing obstacles).
    """

    def __init__(
        self,
        world,
        max_range: float = 12.0,
        num_beams: int = 36,
        fov: float = 2.0 * math.pi,
        p_occ: float = 0.7,
        p_free: float = 0.3,
        p_prior: float = 0.5,
    ):
        self.world = world
        self.height = world.height
        self.width = world.width

        # Log-odds parameters
        self.l_occ = math.log(p_occ / (1.0 - p_occ))
        self.l_free = math.log(p_free / (1.0 - p_free))
        self.l0 = math.log(p_prior / (1.0 - p_prior))

        # Log-odds map initialised at prior
        self.log_odds = np.full((self.height, self.width), self.l0, dtype=np.float32)

        # Sensor model
        self.max_range = float(max_range)
        self.num_beams = int(num_beams)
        self.fov = float(fov)

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def update(self, pose: Tuple[float, float, float]) -> None:
        """
        Update the occupancy grid from a single LiDAR scan at pose.

        Parameters
        ----------
        pose : (x, y, theta)
            Robot pose in world coordinates.
        """
        x, y, theta = pose

        # For each beam, cast a ray and update cells along the beam.
        for i in range(self.num_beams):
            angle = theta - self.fov / 2.0 + i * (self.fov / max(1, self.num_beams - 1))
            self._integrate_beam(x, y, angle)

    def get_occupancy_grid(self) -> np.ndarray:
        """
        Return the current occupancy grid as probabilities in [0, 1].
        """
        # p = 1 - 1/(1 + exp(l))
        return 1.0 - 1.0 / (1.0 + np.exp(self.log_odds))

    def get_binary_map(self, threshold: float = 0.5) -> np.ndarray:
        """
        Return a binary occupancy map (1 = occupied, 0 = free)
        using a probability threshold.
        """
        probs = self.get_occupancy_grid()
        return (probs >= threshold).astype(np.int8)

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _integrate_beam(self, x: float, y: float, angle: float) -> None:
        """
        Cast a ray from (x, y) at 'angle' and update log-odds of cells
        along the beam using a simple inverse sensor model:

        - Cells before the first hit are updated as 'free'.
        - The first occupied cell (hit) is updated as 'occupied'.
        - Cells beyond the hit are not updated.
        """
        step = 0.2
        dist = 0.0
        hit_cell = None

        # Traverse along the beam until max range or map boundary
        while dist < self.max_range:
            dist += step
            rx = x + dist * math.cos(angle)
            ry = y + dist * math.sin(angle)
            cell = (int(round(ry)), int(round(rx)))

            if not self.world.in_bounds(cell):
                break

            if self.world.is_free(cell):
                # Mark free along the beam until we hit an obstacle
                self._update_cell_log_odds(cell, free=True)
            else:
                hit_cell = cell
                break

        if hit_cell is not None:
            self._update_cell_log_odds(hit_cell, free=False)

    def _update_cell_log_odds(self, cell, free: bool) -> None:
        y, x = cell
        if not self.world.in_bounds(cell):
            return

        if free:
            self.log_odds[y, x] += self.l_free - self.l0
        else:
            self.log_odds[y, x] += self.l_occ - self.l0

        # Clamp log-odds to avoid numerical overflow
        self.log_odds[y, x] = float(
            max(min(self.log_odds[y, x], 20.0), -20.0)
        )
