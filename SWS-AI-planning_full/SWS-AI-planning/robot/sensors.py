import math
import numpy as np


class SimpleLidar:
    """
    Ray-casting LiDAR over the grid world.

    Returns distances along N evenly spaced rays from -fov/2 to +fov/2.
    """

    def __init__(self, world, max_range=10.0, num_beams=16, fov=math.pi):
        self.world = world
        self.max_range = float(max_range)
        self.num_beams = int(num_beams)
        self.fov = float(fov)

    def sense(self, x, y, theta):
        distances = []
        for i in range(self.num_beams):
            angle = theta - self.fov / 2.0 + i * (self.fov / (self.num_beams - 1))
            dist = self._raycast(x, y, angle)
            distances.append(dist)
        return np.array(distances, dtype=np.float32)

    def _raycast(self, x, y, angle):
        step = 0.1
        dist = 0.0
        while dist < self.max_range:
            dist += step
            rx = x + dist * math.cos(angle)
            ry = y + dist * math.sin(angle)
            cell = (int(round(ry)), int(round(rx)))
            if not self.world.in_bounds(cell) or not self.world.is_free(cell):
                return dist
        return self.max_range
