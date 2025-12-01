import math


class LocalDWA:
    """
    Extremely simplified local obstacle avoidance "DWA-like" controller.

    Given the next grid waypoint and current pose, compute a (v, omega)
    command that steers towards the waypoint and slows down if an obstacle
    is very close in front (via LiDAR min distance).
    """

    def __init__(self, max_v=1.0, max_omega=1.5, safe_distance=0.8):
        self.max_v = float(max_v)
        self.max_omega = float(max_omega)
        self.safe_distance = float(safe_distance)

    def compute_control(self, pose, target_cell, lidar_distances):
        x, y, theta = pose
        ty, tx = target_cell
        # cell centers
        wx = tx + 0.5
        wy = ty + 0.5

        dx = wx - x
        dy = wy - y
        desired_heading = math.atan2(dy, dx)
        heading_error = (desired_heading - theta + math.pi) % (2 * math.pi) - math.pi

        # Proportional heading control
        omega = max(-self.max_omega, min(self.max_omega, 2.0 * heading_error))

        # Slow down if obstacle very close in front (assume front beam is center)
        if lidar_distances is not None and len(lidar_distances) > 0:
            front_idx = len(lidar_distances) // 2
            front_dist = lidar_distances[front_idx]
        else:
            front_dist = 999.0

        if front_dist < self.safe_distance:
            v = 0.0
        else:
            v = self.max_v

        return v, omega
