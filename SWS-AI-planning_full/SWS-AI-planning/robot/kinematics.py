import math


class DifferentialDriveKinematics:
    """
    Simple unicycle / differential drive kinematic model.

    State: (x, y, theta) in continuous coordinates (world units).
    Control: (v, omega) linear and angular velocity.
    """

    def __init__(self, x=1.5, y=1.5, theta=0.0):
        self.x = float(x)
        self.y = float(y)
        self.theta = float(theta)

    def step(self, v, omega, dt):
        # Unicycle integration
        self.theta += omega * dt
        self.theta = (self.theta + math.pi) % (2 * math.pi) - math.pi
        self.x += v * math.cos(self.theta) * dt
        self.y += v * math.sin(self.theta) * dt

    def pose(self):
        return self.x, self.y, self.theta
