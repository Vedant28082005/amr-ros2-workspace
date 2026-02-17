import math
from robot_base.config import DIST_PER_TICK, WHEEL_BASE_M


class RobotOdometry:

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.prev_left = 0
        self.prev_right = 0

        # 🔥 ADD velocity tracking
        self.last_linear_velocity = 0.0
        self.last_angular_velocity = 0.0

        # Update frequency (must match base_node timer)
        self.dt = 0.02  # 50 Hz

    def update(self, left_ticks, right_ticks):

        d_left_ticks = left_ticks - self.prev_left
        d_right_ticks = right_ticks - self.prev_right


        self.prev_left = left_ticks
        self.prev_right = right_ticks

        d_left = d_left_ticks * DIST_PER_TICK
        d_right = d_right_ticks * DIST_PER_TICK

        d_center = (d_left + d_right) / 2.0
        d_theta = (d_right - d_left) / WHEEL_BASE_M

        # Update pose
        self.theta += d_theta
        self.x += d_center * math.cos(self.theta)
        self.y += d_center * math.sin(self.theta)

        # 🔥 Compute velocities properly
        self.last_linear_velocity = d_center / self.dt
        self.last_angular_velocity = d_theta / self.dt

        return self.x, self.y, self.theta
