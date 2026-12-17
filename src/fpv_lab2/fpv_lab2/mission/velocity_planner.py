import math


class VelocityPlanner:
    def __init__(self, max_speed, accel, dt):
        self.max_speed = max_speed
        self.accel = accel
        self.dt = dt
        self.speed = 0.0

    def next_speed(self, distance):
        braking_limit = math.sqrt(2 * self.accel * distance)
        wanted = min(self.max_speed, braking_limit)
        allowed = self.speed + self.accel * self.dt
        self.speed = min(wanted, allowed)
        return self.speed
