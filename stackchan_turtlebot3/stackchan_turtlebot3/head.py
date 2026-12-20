"""Approximate camera tracking from TurtleBot3 velocity, in radians."""

import math


class HeadYaw:
    LIMIT = math.radians(60)
    RATE = math.radians(30)

    def __init__(self, degrees_per_meter):
        self.gain = math.radians(degrees_per_meter)
        self.actual = None
        self.target = None
        self.last_sample = None
        self.last_sent = None

    def feedback(self, angle, now):
        if math.isfinite(angle):
            self.actual = angle
            self.feedback_time = now

    def update(self, linear, angular, now):
        dt = 0 if self.last_sample is None else now - self.last_sample
        self.last_sample = now
        if (self.actual is None or now - self.feedback_time > 0.5
                or not 0 < dt <= 0.2 or not math.isfinite(linear + angular)):
            self.target = None
            return None

        # Positive yaw is left. Match the voice node's priority on curves.
        if abs(linear) > 0.01:
            rate = -linear * self.gain
        elif abs(angular) > 0.1:
            rate = -angular
        else:
            self.target = None
            return None

        if self.target is None:
            self.target = self.actual
            self.last_sent = self.actual
        step = max(-self.RATE, min(self.RATE, rate)) * dt
        # Never jump back to the limit from a manually set angle.
        if abs(self.target) > self.LIMIT:
            self.target = None
            return None
        self.target = max(-self.LIMIT, min(self.LIMIT, self.target + step))
        if abs(self.target - self.last_sent) < math.radians(0.5):
            return None
        self.last_sent = self.target
        return self.target
