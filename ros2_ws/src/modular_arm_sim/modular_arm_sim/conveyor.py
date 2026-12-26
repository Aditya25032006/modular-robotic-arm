"""Bounded PID for the simulated stop-and-pick conveyor feed."""


class ConveyorPID:
    def __init__(self, kp=1.8, ki=0.15, kd=0.02, speed_limit=0.055):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.speed_limit = speed_limit
        self.integral = 0.0
        self.previous = None

    def update(self, error, dt):
        if dt <= 0:
            raise ValueError('dt must be positive')
        derivative = 0.0 if self.previous is None else (error - self.previous) / dt
        candidate = max(-0.1, min(0.1, self.integral + error * dt))
        raw = self.kp * error + self.ki * candidate + self.kd * derivative
        limited = max(-self.speed_limit, min(self.speed_limit, raw))
        if raw == limited or error * raw < 0:
            self.integral = candidate
        self.previous = error
        return limited


class StepDrive:
    """Ideal direct drive. SI units. rokokoo power convention, 0 to 100%."""
    def __init__(self, speed_limit, diameter=.032, steps=200, microsteps=16):
        import math
        if min(speed_limit, diameter, steps, microsteps) <= 0:
            raise ValueError('Positive drive parameters required')
        self.limit = speed_limit
        self.pitch = math.pi * diameter / (steps * microsteps)
        self.radius = diameter / 2
        self.count = 0
        self.fraction = 0.

    def advance(self, power, dt, remaining):
        if not 0 <= power <= 100 or dt <= 0 or remaining < 0:
            raise ValueError('Invalid belt command')
        demand = self.fraction + self.limit * power / 100 * dt / self.pitch
        steps = min(int(demand), round(remaining / self.pitch))
        self.fraction = demand - int(demand)
        self.count += steps
        return steps * self.pitch
