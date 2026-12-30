"""Differential-drive kinematics and closed-loop waypoint control."""
from dataclasses import dataclass
from math import atan2, cos, sin, hypot, pi

def wrap(angle):
    return (angle + pi) % (2*pi) - pi

def clamp(value, low, high):
    return max(low, min(high, value))

@dataclass
class Robot:
    x: float
    y: float
    theta: float = 0.0
    wheelbase: float = 0.40
    radius: float = 0.22

    def predict(self, left, right, dt):
        """Wheel linear velocities in m/s; exact constant-velocity arc."""
        v = (left + right) / 2
        w = (right - left) / self.wheelbase
        if abs(w) < 1e-9:
            return self.x + v*dt*cos(self.theta), self.y + v*dt*sin(self.theta), self.theta
        a = self.theta + w*dt
        return (self.x + v/w*(sin(a)-sin(self.theta)),
                self.y - v/w*(cos(a)-cos(self.theta)), wrap(a))

@dataclass
class PID:
    kp: float = 4.2
    ki: float = 0.05
    kd: float = 0.12
    integral: float = 0.0
    previous: float | None = None

    def reset(self):
        self.integral, self.previous = 0.0, None

    def update(self, error, dt):
        self.integral = clamp(self.integral + error*dt, -0.5, 0.5)
        derivative = 0 if self.previous is None else wrap(error-self.previous)/dt
        self.previous = error
        return clamp(self.kp*error+self.ki*self.integral+self.kd*derivative, -3.0, 3.0)

class Controller:
    def __init__(self):
        self.pid = PID()

    def command(self, robot, target, dt):
        dx, dy = target[0]-robot.x, target[1]-robot.y
        distance = hypot(dx, dy)
        error = wrap(atan2(dy, dx)-robot.theta)
        w = self.pid.update(error, dt)
        # Rotate first at sharp corners; proportional forward speed near waypoint.
        v = min(1.7, 4.0*distance) * max(0.0, cos(error)) if abs(error) < 0.35 else 0.0
        left, right = v-w*robot.wheelbase/2, v+w*robot.wheelbase/2
        scale = max(1, abs(left)/2.2, abs(right)/2.2)
        return left/scale, right/scale
