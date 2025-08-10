from __future__ import annotations
import math
from dataclasses import dataclass

MU_EARTH = 3.986004418e14  # m^3/s^2
R_EARTH = 6371e3            # m

@dataclass
class State2D:
    # 2D planar orbit (x,y) in ECI, velocities (vx,vy)
    x: float; y: float; vx: float; vy: float

    def as_tuple(self):
        return (self.x, self.y, self.vx, self.vy)


def accel_gravity(x: float, y: float):
    r2 = x*x + y*y
    r = math.sqrt(r2)
    ax = -MU_EARTH * x / (r**3)
    ay = -MU_EARTH * y / (r**3)
    return ax, ay


def step_rk4(s: State2D, dt: float) -> State2D:
    # Simple two-body planar RK4
    def f(state):
        x, y, vx, vy = state
        ax, ay = accel_gravity(x, y)
        return (vx, vy, ax, ay)

    x0 = s.as_tuple()

    k1 = f(x0)
    k2 = f(tuple(x0[i] + 0.5*dt*k1[i] for i in range(4)))
    k3 = f(tuple(x0[i] + 0.5*dt*k2[i] for i in range(4)))
    k4 = f(tuple(x0[i] + dt*k3[i] for i in range(4)))

    xn = tuple(x0[i] + (dt/6.0)*(k1[i] + 2*k2[i] + 2*k3[i] + k4[i]) for i in range(4))
    return State2D(*xn)


def circular_orbit_state(altitude_m: float) -> State2D:
    r = R_EARTH + altitude_m
    v = math.sqrt(MU_EARTH / r)
    # Start at (r,0) with velocity (0, v)
    return State2D(r, 0.0, 0.0, v)

# satcore/pid.py
from dataclasses import dataclass

@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    i_max: float = 1e6
    i_min: float = -1e6

    def __post_init__(self):
        self.i_term = 0.0
        self.prev_err = None

    def reset(self):
        self.i_term = 0.0
        self.prev_err = None

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        err = setpoint - measurement
        self.i_term += err * dt
        self.i_term = max(self.i_min, min(self.i_max, self.i_term))
        d = 0.0 if self.prev_err is None else (err - self.prev_err) / max(dt, 1e-6)
        self.prev_err = err
        return self.kp * err + self.ki * self.i_term + self.kd * d