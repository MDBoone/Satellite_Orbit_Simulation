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