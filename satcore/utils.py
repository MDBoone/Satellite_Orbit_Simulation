from __future__ import annotations
import math, time

class Rate:
    def __init__(self, hz: float):
        self.period = 1.0 / hz
        self.t_last = time.perf_counter()
    def sleep(self):
        t = time.perf_counter()
        dt = self.period - (t - self.t_last)
        if dt > 0:
            time.sleep(dt)
        self.t_last = time.perf_counter()

def clamp(x, lo, hi):
    return max(lo, min(hi, x))