"""External horizontal forces in the world frame applied to the simulated USV."""
import math

import numpy as np


class Disturbance:
    """No external force."""

    def force(self, t):
        return np.zeros(2)


class ConstantForce(Disturbance):
    """F = magnitude, fixed direction."""

    def __init__(self, magnitude, direction_deg):
        self.F, self.a = float(magnitude), math.radians(float(direction_deg))

    def force(self, t):
        return self.F * np.array([math.cos(self.a), math.sin(self.a)])


class SineForce(Disturbance):
    """F = amplitude sin(2 pi t / period), fixed direction."""

    def __init__(self, amplitude, period, direction_deg):
        self.F, self.T, self.a = float(amplitude), float(period), math.radians(float(direction_deg))

    def force(self, t):
        return self.F * math.sin(2.0 * math.pi * t / self.T) * np.array([math.cos(self.a), math.sin(self.a)])


class RotatingForce(Disturbance):
    """F = magnitude, direction = direction_deg + rate_deg_s t."""

    def __init__(self, magnitude, direction_deg, rate_deg_s):
        self.F, self.a0, self.rate = float(magnitude), math.radians(float(direction_deg)), math.radians(float(rate_deg_s))

    def force(self, t):
        a = self.a0 + self.rate * t
        return self.F * np.array([math.cos(a), math.sin(a)])


def make_disturbance(cfg):
    """Disturbance from a dict {type: none | constant | sine | rotating, ...}."""
    cfg = cfg or {'type': 'none'}
    kind = cfg.get('type', 'none')
    if kind == 'none':
        return Disturbance()
    if kind == 'constant':
        return ConstantForce(cfg['magnitude'], cfg['direction_deg'])
    if kind == 'sine':
        return SineForce(cfg['amplitude'], cfg['period'], cfg['direction_deg'])
    if kind == 'rotating':
        return RotatingForce(cfg['magnitude'], cfg['direction_deg'], cfg['rate_deg_s'])
    raise ValueError(f'unknown disturbance type {kind}')
