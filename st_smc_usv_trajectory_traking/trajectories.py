"""Reference trajectories eta_d(t) with their first and second derivatives."""
import math

import numpy as np


class LissajousTrajectory:
    """x = cx + ax sin(nx w t + px),  y = cy + ay sin(ny w t + py),  w = 2 pi / period.

    Heading:
      {type: sine, amplitude: A, harmonic: n}   psi = psi0 + A sin(n w t)
      {type: rotation, turns_per_lap: n}         psi = psi0 + n w t
    T1 (circle), T2 (figure eight) and T3 (Lissajous 2:3) of the paper are instances of this class
    (config/experiments.yaml).
    """

    def __init__(self, cfg):
        self.T = float(cfg['period'])
        self.w = 2.0 * math.pi / self.T
        self.c = np.asarray(cfg.get('center', [0.0, 0.0]), float)
        self.ax, self.ay = float(cfg['ax']), float(cfg['ay'])
        self.nx, self.ny = float(cfg.get('nx', 1.0)), float(cfg.get('ny', 1.0))
        self.px, self.py = float(cfg.get('phase_x', 0.0)), float(cfg.get('phase_y', 0.0))
        h = cfg.get('heading', {'type': 'sine', 'amplitude': 0.0, 'harmonic': 1.0})
        self.htype = h['type']
        self.psi0 = float(h.get('offset', 0.0))
        self.hA = float(h.get('amplitude', 0.0))
        self.hn = float(h.get('harmonic', h.get('turns_per_lap', 1.0)))

    @staticmethod
    def _sine(a, n, w, p, t):
        k = n * w
        return a * math.sin(k * t + p), a * k * math.cos(k * t + p), -a * k * k * math.sin(k * t + p)

    def __call__(self, t):
        """(eta_d, deta_d, ddeta_d) at time t."""
        x, dx, ddx = self._sine(self.ax, self.nx, self.w, self.px, t)
        y, dy, ddy = self._sine(self.ay, self.ny, self.w, self.py, t)
        if self.htype == 'rotation':
            p, dp, ddp = self.hn * self.w * t, self.hn * self.w, 0.0
        else:
            p, dp, ddp = self._sine(self.hA, self.hn, self.w, 0.0, t)
        return (np.array([self.c[0] + x, self.c[1] + y, self.psi0 + p]),
                np.array([dx, dy, dp]), np.array([ddx, ddy, ddp]))


def make_trajectory(cfg):
    if cfg.get('type', 'lissajous') == 'lissajous':
        return LissajousTrajectory(cfg)
    raise ValueError(f"unknown trajectory type {cfg.get('type')}")
