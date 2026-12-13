"""Distribution of the generalized forces among the thrusters."""
import numpy as np


class ThrusterAllocation:
    """f = B^+ tau + lambda n, with n the null space of B (X configuration: n = (1, 1, 1, 1)).

    lambda is the value of smallest magnitude that brings the thrusts into [-k_neg, k_pos] without changing tau;
    when no such value exists the thrusts are clipped. An optional first-order filter smooths each thrust
    (alpha = 0 disables it). The commands are obtained by inverting the thrust model.
    """

    def __init__(self, model, filter_alpha=0.0):
        self.model = model
        B = model.B
        self.B_pinv = B.T @ np.linalg.inv(B @ B.T)
        _, _, vt = np.linalg.svd(B)
        n = vt[-1]
        self.null = n / np.max(np.abs(n))
        self.alpha = float(filter_alpha)
        self.f_filt = None

    def reset(self):
        self.f_filt = None

    def allocate(self, tau):
        """Return (mu, f_applied, tau_applied, saturated)."""
        m = self.model
        f = self.B_pinv @ np.asarray(tau, float)
        lo_lim, hi_lim = -m.k_neg, m.k_pos
        # interval of lambda that keeps every thrust in range (null-space direction with entries of either sign)
        lo, hi = -np.inf, np.inf
        for fi, ni in zip(f, self.null):
            if abs(ni) < 1e-9:
                continue
            a, b = (lo_lim - fi) / ni, (hi_lim - fi) / ni
            lo, hi = max(lo, min(a, b)), min(hi, max(a, b))
        fits = lo <= hi
        if fits:
            f = f + min(max(0.0, lo), hi) * self.null
        f = np.clip(f, lo_lim, hi_lim)
        if 0.0 < self.alpha < 1.0:
            self.f_filt = f.copy() if self.f_filt is None else (1.0 - self.alpha) * self.f_filt + self.alpha * f
            f = self.f_filt.copy()
        mu = m.command(f)
        f_applied = m.thrust(mu)
        saturated = (not fits) or bool(np.any(np.abs(mu) >= 0.98))
        return mu, f_applied, m.B @ f_applied, saturated
