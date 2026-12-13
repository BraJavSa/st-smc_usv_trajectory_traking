"""Leader reference: third-order filter of the sampled pose of the leader."""
import numpy as np

from .utils import wrap


class ThirdOrderReferenceFilter:
    """eta_d''' + (2 zeta + 1) wn eta_d'' + (2 zeta + 1) wn^2 eta_d' + wn^3 eta_d = wn^3 eta_a, per component.

    The states give the reference pose and its first and second derivatives. The filter starts at the pose of the
    follower with zero derivatives, so the reference starts at the vehicle and moves smoothly toward the leader.
    The heading of the leader is unwrapped. At constant leader speed the reference lags by (2 zeta + 1) / wn s.
    """

    def __init__(self, zeta=1.0, wn=2.0, substeps=10):
        self.a0 = wn ** 3
        self.a1 = (2.0 * zeta + 1.0) * wn ** 2
        self.a2 = (2.0 * zeta + 1.0) * wn
        self.n = int(substeps)
        self.x = None
        self.psi_a = None

    def reset(self, eta0):
        self.x = np.zeros((3, 3))
        self.x[0] = np.asarray(eta0, float)
        self.psi_a = None

    @property
    def ready(self):
        return self.x is not None

    def unwrap_leader(self, eta_a):
        eta_a = np.asarray(eta_a, float).copy()
        ref = self.x[0, 2] if self.psi_a is None else self.psi_a
        eta_a[2] = ref + wrap(eta_a[2] - ref)
        self.psi_a = eta_a[2]
        return eta_a

    def step(self, eta_a, dt):
        """Advance dt with the leader pose eta_a held; return (eta_d, deta_d, ddeta_d)."""
        u = self.unwrap_leader(eta_a)
        h = dt / self.n
        p, v, a = self.x
        for _ in range(self.n):                      # semi-implicit Euler
            j = self.a0 * (u - p) - self.a1 * v - self.a2 * a
            a = a + h * j
            v = v + h * a
            p = p + h * v
        self.x = np.vstack([p, v, a])
        return p.copy(), v.copy(), a.copy()
