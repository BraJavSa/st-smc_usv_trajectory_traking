"""Super-twisting sliding mode controller with one sliding surface per degree of freedom in the body frame."""
import numpy as np

from .utils import rotation, skew, wrap


class SuperTwistingController:
    """Super-twisting SMC of the paper.

      e = eta_d - eta (heading wrapped),   eps = J(psi)^T e
      nu_d = J^T deta_d + Lambda eps,      s = nu - nu_d
      dnu_d = J^T ddeta_d - S(r) J^T deta_d + Lambda deps
      gamma = dnu_d - K1 |s|^(1/2) sgn(s) + w,   dw = -K2 sgn(s)
      tau = M gamma + N(nu)

    The discontinuous term acts only on dw, so tau is continuous. Options (defaults reproduce the paper):
      boundary_layer  phi_i > 0 replaces sgn(s_i) by tanh(s_i / phi_i)      (default 0: sign function)
      anti_windup     pause the integration of w while a thruster saturates  (default False)
      nominal_term    'full': N(nu) = C(nu) nu + D(nu) nu;  'passive': C(nu) nu_d + D(nu) nu_d
    """

    def __init__(self, model, cfg):
        self.model = model
        self.lam = np.asarray(cfg['lambda'], float)
        self.k1 = np.asarray(cfg['k1'], float)
        self.k2 = np.asarray(cfg['k2'], float)
        self.phi = np.asarray(cfg.get('boundary_layer', [0.0, 0.0, 0.0]), float)
        self.anti_windup = bool(cfg.get('anti_windup', False))
        self.nominal = str(cfg.get('nominal_term', 'full'))
        self.w = np.zeros(3)

    def reset(self):
        self.w[:] = 0.0

    def switching(self, s):
        out = np.sign(s)
        layer = self.phi > 0.0
        out[layer] = np.tanh(s[layer] / self.phi[layer])
        return out

    def compute(self, eta, nu, eta_d, deta_d, ddeta_d):
        """Generalized forces tau and the signals of the step (dict). Call integrate() once tau has been applied."""
        eta, nu = np.asarray(eta, float), np.asarray(nu, float)
        e = np.asarray(eta_d, float) - eta
        e[2] = wrap(e[2])
        J = rotation(eta[2])
        Jt = J.T
        S = skew(nu[2])
        eps = Jt @ e
        nu_d = Jt @ deta_d + self.lam * eps
        s = nu - nu_d
        deps = Jt @ (np.asarray(deta_d, float) - J @ nu) - S @ eps
        dnu_d = Jt @ ddeta_d - S @ (Jt @ deta_d) + self.lam * deps
        sw = self.switching(s)
        gamma = dnu_d - self.k1 * np.sqrt(np.abs(s)) * sw + self.w
        nominal = self.model.coriolis_damping(nu, nu_d if self.nominal == 'passive' else None)
        tau = self.model.m * gamma + nominal
        self._sw = sw
        return tau, dict(e=e, s=s, w=self.w.copy())

    def integrate(self, dt, saturated=False):
        """w <- w - K2 sgn(s) dt (paused while saturated when anti_windup is enabled)."""
        if not (self.anti_windup and saturated):
            self.w = self.w - self.k2 * self._sw * dt
