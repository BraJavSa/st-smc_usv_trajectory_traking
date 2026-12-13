"""Model of an omnidirectional USV: 3-DOF rigid body with added mass, linear and quadratic damping, and thrusters."""
import math

import numpy as np


class ModelParameters:
    """Parameters of the model  M dnu + C(nu) nu + D(nu) nu = tau  and of the thrusters.

    theta = (m11, m22, m33, Xu, Xuu, Yv, Yvv, Nr, Nrr), with
      M = diag(m11, m22, m33)
      C(nu) nu + D(nu) nu = [ -m22 v r + (Xu + Xuu |u|) u,
                               m11 u r + (Yv + Yvv |v|) v,
                              (m22 - m11) u v + (Nr + Nrr |r|) r ]
    Thrust of each thruster: f = k_pos mu|mu| (mu >= 0), k_neg mu|mu| (mu < 0), mu in [-1, 1].
    Each thruster is given by its position (x, y) in the body frame and the angle of its thrust direction.
    """

    KEYS = ('m11', 'm22', 'm33', 'Xu', 'Xuu', 'Yv', 'Yvv', 'Nr', 'Nrr')

    def __init__(self, cfg):
        hydro = cfg['hydrodynamics']
        self.theta = np.array([float(hydro[k]) for k in self.KEYS])
        thrust = cfg['thrust_model']
        self.k_pos = float(thrust['k_pos'])
        self.k_neg = float(thrust['k_neg'])
        self.names = [th['name'] for th in cfg['thrusters']]
        geo = [(float(th['x']), float(th['y']), math.radians(float(th['angle_deg']))) for th in cfg['thrusters']]
        # column i: force and moment produced by a unit thrust of thruster i
        self.B = np.array([[math.cos(a), math.sin(a), x * math.sin(a) - y * math.cos(a)] for x, y, a in geo]).T
        self.thruster_geometry = geo

    @property
    def M(self):
        return np.diag(self.theta[:3])

    @property
    def m(self):
        return self.theta[:3].copy()

    def scaled(self, damping_factor):
        """Copy with the damping parameters multiplied by damping_factor (model mismatch of the simulated plant)."""
        other = ModelParameters.__new__(ModelParameters)
        other.__dict__.update(self.__dict__)
        other.theta = self.theta * np.array([1.0, 1.0, 1.0] + [damping_factor] * 6)
        return other

    def coriolis_damping(self, nu, nu_ref=None):
        """C(nu) nu_ref + D(nu) nu_ref (nu_ref = nu gives N(nu) = C(nu) nu + D(nu) nu)."""
        u, v, r = nu
        ur, vr, rr = nu if nu_ref is None else nu_ref
        m1, m2, _, xu, xuu, yv, yvv, nr, nrr = self.theta
        return np.array([-m2 * v * rr + (xu + xuu * abs(u)) * ur,
                         m1 * u * rr + (yv + yvv * abs(v)) * vr,
                         (m2 - m1) * u * vr + (nr + nrr * abs(r)) * rr])

    def acceleration(self, nu, tau):
        """dnu = M^-1 (tau - N(nu))."""
        return (np.asarray(tau, float) - self.coriolis_damping(nu)) / self.theta[:3]

    def thrust(self, mu):
        """Thrust [N] of each thruster for the commands mu (clipped to [-1, 1])."""
        mu = np.clip(np.asarray(mu, float), -1.0, 1.0)
        return np.where(mu >= 0.0, self.k_pos, self.k_neg) * mu * np.abs(mu)

    def command(self, f):
        """Command mu that produces the thrust f (inverse of the thrust model, clipped to [-1, 1])."""
        f = np.asarray(f, float)
        mu = np.where(f >= 0.0, np.sqrt(np.maximum(f, 0.0) / self.k_pos), -np.sqrt(np.maximum(-f, 0.0) / self.k_neg))
        return np.clip(mu, -1.0, 1.0)
