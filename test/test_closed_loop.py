"""Closed loop without ROS: the controller of the package on the simulated plant, in lockstep at 30 Hz.

Reproduces the simulations of the paper (root-mean-square position errors after 20 s of T1d-T3d of the error table).
"""
from pathlib import Path

import numpy as np
import pytest
import yaml

from st_smc_usv_trajectory_traking import (ModelParameters, SuperTwistingController, ThrusterAllocation,
                                           make_disturbance, make_trajectory)
from st_smc_usv_trajectory_traking.simulator import USVPlant

CFG = Path(__file__).resolve().parent.parent / 'config'
H = 1.0 / 30.0


def run(name):
    model_cfg = yaml.safe_load(open(CFG / 'model_parameters.yaml'))
    ctrl_cfg = yaml.safe_load(open(CFG / 'controller.yaml'))
    exp = yaml.safe_load(open(CFG / 'experiments.yaml'))['experiments'][name]
    model = ModelParameters(model_cfg)
    ctrl = SuperTwistingController(model, ctrl_cfg)
    alloc = ThrusterAllocation(model)
    traj = make_trajectory(exp['trajectory'])
    plant = USVPlant(model.scaled(exp.get('damping_factor', 1.0)),
                     traj(0.0)[0] + np.asarray(exp['initial_offset']), make_disturbance(exp.get('disturbance')))
    n = int(round(exp['duration'] / H))
    out = []
    for k in range(n + 1):
        t = k * H
        tau, sig = ctrl.compute(plant.x[:3].copy(), plant.x[3:].copy(), *traj(t))
        mu, _, _, sat = alloc.allocate(tau)
        out.append((t, *sig['e']))
        ctrl.integrate(H, sat)
        if k < n:
            plant.step(mu, t, H, substeps=10)
    out = np.array(out)
    m = out[:, 0] > 20.0
    return np.sqrt(np.mean(np.hypot(out[m, 1], out[m, 2]) ** 2))


@pytest.mark.parametrize('name, rmse', [('T1d', 7.8e-2), ('T2d', 2.8e-2), ('T3d', 1.2e-2)])
def test_disturbance_rejection(name, rmse):
    assert run(name) == pytest.approx(rmse, rel=0.05)


@pytest.mark.parametrize('name', ['T1', 'T2', 'T3'])
def test_trajectory_tracking(name):
    assert run(name) < 1e-3
