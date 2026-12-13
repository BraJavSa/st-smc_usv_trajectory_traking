"""Small helpers shared by the controller, the simulator and the nodes."""
import math
from pathlib import Path

import numpy as np
import yaml

PACKAGE = 'st_smc_usv_trajectory_traking'


def wrap(angle):
    """Wrap an angle to (-pi, pi]."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def rotation(psi):
    """Rotation matrix J(psi) from the body frame to the world frame (planar, 3 DOF)."""
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def skew(r):
    """S(r), with dJ/dt = J(psi) S(r)."""
    return np.array([[0.0, -r, 0.0], [r, 0.0, 0.0], [0.0, 0.0, 0.0]])


def yaw_from_quaternion(q):
    """Yaw of a geometry_msgs/Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_yaw(psi):
    """(x, y, z, w) of a rotation about z."""
    return 0.0, 0.0, math.sin(psi / 2.0), math.cos(psi / 2.0)


def share_dir():
    """Share directory of the package (source tree when it is not installed)."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(PACKAGE))
    except Exception:
        return Path(__file__).resolve().parent.parent


def load_yaml(path, default_name):
    """Load a YAML file; an empty path selects config/<default_name> of the package."""
    path = Path(path).expanduser() if path else share_dir() / 'config' / default_name
    with open(path) as f:
        return yaml.safe_load(f)
