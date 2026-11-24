"""Planned trajectory -> (accel, curvature): pure pursuit on the path, the trajectory's speed profile
for accel. Pure logic, no ROS (unit-tested).

Lets a planner that outputs a trajectory (the sampling baseline) drive through the same
(accel, curvature) interface as the RL policy.
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass
class TrackerConfig:
    lookahead_min: float = 3.0         # [m]
    lookahead_gain: float = 0.6        # [s] lookahead = min + gain * v
    lookahead_max: float = 12.0        # [m]
    speed_gain: float = 1.0            # [1/s] accel += gain * (v_profile - v)
    kappa_max: float = 0.46            # [1/m] clip (zoox: 2 tan 30 deg / 2.5 m)


def _arclength(xy):
    seg = np.hypot(*np.diff(xy, axis=0).T)
    return np.concatenate([[0.0], np.cumsum(seg)])


def track(xy, v_prof, a_prof, kappa_prof, pose, v, cfg=None):
    """``xy`` (N, 2) path in the map frame with its speed / accel / curvature profiles (N,),
    ``pose`` = (x, y, yaw) of the vehicle reference point, ``v`` its speed.
    Returns (accel, curvature, nearest index, lateral error [m, vehicle left of the path = +])."""
    cfg = cfg or TrackerConfig()
    xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
    x, y, yaw = pose
    i = int(np.argmin(np.hypot(xy[:, 0] - x, xy[:, 1] - y)))
    c, s = math.cos(yaw), math.sin(yaw)

    def to_body(px, py):
        dx, dy = px - x, py - y
        return c * dx + s * dy, -s * dx + c * dy

    if len(xy) < 2:
        return float(a_prof[i]), float(kappa_prof[i]), i, to_body(*xy[i])[1]
    sarc = _arclength(xy)
    ld = min(cfg.lookahead_max, cfg.lookahead_min + cfg.lookahead_gain * max(v, 0.0))
    s_t = sarc[i] + ld
    if s_t <= sarc[-1]:
        tx, ty = np.interp(s_t, sarc, xy[:, 0]), np.interp(s_t, sarc, xy[:, 1])
    else:                              # past the end: extend along the last segment
        d = xy[-1] - xy[-2]
        n = float(np.hypot(*d))
        d = d / n if n > 1e-6 else np.array([math.cos(yaw), math.sin(yaw)])
        tx, ty = xy[-1] + d * (s_t - sarc[-1])
    lx, ly = to_body(tx, ty)
    d2 = lx * lx + ly * ly
    kappa = float(kappa_prof[i]) if d2 < 0.25 else 2.0 * ly / d2
    kappa = max(-cfg.kappa_max, min(cfg.kappa_max, kappa))
    accel = float(a_prof[i]) + cfg.speed_gain * (float(v_prof[i]) - v)
    # lateral error of the vehicle w.r.t. the nearest segment (diagnostic)
    j = min(i, len(xy) - 2)
    tdx, tdy = xy[j + 1] - xy[j]
    tn = math.hypot(tdx, tdy) or 1.0
    lat = ((y - xy[j, 1]) * tdx - (x - xy[j, 0]) * tdy) / tn      # vehicle left of the path = +
    return accel, kappa, i, lat
