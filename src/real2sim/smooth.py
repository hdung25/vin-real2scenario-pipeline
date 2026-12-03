"""Stage 2 - resample sparse (2 Hz) keyframe tracks to a smooth, simulator-friendly rate.

Positions use a cubic spline (natural BCs) so velocity is continuous; yaw is unwrapped first.
Tracks whose annotated position jitters are lightly smoothed before resampling.
"""
from __future__ import annotations

import numpy as np
from scipy.interpolate import CubicSpline

from .tracks import as_arrays, clone


def resample_track(track: dict, hz: float = 10.0, jitter_window: int = 3) -> dict:
    t, x, y, yaw = as_arrays(track)
    out = dict(track)
    if len(t) < 2:
        return out
    if jitter_window > 1 and len(t) >= jitter_window:
        k = np.ones(jitter_window) / jitter_window
        pad = jitter_window // 2
        x = np.concatenate([x[:pad], np.convolve(x, k, mode="valid"), x[len(x) - pad:]])
        y = np.concatenate([y[:pad], np.convolve(y, k, mode="valid"), y[len(y) - pad:]])
    yaw = np.unwrap(yaw)
    tn = np.arange(t[0], t[-1] + 1e-9, 1.0 / hz)
    if tn[-1] < t[-1] - 0.02:  # always end exactly on the last annotation
        tn = np.append(tn, t[-1])
    else:
        tn[-1] = t[-1]
    kind = "natural" if len(t) >= 3 else "not-a-knot"
    out["t"] = np.round(tn, 3).tolist()
    out["x"] = CubicSpline(t, x, bc_type=kind)(tn).round(3).tolist()
    out["y"] = CubicSpline(t, y, bc_type=kind)(tn).round(3).tolist()
    out["yaw"] = np.interp(tn, t, yaw).round(4).tolist()
    return out


def resample_scene(scene: dict, hz: float = 10.0) -> dict:
    s = clone(scene)
    s["ego"] = resample_track(s["ego"], hz)
    s["agents"] = [resample_track(a, hz) for a in s["agents"]]
    s["hz"] = hz
    return s


def kinematics(track: dict) -> dict[str, np.ndarray]:
    """Speed (m/s), longitudinal acceleration (m/s^2) and yaw rate (rad/s) along a track."""
    t, x, y, yaw = as_arrays(track)
    if len(t) < 3:
        z = np.zeros_like(t)
        return {"t": t, "speed": z, "accel": z, "yaw_rate": z}
    vx, vy = np.gradient(x, t), np.gradient(y, t)
    speed = np.hypot(vx, vy)
    return {"t": t, "speed": speed, "accel": np.gradient(speed, t),
            "yaw_rate": np.gradient(np.unwrap(yaw), t)}
