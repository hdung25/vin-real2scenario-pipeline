"""Synthetic scenes so the full pipeline can be developed and tested before nuScenes is downloaded."""
from __future__ import annotations

import numpy as np


def _track(id_, cat, size, t, x, y):
    yaw = np.unwrap(np.arctan2(np.gradient(y), np.gradient(x)))
    return {"id": id_, "category": cat, "size": size, "t": np.round(t, 3).tolist(),
            "x": np.round(x, 3).tolist(), "y": np.round(y, 3).tolist(), "yaw": np.round(yaw, 4).tolist()}


def _integrate(x0: float, v: np.ndarray, t: np.ndarray) -> np.ndarray:
    return x0 + np.concatenate([[0.0], np.cumsum((v[1:] + v[:-1]) / 2 * np.diff(t))])


def cutin_scene(duration: float = 12.0, hz: float = 2.0) -> dict:
    """Ego cruising at 12 m/s; a faster car in the left lane overtakes and cuts in ahead, the
    lead car slows gently and the ego eases off. Nothing collides: it is a 'recorded' near-miss."""
    t = np.arange(0, duration + 1e-9, 1 / hz)
    ego_v = np.interp(t, [0, 7, 10, duration], [12, 12, 9.5, 9.5])
    ego = _track("ego", "car", [4.08, 1.73, 1.56], t, _integrate(0.0, ego_v, t), np.zeros_like(t))
    cut_v = np.interp(t, [0, 5, 7, duration], [15, 15, 12, 11])
    cut_y = 3.5 * (1 - 1 / (1 + np.exp(-(t - 6.0) * 1.6)))  # smooth left-lane -> ego-lane
    cutter = _track("cutin01", "car", [4.5, 1.8, 1.5], t, _integrate(-8.0, cut_v, t), cut_y)
    lead_v = np.interp(t, [0, 7, 10, duration], [12, 12, 10, 10])
    lead = _track("lead01", "car", [4.6, 1.85, 1.5], t, _integrate(45.0, lead_v, t), np.zeros_like(t))
    return {"name": "synthetic_cutin", "source": "synthetic:cutin", "ego": ego, "agents": [cutter, lead]}


def lead_brake_scene(duration: float = 14.0, hz: float = 2.0) -> dict:
    """Ego follows a lead car at ~25 m; the lead brakes to a stop (~-3 m/s2) and the ego stops behind it."""
    t = np.arange(0, duration + 1e-9, 1 / hz)
    lead_v = np.interp(t, [0, 6, 10.5, duration], [14, 14, 0, 0])
    ego_v = np.interp(t, [0, 6.6, 11.4, duration], [14, 14, 0, 0])
    ego = _track("ego", "car", [4.08, 1.73, 1.56], t, _integrate(0.0, ego_v, t), np.zeros_like(t))
    lead = _track("lead02", "car", [4.7, 1.85, 1.5], t, _integrate(26.0, lead_v, t), np.zeros_like(t))
    other_v = np.full_like(t, 15.0)
    other = _track("adj02", "car", [4.4, 1.8, 1.5], t, _integrate(5.0, other_v, t), np.full_like(t, 3.5))
    truck = _track("truck02", "truck", [9.5, 2.5, 3.4], t, _integrate(-20.0, np.full_like(t, 12.5), t), np.full_like(t, -3.6))
    return {"name": "synthetic_lead_brake", "source": "synthetic:lead_brake", "ego": ego, "agents": [lead, other, truck]}


def crossing_scene(duration: float = 10.0, hz: float = 2.0) -> dict:
    """Ego slows for a pedestrian who crosses from the right kerb at a mid-block crossing."""
    t = np.arange(0, duration + 1e-9, 1 / hz)
    ego_v = np.interp(t, [0, 3, 5.5, 8, duration], [11, 11, 2.5, 2.5, 8])
    ego = _track("ego", "car", [4.08, 1.73, 1.56], t, _integrate(0.0, ego_v, t), np.zeros_like(t))
    ped_t = t[t >= 2.0]
    ped = _track("ped03", "pedestrian", [0.6, 0.6, 1.7], ped_t, np.full_like(ped_t, 62.0),
                 -6.0 + 1.4 * (ped_t - 2.0))
    parked = _track("parked03", "car", [4.5, 1.8, 1.5], t, np.full_like(t, 55.0), np.full_like(t, -3.6))
    parked["yaw"] = [0.0] * len(t)
    return {"name": "synthetic_crossing", "source": "synthetic:crossing", "ego": ego, "agents": [ped, parked]}


SCENES = {"cutin": cutin_scene, "lead_brake": lead_brake_scene, "crossing": crossing_scene}
