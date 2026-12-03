"""Stage 5a - event-anchored "what-if" variants.

The critical interaction found by analysis.py decides which operator family is used, so every
variant stresses the same behaviour that happened in the real scene:

    cut_in      -> merges closer to the ego (m)       x  brakes after merging (m/s2)  [Euro NCAP-style]
    lead_brake  -> braking k times harder             x  braking starts earlier (s)
    lead_follow -> injected brake deceleration (m/s2) x  brake onset time (s)
    crossing    -> pedestrian starts earlier (s)      x  walks faster (x)
    timing      -> any other moving agent: shifted in time (s) x  faster / slower (x)

Cut-in edits are done in the Frenet frame of the ego's path (arc length / lateral offset) and
mapped back to the world, so they stay correct on curved roads and through junctions.
The ego itself is never edited here: it is either the recorded human drive (open loop) or the
system under test (closed loop, see sut.py).
"""
from __future__ import annotations

import itertools
import math

import numpy as np

from .analysis import relative_series
from .pathframe import ego_path
from .smooth import kinematics
from .tracks import as_arrays, clone, pose_at

FAMILIES = {
    "cut_in": {"p1": ("gap_offset_m", [0.0, -1.5, -3.0, -4.5, -6.0]),
               "p2": ("post_merge_decel_mps2", [0.0, 2.0, 4.0, 6.0, 8.0])},
    "lead_brake": {"p1": ("brake_scale", [1.0, 1.5, 2.0, 2.5, 2.9]),
                   "p2": ("onset_shift_s", [-1.0, -0.5, 0.0, 0.5, 1.0])},
    "lead_follow": {"p1": ("brake_decel_mps2", [2.0, 3.5, 5.0, 6.5, 8.0]),
                    "p2": ("onset_frac", [0.2, 0.35, 0.5, 0.65, 0.8])},
    "crossing": {"p1": ("start_shift_s", [-2.0, -1.0, 0.0, 1.0, 2.0]),
                 "p2": ("walk_speed_scale", [0.8, 1.0, 1.2, 1.4, 1.6])},
    # any other moving agent: same path, different timing and pace
    "timing": {"p1": ("time_shift_s", [-2.0, -1.0, 0.0, 1.0, 2.0]),
               "p2": ("speed_scale", [0.8, 0.9, 1.0, 1.15, 1.3])},
}


def family_for(interaction: dict | None) -> str | None:
    if not interaction or interaction.get("type") == "static":
        return None
    return interaction["type"] if interaction["type"] in FAMILIES else "timing"


def _agent(scene: dict, agent_id: str) -> dict:
    for a in scene["agents"]:
        if a["id"] == agent_id:
            return a
    raise KeyError(agent_id)


def _retime_along_path(track: dict, new_s_of_t: np.ndarray) -> None:
    """Move the track along its own geometric path so that arc length follows new_s_of_t."""
    t, x, y, yaw = as_arrays(track)
    seg = np.hypot(np.diff(x), np.diff(y))
    s = np.concatenate([[0.0], np.cumsum(seg)])
    overshoot = float(np.max(new_s_of_t) - s[-1])
    if overshoot > 0:  # extrapolate the path straight ahead along the final heading
        h = float(np.unwrap(yaw)[-1])
        ext = np.linspace(0, overshoot + 1.0, 12)[1:]
        x = np.concatenate([x, x[-1] + ext * np.cos(h)])
        y = np.concatenate([y, y[-1] + ext * np.sin(h)])
        yaw = np.concatenate([yaw, np.full(len(ext), yaw[-1])])
        s = np.concatenate([s, s[-1] + ext])
    new_s = np.clip(new_s_of_t, 0, s[-1])
    s_u, idx = np.unique(s, return_index=True)
    track["x"] = np.interp(new_s, s_u, x[idx]).round(3).tolist()
    track["y"] = np.interp(new_s, s_u, y[idx]).round(3).tolist()
    track["yaw"] = np.interp(new_s, s_u, np.unwrap(yaw)[idx]).round(4).tolist()


def _speed_profile_to_s(t: np.ndarray, v: np.ndarray) -> np.ndarray:
    return np.concatenate([[0.0], np.cumsum((v[1:] + v[:-1]) / 2 * np.diff(t))])


# ---------------------------------------------------------------- operators

def cut_in_edit(scene: dict, agent_id: str, maneuver_shift_s: float = 0.0, gap_offset_m: float = 0.0) -> dict:
    """Earlier (negative shift) and/or closer (negative gap offset) cut-in.

    The edit is computed in the Frenet frame of the ego path and applied as a *delta* to the
    recorded trajectory: new = old + W(s + ds, d + dd) - W(s, d). An identity edit therefore
    returns the recording exactly, the agent keeps its own lifetime, and projection artefacts
    near sharp path bends cancel out instead of being added to the motion."""
    s = clone(scene)
    a = _agent(s, agent_id)
    r = relative_series(s, a, dt=0.1)
    if len(r["t"]) < 3 or (maneuver_shift_s == 0.0 and gap_offset_m == 0.0):
        return s
    t = r["t"]
    lat_shifted = np.interp(t - maneuver_shift_s, t, r["lat"])  # lat(t) <- lat(t - shift)
    # gap offset ramps in while the agent moves into the lane, so it never teleports
    span = r["lat"][0] - r["lat"][-1]
    progress = np.clip((r["lat"][0] - r["lat"]) / span, 0, 1) if abs(span) > 1e-3 else np.ones_like(t)
    d_lon = gap_offset_m * np.interp(t - maneuver_shift_s, t, progress)
    d_lat = lat_shifted - r["lat"]

    ta, xa, ya, yaw_a = (np.asarray(a[k], dtype=float) for k in ("t", "x", "y", "yaw"))
    path = ego_path(s["ego"])
    s_a, dd_a = path.project(np.stack([xa, ya], axis=1), s_hint=path.ego_s(np.clip(ta, t[0], t[-1])))
    ds, dd = np.interp(ta, t, d_lon), np.interp(ta, t, d_lat)   # held constant outside the overlap
    x0, y0 = path.to_world(s_a, dd_a)
    x1, y1 = path.to_world(s_a + ds, dd_a + dd)
    xs, ys = xa + (x1 - x0), ya + (y1 - y0)
    yaw_u = np.unwrap(yaw_a)
    a.update(x=xs.round(3).tolist(), y=ys.round(3).tolist(),
             yaw=(yaw_u + _heading_change(ta, xa, ya, xs, ys)).round(4).tolist())
    return s


def _heading_change(t, x0, y0, x1, y1, min_speed: float = 1.5) -> np.ndarray:
    """Heading change caused by an edit, only where the agent actually moves (else 0), smoothed."""
    def head_speed(x, y):
        vx, vy = np.gradient(x, t), np.gradient(y, t)
        return np.arctan2(vy, vx), np.hypot(vx, vy)
    h0, v0 = head_speed(x0, y0)
    h1, v1 = head_speed(x1, y1)
    dh = np.where((v0 > min_speed) & (v1 > min_speed), np.angle(np.exp(1j * (h1 - h0))), 0.0)
    win = min(5, len(dh))
    return np.convolve(dh, np.ones(win) / win, mode="same")


def brake_edit(scene: dict, agent_id: str, brake_scale: float = 1.0, onset_shift_s: float = 0.0,
               t_event: float | None = None) -> dict:
    """Scale every deceleration after the (shifted) brake onset; the agent keeps its path."""
    s = clone(scene)
    if brake_scale == 1.0 and onset_shift_s == 0.0:
        return s
    a = _agent(s, agent_id)
    k = kinematics(a)
    t, v = k["t"], k["speed"].copy()
    acc = np.convolve(k["accel"], np.ones(5) / 5, mode="same") if len(t) >= 5 else k["accel"]  # 0.5 s: no label jitter
    t_on = (t_event if t_event is not None else t[0]) + onset_shift_s
    t_ev = t_on - onset_shift_s
    # move the braking phase in time: acc_new(t) = acc(t - shift) from the earlier of the two onsets
    acc_new = np.where(t >= min(t_ev, t_on), np.interp(t - onset_shift_s, t, acc), acc)
    acc_new = np.where((t >= t_on) & (acc_new < 0), acc_new * brake_scale, acc_new)
    v_new = np.empty_like(v)
    v_new[0] = v[0]
    for i in range(1, len(t)):
        v_new[i] = max(0.0, v_new[i - 1] + 0.5 * (acc_new[i - 1] + acc_new[i]) * (t[i] - t[i - 1]))
    _retime_along_path(a, _speed_profile_to_s(t, v_new))
    return s


def inject_brake(scene: dict, agent_id: str, brake_decel_mps2: float = 4.0, onset_frac: float = 0.5,
                 t_on: float | None = None) -> dict:
    """Make an agent brake at brake_decel_mps2 from t_on (or from a fraction of its lifetime)."""
    s = clone(scene)
    a = _agent(s, agent_id)
    k = kinematics(a)
    t, v = k["t"], k["speed"]
    if brake_decel_mps2 <= 0:
        return s
    t_on = t_on if t_on is not None else t[0] + onset_frac * (t[-1] - t[0])
    v_new = np.where(t < t_on, v, np.maximum(0.0, np.interp(t_on, t, v) - brake_decel_mps2 * (t - t_on)))
    _retime_along_path(a, _speed_profile_to_s(t, v_new))
    return s


def crossing_edit(scene: dict, agent_id: str, start_shift_s: float = 0.0, walk_speed_scale: float = 1.0) -> dict:
    """Same path, shifted start time and scaled pace (used for crossings and the generic family)."""
    s = clone(scene)
    if start_shift_s == 0.0 and walk_speed_scale == 1.0:
        return s
    a = _agent(s, agent_id)
    t = np.asarray(a["t"])
    new_t = t[0] + start_shift_s + (t - t[0]) / walk_speed_scale
    keep = new_t >= 0
    a["t"] = new_t[keep].round(3).tolist()
    for key in ("x", "y", "yaw"):
        a[key] = np.asarray(a[key])[keep].tolist()
    return s


def apply(scene: dict, interaction: dict, p1: float, p2: float) -> dict:
    kind, aid = family_for(interaction), interaction["id"]
    if kind == "cut_in":
        merged = cut_in_edit(scene, aid, 0.0, p1)
        return inject_brake(merged, aid, p2, t_on=interaction.get("t_event") or 0.0)
    if kind == "lead_brake":
        return brake_edit(scene, aid, p1, p2, interaction.get("t_event"))
    if kind == "lead_follow":
        return inject_brake(scene, aid, p1, p2)
    if kind in ("crossing", "timing"):
        return crossing_edit(scene, aid, p1, p2)
    raise ValueError(f"no variant family for interaction type {kind!r}")


def grid(scene: dict, interaction: dict) -> list[tuple[dict, dict]]:
    """2-D parameter sweep for the interaction's family. Returns [(params, scene), ...]."""
    fam_key = family_for(interaction)
    fam = FAMILIES[fam_key]
    (n1, v1), (n2, v2) = fam["p1"], fam["p2"]
    out = []
    for i, (a, b) in enumerate(itertools.product(v1, v2)):
        v = apply(scene, interaction, a, b)
        v["name"] = f"{scene['name']}_v{i:03d}"
        params = {"family": fam_key, "agent": interaction["id"], n1: a, n2: b,
                  "p1": a, "p2": b}
        v["variant"] = params
        out.append((params, v))
    return out
