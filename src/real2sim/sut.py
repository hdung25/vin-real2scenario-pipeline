"""Closed-loop test: replace the recorded ego driver by a *system under test* (SUT).

The reference SUT is a deliberately simple, transparent ADAS stack:
  * ACC  - Intelligent Driver Model (IDM) tracking the speed the human actually drove,
  * FCW  - forward-collision warning when TTC < fcw_ttc,
  * AEB  - full braking when TTC < aeb_ttc.
The ego keeps the recorded path (lateral control is out of scope) and the SUT only decides the
longitudinal motion along it. Swap in any other controller with the same `step()` signature to
test it against the generated scenarios - that is the point of the tool.
"""
from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

from .tracks import as_arrays, sample


@dataclass
class SUTConfig:
    name: str = "ACC+AEB (IDM reference)"
    time_headway_s: float = 1.4
    min_gap_m: float = 2.5
    max_accel: float = 1.8
    comfort_decel: float = 2.5
    fcw_ttc: float = 2.6
    aeb_ttc: float = 1.4
    aeb_decel: float = 8.0
    acc_max_decel: float = 3.5      # ACC authority limit (ISO 15622 class); harder braking is AEB's job
    reaction_s: float = 0.3


def _path(track: dict):
    t, x, y, yaw = as_arrays(track)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
    s_u, idx = np.unique(s, return_index=True)
    return t, s, (s_u, x[idx], y[idx], np.unwrap(yaw)[idx])


def _pose_on_path(path, s_query: float):
    s_u, x, y, yaw = path
    return float(np.interp(s_query, s_u, x)), float(np.interp(s_query, s_u, y)), float(np.interp(s_query, s_u, yaw))


def _dense(path, step: float = 0.5):
    s_u, x, y, yaw = path
    sd = np.arange(0, s_u[-1] + step, step)
    return sd, np.interp(sd, s_u, x), np.interp(sd, s_u, y), np.interp(sd, s_u, yaw)


def _lead(agents: list[dict], A: np.ndarray, A_prev: np.ndarray, k: int, ego_pose, ego_size,
          dt: float, dense, s_ego: float, horizon: float = 100.0):
    """Closest agent in the ego's *path* corridor: (gap_m, agent_speed_along_path) or None.

    Agents (pre-sampled in A[n, step, xyz]) are projected onto the recorded ego path ahead, so
    curves and junctions are handled; beyond the recorded path the straight heading ray is used."""
    P = A[:, k, :2]
    alive = np.isfinite(P[:, 0])
    if not alive.any():
        return None
    idx = np.nonzero(alive)[0]
    P = P[idx]
    V = (P - A_prev[idx, k, :2]) / dt
    V = np.where(np.isfinite(V), V, 0.0)
    half_w = np.array([(ego_size[1] + agents[i]["size"][1]) / 2 + 0.3 for i in idx])
    half_l = np.array([(ego_size[0] + agents[i]["size"][0]) / 2 for i in idx])
    sd, px, py, pyaw = dense
    ahead = (sd > s_ego) & (sd <= s_ego + horizon)
    if ahead.sum() >= 2:
        sd, px, py, pyaw = sd[ahead], px[ahead], py[ahead], pyaw[ahead]
        D = np.hypot(P[:, None, 0] - px[None, :], P[:, None, 1] - py[None, :])
        j = np.argmin(D, axis=1)
        lat = D[np.arange(len(idx)), j]
        lon = sd[j] - s_ego
        tc, ts_ = np.cos(pyaw[j]), np.sin(pyaw[j])
        inside = (lat <= half_w) & ~((j == len(sd) - 1) & (lat > 1.0))
    else:
        ex, ey, eyaw = ego_pose
        tc, ts_ = np.full(len(idx), math.cos(eyaw)), np.full(len(idx), math.sin(eyaw))
        dx, dy = P[:, 0] - ex, P[:, 1] - ey
        lon, lat = dx * tc + dy * ts_, -dx * ts_ + dy * tc
        inside = (lon > 0) & (np.abs(lat) <= half_w)
    if not inside.any():
        return None
    gap = lon - half_l
    gap = np.where(inside, gap, np.inf)
    i = int(np.argmin(gap))
    return float(gap[i]), float(V[i, 0] * tc[i] + V[i, 1] * ts_[i])


def run(scene: dict, cfg: SUTConfig | None = None, dt: float = 0.1) -> dict:
    """Simulate the SUT as ego. Returns {'ego': track, 'log': {...}, 'result': {...}}."""
    cfg = cfg or SUTConfig()
    e = scene["ego"]
    t_rec, s_rec, path = _path(e)
    v_rec = np.gradient(s_rec, t_rec) if len(t_rec) > 2 else np.zeros_like(t_rec)
    ts = np.arange(t_rec[0], t_rec[-1] + 1e-9, dt)
    s_pos, v = 0.0, float(v_rec[0])
    dense = _dense(path)
    agents = scene["agents"]
    if agents:
        A = np.stack([sample(a, ts) for a in agents])
        A_prev = np.stack([sample(a, ts - dt) for a in agents])
        # first sample of a track has no past: use a forward difference instead
        A_next = np.stack([sample(a, ts + dt) for a in agents])
        miss = np.isnan(A_prev[..., 0]) & np.isfinite(A[..., 0]) & np.isfinite(A_next[..., 0])
        A_prev[miss] = 2 * A[miss] - A_next[miss]
    pending_brake_t = None
    out = {"t": [], "x": [], "y": [], "yaw": []}
    log = {"speed": [], "accel": [], "ttc": [], "gap": [], "fcw": [], "aeb": []}
    for step, t in enumerate(ts):
        pose = _pose_on_path(path, s_pos)
        lead = _lead(agents, A, A_prev, step, pose, e["size"], dt, dense, s_pos) if agents else None
        v_des = max(float(np.interp(t, t_rec, v_rec)), 0.5)
        acc = cfg.max_accel * (1 - (v / v_des) ** 4)
        ttc = math.inf
        gap = None
        if lead is not None:
            gap, v_lead = lead
            dv = v - v_lead
            s_star = cfg.min_gap_m + max(0.0, v * cfg.time_headway_s + v * dv / (2 * math.sqrt(cfg.max_accel * cfg.comfort_decel)))
            acc -= cfg.max_accel * (s_star / max(gap, 0.1)) ** 2
            if dv > 0.1:
                ttc = max(gap, 0.0) / dv
        fcw = ttc < cfg.fcw_ttc
        if ttc < cfg.aeb_ttc and pending_brake_t is None:
            pending_brake_t = t + cfg.reaction_s
        acc = max(acc, -cfg.acc_max_decel)
        aeb = pending_brake_t is not None and t >= pending_brake_t
        if aeb:
            acc = -cfg.aeb_decel
            if ttc > cfg.fcw_ttc and v < 1.0:
                pending_brake_t = None  # threat gone, release
        acc = float(np.clip(acc, -cfg.aeb_decel, cfg.max_accel))
        for k, val in (("t", t), ("x", pose[0]), ("y", pose[1]), ("yaw", pose[2])):
            out[k].append(round(float(val), 4))
        log["speed"].append(round(v, 3))
        log["accel"].append(round(acc, 3))
        log["ttc"].append(None if not math.isfinite(ttc) else round(ttc, 3))
        log["gap"].append(None if gap is None else round(gap, 3))
        log["fcw"].append(bool(fcw))
        log["aeb"].append(bool(aeb))
        v = max(0.0, v + acc * dt)
        s_pos = min(s_pos + v * dt, s_rec[-1])

    ego = {**{k: e[k] for k in ("id", "category", "size")}, **out}
    ttcs = [x for x in log["ttc"] if x is not None]
    return {
        "ego": ego, "log": log, "config": asdict(cfg),
        "summary": {
            "min_ttc": round(min(ttcs), 2) if ttcs else None,
            "fcw": any(log["fcw"]), "aeb": any(log["aeb"]),
            "first_aeb_t": next((round(float(t), 2) for t, a in zip(ts, log["aeb"]) if a), None),
            "max_decel": round(-min(log["accel"]), 2),
        },
    }
