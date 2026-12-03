"""Find the *critical interaction* in a scene: which agent matters most to the ego, what kind of
interaction it is, and when it happens. Variants are then anchored to that event, so every
generated scenario tests the same behaviour, only harder.

All quantities are expressed in the Frenet frame of the ego's recorded path (pathframe.py):
    lon = distance ahead of the ego along its path (m), lat = left-positive offset from it (m).
This keeps "ahead" and "in my lane" correct when the ego turns or follows a curve.
"""
from __future__ import annotations

import math

import numpy as np

from .smooth import kinematics
from .pathframe import ego_path
from .tracks import pose_at, sample

LANE_HALF = 1.75


def relative_series(scene: dict, agent: dict, dt: float = 0.1) -> dict[str, np.ndarray]:
    e = scene["ego"]
    t0, t1 = max(e["t"][0], agent["t"][0]), min(e["t"][-1], agent["t"][-1])
    ts = np.arange(t0, t1 + 1e-9, dt)
    if len(ts) == 0:
        z = np.zeros(0)
        return {"t": z, "lon": z, "lat": z}
    ok, s_rel, d = ego_path(e).agent_frame(agent, ts)
    return {"t": ts[ok], "lon": s_rel[ok], "lat": d[ok]}


def ttc_series(scene: dict, agent: dict, dt: float = 0.1) -> dict[str, np.ndarray]:
    """Constant-velocity TTC (s) along time; inf when not closing or not in the ego corridor."""
    r = relative_series(scene, agent, dt)
    if len(r["t"]) < 2:
        return {"t": r["t"], "ttc": np.full(len(r["t"]), np.inf), "gap": r["lon"]}
    e = scene["ego"]
    half_w = (e["size"][1] + agent["size"][1]) / 2 + 0.3
    gap = r["lon"] - (e["size"][0] + agent["size"][0]) / 2
    closing = -np.gradient(r["lon"], r["t"])
    in_path = (r["lon"] > 0) & (np.abs(r["lat"]) < half_w)
    ttc = np.where(in_path & (closing > 0.1), np.maximum(gap, 0) / np.maximum(closing, 1e-6), np.inf)
    return {"t": r["t"], "ttc": ttc, "gap": gap, "lat": r["lat"], "lon": r["lon"]}


def classify(scene: dict, agent: dict) -> dict:
    """Return {'type', 't_event'} for one agent relative to the ego."""
    r = relative_series(scene, agent)
    if len(r["t"]) < 3:
        return {"type": "none", "t_event": None}
    ahead = r["lon"] > -2
    k = kinematics(agent)
    moving_thr = 0.6 if agent["category"] == "pedestrian" else 2.0
    if np.percentile(k["speed"], 90) < moving_thr:
        return {"type": "static", "t_event": None}
    if agent["category"] == "pedestrian" or agent["category"] == "bicycle":
        crossing = ahead & (np.abs(r["lat"]) < LANE_HALF + 1.0)
        if crossing.any() and (np.abs(r["lat"]) > LANE_HALF + 1.0).any():
            return {"type": "crossing", "t_event": float(r["t"][np.argmax(crossing)])}
    outside = np.abs(r["lat"]) > LANE_HALF + 0.6
    inside = np.abs(r["lat"]) < LANE_HALF - 0.2
    if outside.any() and inside.any():
        first_out = int(np.argmax(outside))
        later_in = np.where(inside & (np.arange(len(inside)) > first_out) & ahead & (r["lon"] < 50))[0]
        if len(later_in):
            return {"type": "cut_in", "t_event": float(r["t"][later_in[0]])}
    if (inside & ahead).mean() > 0.6:
        acc = np.convolve(k["accel"], np.ones(5) / 5, mode="same")  # ~0.5 s: ignore label jitter
        braking = np.where(acc < -1.2)[0]
        if len(braking):
            return {"type": "lead_brake", "t_event": float(k["t"][braking[0]])}
        return {"type": "lead_follow", "t_event": None}
    return {"type": "other", "t_event": None}


def criticality(scene: dict) -> list[dict]:
    """Every agent ranked by how dangerous it is to the ego (lowest min TTC / gap first)."""
    out = []
    k_e = kinematics(scene["ego"])
    for a in scene["agents"]:
        s = ttc_series(scene, a)
        if len(s["t"]) == 0:
            continue
        i = int(np.argmin(s["ttc"])) if np.isfinite(s["ttc"]).any() else None
        thw = None
        if "lat" in s:
            in_path = (s["lon"] > 0) & (np.abs(s["lat"]) < LANE_HALF + 0.5)
            in_path_gaps = s["gap"][in_path]
            ego_v = np.interp(s["t"], k_e["t"], k_e["speed"])
            thw_series = np.where(in_path & (ego_v > 1.0), np.maximum(s["gap"], 0) / np.maximum(ego_v, 1e-6), np.inf)
            if np.isfinite(thw_series).any():
                thw = round(float(np.min(thw_series)), 2)
        else:
            in_path_gaps = []
        min_ttc = round(float(s["ttc"][i]), 2) if i is not None else None
        # risk time: the tighter of TTC and 2x time headway (a 0.5 s headway is as alarming as a 1 s TTC)
        cands = [v for v in (min_ttc, None if thw is None else 2 * thw) if v is not None]
        out.append({
            "id": a["id"], "category": a["category"],
            "min_ttc": min_ttc,
            "t_min_ttc": round(float(s["t"][i]), 2) if i is not None else None,
            "min_thw": thw,
            "min_gap": round(float(np.min(in_path_gaps)), 2) if len(in_path_gaps) else None,
            "risk_s": round(min(cands), 2) if cands else None,
            **classify(scene, a),
        })
    out.sort(key=lambda d: (d["risk_s"] is None, d["risk_s"] if d["risk_s"] is not None else 0))
    return out


def critical_interaction(scene: dict) -> dict | None:
    """The single interaction variants should stress. Prefers an agent with a defined event."""
    ranked = criticality(scene)
    for c in ranked:
        if c["type"] in ("cut_in", "lead_brake", "crossing") and c["risk_s"] is not None:
            return c
    for c in ranked:
        if c["type"] == "lead_follow":
            return c
    moving = [c for c in ranked if c["type"] != "static" and c["risk_s"] is not None]
    if moving:
        return moving[0]
    return next((c for c in ranked if c["type"] != "static"), ranked[0] if ranked else None)
