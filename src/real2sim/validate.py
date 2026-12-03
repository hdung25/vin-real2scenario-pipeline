"""Stage 5b - decide whether a generated scenario is physically plausible, and how critical it is.

A variant is *valid* when every agent stays within kinematic limits for its category and on the
road stage. Collisions are not "invalid" by themselves: a variant that collides with the ego is
reported as critical (that is what a test engineer wants), but agent-agent overlaps that did not
exist in the source scene mean the edit broke the scene and are rejected.
"""
from __future__ import annotations

import math

import numpy as np
from shapely.geometry import Polygon

from .smooth import kinematics
from .tracks import all_tracks, pose_at, sample

# Max |longitudinal accel| (m/s^2), max speed (m/s), max |yaw rate| (rad/s)
LIMITS = {
    "car": (9.0, 45.0, 1.2), "truck": (6.0, 35.0, 0.8), "bus": (6.0, 30.0, 0.8),
    "motorcycle": (10.0, 45.0, 1.8), "bicycle": (4.0, 15.0, 2.0), "pedestrian": (4.0, 4.0, 4.0),
}


def footprint(track: dict, pose) -> Polygon:
    x, y, yaw = pose
    length, width = track["size"][0], track["size"][1]
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(dx, dy) for dx, dy in ((length / 2, width / 2), (length / 2, -width / 2),
                                   (-length / 2, -width / 2), (-length / 2, width / 2))]
    return Polygon([(x + c * dx - s * dy, y + s * dx + c * dy) for dx, dy in pts])


def _peaks(track: dict) -> tuple[float, float, float]:
    """Sustained (0.5 s moving-average) peak |accel|, peak speed and peak |yaw rate| while moving.
    Averaging over 0.5 s keeps 2 Hz annotation jitter from looking like a physical violation."""
    k = kinematics(track)
    if len(k["t"]) < 3:
        return 0.0, float(k["speed"].max(initial=0.0)), 0.0
    win = max(1, min(5, len(k["t"])))
    box = np.ones(win) / win
    acc = np.convolve(k["accel"], box, mode="same")
    yaw_rate = np.convolve(k["yaw_rate"], box, mode="same")
    moving = k["speed"] > 1.5  # heading of a (nearly) standing object is meaningless
    return (float(np.abs(acc).max()), float(k["speed"].max()),
            float(np.abs(yaw_rate[moving]).max()) if moving.any() else 0.0)


def kinematic_violations(track: dict, reference: dict | None = None) -> list[str]:
    """Physical-limit check. With a reference (the same agent in the recording), a limit is only
    enforced above what the recording itself already shows, so noisy real labels are not held
    against a variant; the edit must not make the motion *less* physical than reality."""
    a_max, v_max, w_max = LIMITS.get(track["category"], LIMITS["car"])
    if reference is not None:
        ra, rv, rw = _peaks(reference)
        a_max, v_max, w_max = max(a_max, ra * 1.05 + 0.2), max(v_max, rv * 1.05), max(w_max, rw * 1.05 + 0.05)
    acc, speed, yaw_rate = _peaks(track)
    issues = []
    if acc > a_max:
        issues.append(f"{track['id']}: |accel| {acc:.1f} > {a_max:.1f}")
    if speed > v_max:
        issues.append(f"{track['id']}: speed {speed:.1f} > {v_max:.1f}")
    if track["category"] != "pedestrian" and yaw_rate > w_max:
        issues.append(f"{track['id']}: yaw rate {yaw_rate:.2f} > {w_max:.2f}")
    return issues


def _sample(tracks: list[dict], ts: np.ndarray) -> np.ndarray:
    """(n_tracks, n_times, 3) array of x, y, yaw; NaN where a track does not exist."""
    return np.stack([sample(tr, ts) for tr in tracks])


def overlaps(scene: dict, dt: float = 0.1, only_ego: bool = False) -> list[tuple[float, str, str]]:
    """Footprint intersections over time. A bounding-circle test in numpy prunes the pairs first,
    so scenes with ~100 agents stay fast; shapely only checks the few candidate pairs."""
    tracks = all_tracks(scene)
    ts = np.arange(0, max(t["t"][-1] for t in tracks) + 1e-9, dt)
    pos = _sample(tracks, ts)
    radius = np.array([math.hypot(t["size"][0], t["size"][1]) / 2 for t in tracks])
    hits = []
    for k, t in enumerate(ts):
        xy = pos[:, k, :2]
        alive = ~np.isnan(xy[:, 0])
        d = np.hypot(xy[:, None, 0] - xy[None, :, 0], xy[:, None, 1] - xy[None, :, 1])
        near = (d < radius[:, None] + radius[None, :]) & alive[:, None] & alive[None, :]
        near = np.triu(near, 1)
        if only_ego:
            near[1:, :] = False
        for i, j in zip(*np.nonzero(near)):
            pi, pj = pos[i, k], pos[j, k]
            if footprint(tracks[i], pi).intersects(footprint(tracks[j], pj)):
                hits.append((round(float(t), 2), tracks[i]["id"], tracks[j]["id"]))
    return hits


def min_clearance(scene: dict, dt: float = 0.1) -> float | None:
    """Smallest footprint-to-footprint distance (m) between the ego and any agent; 0 = contact.
    Bounding circles give a cheap lower bound; shapely only runs on the closest candidates."""
    e = scene["ego"]
    ts = np.arange(e["t"][0], e["t"][-1] + 1e-9, dt)
    pe = sample(e, ts)
    r_e = math.hypot(e["size"][0], e["size"][1]) / 2
    cands = []
    for a in scene["agents"]:
        pa = sample(a, ts)
        d = np.hypot(pa[:, 0] - pe[:, 0], pa[:, 1] - pe[:, 1]) - r_e - math.hypot(a["size"][0], a["size"][1]) / 2
        if np.all(np.isnan(d)):
            continue
        for k in np.argsort(np.where(np.isnan(d), np.inf, d))[:3]:
            if np.isfinite(d[k]):
                cands.append((d[k], a, pa[k], pe[k]))
    if not cands:
        return None
    cands.sort(key=lambda c: c[0])
    best = min(footprint(e, c[3]).distance(footprint(c[1], c[2])) for c in cands[:12])
    return round(float(best), 2)


def min_ttc(scene: dict, dt: float = 0.1, horizon: float = 10.0) -> float | None:
    """Smallest constant-velocity time-to-collision between the ego and any agent ahead of it."""
    from .analysis import ttc_series
    best = None
    for a in scene["agents"]:
        ttc = ttc_series(scene, a, dt)["ttc"]
        ttc = ttc[np.isfinite(ttc) & (ttc < horizon)]
        if len(ttc) and (best is None or ttc.min() < best):
            best = float(ttc.min())
    return None if best is None else round(best, 2)


def _edited(scene: dict, source: dict | None) -> list[dict]:
    """Agents whose trajectory differs from the source scene (all agents if there is no source).
    Only edited agents are judged for plausibility: real annotations carry their own noise, and a
    variant must not be rejected for something that was already in the recording."""
    if source is None:
        return scene["agents"]
    src = {a["id"]: a for a in source["agents"]}
    return [a for a in scene["agents"] if a["id"] not in src or a["x"] != src[a["id"]]["x"] or a["t"] != src[a["id"]]["t"]]


def validate(scene: dict, source: dict | None = None, road_bounds: dict | None = None) -> dict:
    edited = _edited(scene, source)
    src = {a["id"]: a for a in source["agents"]} if source else {}
    issues = [msg for tr in edited for msg in kinematic_violations(tr, src.get(tr["id"]))]
    if road_bounds:
        for tr in edited:
            if min(tr["y"]) < road_bounds["y"][0] or max(tr["y"]) > road_bounds["y"][1]:
                issues.append(f"{tr['id']}: leaves road stage")
    hits = overlaps(scene)
    ego_hits = [h for h in hits if "ego" in h[1:]]
    edited_ids = {a["id"] for a in edited}
    agent_hits = {(h[1], h[2]) for h in hits if "ego" not in h[1:] and (h[1] in edited_ids or h[2] in edited_ids)}
    if source is not None:
        agent_hits -= {(h[1], h[2]) for h in overlaps(source) if "ego" not in h[1:]}
    issues += [f"new agent-agent overlap {a}/{b}" for a, b in sorted(agent_hits)]
    ttc = min_ttc(scene)
    return {
        "valid": not issues,
        "issues": issues,
        "ego_collision": bool(ego_hits),
        "first_ego_collision_t": ego_hits[0][0] if ego_hits else None,
        "min_ttc": 0.0 if ego_hits else ttc,
        "min_clearance": 0.0 if ego_hits else min_clearance(scene),
    }
