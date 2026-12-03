"""Common track data model shared by every pipeline stage.

A scene is a dict:
    {
      "name": str,
      "source": str,                    # e.g. "nuscenes:scene-0061" or "synthetic:cutin"
      "ego":    Track,
      "agents": [Track, ...],
    }
A Track is a dict:
    {
      "id": str, "category": "car" | "truck" | "bus" | "motorcycle" | "bicycle" | "pedestrian",
      "size": [length, width, height],   # metres
      "t":   [s, ...],                    # seconds from scene start, strictly increasing
      "x":   [m, ...], "y": [m, ...],     # world frame (ENU, metres)
      "yaw": [rad, ...],                  # heading, counter-clockwise from +x
    }
Plain dicts + JSON keep every stage inspectable and easy to diff.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path

import numpy as np

VEHICLE_CATEGORIES = {"car", "truck", "bus", "motorcycle", "bicycle"}


def load_scene(path: str | Path) -> dict:
    return json.loads(Path(path).read_text(encoding="utf-8"))


def save_scene(scene: dict, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(scene, indent=1), encoding="utf-8")
    return path


def all_tracks(scene: dict) -> list[dict]:
    return [scene["ego"], *scene["agents"]]


_CACHE: dict[tuple, tuple] = {}


def _cached(track: dict) -> tuple:
    """(t, x, y, yaw, unwrapped yaw) numpy arrays, cached on the identity of the track's lists.
    Variant operators always assign new lists, so an edited track never hits a stale entry."""
    lists = (track["t"], track["x"], track["y"], track["yaw"])
    key = tuple(map(id, lists))
    hit = _CACHE.get(key)
    if hit is not None and all(a is b for a, b in zip(hit[0], lists)):
        return hit[1]
    arrs = tuple(np.asarray(v, dtype=float) for v in lists)
    arrs = (*arrs, np.unwrap(arrs[3]))
    if len(_CACHE) > 20000:
        _CACHE.clear()
    _CACHE[key] = (lists, arrs)  # keeping the lists alive keeps their ids unique
    return arrs


def as_arrays(track: dict) -> tuple[np.ndarray, ...]:
    return _cached(track)[:4]


def sample(track: dict, ts: np.ndarray) -> np.ndarray:
    """(len(ts), 3) array of x, y, unwrapped yaw at times ts; NaN outside the track's lifetime."""
    t, x, y, _, yaw_u = _cached(track)
    out = np.full((len(ts), 3), np.nan)
    live = (ts >= t[0] - 1e-6) & (ts <= t[-1] + 1e-6)
    if live.any():
        out[live, 0] = np.interp(ts[live], t, x)
        out[live, 1] = np.interp(ts[live], t, y)
        out[live, 2] = np.interp(ts[live], t, yaw_u)
    return out


def clone(scene: dict) -> dict:
    return copy.deepcopy(scene)


def pose_at(track: dict, t: float) -> tuple[float, float, float] | None:
    """Linearly interpolated (x, y, yaw) at time t, or None outside the track's lifetime."""
    ts, xs, ys, _, yaw_u = _cached(track)
    if t < ts[0] or t > ts[-1]:
        return None
    return (float(np.interp(t, ts, xs)), float(np.interp(t, ts, ys)), float(np.interp(t, ts, yaw_u)))
