"""Frenet-style frame along the ego's recorded path.

Real drives turn, so "ahead / beside the ego" must be measured along the road the ego actually
drives, not along its instantaneous heading: when the ego turns left at a junction, a parked truck
sweeps across its heading ray although nothing moved. Every agent position is projected onto the
(extended) ego path:
    s = arc length along the path (m),  d = signed lateral offset, left positive (m).
"""
from __future__ import annotations

import numpy as np

from .tracks import as_arrays, sample


class EgoPath:
    def __init__(self, ego: dict, step: float = 0.5, back: float = 60.0, front: float = 120.0):
        t, x, y, yaw = as_arrays(ego)
        seg = np.hypot(np.diff(x), np.diff(y))
        s = np.concatenate([[0.0], np.cumsum(seg)])
        self.t_rec, self.s_rec = t, s
        keep = np.concatenate([[True], seg > 1e-3])
        su, xu, yu = s[keep], x[keep], y[keep]
        if len(su) < 2:  # ego never moves: a straight path along its heading
            h = float(yaw[0])
            su = np.array([0.0, 1.0])
            xu = np.array([x[0], x[0] + np.cos(h)])
            yu = np.array([y[0], y[0] + np.sin(h)])
        sd = np.arange(-back, su[-1] + front + step, step)
        px = np.interp(sd, su, xu)
        py = np.interp(sd, su, yu)
        # straight extrapolation before the start / after the end along the end headings
        h0 = np.arctan2(yu[1] - yu[0], xu[1] - xu[0])
        h1 = np.arctan2(yu[-1] - yu[-2], xu[-1] - xu[-2])
        pre, post = sd < 0, sd > su[-1]
        px[pre], py[pre] = xu[0] + sd[pre] * np.cos(h0), yu[0] + sd[pre] * np.sin(h0)
        px[post] = xu[-1] + (sd[post] - su[-1]) * np.cos(h1)
        py[post] = yu[-1] + (sd[post] - su[-1]) * np.sin(h1)
        tx, ty = np.gradient(px), np.gradient(py)
        n = np.hypot(tx, ty) + 1e-9
        self.sd, self.px, self.py, self.tx, self.ty = sd, px, py, tx / n, ty / n

    def ego_s(self, ts: np.ndarray) -> np.ndarray:
        return np.interp(ts, self.t_rec, self.s_rec)

    def project(self, xy: np.ndarray, s_hint: np.ndarray | None = None, window: float = 80.0):
        """Project points (N, 2) -> (s, d). With s_hint, only path points within +-window of the
        hint are considered (keeps the projection on the right branch when the path loops)."""
        P = np.asarray(xy, dtype=float)
        D = np.hypot(P[:, None, 0] - self.px[None, :], P[:, None, 1] - self.py[None, :])
        if s_hint is not None:
            far = np.abs(self.sd[None, :] - np.asarray(s_hint)[:, None]) > window
            D = np.where(far, np.inf, D)
        j = np.argmin(D, axis=1)
        rx, ry = P[:, 0] - self.px[j], P[:, 1] - self.py[j]
        s = self.sd[j] + rx * self.tx[j] + ry * self.ty[j]
        d = -rx * self.ty[j] + ry * self.tx[j]
        return s, d

    def to_world(self, s: np.ndarray, d: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        x = np.interp(s, self.sd, self.px) - d * np.interp(s, self.sd, self.ty)
        y = np.interp(s, self.sd, self.py) + d * np.interp(s, self.sd, self.tx)
        return x, y

    def agent_frame(self, agent: dict, ts: np.ndarray):
        """For the agent sampled at ts: (valid mask, s_rel = s_agent - s_ego, d)."""
        P = sample(agent, ts)[:, :2]
        ok = np.isfinite(P[:, 0])
        s_rel = np.full(len(ts), np.nan)
        d = np.full(len(ts), np.nan)
        if ok.any():
            se = self.ego_s(ts[ok])
            s_a, d_a = self.project(P[ok], s_hint=se)
            s_rel[ok], d[ok] = s_a - se, d_a
        return ok, s_rel, d


_PATHS: dict[tuple, tuple] = {}


def ego_path(ego: dict) -> EgoPath:
    """EgoPath cached on the identity of the ego's coordinate lists."""
    lists = (ego["t"], ego["x"], ego["y"])
    key = tuple(map(id, lists))
    hit = _PATHS.get(key)
    if hit is not None and all(a is b for a, b in zip(hit[0], lists)):
        return hit[1]
    if len(_PATHS) > 2000:
        _PATHS.clear()
    p = EgoPath(ego)
    _PATHS[key] = (lists, p)
    return p
