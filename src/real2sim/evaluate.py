"""Stage 6 - replay a .xosc in esmini and measure how faithfully it reproduces the source tracks.

esmini is run headless with its CSV logger; ADE/FDE (average / final displacement error, metres)
and heading error are computed per entity against the scene JSON the scenario was generated
from. Samples before an entity's first annotation (when it is parked off-stage) are ignored.
"""
from __future__ import annotations

import math
import re
import shutil
import subprocess
from collections import defaultdict
from pathlib import Path

import numpy as np

from .tracks import all_tracks, pose_at

ROOT = Path(__file__).resolve().parents[2]


def find_esmini() -> Path | None:
    for cand in (ROOT / "tools/esmini/bin/esmini.exe", ROOT / "tools/esmini/bin/esmini"):
        if cand.exists():
            return cand
    found = shutil.which("esmini")
    return Path(found) if found else None


def run_esmini(xosc_path: str | Path, csv_path: str | Path, dt: float = 0.05) -> Path:
    exe = find_esmini()
    if exe is None:
        raise FileNotFoundError("esmini not found - see README, section 'Cài esmini'")
    xosc_path, csv_path = Path(xosc_path).resolve(), Path(csv_path).resolve()
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    cmd = [str(exe), "--headless", "--osc", str(xosc_path), "--fixed_timestep", str(dt),
           "--csv_logger", str(csv_path), "--collision", "--disable_stdout"]
    proc = subprocess.run(cmd, capture_output=True, text=True, timeout=300, cwd=xosc_path.parent)
    if proc.returncode != 0 or not csv_path.exists():
        raise RuntimeError(f"esmini failed ({proc.returncode}): {proc.stderr[-500:] or proc.stdout[-500:]}")
    return csv_path


def _parse_csv(csv_path: str | Path):
    """Parse an esmini --csv_logger file into ({entity: [(t, x, y, heading)]}, {entity: [t in collision]}).

    esmini writes a few metadata lines, then one wide row per time step with a column group
    per entity ("#1 Entity_Name", "#1 World_Position_X", ...)."""
    lines = Path(csv_path).read_text(encoding="utf-8", errors="replace").splitlines()
    start = next(i for i, ln in enumerate(lines) if ln.startswith("Index"))
    header = [h.strip() for h in lines[start].split(",")]
    groups: dict[str, dict[str, int]] = defaultdict(dict)
    for i, h in enumerate(header):
        m = re.match(r"#(\d+)\s*(.+?)\s*(\[.*\])?$", h)
        if m:
            groups[m.group(1)][m.group(2)] = i
    t_col = next(i for i, h in enumerate(header) if h.startswith("TimeStamp"))
    out: dict[str, list] = defaultdict(list)
    collisions: dict[str, list] = defaultdict(list)
    for ln in lines[start + 1:]:
        row = [c.strip() for c in ln.split(",")]
        if len(row) < len(header) - 1:
            continue
        t = float(row[t_col])
        for cols in groups.values():
            name = row[cols["Entity_Name"]]
            out[name].append((t, float(row[cols["World_Position_X"]]), float(row[cols["World_Position_Y"]]),
                              float(row[cols["World_Heading_Angle"]])))
            ids = row[cols["collision_ids"]].strip() if "collision_ids" in cols else ""
            if ids:
                collisions[name].append(t)
    return dict(out), dict(collisions)


def read_esmini_csv(csv_path: str | Path) -> dict[str, list[tuple[float, float, float, float]]]:
    return _parse_csv(csv_path)[0]


def read_esmini_collisions(csv_path: str | Path) -> dict[str, list[float]]:
    """{entity: [times it was in collision]} - requires esmini --collision."""
    return _parse_csv(csv_path)[1]


def keyframe_errors(keyframes: dict, replay: dict[str, list], tol: float = 0.03) -> dict:
    """Error of the simulated replay against the ORIGINAL annotations (2 Hz keyframes, before
    smoothing) - the honest end-to-end reconstruction error of the whole pipeline."""
    errs, per = [], {}
    for tr in all_tracks(keyframes):
        samples = replay.get(tr["id"], [])
        if not samples:
            continue
        ts = np.array([s[0] for s in samples])
        e = []
        for t, x, y in zip(tr["t"], tr["x"], tr["y"]):
            i = int(np.argmin(np.abs(ts - t)))
            if abs(ts[i] - t) <= tol:
                e.append(float(np.hypot(samples[i][1] - x, samples[i][2] - y)))
        if e:
            per[tr["id"]] = round(float(np.mean(e)), 3)
            errs += e
    return {"keyframe_mean_m": round(float(np.mean(errs)), 3) if errs else None,
            "keyframe_p95_m": round(float(np.percentile(errs, 95)), 3) if errs else None,
            "keyframes": len(errs), "entities": per}


def displacement_errors(scene: dict, replay: dict[str, list]) -> dict:
    per_entity = {}
    for tr in all_tracks(scene):
        errs, herrs = [], []
        for t, x, y, h in replay.get(tr["id"], []):
            p = pose_at(tr, t)
            if p is None:
                continue
            errs.append(float(np.hypot(p[0] - x, p[1] - y)))
            herrs.append(abs(math.remainder(p[2] - h, 2 * math.pi)))
        if errs:
            per_entity[tr["id"]] = {"ade": round(float(np.mean(errs)), 3), "fde": round(errs[-1], 3),
                                    "max": round(float(np.max(errs)), 3),
                                    "heading_deg": round(math.degrees(float(np.mean(herrs))), 2), "n": len(errs)}
    ades = [v["ade"] for v in per_entity.values()]
    fdes = [v["fde"] for v in per_entity.values()]
    return {"ade_mean": round(float(np.mean(ades)), 3) if ades else None,
            "fde_mean": round(float(np.mean(fdes)), 3) if fdes else None,
            "max": round(max(v["max"] for v in per_entity.values()), 3) if per_entity else None,
            "entities": per_entity}
