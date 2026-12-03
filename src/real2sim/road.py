"""Stage 3 - road network (.xodr) for the scenario.

v1 (fallback, always works): re-centre the scene in a local frame aligned with the ego's
initial heading and lay a straight multi-lane road under it. Trajectories keep their true
shape; the road is a stage, not a reconstruction.

TODO v2: fit the nuScenes map-expansion lane centrelines (lines/arcs/spirals) into a real
OpenDRIVE network, so road-relative actions (lane change, ACC) can be used in variants.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from scenariogeneration import xodr

from .tracks import all_tracks, clone

LANE_WIDTH = 3.5


def to_local_frame(scene: dict, margin: float = 30.0, lane_offset: float = -LANE_WIDTH / 2) -> dict:
    """Rotate/translate so the ego starts at (margin, lane_offset) heading +x, i.e. in the centre
    of the first right-hand lane of the stage road. Stores the transform."""
    s = clone(scene)
    e = s["ego"]
    ox, oy, oyaw = e["x"][0], e["y"][0], e["yaw"][0]
    c, si = math.cos(-oyaw), math.sin(-oyaw)
    for tr in all_tracks(s):
        x = np.asarray(tr["x"]) - ox
        y = np.asarray(tr["y"]) - oy
        tr["x"] = (c * x - si * y + margin).round(3).tolist()
        tr["y"] = (si * x + c * y + lane_offset).round(3).tolist()
        tr["yaw"] = (np.asarray(tr["yaw"]) - oyaw).round(4).tolist()
    s["local_frame"] = {"origin": [ox, oy], "yaw": oyaw, "margin": margin, "lane_offset": lane_offset}
    return s


def straight_road_for(scene: dict, margin: float = 30.0, min_lanes: int = 2) -> tuple[xodr.OpenDrive, dict]:
    """Straight road covering every track (scene must already be in the local frame)."""
    xs = np.concatenate([np.asarray(t["x"]) for t in all_tracks(scene)])
    ys = np.concatenate([np.asarray(t["y"]) for t in all_tracks(scene)])
    length = float(max(50.0, xs.max() + margin))
    lanes_left = max(min_lanes, math.ceil(max(0.0, ys.max()) / LANE_WIDTH) + 1)
    lanes_right = max(min_lanes, math.ceil(max(0.0, -ys.min()) / LANE_WIDTH) + 1)
    odr = xodr.OpenDrive(f"road_{scene['name']}")
    road = xodr.create_road(xodr.Line(length), id=0, left_lanes=lanes_left,
                            right_lanes=lanes_right, lane_width=LANE_WIDTH)
    odr.add_road(road)
    odr.adjust_roads_and_lanes()
    bounds = {"x": [0.0, length], "y": [-lanes_right * LANE_WIDTH, lanes_left * LANE_WIDTH],
              "lanes_left": lanes_left, "lanes_right": lanes_right, "lane_width": LANE_WIDTH}
    return odr, bounds


def write_road(odr: xodr.OpenDrive, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    odr.write_xml(str(path))
    return path
