"""Stage 1 - extract ego + agent trajectories from a nuScenes scene.

nuScenes annotations exist only on keyframes (~2 Hz). Ego pose is taken from the LIDAR_TOP
sample_data of each keyframe so ego and agents share the same timestamps.
"""
from __future__ import annotations

import math
from pathlib import Path

from .tracks import VEHICLE_CATEGORIES

# nuScenes category prefix -> simplified category used downstream
CATEGORY_MAP = {
    "vehicle.car": "car",
    "vehicle.emergency": "car",
    "vehicle.truck": "truck",
    "vehicle.trailer": "truck",
    "vehicle.construction": "truck",
    "vehicle.bus": "bus",
    "vehicle.motorcycle": "motorcycle",
    "vehicle.bicycle": "bicycle",
    "human.pedestrian": "pedestrian",
}

EGO_SIZE = [4.08, 1.73, 1.56]  # Renault Zoe used to record nuScenes (approx.)


def map_category(name: str) -> str | None:
    for prefix, cat in CATEGORY_MAP.items():
        if name.startswith(prefix):
            return cat
    return None


def quat_to_yaw(q) -> float:
    """nuScenes quaternion [w, x, y, z] -> yaw (rad) around +z."""
    w, x, y, z = q
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def extract_scene(nusc, scene_name: str, min_samples: int = 4) -> dict:
    """Return a scene dict (see tracks.py). Agents seen on fewer than `min_samples` keyframes are dropped."""
    scene = next((s for s in nusc.scene if s["name"] == scene_name), None)
    if scene is None:
        raise ValueError(f"Unknown scene {scene_name!r}")

    ego = {"id": "ego", "category": "car", "size": EGO_SIZE, "t": [], "x": [], "y": [], "yaw": []}
    camera = []  # (rel_t, absolute path of the CAM_FRONT keyframe image)
    agents: dict[str, dict] = {}
    t0 = None
    token = scene["first_sample_token"]
    while token:
        sample = nusc.get("sample", token)
        t = sample["timestamp"] / 1e6
        t0 = t if t0 is None else t0
        rel_t = round(t - t0, 3)

        sd = nusc.get("sample_data", sample["data"]["LIDAR_TOP"])
        pose = nusc.get("ego_pose", sd["ego_pose_token"])
        ego["t"].append(rel_t)
        ego["x"].append(pose["translation"][0])
        ego["y"].append(pose["translation"][1])
        ego["yaw"].append(quat_to_yaw(pose["rotation"]))
        cam = nusc.get("sample_data", sample["data"]["CAM_FRONT"])
        camera.append((rel_t, str(Path(nusc.dataroot) / cam["filename"])))

        for ann_token in sample["anns"]:
            ann = nusc.get("sample_annotation", ann_token)
            cat = map_category(ann["category_name"])
            if cat is None:
                continue
            inst = ann["instance_token"]
            w, l, h = ann["size"]  # nuScenes order: width, length, height
            tr = agents.setdefault(inst, {"id": inst[:8], "category": cat, "size": [l, w, h],
                                          "t": [], "x": [], "y": [], "yaw": []})
            tr["t"].append(rel_t)
            tr["x"].append(ann["translation"][0])
            tr["y"].append(ann["translation"][1])
            tr["yaw"].append(quat_to_yaw(ann["rotation"]))
        token = sample["next"]

    kept = [a for a in agents.values() if len(a["t"]) >= min_samples]
    # Vehicles first, then pedestrians - easier to read in the simulator
    kept.sort(key=lambda a: (a["category"] not in VEHICLE_CATEGORIES, a["id"]))
    return {"name": scene_name, "source": f"nuscenes:{scene_name}", "description": scene["description"],
            "location": nusc.get("log", scene["log_token"])["location"], "ego": ego, "agents": kept,
            "camera": camera}


def open_nuscenes(dataroot: str, version: str = "v1.0-mini"):
    from nuscenes.nuscenes import NuScenes  # imported lazily: heavy

    return NuScenes(version=version, dataroot=dataroot, verbose=False)
