"""End-to-end:  real scene -> smoothed local scene -> road + OpenSCENARIO replay
               -> critical interaction -> event-anchored variant sweep
               -> plausibility check -> open-loop (recorded driver) + closed-loop (SUT) test
               -> report.json, per-variant .xosc, dashboard bundle (web/data/<scene>.json)
"""
from __future__ import annotations

import json
from pathlib import Path

from . import analysis, export_xosc, road, smooth, sut, validate, variants
from .tracks import save_scene

ROOT = Path(__file__).resolve().parents[2]
WEB_DATA = ROOT / "web" / "data"


AT_FAULT_SPEED = 1.0  # m/s: below this the ego is (almost) standing and was struck, not striking


def _outcome(at_fault: bool, aeb: bool) -> str:
    if at_fault:
        return "FAIL"
    return "AEB" if aeb else "PASS"


def _at_fault(collision_t: float | None, run: dict) -> bool:
    """A collision counts against the SUT only if the ego was moving at contact. Replayed agents are
    non-reactive (they follow the log), so they can walk into an ego that is standing still at a
    place it reached later than in the recording - that is a limitation of log replay, not a SUT
    failure. Those contacts are still reported separately."""
    if collision_t is None:
        return False
    import numpy as np
    v = float(np.interp(collision_t, run["ego"]["t"], run["log"]["speed"]))
    return v >= AT_FAULT_SPEED


def _with_ego(scene: dict, ego: dict) -> dict:
    return {**scene, "ego": ego}


def _test(scene: dict, bounds: dict, source: dict | None, cfg: sut.SUTConfig) -> dict:
    plaus = validate.validate(scene, source=source, road_bounds=bounds)
    closed = sut.run(scene, cfg)
    closed_check = validate.validate(_with_ego(scene, closed["ego"]))
    return {
        "valid": plaus["valid"],
        "issues": plaus["issues"],
        "open_loop": {"collision": plaus["ego_collision"], "min_ttc": plaus["min_ttc"],
                      "min_clearance": plaus["min_clearance"],
                      "first_collision_t": plaus["first_ego_collision_t"]},
        "sut": {**closed["summary"], "collision": closed_check["ego_collision"],
                "min_clearance": closed_check["min_clearance"],
                "first_collision_t": closed_check["first_ego_collision_t"],
                "at_fault": (af := _at_fault(closed_check["first_ego_collision_t"], closed)),
                "struck_while_stopped": closed_check["ego_collision"] and not af,
                "result": _outcome(af, closed["summary"]["aeb"])},
        "_sut_run": closed,
    }


def _esmini_ego_collision(xosc_path: Path) -> bool:
    from . import evaluate
    csv_path = evaluate.run_esmini(xosc_path, xosc_path.with_suffix(".csv"))
    hit = bool(evaluate.read_esmini_collisions(csv_path).get("ego"))
    csv_path.unlink(missing_ok=True)
    return hit


def relevant_agents(scene: dict, radius: float = 50.0) -> dict:
    """Drop agents that never come within `radius` metres of the ego: they cannot interact with it
    and only slow down simulation and clutter the scenario."""
    import numpy as np
    e = scene["ego"]
    et, ex, ey = (np.asarray(e[k]) for k in ("t", "x", "y"))
    kept = []
    for a in scene["agents"]:
        at = np.asarray(a["t"])
        d = np.hypot(np.asarray(a["x"]) - np.interp(at, et, ex), np.asarray(a["y"]) - np.interp(at, et, ey))
        if d.min() <= radius:
            kept.append(a)
    return {**scene, "agents": kept, "agents_total": len(scene["agents"])}


def _export_camera(frames: list, scene_name: str, width: int = 640) -> list[dict]:
    """Downscale the CAM_FRONT keyframes for the dashboard's real-vs-sim picture-in-picture."""
    import cv2
    out_dir = WEB_DATA / scene_name / "cam"
    out_dir.mkdir(parents=True, exist_ok=True)
    items = []
    for i, (t, path) in enumerate(frames):
        dst = out_dir / f"{i:03d}.jpg"
        if not dst.exists():
            img = cv2.imread(path)
            if img is None:
                continue
            h = int(img.shape[0] * width / img.shape[1])
            cv2.imwrite(str(dst), cv2.resize(img, (width, h), interpolation=cv2.INTER_AREA),
                        [cv2.IMWRITE_JPEG_QUALITY, 82])
        items.append({"t": t, "src": f"data/{scene_name}/cam/{i:03d}.jpg"})
    return items


def _round_track(tr: dict) -> dict:
    return {**tr, **{k: [round(float(v), 2) for v in tr[k]] for k in ("t", "x", "y")},
            "yaw": [round(float(v), 3) for v in tr["yaw"]]}


def convert(scene: dict, out_dir: str | Path, hz: float = 10.0, make_variants: bool = True,
            replay: bool = False, web: bool = True, cfg: sut.SUTConfig | None = None) -> dict:
    cfg = cfg or sut.SUTConfig()
    scene = relevant_agents(scene)
    out = Path(out_dir) / scene["name"]
    out.mkdir(parents=True, exist_ok=True)
    save_scene(scene, out / "source_keyframes.json")

    local = road.to_local_frame(smooth.resample_scene(scene, hz))
    keyframes = road.to_local_frame(scene)
    save_scene(local, out / "scene.json")
    odr, bounds = road.straight_road_for(local)
    road.write_road(odr, out / "road.xodr")
    export_xosc.write_scenario(export_xosc.build_scenario(local, "road.xodr"), out / "scene.xosc")

    ranking = analysis.criticality(local)
    interaction = analysis.critical_interaction(local)
    base = _test(local, bounds, local, cfg)
    report = {"scene": scene["name"], "source": scene["source"], "agents": len(scene["agents"]),
              "agents_total": scene.get("agents_total", len(scene["agents"])),
              "duration_s": round(local["ego"]["t"][-1], 2), "sut": cfg.name,
              "interaction": interaction, "ranking": ranking[:8],
              "base": {k: v for k, v in base.items() if not k.startswith("_")}, "variants": []}

    if replay:
        from . import evaluate
        csv_path = evaluate.run_esmini(out / "scene.xosc", out / "replay.csv")
        rep_tracks = evaluate.read_esmini_csv(csv_path)
        report["replay"] = {**evaluate.displacement_errors(local, rep_tracks),
                            **evaluate.keyframe_errors(keyframes, rep_tracks)}

    bundle_variants = []
    family = None
    fam_key = variants.family_for(interaction)
    if make_variants and fam_key:
        fam = variants.FAMILIES[fam_key]
        family = {"type": fam_key, "p1": {"name": fam["p1"][0], "values": fam["p1"][1]},
                  "p2": {"name": fam["p2"][0], "values": fam["p2"][1]}}
        vdir = out / "variants"
        for params, v in variants.grid(local, interaction):
            res = _test(v, bounds, local, cfg)
            entry = {"name": v["name"], **params, **{k: val for k, val in res.items() if not k.startswith("_")}}
            if res["valid"]:
                p = export_xosc.write_scenario(export_xosc.build_scenario(v, "../road.xodr"),
                                               vdir / f"{v['name']}.xosc")
                entry["xosc"] = str(p.relative_to(out)).replace("\\", "/")
                # same variant with the ego driven by the SUT trajectory (closed-loop result, replayable)
                v_sut = _with_ego(v, res["_sut_run"]["ego"])
                ps = export_xosc.write_scenario(export_xosc.build_scenario(v_sut, "../road.xodr"),
                                                vdir / f"{v['name']}_sut.xosc")
                entry["xosc_sut"] = str(ps.relative_to(out)).replace("\\", "/")
                if replay:
                    entry["esmini"] = {
                        "open_loop_collision": _esmini_ego_collision(p),
                        "sut_collision": _esmini_ego_collision(ps),
                    }
            report["variants"].append(entry)
            agent = next(a for a in v["agents"] if a["id"] == interaction["id"])
            bundle_variants.append({**{k: val for k, val in entry.items()},
                                    "agent_track": _round_track(agent),
                                    "sut_ego": _round_track(res["_sut_run"]["ego"]),
                                    "sut_log": res["_sut_run"]["log"]})

    vs = [v for v in report["variants"] if v["valid"]]
    report["summary"] = {
        "variants_total": len(report["variants"]),
        "variants_valid": len(vs),
        "open_loop_collisions": sum(v["open_loop"]["collision"] for v in vs),
        "sut_pass": sum(v["sut"]["result"] == "PASS" for v in vs),
        "sut_aeb": sum(v["sut"]["result"] == "AEB" for v in vs),
        "sut_fail": sum(v["sut"]["result"] == "FAIL" for v in vs),
        "sut_struck_while_stopped": sum(v["sut"]["struck_while_stopped"] for v in vs),
    }
    if replay and "replay" in report:
        report["summary"]["replay_ade_m"] = report["replay"]["ade_mean"]
        report["summary"]["keyframe_err_m"] = report["replay"]["keyframe_mean_m"]
        checked = [v for v in vs if "esmini" in v]
        agree = sum((v["esmini"]["open_loop_collision"] == v["open_loop"]["collision"]) +
                    (v["esmini"]["sut_collision"] == v["sut"]["collision"]) for v in checked)
        report["summary"]["esmini_agreement"] = f"{agree}/{2 * len(checked)}"
    (out / "report.json").write_text(json.dumps(report, indent=1, ensure_ascii=False), encoding="utf-8")

    if web:
        _write_bundle(local, keyframes, bounds, report, base, family, bundle_variants, out)
    return report


def _write_bundle(local, keyframes, bounds, report, base, family, bundle_variants, out: Path) -> None:
    WEB_DATA.mkdir(parents=True, exist_ok=True)
    bundle = {
        "name": report["scene"], "source": report["source"], "duration_s": report["duration_s"],
        "road": bounds, "sut": report["sut"],
        "ego": _round_track(local["ego"]),
        "agents": [_round_track(a) for a in local["agents"]],
        "keyframes": {"ego": _round_track(keyframes["ego"]),
                      "agents": [_round_track(a) for a in keyframes["agents"]]},
        "interaction": report["interaction"], "ranking": report["ranking"],
        "base": {**report["base"], "sut_ego": _round_track(base["_sut_run"]["ego"]),
                 "sut_log": base["_sut_run"]["log"]},
        "family": family, "variants": bundle_variants, "summary": report["summary"],
        "replay": report.get("replay"),
        "files": {"xosc": f"../scenarios/{report['scene']}/scene.xosc",
                  "xodr": f"../scenarios/{report['scene']}/road.xodr",
                  "report": f"../scenarios/{report['scene']}/report.json"},
    }
    if local.get("camera"):
        bundle["camera"] = _export_camera(local["camera"], report["scene"])
    bundle["description"] = local.get("description")
    bundle["location"] = local.get("location")
    (WEB_DATA / f"{report['scene']}.json").write_text(json.dumps(bundle, separators=(",", ":")), encoding="utf-8")
    idx_path = WEB_DATA / "index.json"
    idx = json.loads(idx_path.read_text(encoding="utf-8")) if idx_path.exists() else []
    idx = [i for i in idx if i["name"] != report["scene"]]
    it = report["interaction"] or {}
    idx.append({"name": report["scene"], "source": report["source"], "duration_s": report["duration_s"],
                "agents": report["agents"], "interaction": it.get("type"), "critical_agent": it.get("id"),
                "summary": report["summary"]})
    idx.sort(key=lambda i: (not i["source"].startswith("nuscenes"), i["name"]))
    idx_path.write_text(json.dumps(idx, indent=1), encoding="utf-8")
