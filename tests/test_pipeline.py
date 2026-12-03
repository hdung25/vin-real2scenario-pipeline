import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from real2sim import analysis, pipeline, road, smooth, sut, validate, variants  # noqa: E402
from real2sim.extract import quat_to_yaw  # noqa: E402
from real2sim.synthetic import SCENES, crossing_scene, cutin_scene, lead_brake_scene  # noqa: E402


def local(scene):
    return road.to_local_frame(smooth.resample_scene(scene, 10))


def test_quat_to_yaw():
    half = math.pi / 4  # 90 deg about z
    assert abs(quat_to_yaw([math.cos(half), 0, 0, math.sin(half)]) - math.pi / 2) < 1e-9


def test_resample_keeps_endpoints():
    s = cutin_scene()
    r = smooth.resample_scene(s, 10)
    assert r["ego"]["t"][0] == s["ego"]["t"][0] and abs(r["ego"]["t"][-1] - s["ego"]["t"][-1]) < 1e-6


def test_local_frame_puts_ego_in_lane_centre():
    loc = road.to_local_frame(cutin_scene(), margin=30)
    assert loc["ego"]["x"][0] == 30 and loc["ego"]["y"][0] == -road.LANE_WIDTH / 2


def test_recorded_scenes_are_valid_and_collision_free():
    for make in SCENES.values():
        loc = local(make())
        _, bounds = road.straight_road_for(loc)
        res = validate.validate(loc, road_bounds=bounds)
        assert res["valid"], res["issues"]
        assert not res["ego_collision"]


def test_critical_interaction_type():
    assert analysis.critical_interaction(local(cutin_scene()))[("type")] == "cut_in"
    assert analysis.critical_interaction(local(cutin_scene()))["id"] == "cutin01"
    assert analysis.critical_interaction(local(lead_brake_scene()))["type"] == "lead_brake"
    assert analysis.critical_interaction(local(crossing_scene()))["type"] == "crossing"


def test_harder_braking_lowers_headway():
    loc = local(lead_brake_scene())
    it = analysis.critical_interaction(loc)
    soft = variants.brake_edit(loc, it["id"], 1.0, 0.0, it["t_event"])
    hard = variants.brake_edit(loc, it["id"], 2.0, 0.0, it["t_event"])
    gap = lambda s: analysis.ttc_series(s, next(a for a in s["agents"] if a["id"] == it["id"]))["gap"].min()
    assert gap(hard) < gap(soft)


def test_identity_variant_is_identity():
    loc = local(lead_brake_scene())
    it = analysis.critical_interaction(loc)
    v = variants.brake_edit(loc, it["id"], 1.0, 0.0, it["t_event"])
    assert v["agents"] == loc["agents"]
    v = variants.brake_edit(loc, it["id"], 1.0001, 0.0, it["t_event"])  # tiny edit -> near-identical
    a0 = next(a for a in loc["agents"] if a["id"] == it["id"])
    a1 = next(a for a in v["agents"] if a["id"] == it["id"])
    assert max(abs(p - q) for p, q in zip(a0["x"], a1["x"])) < 1.0


def test_sut_never_exceeds_its_authority():
    run = sut.run(local(crossing_scene()))
    assert min(run["log"]["accel"]) >= -sut.SUTConfig().aeb_decel - 1e-9
    assert max(run["log"]["accel"]) <= sut.SUTConfig().max_accel + 1e-9


def test_convert_writes_files(tmp_path):
    rep = pipeline.convert(crossing_scene(), tmp_path, web=False)
    out = tmp_path / "synthetic_crossing"
    assert (out / "scene.xosc").exists() and (out / "road.xodr").exists()
    assert rep["summary"]["variants_total"] == 25
    assert rep["summary"]["sut_pass"] + rep["summary"]["sut_aeb"] + rep["summary"]["sut_fail"] == rep["summary"]["variants_valid"]
    assert "<OpenSCENARIO" in (out / "scene.xosc").read_text(encoding="utf-8")
    assert any((out / "variants").glob("*.xosc"))


def test_esmini_replay_matches_source(tmp_path):
    import pytest
    from real2sim import evaluate
    if evaluate.find_esmini() is None:
        pytest.skip("esmini not installed")
    rep = pipeline.convert(cutin_scene(), tmp_path, web=False, make_variants=False, replay=True)
    assert rep["replay"]["ade_mean"] < 0.05          # export is lossless
    assert rep["replay"]["keyframe_mean_m"] < 0.15   # smoothing stays close to the original labels


def test_cut_in_identity_edit_returns_recording():
    loc = local(cutin_scene())
    it = analysis.critical_interaction(loc)
    assert variants.apply(loc, it, 0.0, 0.0)["agents"] == loc["agents"]
    closer = variants.apply(loc, it, -3.0, 0.0)
    a0 = next(a for a in loc["agents"] if a["id"] == it["id"])
    a1 = next(a for a in closer["agents"] if a["id"] == it["id"])
    assert a1["t"] == a0["t"]  # an edit never changes the agent's lifetime


def test_static_agents_are_not_interactions():
    scene = cutin_scene()
    parked = {"id": "parked", "category": "car", "size": [4.5, 1.8, 1.5],
              "t": scene["ego"]["t"], "x": [60.0] * len(scene["ego"]["t"]),
              "y": [3.5] * len(scene["ego"]["t"]), "yaw": [0.0] * len(scene["ego"]["t"])}
    scene["agents"].append(parked)
    ranking = analysis.criticality(local(scene))
    assert next(r for r in ranking if r["id"] == "parked")["type"] == "static"


def test_noisy_reference_does_not_reject_identity():
    loc = local(lead_brake_scene())
    noisy = {**loc["agents"][0], "x": [x + (0.3 if i % 2 else -0.3) for i, x in enumerate(loc["agents"][0]["x"])]}
    assert validate.kinematic_violations(noisy, reference=noisy) == []


def test_turning_ego_does_not_create_fake_cut_in():
    import numpy as np
    t = np.arange(0, 12.01, 0.5)
    yaw = np.clip((t - 3) / 4, 0, 1) * (np.pi / 2)  # ego turns left 90 deg
    v = 8.0
    x = np.cumsum(np.r_[0, np.cos(yaw[:-1]) * v * 0.5])
    y = np.cumsum(np.r_[0, np.sin(yaw[:-1]) * v * 0.5])
    ego = {"id": "ego", "category": "car", "size": [4.1, 1.7, 1.5], "t": t.tolist(), "x": x.tolist(),
           "y": y.tolist(), "yaw": yaw.tolist()}
    truck = {"id": "truck", "category": "truck", "size": [9, 2.5, 3], "t": t.tolist(), "x": [40.0] * len(t),
             "y": [6.0] * len(t), "yaw": [0.0] * len(t)}
    scene = {"name": "turn", "source": "synthetic:turn", "ego": ego, "agents": [truck]}
    assert analysis.criticality(local(scene))[0]["type"] == "static"
