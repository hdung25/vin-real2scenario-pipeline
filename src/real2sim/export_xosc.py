"""Stage 4 - write an OpenSCENARIO 1.x file in which every entity replays its trajectory.

Each entity is teleported to its first pose, then follows a time-stamped Polyline with an
absolute time reference, so the simulator reproduces the recorded timing. Agents that appear
later in the scene are spawned off-stage and released by a SimulationTime trigger.
"""
from __future__ import annotations

from pathlib import Path

from scenariogeneration import xosc

from .tracks import VEHICLE_CATEGORIES

VEHICLE_TYPE = {
    "car": xosc.VehicleCategory.car,
    "truck": xosc.VehicleCategory.truck,
    "bus": xosc.VehicleCategory.bus,
    "motorcycle": xosc.VehicleCategory.motorbike,
    "bicycle": xosc.VehicleCategory.bicycle,
}


def _entity(track: dict):
    length, width, height = track["size"]
    # nuScenes positions are box centres, so the entity reference point is the box centre
    bb = xosc.BoundingBox(width, length, height, 0, 0, height / 2)
    name = track["id"]
    if track["category"] in VEHICLE_CATEGORIES:
        front = xosc.Axle(0.5, 0.6, max(width - 0.2, 0.3), length * 0.3, 0.3)
        rear = xosc.Axle(0.0, 0.6, max(width - 0.2, 0.3), -length * 0.3, 0.3)
        return xosc.Vehicle(name, VEHICLE_TYPE[track["category"]], bb, front, rear, 69, 10, 10)
    return xosc.Pedestrian(name, 80, xosc.PedestrianCategory.pedestrian, bb)


def _follow_event(track: dict) -> xosc.Event:
    positions = [xosc.WorldPosition(x, y, 0, h) for x, y, h in zip(track["x"], track["y"], track["yaw"])]
    traj = xosc.Trajectory(f"traj_{track['id']}", False)
    traj.add_shape(xosc.Polyline(list(track["t"]), positions))
    action = xosc.FollowTrajectoryAction(traj, xosc.FollowingMode.position,
                                         xosc.ReferenceContext.absolute, 1, 0)
    ev = xosc.Event(f"follow_{track['id']}", xosc.Priority.override)
    ev.add_action(f"act_follow_{track['id']}", action)
    start = max(0.0, track["t"][0] - 1e-3)
    ev.add_trigger(xosc.ValueTrigger(f"start_{track['id']}", 0, xosc.ConditionEdge.none,
                                     xosc.SimulationTimeCondition(start, xosc.Rule.greaterOrEqual)))
    return ev


def _teleport_event(name: str, position, at_t: float) -> xosc.Event:
    ev = xosc.Event(name, xosc.Priority.parallel)
    ev.add_action(f"act_{name}", xosc.TeleportAction(position))
    ev.add_trigger(xosc.ValueTrigger(f"start_{name}", 0, xosc.ConditionEdge.none,
                                     xosc.SimulationTimeCondition(at_t, xosc.Rule.greaterOrEqual)))
    return ev


APPEAR_LEAD_S = 0.2  # bring late entities on stage slightly before their first pose is due


def build_scenario(scene: dict, road_file: str, author: str = "real2sim") -> xosc.Scenario:
    tracks = [scene["ego"], *scene["agents"]]
    entities = xosc.Entities()
    init = xosc.Init()
    story = xosc.Story("replay")
    act = xosc.Act("replay_act", xosc.ValueTrigger("act_start", 0, xosc.ConditionEdge.none,
                                                   xosc.SimulationTimeCondition(0, xosc.Rule.greaterOrEqual)))
    duration = max(t["t"][-1] for t in tracks)
    for k, tr in enumerate(tracks):
        entities.add_scenario_object(tr["id"], _entity(tr))
        if tr["t"][0] <= 1e-3:
            init.add_init_action(tr["id"], xosc.TeleportAction(
                xosc.WorldPosition(tr["x"][0], tr["y"][0], 0, tr["yaw"][0])))
        else:  # not yet visible at t=0: park far away until its trajectory starts
            init.add_init_action(tr["id"], xosc.TeleportAction(xosc.WorldPosition(-1000 - 20 * k, -1000, 0, 0)))
        mg = xosc.ManeuverGroup(f"mg_{tr['id']}")
        mg.add_actor(tr["id"])
        man = xosc.Maneuver(f"man_{tr['id']}")
        man.add_event(_follow_event(tr))
        mg.add_maneuver(man)
        first = xosc.WorldPosition(tr["x"][0], tr["y"][0], 0, tr["yaw"][0])
        parked = xosc.WorldPosition(-1000 - 20 * k, -1000, 0, 0)
        if tr["t"][0] > 1e-3:  # appear exactly at its first pose, one step before it starts moving
            m = xosc.Maneuver(f"man_appear_{tr['id']}")
            m.add_event(_teleport_event(f"appear_{tr['id']}", first, max(0.0, tr["t"][0] - APPEAR_LEAD_S)))
            mg.add_maneuver(m)
        if tr["t"][-1] < duration - 0.05:  # leave the stage when its annotation ends
            m = xosc.Maneuver(f"man_leave_{tr['id']}")
            m.add_event(_teleport_event(f"leave_{tr['id']}", parked, tr["t"][-1] + 0.1))
            mg.add_maneuver(m)
        act.add_maneuver_group(mg)
    story.add_act(act)

    duration = max(t["t"][-1] for t in tracks)
    stop = xosc.ValueTrigger("stop", 0, xosc.ConditionEdge.none,
                             xosc.SimulationTimeCondition(duration + 0.5, xosc.Rule.greaterThan), "stop")
    sb = xosc.StoryBoard(init, stop)
    sb.add_story(story)
    return xosc.Scenario(f"{scene['name']}", author, xosc.ParameterDeclarations(), entities, sb,
                         xosc.RoadNetwork(roadfile=road_file), xosc.Catalog())


def write_scenario(scenario: xosc.Scenario, path: str | Path) -> Path:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    scenario.write_xml(str(path))
    return path
