import math

from config import load_mission
from controllers.autonomous_controller import AutonomousController


def make(start=None, yaw=0.0, **changes):
    """Controller with a clean mission (no zones) unless overridden."""
    mission = load_mission()
    mission.update(wildlife_zones=[], wildlife_markers=[], environment_zones=[], battery_start_pct=100.0)
    mission.update(changes)
    rover = AutonomousController(mission, return_home=changes.get("return_home", False))
    if start:
        rover.world.teleport(*start, yaw)
    return rover


def drive(rover, v, w, seconds, through_safety=False):
    """Command the motors directly (optionally through the safety controller)."""
    for _ in range(round(seconds / rover.config.control_dt)):
        cmd_v, cmd_w = v, w
        if through_safety:
            cmd_v, cmd_w, note = rover.safety.filter(rover.world.ground_truth_pose(), v, w,
                                                     rover.lidar.scan(), rover.imu.read())
            if "stop" in note.lower() or "limit" in note:
                rover.motors.v = 0.0
        rover.motors.command(cmd_v, cmd_w, rover.config.control_dt)
        rover.world.step(rover.config.control_dt)


def speed(rover) -> float:
    return math.hypot(*rover.world.data.qvel[:2])


def touching_obstacle(rover) -> bool:
    model, data = rover.world.model, rover.world.data
    for c in data.contact[:data.ncon]:
        bodies = [model.geom_bodyid[g] for g in (c.geom1, c.geom2)]
        roots = [model.body_rootid[b] for b in bodies]
        if rover.world.base_body in roots:
            other = bodies[1] if roots[0] == rover.world.base_body else bodies[0]
            name = model.body(other).name
            if "20239ac7" in name or "87c3cdcb" in name:  # box, cylinder
                return True
    return False
