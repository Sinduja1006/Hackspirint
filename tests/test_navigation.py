import math

from tests.helpers import make


def test_05_imu_reading(record):
    r = make(start=(1.0, 1.0), yaw=1.0)
    imu = r.imu.read()
    record("Stationary, heading 1.000 rad", "heading matches; gravity about 9.81 m/s^2",
           f"yaw {imu.yaw:.3f} rad, accel z {imu.accel[2]:.2f}")
    assert imu.valid and abs(imu.yaw - 1.0) < 0.02 and abs(imu.accel[2] - 9.81) < 0.3


def test_09_waypoint_navigation(record):
    goals = [[2.0, 0.0], [2.0, 2.0], [0.0, 2.0]]
    r = make(waypoints=goals)
    errors, original = [], r.waypoints.advance

    def advance(reached=True):
        x, y, _ = r.world.ground_truth_pose()
        errors.append(math.dist((x, y), r.waypoints.current))
        original(reached)

    r.waypoints.advance = advance
    state = r.run(90)
    record("Spawn; 3 waypoints", "all reached in order, each within 0.25 m",
           f"{state}; errors {[round(e, 2) for e in errors]} m in {r.world.time:.1f} s")
    assert state == "COMPLETE" and len(r.waypoints.reached) == 3 and max(errors) < 0.25


def test_10_return_to_base(record):
    r = make(waypoints=[[3.0, 1.0]], return_home=True)
    state = r.run(90)
    x, y, _ = r.world.ground_truth_pose()
    record("Spawn; one waypoint then base", "ends within 0.25 m of base",
           f"{state}; {math.hypot(x, y):.2f} m from base")
    assert state == "COMPLETE" and math.hypot(x, y) < 0.25


def test_full_demo_mission(record):
    from config import load_mission
    from controllers.autonomous_controller import AutonomousController
    from tests.helpers import touching_obstacle

    r = AutonomousController(load_mission())
    contacts, gaps = [], []

    def watch(rv):
        contacts.append(touching_obstacle(rv))
        x, y, _ = rv.world.ground_truth_pose()
        gaps.append(rv.zones.zones[0].distance(x, y))

    state = r.run(240, watch)
    record("config/mission.json as shipped", "COMPLETE, no contact, never in the wildlife zone",
           f"{state} in {r.world.time:.1f} s; contacts {sum(contacts)}; closest to zone {min(gaps):.2f} m; "
           f"{len(r.hazards.alerts)} alerts")
    assert state == "COMPLETE" and not any(contacts) and min(gaps) > 0
