import math

from main import scenario
from controllers.autonomous_controller import AutonomousController
from tests.helpers import drive, make

DEER = {"name": "deer", "x": 3.0, "y": 0.0, "radius": 1.0}


def test_11_wildlife_zone_enforcement(record):
    r = make(wildlife_zones=[DEER])
    drive(r, 0.5, 0, 12, through_safety=True)  # deliberately drive at the zone
    x, y, _ = r.world.ground_truth_pose()
    gap = r.zones.zones[0].distance(x, y)
    r2 = make(wildlife_zones=[DEER], waypoints=[[3.0, 0.0]])
    state = r2.run(60)
    record("Zone 3 m ahead; (a) driven at it, (b) waypoint inside it",
           "stays outside; waypoint refused", f"(a) stopped {gap:.2f} m outside; (b) {state}, "
           f"skipped {len(r2.waypoints.skipped)}")
    assert gap > 0 and state == "PARTIAL" and len(r2.waypoints.skipped) == 1


def test_uncertain_wildlife_triggers_estop(record):
    r = make(waypoints=[[3.0, 0.0]], wildlife_markers=[
        {"name": "?", "x": 3.0, "y": 1.0, "confidence": 0.3, "appears_at_s": 3}])
    state = r.run(30)
    record("Low-confidence marker appears at 3 s", "emergency stop", f"{state} at {r.world.time:.1f} s")
    assert state == "ESTOP" and r.world.time < 4


def test_12_hazard_detection(record):
    r = make(waypoints=[[5.0, 0.0]], environment_zones=[
        {"name": "smoke", "x": 3.0, "y": 0.0, "radius": 0.6,
         "readings": {"smoke_ppm": 180.0, "temperature_c": 36.0}}])
    state = r.run(90)
    kinds = {a.hazard_type for a in r.hazards.alerts}
    first = r.hazards.alerts[0].location if r.hazards.alerts else None
    record("Simulated smoke zone on the route", "smoke and fire-risk alerts, on entry only; rover avoids zone",
           f"{sorted(kinds)}, {len(r.hazards.alerts)} alerts, first at {first}; mission {state}")
    assert kinds == {"smoke", "fire_risk"} and len(r.hazards.alerts) == 2
    assert abs(math.dist(first, (3.0, 0.0)) - 0.6) < 0.1 and state == "COMPLETE"


def test_13_low_battery(record):
    mission, _ = scenario("lowbattery")
    r = AutonomousController(mission)
    state = r.run(200)
    x, y, _ = r.world.ground_truth_pose()
    warned = [e for e in r.telemetry.events if "low battery" in e["text"]]
    critical = make(battery_start_pct=4.0, waypoints=[[3.0, 0.0]])
    record("Estimate 20.2% (and separately 4%)", "warns, returns to base; 4% shuts down",
           f"warned at {warned[0]['t'] if warned else None} s, {state} {math.hypot(x, y):.2f} m from base, "
           f"{len(r.waypoints.reached)} target(s); 4% case: {critical.run(10)}")
    assert warned and state == "COMPLETE" and math.hypot(x, y) < 0.25 and r.waypoints.returning
    assert critical.state == "SHUTDOWN"


def test_15_missing_sensor_readings(record):
    outcomes = {}
    for kind in ("lidar", "imu", "environment"):
        r = make(waypoints=[[4.0, 0.0]])
        for _ in range(60):
            r.step()
        if kind == "lidar":
            r.lidar.dropout = 0.8
        else:
            getattr(r, kind).failed = True
        for _ in range(20):
            r.step()
        x0 = r.world.ground_truth_pose()[0]
        for _ in range(40):
            r.step()
        outcomes[kind] = (r.state, round(abs(r.world.ground_truth_pose()[0] - x0), 3))
        r.lidar.dropout, r.imu.failed, r.environment.failed = 0.0, False, False
        assert r.run(60) == "COMPLETE"
    record("Each sensor broken mid-drive, then restored", "SAFE_STOP with no movement, then resumes",
           f"(state, drift m): {outcomes}; all resumed")
    assert all(state == "SAFE_STOP" and drift < 0.02 for state, drift in outcomes.values())
