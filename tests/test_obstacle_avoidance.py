import math

import numpy as np

from tests.helpers import drive, make, touching_obstacle


def test_06_lidar_distance(record):
    r = make(start=(1.0, 4.0))
    scan = r.lidar.scan()
    measured = float(scan.ranges[np.argmin(np.abs(scan.angles))])
    truth = 3.5 - r.world.lidar_origin()[0]
    record("Facing the box from x=1", f"range within 0.1 m of {truth:.2f} m", f"{measured:.2f} m")
    assert abs(measured - truth) < 0.1 and len(scan.ranges) == 360


def test_07_obstacle_detection(record):
    r = make(start=(2.6, 4.0))
    clearance = r.safety.clearance(r.lidar.scan(), 1)
    r.obstacles.update(r.world.ground_truth_pose(), r.lidar.scan())
    near_box = sum(1 for x, y in r.obstacles.points() if 3.3 < x < 4.7 and 3.3 < y < 4.7)
    record("Box face 0.9 m ahead of rover centre", "clearance about 0.63 m; box appears in map",
           f"clearance {clearance:.2f} m; {near_box} map cells on the box")
    assert abs(clearance - 0.63) < 0.1 and near_box > 0


def test_safety_stop_before_collision(record):
    r = make(start=(2.0, 4.0))
    touched = False
    for _ in range(100):
        drive(r, 0.5, 0, 0.1, through_safety=True)
        touched |= touching_obstacle(r)
    gap = 3.5 - (r.world.ground_truth_pose()[0] + r.config.front_extent)
    record("Driven straight at the box for 10 s (no planner)", "stops with 0.2 m or more gap",
           f"gap {gap:.2f} m, contact {touched}")
    assert not touched and gap >= 0.2


def test_08_obstacle_avoidance(record):
    r = make(start=(4.0, 2.0), yaw=math.pi / 2, waypoints=[[4.0, 6.0]])
    contacts, gaps = [], []

    def watch(rv):
        x, y, _ = rv.world.ground_truth_pose()
        contacts.append(touching_obstacle(rv))
        gaps.append(math.hypot(max(3.5 - x, 0, x - 4.5), max(3.5 - y, 0, y - 4.5)))

    state = r.run(90, watch)
    record("Box directly between start (4,2) and goal (4,6)", "goes round, no contact, centre 0.45 m or more away",
           f"{state}; contacts {sum(contacts)}; closest {min(gaps):.2f} m")
    assert state == "COMPLETE" and not any(contacts) and min(gaps) >= 0.45
