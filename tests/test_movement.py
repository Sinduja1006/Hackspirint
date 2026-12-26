import math

from controllers.manual_controller import KEY_UP, ManualController
from controllers.motor_controller import heading_correction
from tests.helpers import drive, make, speed


def test_01_forward(record):
    r = make()
    x0, y0, _ = r.world.ground_truth_pose()
    drive(r, 0.4, 0, 5)
    x, y, _ = r.world.ground_truth_pose()
    record("At spawn, facing +x", "about 1.9 m forward, under 0.1 m sideways",
           f"{x - x0:.2f} m forward, {abs(y - y0):.3f} m sideways")
    assert 1.6 < x - x0 < 2.1 and abs(y - y0) < 0.1


def test_02_reverse(record):
    r = make()
    x0, y0, _ = r.world.ground_truth_pose()
    drive(r, -0.4, 0, 5)
    x, y, _ = r.world.ground_truth_pose()
    record("At spawn", "about 1.9 m backward, under 0.1 m sideways",
           f"{x0 - x:.2f} m backward, {abs(y - y0):.3f} m sideways")
    assert 1.6 < x0 - x < 2.1 and abs(y - y0) < 0.1


def test_03_turning(record):
    errors = []
    for target in (math.pi / 2, -math.pi / 2):
        r = make()
        for _ in range(120):
            r.motors.command(0, heading_correction(target, r.imu.read().yaw), r.config.control_dt)
            r.world.step(r.config.control_dt)
        errors.append(abs(math.degrees(r.world.ground_truth_pose()[2] - target)))
    record("At spawn, IMU feedback", "90 degrees left and right, error under 5 degrees",
           f"errors {errors[0]:.1f} and {errors[1]:.1f} degrees")
    assert max(errors) < 5


def test_04_emergency_stop(record):
    r = make()
    drive(r, r.config.max_speed, 0, 3)
    before = speed(r)
    r.motors.emergency_stop()
    stop_time = None
    for i in range(40):
        r.motors.command(0.5, 0.5, 0.05)  # later commands must be ignored
        r.world.step(0.05)
        if stop_time is None and speed(r) < 0.02:
            stop_time = (i + 1) * 0.05
    record(f"Driving at {before:.2f} m/s", "stopped within 0.5 s and stays stopped",
           f"stopped in {stop_time} s, speed 2 s later {speed(r):.3f} m/s")
    assert before > 0.4 and stop_time is not None and stop_time <= 0.5 and speed(r) < 0.02


def test_manual_keyboard_and_deadman(record):
    r = make()
    manual = ManualController(r)
    x0 = r.world.ground_truth_pose()[0]
    manual.on_key(KEY_UP, now=0.0)
    for i in range(10):
        manual.step(now=i * 0.05)
    moving = speed(r)
    for i in range(20):
        manual.step(now=1.0 + i * 0.05)  # no further key press
    moved = r.world.ground_truth_pose()[0] - x0
    manual.on_key(ord("X"), now=3.0)
    manual.on_key(KEY_UP, now=3.0)
    manual.step(now=3.05)
    record("One UP key press, then nothing (simulated key events)",
           "moves, stops by itself, X blocks further motion",
           f"moved {moved:.2f} m, speed while held {moving:.2f}, after {speed(r):.3f} m/s")
    assert moving > 0.1 and moved > 0.1 and speed(r) < 0.02 and r.motors.estopped
