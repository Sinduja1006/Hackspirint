"""WildGuard command line. Run `python main.py --help`."""
import argparse
import sys
import time

from config import RUNS_DIR, load_mission


def scenario(name):
    """Return (mission, fault-injection hook) for a named demo."""
    mission, hook = load_mission(), None
    if name == "wildlife":
        mission["wildlife_markers"] = [{"name": "elephant_marker", "x": 8.0, "y": 4.0, "radius": 1.0}]
    elif name == "uncertain":
        mission["wildlife_markers"] = [{"name": "unknown_shape", "x": 3.0, "y": 2.0,
                                        "confidence": 0.3, "appears_at_s": 5}]
    elif name == "lowbattery":
        mission["battery_start_pct"] = 20.2
    elif name == "sensorfail":
        def hook(rover):
            rover.lidar.dropout = 0.8 if 8 <= rover.world.time < 14 else 0.0
    return mission, hook


def run_demo(name, viewer=False, realtime=False, max_seconds=240.0):
    from controllers.autonomous_controller import AutonomousController

    mission, hook = scenario(name)
    estop = RUNS_DIR / "ESTOP"
    estop.unlink(missing_ok=True)
    rover = AutonomousController(mission, log_dir=RUNS_DIR, estop_file=estop)
    window = None
    if viewer:
        import mujoco.viewer
        window = mujoco.viewer.launch_passive(rover.world.model, rover.world.data)
    printed = [0]
    started = time.monotonic()

    def on_step(r):
        if hook:
            hook(r)
        for event in r.telemetry.events[printed[0]:]:
            print(f"{event['t']:7.1f}s  {event['text']}")
        printed[0] = len(r.telemetry.events)
        if window:
            window.sync()
        if realtime or window:
            time.sleep(max(0.0, r.world.time - (time.monotonic() - started)))

    try:
        state = rover.run(max_seconds, on_step)
    finally:
        rover.motors.stop()
        if window:
            window.close()
    x, y, _ = rover.world.ground_truth_pose()
    print(f"\nResult: {state} after {rover.world.time:.1f} s at ({x:.2f}, {y:.2f})")
    print(f"Targets reached {len(rover.waypoints.reached)}, skipped {len(rover.waypoints.skipped)}, "
          f"alerts {len(rover.hazards.alerts)}, battery estimate {rover.battery.percent:.1f}%")
    print(f"Log: {rover.telemetry.path}")
    return rover


def main():
    parser = argparse.ArgumentParser(description="WildGuard rover simulation")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("check", help="load the model and print a summary")
    sub.add_parser("manual", help="drive with the keyboard (opens a window)")
    demo = sub.add_parser("demo", help="autonomous mission")
    demo.add_argument("scenario", choices=["mission", "wildlife", "uncertain", "lowbattery", "sensorfail"],
                      nargs="?", default="mission")
    demo.add_argument("--viewer", action="store_true", help="show the 3D window")
    demo.add_argument("--realtime", action="store_true", help="run at real speed (for the live dashboard)")
    args = parser.parse_args()

    if args.command == "check":
        from simulation.world import RoverWorld
        world = RoverWorld()
        print(f"Model loaded: {world.model.nbody} bodies, {world.model.nu} motors, "
              f"{world.model.nsensor} IMU sensors. Rover at {world.ground_truth_pose()[:2]}")
    elif args.command == "manual":
        from controllers.manual_controller import run_manual
        run_manual()
    else:
        run_demo(args.scenario, args.viewer, args.realtime)


if __name__ == "__main__":
    sys.exit(main())
