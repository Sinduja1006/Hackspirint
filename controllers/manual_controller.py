"""Keyboard driving in the MuJoCo viewer. The safety controller stays active.

The viewer reports key presses only (not releases), so each key sets a motion that
expires after HOLD_SECONDS. Press again (or hold, if your system repeats keys) to continue.
"""
import time

from controllers.autonomous_controller import AutonomousController
from controllers.motor_controller import heading_correction

HOLD_SECONDS = 0.6
KEY_UP, KEY_DOWN, KEY_LEFT, KEY_RIGHT = 265, 264, 263, 262
HELP = "Arrows: drive/turn | SPACE: stop | X: emergency stop | R: reset e-stop | - / =: slower/faster"


class ManualController:
    def __init__(self, rover: AutonomousController):
        self.rover = rover
        self.v = self.w = 0.0
        self.expires = 0.0
        self.hold_yaw = None

    def on_key(self, key: int, now: float | None = None):
        now = time.monotonic() if now is None else now
        c, motors = self.rover.config, self.rover.motors
        moves = {KEY_UP: (c.max_speed, 0), KEY_DOWN: (-c.max_speed, 0),
                 KEY_LEFT: (0, c.max_turn_rate), KEY_RIGHT: (0, -c.max_turn_rate)}
        if key in moves:
            (self.v, self.w), self.expires = moves[key], now + HOLD_SECONDS
        elif key == ord(" "):
            self.v = self.w = 0.0
            motors.stop()
        elif key == ord("X"):
            self.v = self.w = 0.0
            motors.emergency_stop()
        elif key == ord("R"):
            motors.reset_emergency_stop()
        elif key == ord("-"):
            motors.speed_scale = max(0.2, motors.speed_scale - 0.2)
        elif key == ord("="):
            motors.speed_scale = min(1.0, motors.speed_scale + 0.2)

    def step(self, now: float | None = None) -> str:
        now = time.monotonic() if now is None else now
        rover, dt = self.rover, self.rover.config.control_dt
        v, w = (self.v, self.w) if now < self.expires else (0.0, 0.0)
        pose = rover.world.ground_truth_pose()
        imu, scan = rover.imu.read(), rover.lidar.scan()
        # Driving straight: hold the starting heading using the IMU.
        if v and not w and imu.valid:
            self.hold_yaw = imu.yaw if self.hold_yaw is None else self.hold_yaw
            w = heading_correction(self.hold_yaw, imu.yaw)
        else:
            self.hold_yaw = None
        v, w, note = rover.safety.filter(pose, v, w, scan, imu)
        if note.startswith(("SAFE STOP", "obstacle", "zone stop", "corridor")):
            rover.motors.v = 0.0
        rover.motors.command(v, w, dt)
        rover.world.step(dt)
        return note


def run_manual():
    import mujoco.viewer

    rover = AutonomousController()
    manual = ManualController(rover)
    print(HELP)
    with mujoco.viewer.launch_passive(rover.world.model, rover.world.data,
                                      key_callback=manual.on_key) as viewer:
        last_note = ""
        while viewer.is_running():
            started = time.monotonic()
            with viewer.lock():
                note = manual.step()
            if note != last_note:
                print(note or "clear")
                last_note = note
            viewer.sync()
            time.sleep(max(0.0, rover.config.control_dt - (time.monotonic() - started)))
