"""Converts (speed, turn rate) to wheel speeds with smooth acceleration."""
import math


def heading_correction(target_yaw: float, measured_yaw: float, gain: float = 1.8) -> float:
    """Turn rate that steers the IMU-measured heading toward the target heading."""
    error = target_yaw - measured_yaw
    return gain * math.atan2(math.sin(error), math.cos(error))


def _ramp(current, target, step):
    return current + max(-step, min(step, target - current))


class MotorController:
    def __init__(self, world, config):
        self.world, self.config = world, config
        self.v = self.w = 0.0
        self.speed_scale = 1.0  # adjustable speed, 0..1
        self.estopped = False

    def command(self, v: float, w: float, dt: float):
        c = self.config
        if self.estopped or not (math.isfinite(v) and math.isfinite(w)):
            v = w = self.v = self.w = 0.0
        else:
            v = max(-c.max_speed, min(c.max_speed, v)) * self.speed_scale
            w = max(-c.max_turn_rate, min(c.max_turn_rate, w)) * self.speed_scale
            self.v = _ramp(self.v, v, c.max_accel * dt)
            self.w = _ramp(self.w, w, c.max_turn_accel * dt)
        self._write()

    def _write(self):
        c = self.config
        half = self.w * c.effective_separation / 2
        clamp = lambda s: max(-c.max_wheel_speed, min(c.max_wheel_speed, s / c.wheel_radius))
        self.world.set_wheels(clamp(self.v - half), clamp(self.v + half))

    def stop(self):
        """Normal protective stop: wheels commanded to zero immediately."""
        self.v = self.w = 0.0
        self._write()

    def emergency_stop(self):
        self.estopped = True
        self.stop()

    def reset_emergency_stop(self):
        self.estopped = False
