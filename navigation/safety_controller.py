"""The final authority: every movement command passes through here."""
import math

import numpy as np


class SafetyController:
    def __init__(self, config, zones, wildlife):
        self.config, self.zones, self.wildlife = config, zones, wildlife
        self.blocked_ahead = False

    def sensor_fault(self, scan, imu) -> str:
        if scan is None or scan.missing_fraction > self.config.max_missing_fraction:
            return "lidar readings missing"
        if not imu.valid:
            return "IMU reading invalid"
        if imu.tilt_deg > self.config.max_tilt_deg:
            return "rover tilted too far"
        return ""

    def clearance(self, scan, direction: int) -> float:
        """Free distance beyond the front (+1) or rear (-1) edge, in the rover's lane."""
        angles, ranges = scan.hits()
        forward = 0.174 + ranges * np.cos(angles)   # lidar sits 0.174 m ahead of centre
        side = ranges * np.sin(angles)
        ahead = forward * direction
        lane = (np.abs(side) < self.config.half_width + 0.07) & (ahead > 0)
        # A missing ray pointing the way we travel is treated as an obstacle.
        heading = 0.0 if direction > 0 else math.pi
        off = np.angle(np.exp(1j * (scan.angles - heading)))
        if np.any(~np.isfinite(scan.ranges[np.abs(off) < 0.2])):
            return 0.0
        return float(np.min(ahead[lane] - self.config.front_extent)) if np.any(lane) else scan.max_range

    def filter(self, pose, v, w, scan, imu) -> tuple[float, float, str]:
        self.blocked_ahead = False
        fault = self.sensor_fault(scan, imu)
        if fault:
            return 0.0, 0.0, f"SAFE STOP: {fault}"
        v, w, note = self.wildlife.limit(pose, v, w)
        if v != 0:
            direction = 1 if v > 0 else -1
            free = self.clearance(scan, direction)
            if free < self.config.stop_margin:
                self.blocked_ahead = direction > 0
                return 0.0, w, "obstacle stop"
            v = direction * min(abs(v), 0.1 + 0.5 * (free - self.config.stop_margin))
            x, y, yaw = pose
            nx, ny = x + 0.3 * direction * math.cos(yaw), y + 0.3 * direction * math.sin(yaw)
            if not self.zones.in_corridor(nx, ny) and self.zones.in_corridor(x, y):
                return 0.0, w, "corridor limit"
        return v, w, note
