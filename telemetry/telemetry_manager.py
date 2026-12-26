"""Collects rover state, events and alerts; writes them if a log folder is given."""
import datetime as dt
import math
from pathlib import Path

from telemetry.logger import JsonlLogger


class TelemetryManager:
    def __init__(self, log_dir=None, mission=None):
        self.events, self.alerts, self.history, self.logger = [], [], [], None
        if log_dir:
            stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            self.logger = JsonlLogger(Path(log_dir) / f"run_{stamp}.jsonl")
            self._write({"type": "mission", "data": mission})

    @property
    def path(self):
        return self.logger.path if self.logger else None

    def _write(self, record):
        if self.logger:
            self.logger.write(record)

    def event(self, t, text):
        item = {"type": "event", "t": round(t, 2), "text": text}
        self.events.append(item)
        self._write(item)

    def alert(self, t, alert):
        item = {"type": "alert", "t": round(t, 2), **alert.to_dict()}
        self.alerts.append(item)
        self._write(item)

    def record(self, rover, pose, imu, readings):
        scan = rover.scan
        _, ranges = scan.hits()
        zones = [{"name": z.name, "x": z.x, "y": z.y, "radius": z.radius} for z in rover.zones.zones]
        item = {
            "type": "state", "t": round(rover.world.time, 2), "status": rover.state, "note": rover.note,
            "x": round(pose[0], 3), "y": round(pose[1], 3), "heading_deg": round(math.degrees(pose[2]), 1),
            "speed": round(rover.motors.v, 3), "turn_rate": round(rover.motors.w, 3),
            "imu": {"valid": imu.valid, "gyro": [round(float(g), 3) for g in imu.gyro],
                    "accel": [round(float(g), 3) for g in imu.accel]},
            "battery_pct_estimate": round(rover.battery.percent, 2),
            "nearest_obstacle_m": round(float(min(ranges)), 2) if len(ranges) else None,
            "lidar": [round(float(r), 2) if math.isfinite(r) else None for r in scan.ranges[::4]],
            "environment_SIMULATED": readings,
            "zones": zones,
            "path": [[round(a, 2), round(b, 2)] for a, b in (rover.path or [])[::3]],
            "target": rover.waypoints.current,
            "waypoints_done": len(rover.waypoints.reached),
            "waypoints_total": len(rover.waypoints.targets),
            "emergency_stop": rover.state == "ESTOP" or rover.motors.estopped,
            "localization": "SIMULATION GROUND TRUTH",
        }
        self.history.append(item)
        self._write(item)

    def close(self):
        if self.logger:
            self.logger.close()
