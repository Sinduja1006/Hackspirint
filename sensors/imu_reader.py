"""Reads the IMU that is defined in the exported model."""
import math
from dataclasses import dataclass

import numpy as np

from simulation.world import PREFIX


@dataclass
class ImuReading:
    valid: bool
    yaw: float = 0.0
    tilt_deg: float = 0.0
    gyro: tuple = (0.0, 0.0, 0.0)
    accel: tuple = (0.0, 0.0, 0.0)


class ImuReader:
    def __init__(self, world):
        self.world = world
        self.failed = False  # tests / demos set this to simulate a broken sensor

    def _sensor(self, name):
        sensor = self.world.data.sensor(PREFIX + "imu_" + name)
        return np.array(sensor.data, dtype=float)

    def read(self) -> ImuReading:
        if self.failed:
            return ImuReading(valid=False)
        gyro, accel, quat = self._sensor("gyro"), self._sensor("accelerometer"), self._sensor("framequat")
        values = np.concatenate([gyro, accel, quat])
        if not np.all(np.isfinite(values)) or not 0.9 < np.linalg.norm(quat) < 1.1:
            return ImuReading(valid=False)
        w, x, y, z = quat
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
        return ImuReading(True, yaw, tilt, tuple(gyro), tuple(accel))
