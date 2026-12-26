"""SIMULATED 2D lidar using MuJoCo ray casting (the export only has the lidar's shape)."""
import math
from dataclasses import dataclass

import mujoco
import numpy as np


@dataclass
class LidarScan:
    angles: np.ndarray   # rad, relative to the rover's front, counter-clockwise
    ranges: np.ndarray   # m; NaN = missing reading; max_range = nothing seen
    max_range: float

    @property
    def missing_fraction(self) -> float:
        return float(np.mean(~np.isfinite(self.ranges)))

    def hits(self):
        """(angle, range) pairs where something was actually detected."""
        mask = np.isfinite(self.ranges) & (self.ranges < self.max_range - 1e-6)
        return self.angles[mask], self.ranges[mask]


class LidarSimulator:
    def __init__(self, world, config, noise_std: float = 0.0, seed: int = 0):
        self.world, self.config, self.noise_std = world, config, noise_std
        self.rng = np.random.default_rng(seed)
        self.dropout = 0.0  # fraction of rays lost, for failure tests
        self.angles = np.linspace(-math.pi, math.pi, config.lidar_rays, endpoint=False)
        self._groups = np.array([0, 0, 0, 1, 0, 0], dtype=np.uint8)  # collision shapes only

    def _cast(self, origin, direction) -> float:
        """Distance to the first non-rover surface."""
        model, data = self.world.model, self.world.data
        travelled, start = 0.0, origin.copy()
        geom = np.zeros(1, dtype=np.int32)
        for _ in range(8):
            dist = mujoco.mj_ray(model, data, start, direction, self._groups, 1,
                                 self.world.lidar_body, geom)
            if dist < 0:
                break
            body = model.geom_bodyid[geom[0]]
            if model.body_rootid[body] != self.world.base_body:
                return travelled + dist
            travelled += dist + 1e-3          # it was part of the rover: continue past it
            start = origin + direction * travelled
        return self.config.lidar_max_range

    def scan(self) -> LidarScan:
        _, _, yaw = self.world.ground_truth_pose()
        origin = self.world.lidar_origin()
        ranges = np.empty_like(self.angles)
        for i, angle in enumerate(self.angles):
            direction = np.array([math.cos(yaw + angle), math.sin(yaw + angle), 0.0])
            ranges[i] = self._cast(origin, direction)
        if self.noise_std:
            ranges += self.rng.normal(0, self.noise_std, ranges.shape)
        ranges = np.clip(ranges, self.config.lidar_min_range, self.config.lidar_max_range)
        if self.dropout:
            ranges[self.rng.random(ranges.shape) < self.dropout] = np.nan
        return LidarScan(self.angles, ranges, self.config.lidar_max_range)
