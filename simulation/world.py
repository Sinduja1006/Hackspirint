"""Loads the exported MuJoCo scene (read-only) and steps it."""
import math

import mujoco
import numpy as np

from config import MODEL_PATH

PREFIX = "7349844db6cc4d26943fdddd8ed54842__"


class RoverWorld:
    def __init__(self, model_path=MODEL_PATH):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.data = mujoco.MjData(self.model)
        self.base_body = self.model.body(PREFIX + "base_link").id
        self.lidar_body = self.model.body(PREFIX + "lidar_link").id
        self._left = self.model.actuator(PREFIX + "fl_wheel_to_chassis_velocity").id
        self._right = self.model.actuator(PREFIX + "fr_wheel_to_chassis_velocity").id
        self._free_qpos = self.model.joint(PREFIX + "spawn").qposadr[0]
        self._settle()

    def _settle(self, seconds=1.0):
        for _ in range(int(seconds / self.model.opt.timestep)):
            mujoco.mj_step(self.model, self.data)
        self.data.time = 0.0

    @property
    def time(self) -> float:
        return float(self.data.time)

    def set_wheels(self, left: float, right: float):
        self.data.ctrl[self._left] = left
        self.data.ctrl[self._right] = right

    def step(self, seconds: float):
        for _ in range(max(1, round(seconds / self.model.opt.timestep))):
            mujoco.mj_step(self.model, self.data)

    def ground_truth_pose(self):
        """SIMULATION-ONLY localisation: a real rover cannot read this."""
        x, y = self.data.qpos[self._free_qpos:self._free_qpos + 2]
        w, qx, qy, qz = self.data.qpos[self._free_qpos + 3:self._free_qpos + 7]
        yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        return float(x), float(y), yaw

    def teleport(self, x: float, y: float, yaw: float = 0.0):
        """Test helper: place the rover before a test starts."""
        adr = self._free_qpos
        self.data.qpos[adr:adr + 2] = [x, y]
        self.data.qpos[adr + 3:adr + 7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        self._settle(0.3)

    def lidar_origin(self) -> np.ndarray:
        return self.data.xpos[self.lidar_body].copy()
