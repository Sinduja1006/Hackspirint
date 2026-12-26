"""The control loop: sense -> decide -> safety check -> drive -> record."""
import math
from pathlib import Path

from config import RoverConfig, load_mission
from controllers.motor_controller import MotorController
from navigation.navigation_adapter import NavigationAdapter
from navigation.obstacle_avoidance import ObstacleMap
from navigation.path_planner import PathPlanner
from navigation.safety_controller import SafetyController
from navigation.waypoint_planner import WaypointPlanner
from power.battery import BatteryEstimator
from sensors.environment_simulator import EnvironmentSimulator
from sensors.hazard_detector import HazardDetector
from sensors.imu_reader import ImuReader
from sensors.lidar_simulator import LidarSimulator
from sensors.wildlife_detector import SimulatedMarkerDetector
from simulation.world import RoverWorld
from telemetry.telemetry_manager import TelemetryManager
from wildlife.restricted_zones import RestrictedZones, Zone
from wildlife.wildlife_safety import WildlifeSafety

FINISHED = {"COMPLETE", "PARTIAL", "SHUTDOWN", "ESTOP"}


class AutonomousController:
    def __init__(self, mission=None, config=None, log_dir=None, estop_file=None, return_home=True):
        self.config = c = config or RoverConfig()
        self.mission = m = mission or load_mission()
        self.world = RoverWorld()
        self.imu = ImuReader(self.world)
        self.lidar = LidarSimulator(self.world, c)
        self.environment = EnvironmentSimulator(m["ambient"], m["environment_zones"])
        self.hazards = HazardDetector()
        self.detector = SimulatedMarkerDetector(m["wildlife_markers"])
        self.zones = RestrictedZones(m["wildlife_zones"], m["corridor"])
        self.wildlife = WildlifeSafety(self.zones, c)
        self.safety = SafetyController(c, self.zones, self.wildlife)
        self.motors = MotorController(self.world, c)
        self.planner = PathPlanner(c, self.zones)
        self.navigator = NavigationAdapter(c)
        self.obstacles = ObstacleMap(c.grid_resolution)
        self.waypoints = WaypointPlanner(m["waypoints"], m["base"], return_home)
        self.battery = BatteryEstimator(c.battery_capacity_wh, m.get("battery_start_pct", 100))
        self.telemetry = TelemetryManager(log_dir, m)
        self.estop_file = Path(estop_file) if estop_file else None
        self.state, self.note, self.path, self.scan = "NAVIGATING", "", None, None
        self._tick, self._plan_age, self._blocked_ticks, self._recoveries = 0, 0, 0, 0
        self._reverse_ticks, self._fault_latched = 0, False
        self._best, self._stall = float("inf"), 0

    # ---------------------------------------------------------------- helpers
    def _event(self, text):
        self.telemetry.event(self.world.time, text)

    def emergency_stop(self, reason="operator"):
        self.motors.emergency_stop()
        self.state, self.note = "ESTOP", f"emergency stop: {reason}"
        self._event(self.note)

    def _finish(self, state, note):
        self.motors.stop()
        self.state, self.note = state, note
        self._event(f"{state}: {note}")

    def _next_target(self, reached):
        verb = "reached" if reached else "skipped (unreachable)"
        self._event(f"waypoint {self.waypoints.current} {verb}")
        self.waypoints.advance(reached)
        self.path, self._recoveries, self._stall, self._best = None, 0, 0, float("inf")

    def _recover(self):
        """Back off a little and replan; give up on the waypoint after three tries."""
        self._recoveries += 1
        self._event(f"recovery attempt {self._recoveries}")
        self.path, self._blocked_ticks, self._stall = None, 0, 0
        if self._recoveries > 3:
            self._next_target(reached=False)
        else:
            self._reverse_ticks = 20

    # ---------------------------------------------------------------- one step
    def step(self):
        c, dt = self.config, self.config.control_dt
        pose = self.world.ground_truth_pose()
        imu = self.imu.read()
        if imu.valid:
            pose = (pose[0], pose[1], imu.yaw)  # heading comes from the IMU
        if self._tick % 2 == 0 or self.scan is None:  # lidar at 10 Hz
            self.scan = self.lidar.scan()
        readings = self.environment.read(pose[0], pose[1])
        v = w = 0.0

        if self.estop_file and self.estop_file.exists() and self.state not in FINISHED:
            self.emergency_stop("dashboard button")

        if self.state not in FINISHED:
            v, w = self._decide(pose, imu, readings)
        if self.state not in FINISHED:
            v, w, safety_note = self.safety.filter(pose, v, w, self.scan, imu)
            self.note = safety_note
            if safety_note.startswith(("SAFE STOP", "obstacle", "zone stop", "corridor")):
                self.motors.v = 0.0
                if safety_note.startswith("SAFE STOP"):
                    self.motors.stop()
                self._blocked_ticks += 1
            else:
                self._blocked_ticks = 0
            self.motors.command(v, w, dt)
        else:
            self.motors.stop()

        self.world.step(dt)
        self.battery.update(self.motors.v, self.motors.w, dt)
        if self._tick % 4 == 0 or self.state in FINISHED:
            self.telemetry.record(self, self.world.ground_truth_pose(), imu, readings)
        self._tick += 1

    def _decide(self, pose, imu, readings):
        c = self.config
        x, y, _ = pose
        fault = self.safety.sensor_fault(self.scan, imu)
        if fault or any(value is None for value in readings.values()):
            reason = fault or "environment sensors missing"
            if not self._fault_latched:
                self._event(f"SAFE STOP: {reason}")
            self._fault_latched = True
            self.state = "SAFE_STOP"
            self.motors.stop()
            self.note = f"SAFE STOP: {reason}"
            return 0.0, 0.0
        if self._fault_latched:
            self._fault_latched, self.state, self.path = False, "NAVIGATING", None
            self._blocked_ticks, self._stall, self._best = 0, 0, float("inf")
            self._event("sensors recovered")

        uncertain, new_zones = self.wildlife.register(self.detector.detect(x, y, self.world.time))
        if uncertain:
            self.emergency_stop("uncertain wildlife detection")
            return 0.0, 0.0
        for name in new_zones:
            self._event(f"wildlife marker '{name}' seen: new no-go zone, replanning")
            self.path = None

        for alert in self.hazards.evaluate(readings, (x, y)):
            self.telemetry.alert(self.world.time, alert)
            if alert.severity == "CRITICAL":
                # Keep out of the area where the reading was taken.
                hx, hy = x + 0.5 * math.cos(pose[2]), y + 0.5 * math.sin(pose[2])
                if self.zones.add(Zone(f"hazard_{round(x)}_{round(y)}", hx, hy, 0.8)):
                    self.motors.stop()
                    self.path = None

        if self.battery.percent <= c.critical_battery_pct:
            self._finish("SHUTDOWN", "estimated battery critical")
            return 0.0, 0.0
        if self.battery.percent <= c.low_battery_pct and not self.waypoints.returning:
            self._event(f"low battery estimate ({self.battery.percent:.1f}%): returning to base")
            self.waypoints.return_to_base()
            self.path, self._best, self._stall = None, float("inf"), 0

        target = self.waypoints.current
        if target is None:
            done = not self.waypoints.skipped
            self._finish("COMPLETE" if done else "PARTIAL",
                         "mission finished" if done else "some waypoints were unreachable")
            return 0.0, 0.0
        if math.dist((x, y), target) <= c.waypoint_tolerance:
            self._next_target(reached=True)
            return 0.0, 0.0
        self.state = "RETURNING" if self.waypoints.returning or target == self.waypoints.base else "NAVIGATING"

        if self._tick % 2 == 0:
            self.obstacles.update(pose, self.scan)
        if self._reverse_ticks > 0:
            self._reverse_ticks -= 1
            return -0.15, 0.0

        self._plan_age += 1
        if self.path is None or self._plan_age >= 20:  # replan every second
            self.path = self.planner.plan((x, y), target, self.obstacles.points())
            self._plan_age = 0
            if self.path is None:
                self._event(f"no safe path to {target}")
                self._next_target(reached=False)
                return 0.0, 0.0

        remaining = sum(math.dist(a, b) for a, b in zip(self.path, self.path[1:]))
        if remaining < self._best - 0.15:
            self._best, self._stall = remaining, 0
        self._stall += 1
        if self._blocked_ticks > 40 or self._stall > 300:  # 2 s blocked or 15 s no progress
            self._best = float("inf")
            self._recover()
            return 0.0, 0.0
        return self.navigator.steer(pose, self.path)

    def run(self, max_seconds=240.0, on_step=None):
        while self.state not in FINISHED and self.world.time < max_seconds:
            self.step()
            if on_step:
                on_step(self)
        self.motors.stop()
        self.telemetry.close()
        return self.state
