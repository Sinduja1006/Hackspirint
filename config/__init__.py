"""All tunable numbers live here (plus config/mission.json)."""
import copy
import json
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MODEL_PATH = ROOT / "simulation" / "cyberwave_export" / "mujoco_scene.xml"
MISSION_PATH = ROOT / "config" / "mission.json"
RUNS_DIR = ROOT / "runs"


@dataclass(frozen=True)
class RoverConfig:
    wheel_radius: float = 0.127          # m, Cyberwave catalogue
    wheel_separation: float = 0.36       # m, geometric
    effective_separation: float = 0.77   # m, measured in MuJoCo (wheels skid when turning)
    max_wheel_speed: float = 19.69       # rad/s, motor limit in the XML
    max_speed: float = 0.5               # m/s, deliberately slow near wildlife
    max_turn_rate: float = 1.0           # rad/s
    max_accel: float = 0.6               # m/s^2
    max_turn_accel: float = 2.0          # rad/s^2
    control_dt: float = 0.05             # s (20 Hz)

    lidar_rays: int = 360
    lidar_min_range: float = 0.15
    lidar_max_range: float = 10.0
    max_missing_fraction: float = 0.2    # more bad rays than this = unsafe

    front_extent: float = 0.27           # m, rover centre to front/rear edge
    half_width: float = 0.23
    stop_margin: float = 0.35            # m of free space required ahead
    plan_clearance: float = 0.65         # m the planner keeps from obstacles
    grid_resolution: float = 0.2
    waypoint_tolerance: float = 0.2
    wildlife_caution: float = 1.0        # slow down inside zone radius + this
    wildlife_min_confidence: float = 0.6
    max_tilt_deg: float = 20.0

    battery_capacity_wh: float = 294.0   # Cyberwave catalogue value
    low_battery_pct: float = 20.0
    critical_battery_pct: float = 5.0


def load_mission(path=MISSION_PATH) -> dict:
    with open(path, encoding="utf-8") as handle:
        return copy.deepcopy(json.load(handle))
