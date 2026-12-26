"""SIMULATED environmental sensors: values come from zones in mission.json, not from hardware."""
import math

SOURCE = "SIMULATED"


class EnvironmentSimulator:
    def __init__(self, ambient: dict, zones: list):
        self.ambient, self.zones = dict(ambient), list(zones)
        self.failed = False

    def read(self, x: float, y: float) -> dict:
        if self.failed:
            return {key: None for key in self.ambient}
        readings = dict(self.ambient)
        for zone in self.zones:
            if math.hypot(x - zone["x"], y - zone["y"]) <= zone["radius"]:
                readings.update(zone["readings"])
        return readings
