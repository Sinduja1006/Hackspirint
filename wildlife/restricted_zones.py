"""No-go circles and the monitoring corridor."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Zone:
    name: str
    x: float
    y: float
    radius: float

    def distance(self, x: float, y: float) -> float:
        """Distance to the zone edge (negative = inside)."""
        return math.hypot(x - self.x, y - self.y) - self.radius


class RestrictedZones:
    def __init__(self, zones: list, corridor: dict):
        self.zones = [Zone(z["name"], z["x"], z["y"], z["radius"]) for z in zones]
        self.corridor = corridor

    def add(self, zone: Zone):
        if zone.name not in {z.name for z in self.zones}:
            self.zones.append(zone)
            return True
        return False

    def nearest(self, x, y):
        return min(self.zones, key=lambda z: z.distance(x, y), default=None)

    def in_corridor(self, x, y, margin: float = 0.0) -> bool:
        c = self.corridor
        return (c["x_min"] + margin <= x <= c["x_max"] - margin
                and c["y_min"] + margin <= y <= c["y_max"] - margin)
