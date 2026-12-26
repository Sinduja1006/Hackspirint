"""Wildlife rules: never approach; slow when near; stop if too close or unsure."""
import math

from wildlife.restricted_zones import Zone


class WildlifeSafety:
    MARGIN = 0.3  # m outside a zone edge at which motion toward it is refused

    def __init__(self, zones, config):
        self.zones, self.config = zones, config

    def register(self, detections) -> tuple[bool, list]:
        """Returns (uncertain?, names of newly added zones). Uncertain sightings stop the rover."""
        uncertain, added = False, []
        for d in detections:
            if not math.isfinite(d.confidence) or d.confidence < self.config.wildlife_min_confidence:
                uncertain = True
            if self.zones.add(Zone(d.name, d.x, d.y, d.radius)):
                added.append(d.name)
        return uncertain, added

    def limit(self, pose, v: float, w: float) -> tuple[float, float, str]:
        x, y, yaw = pose
        zone = self.zones.nearest(x, y)
        if zone is None:
            return v, w, ""
        gap = zone.distance(x, y)
        ahead = (x + 0.3 * math.cos(yaw) * (1 if v >= 0 else -1),
                 y + 0.3 * math.sin(yaw) * (1 if v >= 0 else -1))
        approaching = v != 0 and zone.distance(*ahead) < gap
        if gap < self.MARGIN and approaching:
            return 0.0, w, f"zone stop: {zone.name}"
        if gap < self.config.wildlife_caution:
            v = max(-0.25, min(0.25, v))
            return v, w, f"zone caution: {zone.name}"
        return v, w, ""
