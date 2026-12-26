"""Interface for wildlife detection. The only implementation here is SIMULATED markers."""
import math
from abc import ABC, abstractmethod
from dataclasses import dataclass


@dataclass
class Detection:
    name: str
    x: float
    y: float
    confidence: float
    radius: float = 1.0


class WildlifeDetector(ABC):
    """A future camera-based detector implements this same method."""

    @abstractmethod
    def detect(self, x: float, y: float, time_s: float) -> list[Detection]:
        ...


class SimulatedMarkerDetector(WildlifeDetector):
    """Reports artificial markers within range. This is NOT animal detection."""

    def __init__(self, markers: list, sensing_range: float = 4.0):
        self.markers, self.sensing_range = list(markers), sensing_range

    def detect(self, x, y, time_s):
        found = []
        for m in self.markers:
            if time_s >= m.get("appears_at_s", 0) and math.hypot(x - m["x"], y - m["y"]) <= self.sensing_range:
                found.append(Detection(m["name"], m["x"], m["y"], m.get("confidence", 1.0),
                                       m.get("radius", 1.0)))
        return found
