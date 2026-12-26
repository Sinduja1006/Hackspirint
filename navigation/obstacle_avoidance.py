"""Remembers where the lidar has seen things, so the planner can route around them."""
import math


class ObstacleMap:
    """Assumes obstacles stay still; cells are never cleared (a known limitation)."""

    def __init__(self, resolution: float):
        self.resolution = resolution
        self.cells: set[tuple[int, int]] = set()

    def update(self, pose, scan) -> int:
        x, y, yaw = pose
        before = len(self.cells)
        lx, ly = x + 0.174 * math.cos(yaw), y + 0.174 * math.sin(yaw)
        angles, ranges = scan.hits()
        for angle, dist in zip(angles, ranges):
            if dist < 6.0:
                px, py = lx + dist * math.cos(yaw + angle), ly + dist * math.sin(yaw + angle)
                self.cells.add((round(px / self.resolution), round(py / self.resolution)))
        return len(self.cells) - before

    def points(self):
        return [(i * self.resolution, j * self.resolution) for i, j in self.cells]
