"""Turns a planned path into speed and turn-rate requests (feedback on measured heading)."""
import math


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class NavigationAdapter:
    LOOKAHEAD = 0.45

    def __init__(self, config):
        self.config = config

    def steer(self, pose, path) -> tuple[float, float]:
        x, y, yaw = pose
        nearest = min(range(len(path)), key=lambda i: math.dist((x, y), path[i]))
        del path[:nearest]
        target = next((p for p in path if math.dist((x, y), p) >= self.LOOKAHEAD), path[-1])
        error = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
        w = max(-self.config.max_turn_rate, min(self.config.max_turn_rate, 1.8 * error))
        if abs(error) > 0.45:
            return 0.0, w  # turn on the spot first
        distance = math.dist((x, y), path[-1])
        v = min(self.config.max_speed, 0.1 + 0.6 * distance) * math.cos(error)
        return v, w
