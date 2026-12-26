"""Keeps track of mission waypoints and return-to-base."""


class WaypointPlanner:
    def __init__(self, waypoints, base, return_home=True):
        self.base = tuple(base)
        self.targets = [tuple(p) for p in waypoints]
        if return_home:
            self.targets.append(self.base)
        self.index = 0
        self.reached: list = []
        self.skipped: list = []
        self.returning = False

    @property
    def current(self):
        return self.targets[self.index] if self.index < len(self.targets) else None

    def advance(self, reached=True):
        (self.reached if reached else self.skipped).append(self.current)
        self.index += 1

    def return_to_base(self):
        if not self.returning:
            self.targets = self.targets[:self.index] + [self.base]
            self.returning = True
