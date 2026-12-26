"""ESTIMATED battery. The export has no battery model; this is arithmetic, not telemetry."""


class BatteryEstimator:
    IDLE_W = 25.0        # assumed: computer + sensors
    DRIVE_W_PER_MS = 120.0   # assumed: extra watts per m/s
    TURN_W_PER_RADS = 60.0   # assumed: extra watts per rad/s (skid turning)

    def __init__(self, capacity_wh: float, start_pct: float = 100.0):
        self.capacity_wh = capacity_wh
        self.energy_wh = capacity_wh * start_pct / 100.0
        self.used_wh = 0.0

    @property
    def percent(self) -> float:
        return 100.0 * self.energy_wh / self.capacity_wh

    def update(self, v: float, w: float, dt: float) -> float:
        watts = self.IDLE_W + self.DRIVE_W_PER_MS * abs(v) + self.TURN_W_PER_RADS * abs(w)
        spent = watts * dt / 3600.0
        self.used_wh += spent
        self.energy_wh = max(0.0, self.energy_wh - spent)
        return self.percent
