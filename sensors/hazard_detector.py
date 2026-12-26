"""Turns (simulated) readings into alerts using configurable thresholds."""
import datetime as dt
import math
from dataclasses import asdict, dataclass

# reading name: (hazard type, warning level, critical level). Illustrative demo values,
# NOT validated safety limits.
THRESHOLDS = {
    "smoke_ppm": ("smoke", 50, 150),
    "temperature_c": ("abnormal_temperature", 40, 55),
    "air_quality_index": ("poor_air_quality", 150, 300),
    "co2_ppm": ("co2_anomaly", 1000, 5000),
    "gas_ppm": ("gas_anomaly", 25, 100),
    "sound_db": ("acoustic_event", 75, 100),
}
ACTIONS = {"WARNING": "Log the location and ask a ranger to review",
           "CRITICAL": "Leave the area, do not re-enter, and notify a ranger"}


@dataclass
class Alert:
    alert_id: str
    timestamp: str
    location: tuple
    hazard_type: str
    severity: str
    sensor_source: str
    value: float
    recommended_action: str

    def to_dict(self):
        return asdict(self)


class HazardDetector:
    def __init__(self, thresholds=None):
        self.thresholds = thresholds or THRESHOLDS
        self.alerts: list[Alert] = []
        self._active: dict[str, str] = {}

    def _new(self, hazard, severity, sensor, value, location):
        alert = Alert(f"WG-{len(self.alerts) + 1:04d}",
                      dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds"),
                      (round(location[0], 2), round(location[1], 2)), hazard, severity,
                      f"SIMULATED:{sensor}", value, ACTIONS[severity])
        self.alerts.append(alert)
        return alert

    def evaluate(self, readings: dict, location) -> list[Alert]:
        """Return only NEW alerts (first entry, or severity changed)."""
        new, levels = [], {}
        for name, (hazard, warn, critical) in self.thresholds.items():
            value = readings.get(name)
            if value is None or not math.isfinite(value):
                continue
            severity = "CRITICAL" if value >= critical else "WARNING" if value >= warn else None
            if severity:
                levels[hazard] = (severity, name, value)
        smoke, heat = readings.get("smoke_ppm"), readings.get("temperature_c")
        if smoke is not None and heat is not None and smoke >= 50 and heat >= 35:
            levels["fire_risk"] = ("CRITICAL", "smoke_ppm+temperature_c", smoke)
        for hazard, (severity, sensor, value) in levels.items():
            if self._active.get(hazard) != severity:
                new.append(self._new(hazard, severity, sensor, value, location))
        self._active = {hazard: item[0] for hazard, item in levels.items()}
        return new
