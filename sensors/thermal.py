"""Placeholder for a future thermal camera. The model has none, so no readings are produced."""


class ThermalCamera:
    available = False

    def read(self):
        return None  # never invent thermal data
