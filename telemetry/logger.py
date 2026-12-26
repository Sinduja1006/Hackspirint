"""Appends one JSON object per line. Works with no network."""
import json
from pathlib import Path


class JsonlLogger:
    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._file = open(path, "w", encoding="utf-8")

    def write(self, record: dict):
        self._file.write(json.dumps(record, allow_nan=False) + "\n")
        self._file.flush()

    def close(self):
        if not self._file.closed:
            self._file.close()
