"""Reads run logs for the dashboard. Tolerates a half-written last line."""
import json
from pathlib import Path


def list_runs(runs_dir) -> list[Path]:
    return sorted(Path(runs_dir).glob("run_*.jsonl"), reverse=True)


def load_run(path) -> dict:
    run = {"mission": {}, "states": [], "events": [], "alerts": []}
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if record["type"] == "mission":
                run["mission"] = record["data"]
            else:
                run[record["type"] + "s"].append(record)
    return run
