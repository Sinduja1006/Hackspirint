"""Shared helpers. Every test records its conditions and measured result;
the table is written to documentation/TEST_RESULTS.md after each run."""
import datetime as dt
import platform
import sys
from pathlib import Path

import mujoco
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
RESULTS: dict = {}


@pytest.fixture
def record(request):
    def _record(initial: str, expected: str, actual: str):
        RESULTS[request.node.nodeid] = [initial, expected, actual, "not finished"]
    return _record


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    report = (yield).get_result()
    if report.when == "call" or report.failed or report.skipped:
        row = RESULTS.setdefault(item.nodeid, ["-", "-", "no measurement", ""])
        row[3] = "PASS" if report.passed else "SKIPPED" if report.skipped else "FAIL"


def pytest_sessionfinish(session):
    if not RESULTS:
        return
    lines = ["# Test results", "",
             f"Generated {dt.datetime.now(dt.timezone.utc):%Y-%m-%d %H:%M} UTC by `pytest`. "
             f"Python {platform.python_version()}, MuJoCo {mujoco.__version__}, {platform.system()}. "
             "All results are from LOCAL SIMULATION, not Cyberwave or hardware.", "",
             "| Test | Initial conditions | Expected | Actual | Result |", "|---|---|---|---|---|"]
    for node, row in RESULTS.items():
        lines.append("| " + " | ".join([node.split("::")[-1], *row]) + " |")
    (ROOT / "documentation" / "TEST_RESULTS.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
