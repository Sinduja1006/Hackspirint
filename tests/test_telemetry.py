import socket

from controllers.autonomous_controller import AutonomousController
from config import ROOT, load_mission
from telemetry.dashboard_data import list_runs, load_run


def test_14_telemetry_logging(record, tmp_path):
    r = AutonomousController(load_mission(), log_dir=tmp_path)
    r.run(40)
    run = load_run(list_runs(tmp_path)[0])
    s = run["states"][-1]
    record("40 s of the demo mission with logging", "states, events and alerts readable from file",
           f"{len(run['states'])} states, {len(run['events'])} events, {len(run['alerts'])} alerts")
    assert len(run["states"]) > 100 and run["events"] and run["alerts"]
    assert {"x", "y", "heading_deg", "battery_pct_estimate", "lidar", "imu", "emergency_stop"} <= s.keys()


def test_16_offline_operation(record, monkeypatch):
    attempts = []

    def blocked(*args, **kwargs):
        attempts.append(args)
        raise OSError("network disabled for test")

    monkeypatch.setattr(socket.socket, "connect", blocked)
    monkeypatch.setattr(socket, "getaddrinfo", blocked)
    state = AutonomousController(load_mission()).run(240)
    record("Python network connections blocked", "mission completes, no connection attempted",
           f"{state}; {len(attempts)} connection attempts")
    assert state == "COMPLETE" and not attempts


def test_dashboard_renders(record, monkeypatch, tmp_path):
    from streamlit.testing.v1 import AppTest
    import config

    monkeypatch.setattr(config, "RUNS_DIR", tmp_path)
    AutonomousController(load_mission(), log_dir=tmp_path).run(40)
    app = AppTest.from_file(str(ROOT / "dashboard" / "app.py"), default_timeout=60).run()
    record("One logged run", "page renders without errors",
           f"{len(app.exception)} errors, {len(app.metric)} status tiles")
    assert not app.exception and len(app.metric) == 6


def test_dashboard_stop_file(record, tmp_path):
    stop = tmp_path / "ESTOP"
    r = AutonomousController(load_mission(), estop_file=stop)
    for _ in range(60):
        r.step()
    stop.touch()
    r.step()
    record("Mission running, stop file created (what the button does)", "emergency stop", r.state)
    assert r.state == "ESTOP"
