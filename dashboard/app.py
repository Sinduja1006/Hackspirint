"""Streamlit dashboard. Start with:  streamlit run dashboard/app.py"""
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import matplotlib.pyplot as plt
import streamlit as st

from config import RUNS_DIR
from telemetry.dashboard_data import list_runs, load_run

ESTOP_FILE = RUNS_DIR / "ESTOP"
st.set_page_config(page_title="WildGuard", layout="wide")
st.title("WildGuard rover monitor")
st.warning("SIMULATION DATA ONLY: environment values, wildlife zones, battery and position are "
           "simulated or estimated. No physical rover or sensor is connected.")

runs = list_runs(RUNS_DIR)
if not runs:
    st.info("No runs yet. In a terminal run:  python main.py demo mission")
    st.stop()

with st.sidebar:
    chosen = st.selectbox("Run", runs, format_func=lambda p: p.stem)
    live = st.toggle("Follow live (auto refresh)", value=False)
    if st.button("EMERGENCY STOP", type="primary", width="stretch"):
        RUNS_DIR.mkdir(exist_ok=True)
        ESTOP_FILE.touch()
    if ESTOP_FILE.exists():
        st.error("Stop requested")
        if st.button("Clear stop request"):
            ESTOP_FILE.unlink(missing_ok=True)
            st.rerun()
    st.caption("The button stops a locally running simulation only.")

run = load_run(chosen)
states = run["states"]
if not states:
    st.info("This run has no data yet.")
    st.stop()

index = len(states) - 1
if not live and len(states) > 1:
    index = st.slider("Replay position", 0, len(states) - 1, len(states) - 1)
s, mission = states[index], run["mission"]

cols = st.columns([2.2, 1.3, 1.2, 1.2, 1.4, 1.3])
cols[0].metric("Status", s["status"])
cols[1].metric("Position (m)", f"{s['x']:.1f}, {s['y']:.1f}")
cols[2].metric("Heading (deg)", f"{s['heading_deg']:.0f}")
cols[3].metric("Speed (m/s)", f"{s['speed']:.2f}")
cols[4].metric("Battery (estimate)", f"{s['battery_pct_estimate']:.1f}%")
cols[5].metric("Emergency stop", "ACTIVE" if s["emergency_stop"] else "off")
if s["note"]:
    st.info(s["note"])
st.progress(s["waypoints_done"] / max(1, s["waypoints_total"]),
            text=f"Mission: {s['waypoints_done']} of {s['waypoints_total']} targets reached; "
                 f"next {s['target']}")

left, right = st.columns([3, 2])
with left:
    st.subheader("Top-down map")
    fig, ax = plt.subplots(figsize=(8, 6.4))
    c = mission["corridor"]
    ax.add_patch(plt.Rectangle((c["x_min"], c["y_min"]), c["x_max"] - c["x_min"],
                               c["y_max"] - c["y_min"], fill=False, ls="--", color="gray"))
    for z in s["zones"]:
        hazard = z["name"].startswith("hazard")
        ax.add_patch(plt.Circle((z["x"], z["y"]), z["radius"], alpha=0.3,
                                color="red" if hazard else "green"))
        ax.text(z["x"], z["y"], z["name"], ha="center", fontsize=7)
    yaw = math.radians(s["heading_deg"])
    for k, dist in enumerate(s["lidar"]):
        if dist is not None and dist < 9.9:
            a = yaw - math.pi + k * 4 * 2 * math.pi / 360
            ax.plot(s["x"] + dist * math.cos(a), s["y"] + dist * math.sin(a), ".", color="black", ms=3)
    ax.plot([p["x"] for p in states[:index + 1]], [p["y"] for p in states[:index + 1]], color="blue")
    if s["path"]:
        ax.plot(*zip(*s["path"]), ":", color="orange")
    ax.plot(*zip(*mission["waypoints"]), "s", color="purple")
    ax.plot(*mission["base"], "k^", ms=9)
    ax.arrow(s["x"], s["y"], 0.4 * math.cos(yaw), 0.4 * math.sin(yaw), head_width=0.25, color="blue")
    ax.set_aspect("equal")
    ax.set_xlim(c["x_min"] - 0.5, c["x_max"] + 0.5)
    ax.set_ylim(c["y_min"] - 0.5, c["y_max"] + 0.5)
    st.pyplot(fig)
    plt.close(fig)
    st.caption("Blue: track. Orange: planned path. Black dots: simulated lidar. "
               "Green: wildlife no-go. Red: hazard. Squares: waypoints. Triangle: base.")
with right:
    st.subheader("Environment (SIMULATED)")
    st.table({"Reading": list(s["environment_SIMULATED"]),
              "Value": [str(v) for v in s["environment_SIMULATED"].values()]})
    nearest = s["nearest_obstacle_m"]
    st.write(f"Nearest obstacle (lidar): **{'none in range' if nearest is None else f'{nearest} m'}**")

st.subheader("Hazard alerts")
alerts = [a for a in run["alerts"] if a["t"] <= s["t"]]
if alerts:
    st.dataframe([{k: str(v) for k, v in a.items() if k != "type"} for a in alerts], hide_index=True)
else:
    st.write("None so far.")
with st.expander("Event log", expanded=True):
    for event in [e for e in run["events"] if e["t"] <= s["t"]][-12:]:
        st.text(f"{event['t']:7.1f}s  {event['text']}")

if live:
    time.sleep(1)
    st.rerun()
