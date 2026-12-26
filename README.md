# WildGuard – Wildlife Intelligence Rover

An autonomous environmental-monitoring rover simulation designed to support wildlife conservation.

## Project Goals
- Monitor environmental conditions.
- Detect potential environmental hazards.
- Navigate designated monitoring areas.
- Operate quietly to minimize disturbance to wildlife.
- Support wildlife monitoring through AI-assisted analysis.

## Development Status
Currently in the simulation and prototype development stage.

## Technology
- Cyberwave Simulation
- GitHub
- AI-assisted environmental monitoring

---

## Local prototype (MuJoCo simulation)

A Python application that drives the exported Cyberwave rover in MuJoCo on your own computer.
Everything here is **simulation**: no physical rover, sensor or animal is involved, and it has
not been run on the Cyberwave service.

![Dashboard](documentation/images/dashboard.png)

### Setup (once)

Needs Python 3.10 or newer. Open a terminal in this folder.

Windows (PowerShell):

    py -m venv .venv
    .venv\Scripts\python -m pip install -r requirements.txt
    .venv\Scripts\Activate.ps1

If PowerShell blocks the last line, use Command Prompt and run `.venv\Scripts\activate.bat`.

Mac or Linux:

    python3 -m venv .venv
    source .venv/bin/activate
    pip install -r requirements.txt

### Run

| Command | What you see |
|---|---|
| `python main.py check` | Confirms the model loads |
| `python main.py manual` | 3D window, keyboard driving |
| `python main.py demo mission --viewer` | Autonomous mission in 3D, at real speed |
| `python main.py demo mission --realtime` | Same without 3D; use it with the dashboard's "Follow live" |
| `python main.py demo wildlife` | An animal marker on a waypoint: the rover refuses to approach |
| `python main.py demo uncertain` | Doubtful detection: emergency stop |
| `python main.py demo lowbattery` | Low estimate: returns to base |
| `python main.py demo sensorfail` | Lidar drops out: stops, then resumes |
| `streamlit run dashboard/app.py` | Dashboard at http://localhost:8501 |

**Mac:** for anything that opens a 3D window, type `mjpython` instead of `python`.

Keys in manual mode (click the 3D window first): arrows drive and turn, Space stops,
X is emergency stop, R resets it, `-` and `=` change speed. Each press moves for 0.6 s.
Some keys also switch display options in the MuJoCo window; this does not affect the rover.

### Test

    pytest

Results are rewritten to `documentation/TEST_RESULTS.md`.

### Change the mission

Edit `config/mission.json` (waypoints, corridor, wildlife zones, hazard zones, start battery).
Speeds and safety distances are in `config/__init__.py`.

### Folders

| Folder | Contents |
|---|---|
| `simulation/` | Original Cyberwave export (unchanged) and the model loader |
| `controllers/` | Motors, keyboard driving, autonomous mission loop |
| `navigation/` | Path planner, steering, obstacle map, safety controller |
| `sensors/` | IMU, simulated lidar, environment, hazards, wildlife interface, thermal placeholder |
| `wildlife/` | No-go zones and approach rules |
| `power/` | Battery estimate |
| `telemetry/`, `dashboard/` | Logs and the web page |
| `integration/` | Optional Cyberwave adapter |

### Cyberwave (optional, untested against the real service)

    python -m integration.cyberwave_adapter            # dry run: sends nothing

To send three short moves to your existing rover in the free `playground` mode:

    pip install -r requirements-cyberwave.txt
    export CYBERWAVE_API_KEY=...        # PowerShell: $env:CYBERWAVE_API_KEY="..."
    python -m integration.cyberwave_adapter --send

Never commit the key. The adapter refuses the billed `simulation` mode and `live` hardware.
