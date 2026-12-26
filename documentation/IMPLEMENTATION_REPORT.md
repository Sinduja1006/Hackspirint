# WildGuard implementation report (26 December 2026)

## How it works

Twenty times a second the rover: reads its sensors, picks the next move along an A* path,
passes that move through the safety controller, drives the wheels, and logs what happened.
The safety controller has the last word: missing data, an obstacle, a no-go zone or the
corridor edge stops the movement.

## Implemented and tested in local simulation

Tested with Python 3.10 + MuJoCo 3.17.0 (fresh install) and Python 3.13 + MuJoCo 4.2.0, on Linux only.
Windows and Mac are untested.

Manual and autonomous driving, smooth acceleration, IMU heading correction, waypoints,
return to base, path planning around obstacles, recovery, corridor limit, simulated 360-degree
lidar, simulated environment sensors and alerts, wildlife no-go zones, emergency stop,
battery estimate, logging, dashboard, offline run. Measured values: `TEST_RESULTS.md`.

The keyboard window was also checked once with real key presses on a virtual Linux screen
(the rover drove 1.3 m). The check script crashed on exit there (segmentation fault),
probably the virtual graphics. Check that the window closes cleanly on your computer.

## Limitations: say these if a judge asks

| Area | Limitation |
|---|---|
| Position | Read directly from the simulator. A real rover needs GPS, odometry or SLAM |
| Sensors | Lidar is ray casting; smoke, gas, temperature and the rest are values from a file |
| Lidar height | About 32 cm above ground: lower objects, including small animals, are invisible |
| Wildlife | Artificial markers only. Nothing detects real animals |
| Obstacle map | Assumes obstacles do not move; it never erases them |
| Battery | Power figures are assumptions; only the 294 Wh capacity is from Cyberwave's catalogue |
| Hazard limits | Illustrative numbers, not validated safety thresholds |
| Manual mode | Obstacle, zone and corridor protection, but no alerts or logging; no live wildlife detection |
| Emergency stop | Software only; the dashboard button works on the local simulation only |
| Terrain | Tested on the flat slab of the export only |

## Not done

- Run on Cyberwave (needs your account and API key). The adapter was tested with a fake client.
- Camera-trap animal identification and health profiles (part A). It is a separate
  computer-vision project and needs animal image data.
- Thermal camera (placeholder only) and noise measurement.
- GitHub upload.

## Three-minute demo

1. Show the dashboard and say it is all simulation.
2. `python main.py demo mission --viewer`: the rover drives its route around the box.
   In the dashboard, turn on "Follow live" to show the smoke alert and reroute.
3. `python main.py demo wildlife`: the rover gives up a waypoint rather than approach an animal.
4. Run the mission again and press EMERGENCY STOP in the dashboard.
5. Show `TEST_RESULTS.md`, then name two limitations yourself (position, wildlife detection).
