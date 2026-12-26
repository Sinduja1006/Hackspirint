# Test results

Generated 2026-12-26 05:31 UTC by `pytest`. Python 3.12.10, MuJoCo 4.2.0, Windows. All results are from LOCAL SIMULATION, not Cyberwave or hardware.

| Test | Initial conditions | Expected | Actual | Result |
|---|---|---|---|---|
| test_cyberwave_adapter_with_fake_client | FAKE client only, not the real service | playground, existing twin, speed capped; paid/live refused | playground, calls ['move_forward', 'stop'], speed sent 0.3 | PASS |
| test_original_export_unchanged | Checksums taken from the uploaded ZIP | all files identical | 11 files, 0 changed | PASS |
| test_01_forward | At spawn, facing +x | about 1.9 m forward, under 0.1 m sideways | 1.85 m forward, 0.002 m sideways | PASS |
| test_02_reverse | At spawn | about 1.9 m backward, under 0.1 m sideways | 1.85 m backward, 0.005 m sideways | PASS |
| test_03_turning | At spawn, IMU feedback | 90 degrees left and right, error under 5 degrees | errors 1.1 and 1.1 degrees | PASS |
| test_04_emergency_stop | Driving at 0.50 m/s | stopped within 0.5 s and stays stopped | stopped in 0.1 s, speed 2 s later 0.000 m/s | PASS |
| test_manual_keyboard_and_deadman | One UP key press, then nothing (simulated key events) | moves, stops by itself, X blocks further motion | moved 0.15 m, speed while held 0.29, after 0.001 m/s | PASS |
| test_05_imu_reading | Stationary, heading 1.000 rad | heading matches; gravity about 9.81 m/s^2 | yaw 1.000 rad, accel z 9.81 | PASS |
| test_09_waypoint_navigation | Spawn; 3 waypoints | all reached in order, each within 0.25 m | COMPLETE; errors [0.2, 0.19, 0.19] m in 17.3 s | PASS |
| test_10_return_to_base | Spawn; one waypoint then base | ends within 0.25 m of base | COMPLETE; 0.18 m from base | PASS |
| test_full_demo_mission | config/mission.json as shipped | COMPLETE, no contact, never in the wildlife zone | COMPLETE in 84.8 s; contacts 0; closest to zone 0.49 m; 3 alerts | PASS |
| test_06_lidar_distance | Facing the box from x=1 | range within 0.1 m of 2.33 m | 2.33 m | PASS |
| test_07_obstacle_detection | Box face 0.9 m ahead of rover centre | clearance about 0.63 m; box appears in map | clearance 0.63 m; 5 map cells on the box | PASS |
| test_safety_stop_before_collision | Driven straight at the box for 10 s (no planner) | stops with 0.2 m or more gap | gap 0.35 m, contact False | PASS |
| test_08_obstacle_avoidance | Box directly between start (4,2) and goal (4,6) | goes round, no contact, centre 0.45 m or more away | COMPLETE; contacts 0; closest 0.70 m | PASS |
| test_11_wildlife_zone_enforcement | Zone 3 m ahead; (a) driven at it, (b) waypoint inside it | stays outside; waypoint refused | (a) stopped 0.28 m outside; (b) PARTIAL, skipped 1 | PASS |
| test_uncertain_wildlife_triggers_estop | Low-confidence marker appears at 3 s | emergency stop | ESTOP at 3.1 s | PASS |
| test_12_hazard_detection | Simulated smoke zone on the route | smoke and fire-risk alerts, on entry only; rover avoids zone | ['fire_risk', 'smoke'], 2 alerts, first at (2.42, 0.0); mission COMPLETE | PASS |
| test_13_low_battery | Estimate 20.2% (and separately 4%) | warns, returns to base; 4% shuts down | warned at 23.1 s, COMPLETE 0.18 m from base, 2 target(s); 4% case: SHUTDOWN | PASS |
| test_15_missing_sensor_readings | Each sensor broken mid-drive, then restored | SAFE_STOP with no movement, then resumes | (state, drift m): {'lidar': ('SAFE_STOP', 0.001), 'imu': ('SAFE_STOP', 0.001), 'environment': ('SAFE_STOP', 0.001)}; all resumed | PASS |
| test_14_telemetry_logging | 40 s of the demo mission with logging | states, events and alerts readable from file | 200 states, 3 events, 3 alerts | PASS |
| test_16_offline_operation | Python network connections blocked | mission completes, no connection attempted | COMPLETE; 0 connection attempts | PASS |
| test_dashboard_renders | One logged run | page renders without errors | 0 errors, 6 status tiles | PASS |
| test_dashboard_stop_file | Mission running, stop file created (what the button does) | emergency stop | ESTOP | PASS |
