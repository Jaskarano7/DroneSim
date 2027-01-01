# DroneSim

A quadcopter simulator written from scratch in C++20 and DirectX 11, for learning.
No physics engine, ROS or PX4 yet.

## Features
- 6-DOF rigid body with RK4 at 500 Hz, motor lag and mixer
- Rate, attitude, altitude and position controllers
- Simulated gyro, accelerometer, magnetometer, barometer and GPS, with estimator
- Ground and box collisions, waypoint mission, CSV logging and plots
- Dear ImGui user interface with live parameters and graphs
- Editable boxes and waypoints, saved between runs
- Follow camera (position and heading) and fixed camera views

## Build and test (PowerShell)
```powershell
cmake -S . -B build -G "Visual Studio 18 2026" -A x64
cmake --build build --config Debug
ctest --test-dir build -C Debug --output-on-failure
.\build\Debug\DroneSim.exe
```

CMake downloads Dear ImGui v1.93.1 and ImPlot v1.1 on the first configure,
so that step needs Git and an internet connection.

## User interface
- Top toolbar: flight toggles, reset, camera views and help
- Bottom status bar: flight state and warnings
- Left panel: position, velocity, attitude and motor speeds
- Right panel, **Parameters** tab: live values with limits and "Reset to defaults"
  (not saved on exit)
- Right panel, **Scene** tab: add, remove, move and resize boxes; add, remove,
  move and reorder waypoints. Edit while disarmed.
- Bottom panel: 30 s graphs of truth, estimate and target

Boxes and waypoints are saved to `scene.txt` in the project folder.
"Restore original" brings back the default layout.

## Keys
| Key | Action |
|---|---|
| Up / Down | arm and take off / climb, descend, land |
| H | hold current height |
| W A S D | tilt, or move the target in position hold |
| Q / E | turn |
| P | position hold |
| M | waypoint mission |
| J | 1 m target step (test) |
| L | start / stop logging to FlightLogs |
| F | fly on truth / estimate |
| G | air drag on / off |
| R | reset flight |
| C | follow drone |
| N | follow drone heading |
| B | show / hide the estimate drone |
| 1 / 2 / 3 / 4 | view: home, top, side, back |
| Tab / T / V | right panel / telemetry / graphs |
| F1 | shortcut help |
| Esc | quit |

Mouse: left-drag orbits, right-drag pans (not while following), wheel zooms.

## Plots
```powershell
python tools\plot_log.py
python tools\step_response.py
```

## Results
Measured with the default parameters. Hover on estimate, drag on (RMS):

| | Estimation error | Tracking error |
|---|---|---|
| x, y | 0.11 m, 0.11 m | 0.10 m, 0.08 m |
| z | 0.02 m | 0.02 m |
| roll, pitch | 0.003 rad | |
| yaw | 0.001 rad | |

1 m step on truth:

| | Drag on | Drag off |
|---|---|---|
| Rise time | 6.1 s | 2.8 s |
| Settling (5 cm) | 8.9 s | 4.2 s |
| Overshoot | 0 % | 0 % |

## Frames
World: X East, Y North, Z up. Body: forward, left, up.
PX4 uses NED and forward-right-down: see `src/math/FrameConversion.h`.

## Known limits
- Flying on the estimate needs drag on.
- No obstacle avoidance.
- Mass, inertia and motor constants are made up.
- Simulated sensors have no vibration, magnetic disturbance or GPS drift.
