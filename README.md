# AVA-ROBOTICS v0.6

**Autonomous mobile robotics simulation â€” perception, planning and control.**

AVA-ROBOTICS extends [AVA-NAV](https://github.com/AlphaVonAntraxia/AVA-NAV) from discrete path planning into a closed-loop virtual robot. It combines the original A* and Dijkstra planner, simulated 360Â° LiDAR, incremental mapping, differential-drive kinematics, PID waypoint tracking and reactive replanning in a 2D environment. No electronics, hardware, ROS installation or GPU is required.

![Simulator screenshot showing a dynamic-obstacle replan](docs/simulator.png)

## Quick start (Windows PowerShell)

Use Python 3.12 (the tested version); Python 3.13 may also work but has not been tested. Extract this ZIP into a new directory, not into AVA-NAV.

```powershell
cd "$HOME\Downloads\AVA-ROBOTICS-v0.6\AVA-ROBOTICS"
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe main.py
```

Adjust the first path to the extracted folder containing `main.py`. If `py -3.12` fails, install Python 3.12 from python.org or use an existing compatible Python installation. These commands avoid PowerShell activation-policy issues. Keep the existing AVA-NAV directory and Git repository separate.

### Controls

| Key | Action |
|---|---|
| Space | Pause/resume |
| R | Restart the same mission |
| N | Next seed |
| A | Switch planner and restart |
| 1 / 2 / 3 | Open / static / dynamic scenario |
| L | Toggle LiDAR rays |
| M | Toggle undiscovered static obstacles (debug overlay) |
| F | Cycle 1Ã— / 2Ã— / 4Ã— speed |
| Esc | Quit |

Dark cells are unknown, blue-gray cells are observed free space, gray blocks are mapped walls. Green is the remaining planned route, cyan is actual travel, red is the actual moving obstacle (for visualization only), and gold outlines are currently sensed moving blocks.

## Architecture

```mermaid
flowchart TD
 W[Seeded virtual environment] --> S[Virtual LiDAR]
 S --> M[Occupancy map]
 M --> P[AVA-NAV A* or Dijkstra]
 P --> C[PID heading + proportional speed]
 C --> R[Differential-drive kinematics]
 R --> S
 W --> E[Collision evaluator]
 R --> E
 E --> B[Mission metrics]
 P --> B
```

| Module | Function |
|---|---|
| `ava_robotics/planner.py` | Unmodified, MIT-licensed AVA-NAV planner |
| `ava_robotics/world.py` | Seeded 22Ã—16 m grid, discrete moving obstacles, circle-square overlap |
| `ava_robotics/perception.py` | Ideal 96-ray LiDAR, 5 m range, static/free/current dynamic occupancy |
| `ava_robotics/physics.py` | Exact constant-wheel-velocity differential-drive arcs, PID heading control |
| `ava_robotics/simulation.py` | 20 Hz simulation, 5 Hz scans, waypoint following and replanning |
| `ava_robotics/ui.py` | Pygame dashboard and interactive controls |
| `benchmark.py` | Paired seeded missions, success and computational metrics |
| `generate_graphs.py` | Reproducible plots from the CSV summaries |
| `tests/test_robotics.py` | Unit and end-to-end tests |

### Engineering model

Each grid cell represents one metre. A* uses Manhattan distance on a four-connected, unit-cost grid; Dijkstra uses zero heuristic. Both compute shortest paths given the currently available occupancy information, not necessarily the true unknown map. Unknown cells are optimistically traversable. Static sensor hits persist, while moving obstacle detections are refreshed each scan. The planner receives the union of mapped static and currently observed dynamic obstacles, rather than the world's full obstacle list.

The robot uses a 0.40 m wheelbase and a circular collision footprint of radius 0.22 m. Wheel commands are linear wheel velocities:

- Forward speed: `v = (v_right + v_left)/2`.
- Angular speed: `omega = (v_right - v_left)/wheelbase`.
- Pose: `dx/dt = v*cos(theta)`, `dy/dt = v*sin(theta)`, `dtheta/dt = omega`.

Heading error is wrapped to [-pi, pi). A saturated PID controller (Kp=4.2, Ki=0.05, Kd=0.12) sets angular speed. Forward speed scales with distance and heading alignment; the robot rotates before sharp turns. The wheel commands are limited to 2.2 m/s. The controller resets its integral when advancing or replanning. The simulator checks footprint intersections independently of the planner.

When a new LiDAR scan reveals an obstacle on the remaining path, the robot replans from its current grid cell. It recentres before continuing if needed. A failed plan triggers periodic retries, not a false success. A mission ends at a 0.075 m goal tolerance, collision, or 100 s simulated timeout.

## Verification and experiments

Run the full test suite (standard library unittest):

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
```

Run a specific scenario:

```powershell
.\.venv\Scripts\python.exe main.py --seed 42 --scenario dynamic --algorithm astar
```

Generate new benchmark data and graphs:

```powershell
.\.venv\Scripts\python.exe benchmark.py --seeds 10 --start-seed 42
.\.venv\Scripts\python.exe generate_graphs.py
```

The delivered files were generated on Python 3.12.16, pygame-ce 2.5.9. All 15 tests passed. A headless Pygame smoke test rendered 100 steps and saved the screenshot above. The interactive Windows GUI, all 15 automated tests, and all 60 benchmark missions were independently reproduced on Windows 11 using Python 3.14.

### Baseline benchmark (60 missions)

10 seeds (42â€“51) Ã— 3 scenario types Ã— 2 planners. Each planner receives the same seed and world scenario. Open maps are identical across seeds; their runs check baseline repeatability rather than independent map diversity. Static and dynamic maps vary by seed. Success is goal reached without a collision before timeout. Expanded nodes, coverage and replans are averaged over all missions, including failures; completion time and distance use successful runs only.

| Scenario | A* success | Dijkstra success | A* mean expanded | Dijkstra mean expanded |
|---|---:|---:|---:|---:|
| Open | 10/10 | 10/10 | 280.0 | 348.0 |
| Static | 10/10 | 10/10 | 618.0 | 1,019.1 |
| Dynamic | 8/10 | 8/10 | 938.2 | 1,594.1 |

**56/60 missions succeeded overall.** Both planners had two collisions in dynamic environments; neither timed out in this benchmark. Dynamic replanning averaged 1.5 directly moving-triggered replans per A* mission and 1.3 per Dijkstra mission. A* expanded fewer nodes on average in all three scenarios; this does not establish a universal time or reliability advantage. Planning wall-clock times are machine-dependent. The experiment is small and is not real-world validation.

![Success rate](docs/graphs/success_rate.png)
![Expanded nodes](docs/graphs/expanded_nodes.png)
![Replanning effort](docs/graphs/replans.png)
![Dynamic-triggered replans](docs/graphs/dynamic_replans.png)
![Completion time](docs/graphs/completion_time.png)
![Map coverage](docs/graphs/map_coverage.png)

Raw results: [benchmark_runs.csv](results/benchmark_runs.csv) and [benchmark_summary.csv](results/benchmark_summary.csv). Test logs and headless-render logs are also included. Fixed seeds and fixed timesteps make the non-timing results reproducible; exact wall-clock measurements can differ. The tracking-error field estimates lateral distance to the current commanded line segment (not error against a time-parameterized ground-truth trajectory).

## Scope and limitations

This is an educational, AI-assisted simulation prototype, not a hardware-tested autonomous robot or a safety-certified controller.

- Perfect pose and ideal range sensing; no odometry drift, sensor noise, SLAM or probabilistic localization.
- Dynamic obstacle classification is supplied by the idealized virtual sensor; real LiDAR does not inherently classify moving objects.
- Moving obstacles shift between grid cells at fixed intervals; no prediction of future motion or velocity obstacles.
- Optimistic planning may route through unknown blocked space, causing detours. Four measured collisions illustrate the current reactive controller's limitations.
- A simple occupancy map, not probabilistic log-odds. Current moving detections expire each scan.
- The model includes kinematics, not actuator dynamics, wheel slip, torque, battery or electrical circuits.
- Collision checking at the fixed timestep is approximate and not a formal continuous-time safety guarantee.

### Roadmap

- v0.1â€“v0.6: environment, planning, control, perception, dynamic replanning, evaluation (implemented).
- v0.7: noisy sensing, motion uncertainty, improved occupancy confidence.
- v0.8: odometry and localization.
- v0.9: predictive avoidance, exploration, improved local planning.
- v1.0: broader scenario coverage and end-to-end validation.

## Provenance

The existing AVA-NAV repository is preserved. Its planner was copied unchanged from `main/planner.py` at blob SHA `77cc54fb36832bb42a73af683321f5b3fa4e9c15`, with the original MIT license. The new modules are an AI-assisted extension prepared for Aryan Sahani to review, run, modify and learn from. No new repository has been published automatically. Keep descriptions of personal contribution accurate when using this work in applications.

