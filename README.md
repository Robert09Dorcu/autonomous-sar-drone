# Autonomous Urban Search & Rescue Drone

Autonomous Search & Rescue system for a nano-quadrotor operating in a simulated urban environment. The drone plans its route, explores target zones, detects victims visually, and delivers medical kits — with zero manual piloting.

Built as a bachelor's thesis project at the Technical University "Gheorghe Asachi" of Iași, Faculty of Automatic Control and Computer Engineering.

![Demo](Demo_mission.gif)

---

## What it does

1. **Selects victims** — greedy nearest-neighbor prioritization across 3 of 6 available targets
2. **Builds a 2D obstacle map** — extracted automatically from the 3D Gazebo scene, with calibrated safety margins per object type
3. **Plans routes with Theta\*** — an any-angle pathfinding algorithm, computed offline before takeoff
4. **Explores with orbit sweep** — the drone circles the target zone with its camera always pointed at the center, an original exploration strategy (see below)
5. **Detects victims with YOLOv8n** — real-time inference at 30 FPS, running as a separate process
6. **Delivers a medkit** — guided approach using bounding-box size as a distance proxy, then a controlled descent

---

## Why this project is interesting

This isn't a toy simulation. It runs the **real Crazyflie firmware**, compiled for x86 and executed in Software-In-The-Loop (SITL) via [CrazySim](https://github.com/gtfactslab/CrazySim), integrated with Gazebo Garden. That means every bug found during development was a real firmware bug — not a quirk of a simplified physics model. Three of them required patching the firmware's C source directly:

- **Yaw wraparound at ±180°** — `send_hover_setpoint` with yawrate destabilized the internal PID controller when crossing the ±180° boundary. Fixed by switching to `send_position_setpoint` with incremental absolute yaw computed in Python.
- **NaN propagation in the Kalman filter** — a quaternion normalization in `mm_pose.c` divided by a near-zero value at yaw > 90°, corrupting the entire estimated state. Patched directly in the firmware's C source.
- **500ms firmware watchdog** — plain `time.sleep()` calls between mission phases exceeded the failsafe timeout and cut the motors. Solved with a `hover_hold()` function streaming setpoints at 50Hz during any pause.

---

## Architecture

```
fly_mission.py          ← main orchestrator
yolo_node.py             ← YOLO detection, separate process, IPC via flag files
start_mission.sh         ← launch script
modules/
    hlc_flight.py         ← low-level flight primitives (takeoff, land, hover_hold)
    mission_flight.py     ← smooth waypoint following with lookahead
    map_builder.py         ← 2D obstacle grid extraction from Gazebo scene
    theta_star.py          ← any-angle path planning
    exploration.py         ← orbit sweep + adaptive radius + YOLO gating
    drop_kit.py             ← medkit delivery sequence
```

**Stack:** Python 3 · CrazySim (Crazyflie firmware SITL) · Gazebo Garden · cflib/CRTP over UDP · YOLOv8n · Theta\* · Kalman filter (firmware-side)

---

## Orbit sweep — a small original contribution

Instead of exploring the target zone with a square spiral, the drone orbits it in a circle, with yaw recalculated at every waypoint to always face the zone's center:

```python
yaw_toward_center = atan2(cy - py, cx - px)
```

This guarantees the camera covers the interior of the search circle continuously — a square spiral's camera faces the direction of travel, which can point away from the target in corners. The orbit radius is adaptive (10 / 8 / 6 m), falling back to a smaller radius when obstacles block too many points on the outer circle.

<!-- ![orbit sweep diagram](docs/orbit_sweep.png) -->

---

## Path planning comparison

| Algorithm | Avg. waypoints | Avg. length | Avg. compute time |
|---|---|---|---|
| Dijkstra | 6.6 | 32.9 m | 180 ms |
| A\* | 6.6 | 32.9 m | 22 ms |
| Theta\* | 6.3 | 32.6 m | 993 ms |

Theta\* is chosen despite the higher compute time because planning happens **offline, before takeoff** — the ~1s cost is irrelevant against an 8–12 minute mission, while the resulting routes have ~10x fewer waypoints than a grid-constrained algorithm, producing noticeably smoother flight.

---

## Results

- **>85% success rate** in locating and delivering medkits across repeated test runs
- **~80% Real-Time Factor** in Gazebo (up from <30% before physics engine calibration)
- **30 FPS** YOLO inference sustained in parallel with the flight control loop (100Hz)

---

## Running it

Requires [CrazySim](https://github.com/gtfactslab/CrazySim) set up with Gazebo Garden on Ubuntu 22.04, an NVIDIA GPU (for YOLO inference), and Python 3.10+.

```bash
# Terminal 1 — launch the simulator
cd CrazySim/crazyflie-firmware
bash tools/crazyflie-simulation/simulator_files/gazebo/launch/sitl_singleagent.sh -m crazyflie -x -15 -y 0

# Terminal 2 — run the mission
cd CrazySim
source venv/bin/activate
bash start_mission.sh
```

---

## What's not here

This repository contains only the code written for this project — the mission logic, planning, exploration, and detection modules, plus the modified firmware file. It does not include CrazySim, Gazebo assets, or the Crazyflie firmware itself, which are external dependencies with their own repositories.

## Future work

- Validation on real Crazyflie 2.1 hardware with an AI-deck
- Multi-drone coordination (swarm search)
- Adaptive timeout based on planned route length
- YOLOv8n fine-tuning on scene-specific imagery

---

## Author

Robert-Gabriel Dorcu — Automatic Control and Computer Engineering, Technical University "Gheorghe Asachi" of Iași
