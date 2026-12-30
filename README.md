# PROI — Probabilistic Mobile Robot Localization and Sensor Fusion

This project extends my Probabilistic Robotics university lab on a simulated TurtleBot3 Burger. The original demonstration compares a Kalman filter (KF), extended Kalman filter (EKF) and particle filter (PF) using artificially noisy measurements.

**M1 completed.** The [sensor models](docs/M1-sensor-modelling.md) estimate motion from wheel angles and map-frame pose from LiDAR scan matching. Stationary and four-waypoint experiments characterize their errors. The [operational calibration](config/sensor_uncertainty.yaml) is preliminary.

**M2 planned.** Fusing these inputs is the next milestone. The original filters still run separately. Nav2 uses AMCL for navigation.

## System architecture

```mermaid
flowchart TD
    G[Gazebo and TurtleBot3] -->|Scan and odometry| N[Nav2 with AMCL]
    N -->|Velocity| G
    G -->|Odometry| F[Original KF, EKF and PF]
    F --> V[RViz2]
    G -->|Joint angles| W[Wheel odometry]
    G -->|Laser scans| I[Scan-to-map ICP]
    M[Occupancy map] --> I
    W -->|Initial guess| I
    W -->|Motion| E[Evaluation and calibration]
    I -->|Map pose| E
    G -->|World-state reference| E
```

## Prerequisites

- Docker with the Compose plugin and a local checkout. Run commands from the repository root in a Linux shell. The container includes ROS 2 Humble.
- For any simulation run, use a graphical session. The tested setup uses Windows 11, Docker Desktop with WSL2 integration, WSLg and an NVIDIA GPU.

## Quick start

Set the host user and group, then choose **one** container configuration.

```bash
export HOST_UID=$(id -u) HOST_GID=$(id -g)
```

**Windows with WSL2 and WSLg · tested.** Run inside WSL. The override uses `/dev/dxg` and the WSL graphics libraries.

```bash
docker compose -f compose.yaml -f compose.wsl.yaml up -d --build proi
```

**Native Linux · unverified.** The override uses X11 and software rendering. In a desktop session with `DISPLAY` set, supply a readable Xauthority file containing the current display cookie.

```bash
export PROI_XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
test -r "$PROI_XAUTHORITY" && docker compose -f compose.yaml -f compose.linux.yaml up -d --build proi
```

**Headless container · build and test use only.** The base configuration omits display forwarding. The launcher requires a display.

```bash
docker compose -f compose.yaml up -d --build proi
```

**Build the workspace** for any of the configurations above.

```bash
docker exec proi_dev bash -c 'source /opt/ros/humble/setup.bash && cd /workspace/data && colcon build --symlink-install'
```

## Launch modes

Run one command at a time from the host. The first two modes open RViz2. Evaluation modes stop automatically after export.

| Mode | Docker command |
|---|---|
| Original four goals, all filters | `docker exec -it proi_dev ./start.launch.sh` |
| [Interactive controller](docs/gui-handover.md) | `docker exec -it proi_dev ./start.launch.sh --gui` |
| Wheel odometry against Gazebo | `docker exec -it proi_dev ./start.launch.sh --evaluate-wheel` |
| Wheel and [LiDAR ICP](analysis/lidar-evaluation.md) on the same route | `docker exec -it proi_dev ./start.launch.sh --evaluate-lidar` |

Use Ctrl+C for the automatic demo or **Quit** in the GUI. Standard evaluation outputs go to `analysis/results/latest/` and `analysis/results/lidar/latest/` respectively.

### Calibration runs

`PROI_LIDAR_EXPERIMENT` defaults to `mission`. For calibration, supply a **new** `PROI_CALIBRATION_RUN_DIR` for each run. The examples below use a fresh batch directory. Stationary duration defaults to 30 simulation seconds. Mission validation uses the four original goals.

```bash
batch="analysis/results/calibration/$(date +%Y%m%d_%H%M%S)"
docker exec -it -e PROI_LIDAR_EXPERIMENT=stationary \
  -e PROI_STATIONARY_DURATION_S=30 \
  -e PROI_CALIBRATION_RUN_DIR="$batch/stationary/run_01" \
  proi_dev ./start.launch.sh --evaluate-lidar
docker exec -it -e PROI_LIDAR_EXPERIMENT=mission_validation \
  -e PROI_CALIBRATION_RUN_DIR="$batch/mission_validation/run_01" \
  proi_dev ./start.launch.sh --evaluate-lidar
```

Repeat with `run_02` and so on in the same batch. See [calibration and model export](docs/M1-sensor-modelling.md#calibration-and-model-export) for the recorded protocol and summary commands.

## Milestones

| Milestone | Documentation | Status |
|---|---|---|
| M0 | [Development Environment](docs/M0-development-environment.md) | Implemented |
| M1 | [Sensor Modelling](docs/M1-sensor-modelling.md) | Completed |
| M2 | [Sensor Fusion](docs/M2-sensor-fusion.md) | Planned |
| M3 | [Experimental Evaluation](docs/M3-experimental-evaluation.md) | Planned |
| M4 | [Finalization](docs/M4-finalization.md) | Planned |

## Additional documentation

- [Interactive Experiment Controller](docs/gui-handover.md)
- [Original laboratory plots and videos](docs/historical-results.md)
- [Documentation index](docs/README.md)
