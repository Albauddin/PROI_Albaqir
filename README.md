# PROI — Probabilistic Mobile Robot Localization and Sensor Fusion

This project extends my Probabilistic Robotics university laboratory project. It compares the Kalman Filter (KF), Extended Kalman Filter (EKF) and Particle Filter (PF) on a simulated TurtleBot3 Burger following a four-waypoint route.

**Implemented in M0.** The original estimators use simulated measurements with artificial noise. A Docker environment, readiness checks and an interactive controller make it possible to repeat the route and compare estimates in RViz2. Nav2 uses AMCL for localization throughout.

**M1 in progress.** [Wheel odometry and its initial validation](docs/M1-sensor-modelling.md) are implemented. LiDAR modelling and uncertainty characterization are next. Sensor fusion and comparative evaluation remain planned.

## System architecture

```mermaid
flowchart TD
    D[Automatic demo or GUI] -->|Goals| N[Nav2 with AMCL]
    N -->|Velocity| G[Gazebo and TurtleBot3]
    G -->|Scan and odometry| N
    G -->|Odometry| F[KF, EKF and PF]
    F -->|Estimates| R[RViz2]
    N -->|Map and paths| R
```

## Prerequisites

- Docker with the Compose plugin and a local checkout. Run commands from the repository root in a Linux shell. The container includes ROS 2 Humble.
- For either demonstration, use a graphical session. The tested setup uses Windows 11, Docker Desktop with WSL2 integration, WSLg and an NVIDIA GPU.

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

**Headless container · build and test use only.** The base configuration omits display forwarding. Neither demonstration supports headless startup.

```bash
docker compose -f compose.yaml up -d --build proi
```

**Build the workspace** for any of the configurations above.

```bash
docker exec proi_dev bash -c 'source /opt/ros/humble/setup.bash && cd /workspace/data && colcon build --symlink-install'
```

## Demonstrations

Run one session at a time. Both modes start Gazebo, initialize Nav2 localization and open RViz2.

**Automatic** runs the original route with all three filters. Press Ctrl+C to shut down.

```bash
docker exec -it proi_dev bash -c 'cd /workspace/data && ./start.launch.sh'
```

**Interactive** waits for a filter selection and **Start Demo**. Use **New Experiment** between runs and **Quit** to close the session.

```bash
docker exec -it proi_dev bash -c 'cd /workspace/data && ./start.launch.sh --gui'
```

## Milestones

| Milestone | Documentation | Status |
|---|---|---|
| M0 | [Development Environment](docs/M0-development-environment.md) | Implemented |
| M1 | [Sensor Modelling](docs/M1-sensor-modelling.md) | In progress |
| M2 | [Sensor Fusion](docs/M2-sensor-fusion.md) | Planned |
| M3 | [Experimental Evaluation](docs/M3-experimental-evaluation.md) | Planned |
| M4 | [Finalization](docs/M4-finalization.md) | Planned |

## Additional documentation

- [Interactive Experiment Controller](docs/gui-handover.md)
- [Original laboratory plots and videos](docs/historical-results.md)
- [Documentation index](docs/README.md)
