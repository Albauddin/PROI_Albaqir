# M0 — Development Environment

[Project overview](../README.md) · [Interactive Experiment Controller](gui-handover.md) · [Documentation index](README.md)

## Objective

Reconstruct the original university lab in a reproducible ROS 2 environment. A shared container and an ordered startup sequence let developers run the original TurtleBot3 mission without rebuilding a host ROS installation or coordinating multiple terminals.

## System Architecture

```mermaid
flowchart TB
    W[Windows 11] --> L[WSL2 with WSLg]
    L --> C
    H[Native Linux with X11] --> C
    subgraph C["Docker container proi_dev"]
        subgraph ROS["ROS 2 Humble"]
            S[Startup script] -->|Launch| G[Gazebo Classic with TurtleBot3]
            S -->|Bringup| N[Nav2 with AMCL]
            S -->|Interactive mode| E[Experiment controller]
            E -->|NavigateToPose| N
            N -->|Velocity commands| G
            G -->|Odometry and scan| N
            G -->|Odometry| F[KF, EKF and PF]
            E -.->|Launch selection| F
            E -.->|Manage window| R[RViz2]
            N -->|Map and paths| R
            F -->|Estimates| R
        end
    end
```

AMCL provides the map-to-odom transform. The experimental filters run alongside navigation. In automatic mode the startup script launches RViz2, all filters and the four-goal client directly.

## Development Environment

These versions were observed on the development machine. They are a reference for reproducing the setup, not minimum requirements.

| Component | Observed version or hardware |
|---|---|
| Container OS | Ubuntu 22.04.5 LTS |
| Robotics stack | ROS 2 Humble, Gazebo Classic 11.10.2 |
| Toolchain | Python 3.10.12, GCC 11.4.0 |
| Docker Desktop | 4.99.0 |
| Docker Engine | 29.9.3 |
| Docker Compose | 5.7.0 |
| Graphics | Mesa 23.2.1, OpenGL 4.2 |
| GPU | NVIDIA RTX 4060 Laptop GPU |

## Docker Infrastructure

The [Dockerfile](../Dockerfile) builds one image for all platforms. [Base Compose](../compose.yaml) mounts the repository at `/workspace/data`. The non-root `proi` user uses `HOST_UID` and `HOST_GID` to match host file ownership. [`.env.example`](../.env.example) documents defaults for these IDs, the ROS domain and robot model. An optional local `.env` supplies machine-specific values and stays out of Git.

- [WSL override](../compose.wsl.yaml) exposes WSLg, `/dev/dxg` and the WSL libraries. Mesa translates OpenGL calls through D3D12 for hardware rendering. The application requires no CUDA computation.
- [Linux override](../compose.linux.yaml) mounts the X11 socket and an authorization file selected by `PROI_XAUTHORITY`. It enables software rendering.
- Base Compose alone supports shell and build work without display forwarding. See the [quick start](../README.md#quick-start) for commands.

## Dependency Management

The [filters manifest](../src/filters/package.xml) changed `eigen3` to `eigen`. These names correspond to different layers of dependency resolution.

| Layer | Eigen identifier | Purpose |
|---|---|---|
| rosdep | `eigen` | Cross-platform dependency key in `package.xml` |
| Ubuntu APT | `libeigen3-dev` | Installs the development headers |
| [CMake](../src/filters/CMakeLists.txt) | `Eigen3` | Locates the installed library during configuration |

The [Python package manifest](../src/my_cool_project/package.xml) now declares `python3-setuptools` as its build tool. The export retains `ament_python` as the build type so colcon selects the correct build process.

## Startup Orchestration

[`start.launch.sh`](../start.launch.sh) runs localization first and waits for the map-to-odom transform before starting navigation in both demonstration modes. Separate Nav2 and RViz2 processes allow the GUI to replace RViz2 without restarting navigation.

```mermaid
sequenceDiagram
    participant S as Startup script
    participant G as Gazebo
    participant N as Nav2
    participant P as Initial pose publisher
    participant C as Controller GUI
    participant R as RViz2
    S->>G: Launch TurtleBot3 world
    G-->>S: Receive odometry and LiDAR data
    S->>N: Start localization with map and simulation time
    N-->>S: Map server and AMCL active
    S->>P: Start publisher
    P->>N: Publish initial pose once a subscriber connects
    N-->>S: Map to odom transform available
    S->>N: Start navigation
    S->>N: Query planner, controller and BT navigator
    N-->>S: Lifecycle states active
    alt Interactive
        S->>C: Start GUI
        C->>R: Open saved configuration
        C->>C: Wait for Start Demo and launch filters
        C->>N: Send waypoint goals
    else Automatic
        S->>S: Launch all filters
        S->>R: Open saved configuration
        S->>N: Run four-goal client
    end
```

Readiness checks poll for up to 90 seconds per condition. The [initial pose publisher](../src/my_cool_project/my_cool_project/initial_pose_publisher.py) waits for a subscriber on `/initialpose`. After a 20-second timeout, demonstrations warn and proceed to the transform check. Navigation evaluations abort. The stationary calibration path runs a standalone map server without AMCL or navigation.

Each session writes separate logs under `log/m0-startup.*`. Ctrl+C triggers process-group cleanup with SIGINT followed by SIGTERM after three seconds. Interactive mode also triggers cleanup when the GUI exits.

## Validation

| Area | Recorded evidence on WSL2 and WSLg |
|---|---|
| Build | Docker image built, all three ROS packages compiled and rosdep dependency check passed. |
| Simulation | Gazebo and TurtleBot3 launched with hardware-accelerated graphics. Odometry, LiDAR and IMU measurements were observed. |
| Localization | AMCL initialized and the map-to-odom transform was verified. |
| Navigation | Planner and controller became active. The developer confirmed the four-waypoint demonstration. |
| GUI | Controller tests and live simulation checks covered navigation controls, reset and filter selection. See [testing and validation](gui-handover.md#testing-and-validation). |

## Lessons Learned

### Making the environment portable

I already use isolated Docker environments for my projects.
What was different this time was separating the common Docker
configuration from platform-specific settings. This makes it
easier for other people to try the project on WSL2 or native Linux.

### Dependency management

Something I overlooked in the original implementation was that
a working project doesn't necessarily mean all its dependencies
are declared correctly. Rebuilding the environment and checking
it with rosdep exposed incorrect dependency names in package.xml.

### Startup synchronization

Initially, I used sleep delays between launching ROS components.
The problem was that waiting five seconds doesn't guarantee
that another subsystem is ready.

I replaced these assumptions with checks for sensor data,
subscriber availability and ROS 2 lifecycle states.

### Localization before navigation

I learned more about how Nav2 depends on localization.
Without an initialized AMCL pose and a valid map-to-odom
transformation, the navigation stack couldn't establish the
robot's global position and plan a path to the destination.

### GPU acceleration

I initially associated GPU acceleration with CUDA.
However, Gazebo and RViz2 can use hardware-accelerated OpenGL
without requiring CUDA for computation. This allowed me to
keep the development environment simpler.

## Known Limitations

Native Linux remains unverified. Both demo modes require a display. The tested route and GUI checks do not cover every experiment configuration. RViz2 can crash during shutdown or replacement. See [controller limitations](gui-handover.md#known-limitations) for diagnostics.
