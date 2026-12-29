# Interactive Experiment Controller

[Project overview](../README.md) · [Development environment](M0-development-environment.md) · [Documentation index](README.md)

## Objective

Use the PyQt5 controller to run the same TurtleBot3 mission with different state estimators. The GUI controls navigation, filter selection and experiment reset while Gazebo and Nav2 stay running between trials.

## Architecture

```mermaid
flowchart LR
    S[Startup script] -->|Launch| Q[PyQt5 window]
    Q -->|Commands and timer| C[ROS 2 controller]
    C -->|NavigateToPose and cancel| N[Nav2]
    N -->|Feedback and result| C
    C -->|Launch or stop| F[Selected filters]
    C -->|Reset world| G[Gazebo]
    C -->|Set initial pose| A[AMCL]
    A -->|Localization| N
    G -->|Odometry| F
    G -->|Odometry| C
    A -->|Pose| C
    Q -->|Manage process| R[RViz2]
    F -->|Estimates| R
```

The [Qt window](../src/my_cool_project/my_cool_project/demo_gui.py) uses a 20 ms timer to call `rclpy.spin_once` with zero timeout and advance the [controller](../src/my_cool_project/my_cool_project/demo_controller.py). The controller sends one map-frame pose at a time through `/navigate_to_pose`. It tracks acceptance, result and cancellation futures separately. Feedback must match the current goal ID. Successful waypoints are separated by two seconds.

The [startup script](../start.launch.sh) waits for the GUI process. It passes `PROI_RVIZ_CONFIG` and `PROI_RVIZ_LOG` so the GUI can manage RViz2. Running `ros2 run my_cool_project demo_gui` independently in a sourced container assumes an existing stack. Quit then leaves external processes running, but New Experiment still resets the connected Gazebo world.

## Controller interface

After the [workspace build](../README.md#quick-start), launch from the repository root.

```bash
docker exec -it proi_dev bash -c 'cd /workspace/data && ./start.launch.sh --gui'
```

Select a filter and mission. The status area shows the state, waypoint number and total, elapsed wall time, remaining distance and outcome.

| Control | Behavior |
|---|---|
| Start Demo | Checks Nav2 availability, launches the selection and waits for filter nodes before sending a goal. |
| Pause | Requests cancellation. Gazebo, filters and elapsed time continue. |
| Resume | Resends the interrupted waypoint, or continues to the next if the previous goal succeeded during cancellation. |
| Stop | Ends navigation and stops the filter launch. Keeps the simulator available. |
| New Experiment | Clears progress, restores the starting pose and refreshes the managed RViz window. |
| Quit | Requests cancellation and filter cleanup. Closing the window has the same effect. The launcher then shuts down the interactive session. |

## Experiment workflow

1. Select **Compare all three filters**, choose the four-goal mission and press **Start Demo**. Avoid sending concurrent goals from RViz.
2. Pause during motion. Wait for **PAUSED**, then resume. Check the waypoint number and remaining distance.
3. Stop or wait for completion. Inspect the final estimates before pressing **New Experiment**.
4. Wait for **READY** and the RViz map to reload. Select **Kalman Filter** and repeat the route. Check that the old PF path and EKF pose have disappeared.
5. Press **Quit** to end the session.

To add a mission, register a nonempty ordered list of dictionaries in the [`MISSIONS` registry](../src/my_cool_project/my_cool_project/run_demo.py). Each dictionary needs `x` and `y` in map-frame metres and `yaw` in radians. The GUI populates its selector from the registry. Keep `POSES` unchanged to preserve the original automated route. If the world or spawn point changes, update the shared initial pose and verify the reset checks against the new map.

## State machine

```mermaid
stateDiagram-v2
    [*] --> READY
    READY --> RUNNING: Start
    READY --> FAILED: Start unavailable
    RUNNING --> PAUSING: Pause or Stop
    PAUSING --> PAUSED: Pause resolved
    PAUSING --> STOPPED: Stop resolved
    PAUSED --> RUNNING: Resume
    PAUSED --> STOPPED: Stop
    RUNNING --> COMPLETED: Final goal reached
    PAUSING --> COMPLETED: Final goal wins race
    RUNNING --> FAILED: Navigation or filter failure
    PAUSING --> FAILED: Goal failure
    PAUSED --> FAILED: Filter launch exits
    READY --> RESETTING: New Experiment
    COMPLETED --> RESETTING: New Experiment
    STOPPED --> RESETTING: New Experiment
    FAILED --> RESETTING: Retry
    RESETTING --> READY: Pose verified
    RESETTING --> FAILED: Timeout or service error
```

If acceptance is pending, the controller waits for the goal handle before canceling. A cancellation acknowledgement alone does not establish that motion has ended. The controller waits for the terminal result. Between goals, pause and stop can resolve immediately. Rejection, abort or unexpected cancellation ends the run in **FAILED**.

## Filter selection

The [launch file](../src/filters/launch/filters.launch.py) creates one process per selected estimator and a shared `ground_truth_checker`. The GUI tracks one launch subprocess and allows 15 seconds for the expected node names to appear. On completion, stop or failure, it sends SIGINT to the launcher and waits for exit before enabling another run.

| Selection | Launch argument | Nodes | RViz topics |
|---|---|---|---|
| Kalman Filter | `filter:=kf` | `/kf_node` | `/kf_pose` |
| Extended Kalman Filter | `filter:=ekf` | `/ekf_node` | `/ekf_pose` |
| Particle Filter | `filter:=pf` | `/pf_node` | `/particle_filter`, `/pf_path` |
| Compare all three | `filter:=all` (default) | All three | All of the above |

AMCL supplies localization to Nav2 in every mode. Its `/particle_cloud` may remain visible during a KF-only run. The experimental PF publishes its own cloud on `/particle_filter`. Avoid separate filter launches on the same ROS domain.

## Experiment reset

The [reset sequence](../src/my_cool_project/my_cool_project/experiment_reset.py) shares the [startup pose](../src/my_cool_project/my_cool_project/initial_pose_publisher.py) near (−2.0, −0.5) m, facing positive x.

1. Call `/reset_world` to reset **all Gazebo models** without rewinding simulation time.
2. Wait at least 0.5 seconds and check that fresh `/odom` data places the robot within 5 cm of the target.
3. Call `/set_initial_pose` and verify `/amcl_pose` within 25 cm. Recheck odometry. Both orientation checks require an absolute quaternion w above 0.995.
4. Return to **READY** on success. A 20-second timeout reports the failed phase and permits a retry.

RViz retains the last covariance poses when publishers disappear. In parallel with reset, the GUI reopens RViz with the [saved configuration](../config/tb3_navigation2.rviz) to clear old poses, particles and paths. Unsaved view changes are lost. Rendering may continue loading after pose verification.

## Testing and validation

Run the [controller tests](../src/my_cool_project/test/test_demo_controller.py) from the WSL repository root after building.

```bash
docker exec proi_dev bash -c 'source /opt/ros/humble/setup.bash && cd /workspace/data && source install/setup.bash && python3 -m pytest -q src/my_cool_project/test/test_demo_controller.py'
```

| Evidence | Coverage |
|---|---|
| Eight passing automated cases | Mocked action and filter interactions cover pause, resume, completion, restart, stop, rejection, abort, cancellation, unavailable Nav2, a success race and reset readiness or timeout. |
| Simulated action server | Real filter processes exercised all four selections, consecutive experiments and four-goal completion. |
| Live Gazebo and Nav2 | Startup, navigation feedback, pause, resume, stop, pose reset, switching from all filters to KF, RViz replacement and shutdown were exercised. Observed reset odometry was approximately (−1.99994, −0.50000) m. |
| Developer demonstration | The developer confirmed four-waypoint navigation. This does not establish full-route coverage for every GUI selection. |

## Known limitations

Use the directory printed at startup under `log/m0-startup.*`. In interactive mode, filter output goes to `gui.log`. RViz appends to `rviz.log` across resets.

| Symptom | First check |
| --- | --- |
| Startup waits or times out | Inspect `gazebo.log` for spawn and sensor problems, then `nav2.log` for inactive lifecycle nodes. Check the terminal for initial pose warnings. |
| Start fails or a filter is missing | Check `gui.log`, the action server and node names. Expected names are `/kf_node`, `/ekf_node` and `/pf_node` according to selection. Discovery alone does not prove estimates are being published. |
| Reset times out | Read the phase in the GUI. Check the two reset services, unpaused simulation, odometry and AMCL. Fix the issue and press New Experiment again. |
| Old data remains | Check whether this is an independently launched RViz window or AMCL particle display. Confirm the managed window reopened and check for duplicate publishers. |
| Pause or Quit waits indefinitely | Loss of Nav2 during a pending goal can leave the controller waiting for a terminal result. Use Ctrl+C in the startup terminal to stop the session. |
| RViz closes unexpectedly | Inspect `rviz.log`. RViz exited with signal 11 during a tested restart. The replacement opened successfully. The crash remains unresolved. |

For diagnostics, open a second WSL terminal and run the following. Choose a topic for an active filter when inspecting publishers.

```bash
docker exec -it proi_dev bash
source /opt/ros/humble/setup.bash
source /workspace/data/install/setup.bash
ros2 node list
ros2 action info /navigate_to_pose
ros2 service list | grep -E 'reset_world|set_initial_pose'
ros2 topic echo /odom --once --field pose.pose
ros2 topic info /kf_pose --verbose
```

## Lessons learned

### Making experiments easier to demonstrate

The original implementation started the demonstration
automatically. I wanted more control over when an experiment
starts and which filter is demonstrated, without repeatedly
entering terminal commands.

### Repeating experiments

Resetting the robot position and restarting the selected
filters makes it easier to demonstrate different estimators
under similar starting conditions.

### Pausing autonomous navigation

To implement pause and resume, the controller cancels the
active navigation goal, remembers the current waypoint and
resends it when the experiment resumes.
