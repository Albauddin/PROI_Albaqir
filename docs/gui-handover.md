# PROI experiment controller handover

**29 December 2026 · `improvement/sensor-fusion` · Working-tree prototype**

Use the controller to compare KF, EKF and PF estimates during the same four-goal TurtleBot3 Burger route. Nav2 uses AMCL for localization in every mode. Selecting a filter changes the estimates shown in RViz2. It does not change how Nav2 steers the robot.

**Before transferring this work**, check `git status --short`. At handover, the GUI modules, tests, Docker configuration and other changes were still uncommitted. A fresh checkout of the branch alone may omit them. Preserve the working tree, including untracked source and configuration files. Keep local `.env` settings private.

## Run the demo

Use WSL2 Ubuntu with WSLg and Docker Desktop. The container runs Ubuntu 22.04, ROS 2 Humble, Gazebo Classic, Nav2, RViz2 and PyQt5. Run these commands from the repository root in WSL. ROS stays inside `proi_dev`, where the repository is mounted at `/workspace/data`.

For a new environment or after dependency changes, build the image and start the container.

```bash
export HOST_UID=$(id -u) HOST_GID=$(id -g)
docker compose -f compose.yaml -f compose.wsl.yaml build proi
docker compose -f compose.yaml -f compose.wsl.yaml up -d proi
```

Build the workspace and start the interactive session.

```bash
docker exec proi_dev bash -c 'source /opt/ros/humble/setup.bash && cd /workspace/data && colcon build --symlink-install'
docker exec -it proi_dev bash -c 'cd /workspace/data && ./start.launch.sh --gui'
```

For subsequent sessions with the same build, repeat only the last command. Keep that terminal open. The launcher prints the session log directory. It waits for odometry, LiDAR, map server and AMCL, publishes the initial pose, then checks the planner, controller and behavior tree navigator. The GUI opens in **READY**. Filters start on demand.

Omit `--gui` for the original automated run with all three filters. Run one session at a time. Avoid sending goals from RViz or launching additional filters while the GUI controls the robot.

## Run two comparable experiments

1. Choose **Compare all three filters** and the original mission. Press **Start Demo**. Check the waypoint number, remaining distance and filter displays.
2. Press **Pause** during motion. Wait for **PAUSED**, then **Resume**. Gazebo, filters and the wall-clock timer keep running during a pause.
3. Press **Stop** or wait for **COMPLETED**. The controller stops its filters. RViz can retain their final estimates for inspection.
4. Press **New Experiment**. Wait for **READY** and the RViz window to reopen. The robot should be near x = −2.0 m, y = −0.5 m, facing along positive x. Confirm the previous particle cloud and path are gone.
5. Choose **Kalman Filter** and start again. Expect only the KF estimate alongside the normal navigation displays. AMCL particles may still appear on `/particle_cloud`. The experimental PF publishes on `/particle_filter`.
6. Press **Quit** or close the controller window to end the entire interactive session. Use **Stop** to keep Gazebo and Nav2 available.

## Process ownership and code map

| Component | Responsibility |
| --- | --- |
| [Startup script](../start.launch.sh) | Starts process groups for Gazebo, Nav2 and the GUI. Waits for the GUI process, then runs the exit trap to stop this session. Automated mode launches filters, RViz and the demo separately. |
| [Qt window](../src/my_cool_project/my_cool_project/demo_gui.py) | Updates controls every 20 ms, spins ROS once with zero timeout and advances the controller. Owns RViz when the script supplies `PROI_RVIZ_CONFIG` and `PROI_RVIZ_LOG`. |
| [Controller](../src/my_cool_project/my_cool_project/demo_controller.py) | Owns the NavigateToPose action client, waypoint index, elapsed time, filter launch process and state transitions. |
| [Mission registry](../src/my_cool_project/my_cool_project/run_demo.py) | Shares the original poses and goal builder with automated mode. |
| [Reset sequence](../src/my_cool_project/my_cool_project/experiment_reset.py) and [initial pose](../src/my_cool_project/my_cool_project/initial_pose_publisher.py) | Restore Gazebo model poses and initialize AMCL using the same map pose and covariance as startup. |
| [Filter launch](../src/filters/launch/filters.launch.py) | Accepts `filter:=kf`, `filter:=ekf`, `filter:=pf` or `filter:=all` (default). Every selection includes `ground_truth_checker`. |
| [RViz configuration](../config/tb3_navigation2.rviz) | Defines the map frame and displays for `/kf_pose`, `/ekf_pose`, `/particle_filter` and `/pf_path`. |
| [Executable registration](../src/my_cool_project/setup.py) and [manifest](../src/my_cool_project/package.xml) | Register `demo_gui` and declare ROS runtime and test dependencies. |

Running `ros2 run my_cool_project demo_gui` directly in a sourced container expects an existing simulation and Nav2 stack. In this mode the GUI does not manage external RViz windows or shut down external Gazebo and Nav2 processes. **New Experiment still resets the connected Gazebo world.**

## State and reset behavior

| State | What happens next |
| --- | --- |
| READY | Start checks the action server and launches the selection. The controller allows 15 seconds for the expected filter node names to appear. |
| RUNNING | Sends one map-frame pose at a time. Success advances the index. The controller waits two seconds between goals. |
| PAUSING | Pause or Stop waits for a pending goal handle, requests cancellation and checks the terminal result. A cancellation acknowledgement alone is insufficient. |
| PAUSED | Resume resends the interrupted waypoint. If success raced cancellation, the completed waypoint is skipped. |
| COMPLETED, STOPPED or FAILED | Filters shut down. New Experiment becomes available after their launch process exits. Rejection, abort and unexpected cancellation fail the run. |
| RESETTING | Start remains disabled while the robot pose is verified. A 20-second timeout reports failure and permits a retry. |

New Experiment calls `/reset_world` (std_srvs/Empty). **All models reset**, while simulation time continues. After a 0.5-second settling interval, odometry must be within 5 cm of the target. The controller calls `/set_initial_pose` (nav2_msgs/SetInitialPose), then checks `/amcl_pose` within 25 cm and rechecks `/odom`. Both orientation checks require an absolute quaternion w above 0.995.

In parallel, the GUI replaces its RViz process. Stopping a pose publisher leaves the last PoseWithCovariance display visible. Reloading the saved configuration clears those poses, particle data and paths. Unsaved view changes are lost. READY confirms the pose checks. RViz may still be loading.

## Troubleshooting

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

## Verification and next work

Run the [controller tests](../src/my_cool_project/test/test_demo_controller.py) from the WSL repository root after building.

```bash
docker exec proi_dev bash -c 'source /opt/ros/humble/setup.bash && cd /workspace/data && source install/setup.bash && python3 -m pytest -q src/my_cool_project/test/test_demo_controller.py'
```

Implementation testing recorded eight passing controller cases. These use mocked actions and filter processes. A separate simulated action server exercised four-goal completion and consecutive filter selections. Live Gazebo checks covered startup, pause, resume, stop, pose restoration, switching from all filters to KF with a new RViz process, and session shutdown. The observed reset position was approximately (−1.99994, −0.50000) m.

**Remaining acceptance check:** drive all four waypoints to completion in Gazebo, then repeat with another filter. Confirm the path and arrows visually after reset, record any navigation failures and retain the session logs. Investigate the RViz shutdown crash and add bounded recovery for lost Nav2 results.

To add a mission, register a nonempty ordered list of dictionaries in `MISSIONS` in `run_demo.py`. Each dictionary needs `x` and `y` in map-frame metres and `yaw` in radians. The GUI populates its selector from the registry. Keep `POSES` unchanged to preserve the original automated route. If the world or spawn point changes, update the shared initial pose and verify the reset checks against the new map.
