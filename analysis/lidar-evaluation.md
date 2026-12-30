# M1.4 — LiDAR ICP evaluation

From the repository root in WSL, with the [graphics-enabled container](../README.md#quick-start) running and any previous Gazebo session stopped, run

```bash
docker exec proi_dev bash -c 'source /opt/ros/humble/setup.bash && cd /workspace/data && colcon build --symlink-install --packages-select sensor_models my_cool_project'
docker exec -it proi_dev bash -c 'cd /workspace/data && ./start.launch.sh --evaluate-lidar'
```

The launcher checks Gazebo and Nav2 readiness. The coordinator requires ten consecutive stationary wheel samples, calls `/wheel/reset_odometry` once and then starts ICP. The ICP node publishes its exact first wheel pose on the transient-local `/lidar/wheel_origin` topic. Successful map-frame pose publications establish that the node has received map points, wheel motion and a valid mounting transform. The mission starts after two synchronized poses and fresh reference, wheel and scan data. Logs are in the printed session directory, including `lidar.log` and `evaluation.log`.

## Frames and time

The evaluator uses the configured [initial map pose](../src/my_cool_project/my_cool_project/initial_pose_publisher.py) and computes `T_map_initial × inverse(T_wheel_origin) × T_wheel_current`. ICP uses the same wheel reference for its initial guesses, so the two estimates are statistically dependent. Gazebo world and map are assumed coincident for the current environment. Any residual world-to-map offset contributes to reported absolute error. Recheck that assumption for a different map. Neither ground truth nor AMCL corrects the ICP estimate.

Each ICP scan timestamp selects one comparison row. The evaluator linearly interpolates reference and wheel positions and follows the shortest angular arc for yaw. Exact samples need no interpolation. Missing brackets and excessive gaps exclude rows. Bad poses, duplicate or reversed timestamps abort the run. No trajectory is fitted to ground truth.

Set these optional environment variables **inside the container** before starting the script.

| Variable | Default | Meaning |
|---|---:|---|
| `ICP_MAX_ITERATIONS` | 30 | Maximum iterations per scan |
| `ICP_TRANSLATION_TOLERANCE` | 0.001 | Translation convergence threshold in metres |
| `ICP_ROTATION_TOLERANCE` | 0.001 | Rotation convergence threshold in radians |
| `LIDAR_MAX_GAP_S` | 0.1 | Maximum bracket width in seconds. At the observed 34 ms cadence this allows one missed odometry update. |

## Reading the results

After all four goals and a final synchronized sample, the evaluator stages and atomically publishes `analysis/results/lidar/latest/`. It leaves the wheel-only `analysis/results/latest/` intact. The directory contains raw planar poses, wheel origin, scan timestamps, synchronized measurements, metrics and three plots. Raw timestamps are simulation nanoseconds. Distances are sampled at the common ICP times. Heading errors are signed and wrapped.

- `sync_coverage_pct` counts usable comparison rows divided by recorded ICP poses. Both estimators use exactly these rows.
- `scan_publication_pct` counts recorded scan stamps with a corresponding ICP pose divided by all recorded scans, including startup. Missing or delayed messages can affect this fraction. It does not measure solver convergence directly.
- `observed_icp_hz` uses the number of intervals between received ICP poses divided by the simulation time between the first and last pose. The ICP node logs periodic diagnostic counters for skipped scans and failed optimization attempts.
