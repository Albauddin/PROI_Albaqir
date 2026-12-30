# M1 — Sensor Modelling

[Project overview](../README.md) · [Development environment](M0-development-environment.md) · [Documentation index](README.md)

**In progress.** Wheel odometry and initial validation are complete. LiDAR modelling and sensor uncertainty characterization remain open.

## Objective

Estimate the TurtleBot3 Burger’s planar motion from wheel joint angles and compare it with Gazebo’s world-state reference. This establishes a baseline for the motion input to M2 while Nav2 continues to navigate using AMCL.

## Sensor architecture

```mermaid
flowchart TD
    G[Gazebo Classic and TurtleBot3 Burger] -->|World state| O["Reference /odom"]
    G -->|Wheel angles| J["/joint_states"]
    J --> W[Wheel odometry node]
    W --> P["/wheel/odom"]
    O --> E[Exact timestamp matching]
    P --> E
    E --> A[Align initial poses]
    A --> R[Errors, metrics and plots]
    G -->|Laser scans| N[Nav2 with AMCL]
    O --> N
    N -->|Velocity commands| G
```

The experimental branch only observes motion. It publishes no additional TF transforms and leaves the navigation stack’s odometry and localization unchanged.

## Gazebo sensor investigation

With Gazebo ROS plugins **3.9.0**, the Burger differential-drive plugin defaults to world-state odometry. Consequently, `/odom` serves as the simulation reference. Its published covariance entries are predefined parameters. They do not measure the uncertainty observed in these experiments.

The `/joint_states` stream provides continuous simulated wheel angles. The custom model uses successive differences directly, without adding artificial noise.

| Parameter | Value | Interpretation |
|---|---:|---|
| Wheel radius | 0.033 m | Half the configured 0.066 m diameter |
| Wheel separation | 0.160 m | Distance between the wheel centres |
| Configured update rate | 30 Hz | Differential drive and joint-state publishers |
| Observed sampling interval | 34 ms | Simulation timestamps in Automated 2 |

The node calculates elapsed time from each pair of joint timestamps. It does not assume an exact 1/30 s period.

## Differential-drive mathematical model

| Symbol | Meaning | Unit |
|---|---|---|
| $i \in \{L,R\}$, $k$ | Left or right wheel and sample index | — |
| $r$, $b$ | Wheel radius and separation | m |
| $\phi_{i,k}$, $\Delta\phi_i$ | Continuous wheel angle and increment | rad |
| $\Delta s_i$, $\Delta s$ | Wheel travel and signed centre travel | m |
| $\mathbf{p}_k=(x_k,y_k)^T$, $\theta_k$ | Planar position and yaw | m, rad |
| $\Delta t$, $v$, $\omega$ | Elapsed time, forward speed and yaw rate | s, m/s, rad/s |

**Wheel motion.** For two consecutive valid measurements, convert each angular increment to a signed distance along the floor.

$$
\Delta\phi_i = \phi_{i,k}-\phi_{i,k-1}, \qquad
\Delta s_i = r\,\Delta\phi_i
$$

**Centre motion.** The average wheel travel gives translation. The difference gives the heading change, positive for a counterclockwise turn.

$$
\Delta s = \frac{\Delta s_R+\Delta s_L}{2}, \qquad
\Delta\theta = \frac{\Delta s_R-\Delta s_L}{b}
$$

**Midpoint integration.** Apply translation along the heading halfway through the turn. Normalize yaw using the principal angle.

$$
\theta_m = \theta_{k-1}+\frac{\Delta\theta}{2}, \qquad
\operatorname{wrap}(\alpha)=\operatorname{atan2}(\sin\alpha,\cos\alpha)
$$

$$
\begin{aligned}
x_k &= x_{k-1}+\Delta s\cos\theta_m \\
y_k &= y_{k-1}+\Delta s\sin\theta_m \\
\theta_k &= \operatorname{wrap}(\theta_{k-1}+\Delta\theta)
\end{aligned}
$$

**Velocity.** For a positive simulation time increment, the interval averages are

$$
\Delta t = t_k-t_{k-1}, \qquad
v_k = \frac{\Delta s}{\Delta t}, \qquad
\omega_k = \frac{\Delta\theta}{\Delta t}.
$$

## ROS 2 implementation

The [C++ model](../src/sensor_models/include/sensor_models/wheel_odometry.hpp) handles integration. The [ROS node](../src/sensor_models/src/wheel_odometry_node.cpp) resolves joints by name, checks measurements, computes velocities and preserves the joint timestamp in its output.

| Interface | Type | Behavior |
|---|---|---|
| `/joint_states` | `sensor_msgs/msg/JointState` | Reads `wheel_left_joint` and `wheel_right_joint` |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Pose in `wheel_odom`, child frame `base_footprint` |
| `/wheel/reset_odometry` | `std_srvs/srv/Trigger` | Clears pose, previous wheel angles and timing state |

The first valid sample after startup or reset establishes a baseline without producing displacement. The node ignores duplicate timestamps and reinitializes if simulation time moves backwards. The evaluator rejects non-increasing timestamps within a recording. The wheel covariance fields retain uncalibrated zero placeholders.

## Automated evaluation framework

After the [workspace build](../README.md#quick-start), run the following in `proi_dev` from `/workspace/data` with display forwarding enabled.

```bash
./start.launch.sh --evaluate-wheel
```

```mermaid
flowchart TD
    S[Start Gazebo and initialize Nav2 and AMCL] --> W[Start wheel node with simulation time]
    W --> V[Verify joint, reference and wheel messages]
    V --> B[Reset wheel odometry and begin recording]
    B --> M[Wait for two exact matches and Nav2 readiness]
    M --> G[Run original four navigation goals]
    G --> F[Confirm final matched sample]
    F --> T[Stage CSV files and plots]
    T --> P[Publish complete results to latest]
    P --> X[Stop session processes]
    G -.->|Mission failure| X
    T -.->|Export failure| X
```

The [launcher](../start.launch.sh) checks incoming messages and lifecycle states. The [coordinator](../analysis/run_wheel_experiment.py) reuses the [original waypoints](../src/my_cool_project/my_cool_project/run_demo.py) and [navigation controller](../src/my_cool_project/my_cool_project/demo_controller.py) without starting KF, EKF, PF or RViz2. It allows 30 seconds for synchronized data and Nav2, five seconds without a match during navigation and 300 seconds per waypoint.

The [evaluator](../analysis/evaluate_wheel_odometry.py) writes four CSV files and three plots to a temporary directory. It checks all seven files are present and nonempty before publishing `analysis/results/latest/`. Subsequent runs use Linux `renameat2` to exchange directories atomically. A failed mission, synchronization error or failed export leaves the previous successful run in place. The launcher prints the summary and stops its process groups. Separate logs are available under `log/m0-startup.*`.

## Experimental validation

**Synchronization.** Join strictly increasing header timestamps as integer nanoseconds. Each wheel sample can match at most one reference sample. No interpolation is used.

$$
T = T_{\mathrm{wheel}}\cap T_{\mathrm{ref}}, \qquad
N = \lvert T\rvert, \qquad
C_{\mathrm{wheel}} = 100\,\frac{N}{\lvert T_{\mathrm{wheel}}\rvert}\%
$$

**Frame alignment.** For each stream independently, subtract its first matched position and rotate by the negative initial yaw. This compares relative motion even when the robot spawns away from the world origin.

$$
\tilde{\mathbf p}_k =
\begin{bmatrix}
\cos\theta_0 & \sin\theta_0 \\
-\sin\theta_0 & \cos\theta_0
\end{bmatrix}
(\mathbf p_k-\mathbf p_0), \qquad
\tilde{\theta}_k=\operatorname{wrap}(\theta_k-\theta_0)
$$

**Errors and summary statistics.** Indices run from $0$ to $N-1$. Subscripts $w$ and $g$ denote wheel and reference measurements.

$$
e_{p,k} = \lVert\tilde{\mathbf p}_{w,k}-\tilde{\mathbf p}_{g,k}\rVert_2,
\qquad e_{\theta,k} = \operatorname{wrap}(\tilde{\theta}_{w,k}-\tilde{\theta}_{g,k})
$$

$$
\operatorname{RMSE}(e)=\sqrt{\frac{1}{N}\sum_{k=0}^{N-1}e_k^2},
\qquad L=\sum_{k=1}^{N-1}\lVert\tilde{\mathbf p}_k-\tilde{\mathbf p}_{k-1}\rVert_2
$$

$$
e_{\max}=\max_k e_{p,k}, \qquad d_{\mathrm{final}}=e_{p,N-1}
$$

| Quantity | Interpretation | Unit |
|---|---|---|
| $N$, $C_{\mathrm{wheel}}$ | Matched pairs and fraction of wheel samples matched | count, % |
| $e_p$, $e_\theta$ | Position separation and signed heading difference | m, rad |
| $L$, $d_{\mathrm{final}}$ | Path length per stream and endpoint separation | m |
| $v_w-v_g$, $\omega_w-\omega_g$ | Velocity errors used for the two velocity RMSE values | m/s, rad/s |

## Mathematical and integration tests

**22 C++ cases passed across three test executables. All 45 Python cases passed.** The Python count includes parameterized inputs, mission supervision and file handling. The reset case runs the compiled ROS node with synthetic joint messages. The figures and assertions below use synthetic fixtures. [Gazebo results](#results) follow separately.

![Synthetic wheel travel and rotation, cardinal LiDAR beams and rejected ranges, ICP inliers and measured iteration errors, wrapped interpolation and a residual covariance ellipse](assets/m1/mathematical_tests.png)

<details>
<summary><strong>Wheel odometry · 11 C++ cases passed</strong></summary>

[WheelOdometryTest source](../src/sensor_models/test/test_wheel_odometry.cpp). Each update takes left and right wheel increments in radians. Radius is 0.033 m and separation is 0.160 m. Pose triples are (x in m, y in m, yaw in rad). Each numeric assertion uses an absolute tolerance of `1e-9`.

| Test | Setup and property | Expected assertion |
|---|---|---|
| `Stationary` | No wheel motion (0, 0) | Pose (0, 0, 0) |
| `Forward` | Equal increments (+1, +1) | (0.033, 0, 0) |
| `Backward` | Equal increments (−1, −1) | (−0.033, 0, 0) |
| `Counterclockwise` | Opposite increments (−1, +1) | (0, 0, +0.4125) |
| `Clockwise` | Opposite increments (+1, −1) | (0, 0, −0.4125) |
| `CurvedMotion` | One unequal step (+1, +2), midpoint heading 0.103125 | x = 0.0495 cos(0.103125), y = 0.0495 sin(0.103125), yaw = 0.20625 |
| `Reset` | Move (+2, +3), then reset | (0, 0, 0) |
| `AngleNormalization` | (−10, +10) produces an unwrapped turn of 4.125 rad | Yaw = 4.125 − 2π |
| `AccumulatedMotion` | Ten (+1, +1) steps | (0.33, 0, 0) |
| `RotatedForwardMotion` | Start at (0, 0, π/2), then (+1, +1) | (0, 0.033, π/2) |
| `InvalidParameters` | Construct with zero radius or −0.1 m separation | Each throws `std::invalid_argument` |

</details>

<details>
<summary><strong>LiDAR preprocessing · 4 C++ cases passed</strong></summary>

[LiDAR tests](../src/sensor_models/test/test_lidar_observation.cpp). Beams start at zero radians. Valid ranges span 0.12–3.5 m inclusive. Counts and indices are exact. Coordinate and angle checks use absolute tolerance `1e-6`.

| Test | Input | Expected assertion |
|---|---|---|
| `CardinalDirections` | Four 1 m returns spaced by π/2 | Four points in order (1, 0), (0, 1), (−1, 0), (0, −1) m |
| `RejectInvalidRanges` | 0.05, +∞, −∞, NaN, 4 and 1 m at 0.1 rad increments | One point remains at original beam index 5 and angle 0.5 rad |
| `RangeBoundaries` | Both endpoint values, also supplied as the limits | Both accepted |
| `EmptyScan` | Empty range vector | Empty point vector |

</details>

<details>
<summary><strong>Occupancy maps and ICP · 7 C++ cases passed</strong></summary>

[ICP test executable](../src/sensor_models/test/test_icp.cpp) contains three `OccupancyMap` and four `ICP` cases. Positions and distances are in metres, angles in radians. Floating-point comparisons use absolute tolerance `1e-6`. Counts and Boolean flags are exact.

| Test | Setup and property | Expected assertion |
|---|---|---|
| `ConvertOccupiedCells` | 2 × 2 grid [0, 100, −1, 100], 0.05 m cells, identity origin | Two occupied centres (0.075, 0.025) and (0.075, 0.075) |
| `RotatedOrigin` | One occupied 0.1 m cell, origin (1, 2, π/2) | One centre at (0.95, 2.05) |
| `BoundaryExtraction` | Occupied 3 × 3 block inside a free 5 × 5 grid, 0.01 m cells | All cells give 9 points. Boundary mode at threshold 65 gives 8. |
| `NearestNeighbourAndOutlierRejection` | Move (0, 0), (1, 0), (10, 10) by (1, 2, π/2). Targets (1.02, 2), (1.03, 3). Gate 0.2 m. | Two matches with distances 0.02 and 0.03. Distant point excluded. |
| `RecoverRigidTransformation` | Pair the origin and unit-axis endpoints with their images under (2, −1, 0.523598775598) | SVD fit succeeds and recovers all three transform components |
| `CompleteAlignment` | Transform (0, 0), (1, 0), (0, 1), (1.5, 0.7), (0.5, 2) by (0.5, −0.3, 0.2). Add source outlier (10, 10). Start at (0.4, −0.25, 0.15). | Converges with 5 matches, recovers the target pose and yields RMSE within `1e-6` m of zero |
| `InsufficientCorrespondences` | Source (0, 0), target (10, 10), identity guess | No convergence and zero matches |

The plotted crosses show the initial guess. White dots show the fitted points inside the target rings. The generator omits the outlier from the view but includes it in the solve. The default solve took two iterations in the reproduction run. Rerunning from the same guess with limits 0, 1 and 2 gave correspondence RMSE of `7.97093e-2`, `3.38573e-16` and `2.24803e-16` m. The final two values are at floating-point precision. Only the final alignment is asserted by GoogleTest.

</details>

<details>
<summary><strong>Wheel evaluation and ROS reset · 18 Python cases passed</strong></summary>

[Wheel evaluation tests](../analysis/test_wheel_evaluation.py). The shared fixture supplies matching reference and wheel poses at seconds 1 and 2, with x equal to the timestamp in metres. Counts in parentheses identify parameterized cases. Python `≈` below means `pytest.approx` with default relative tolerance `1e-6` or absolute tolerance `1e-12` unless specified.

| Test | Setup | Expected assertion |
|---|---|---|
| `test_replace` | Export two pairs, append the pair at second 3, export again | Initial file set equals `FILES`. Same `latest` path, changed metric bytes and no sibling directory. |
| `test_failed_export` (5) | Missing wheel data, 1 ns offset, plot exception, missing plots or wheel exit before publication | `ValueError` or `RuntimeError`. Previous metrics text preserved and staging directory removed. |
| `test_bad_stamp` (3) | After second 2, send −1, 1 or 2 | Negative, reversed and duplicate times each raise `ValueError` |
| `test_missing_stream_blocks_mission` | Only reference data, mocked clock advances 31 s | `TimeoutError` before controller start |
| `test_mission` (4) | Mock completion at index 4, failure, stop or apparent completion at index 3 | Start once with `POSES` and no filters. Only completion at 4 returns normally. Others raise `RuntimeError`. |
| `test_reset_service_and_baseline` | Run the remapped node. Move 0 → 1 rad, reset, send NaN, then 100 → 100 → 101 rad. Rewind time and repeat 50 rad. | Reset succeeds. NaN adds no output. Stamps exactly [2, 5, 6, 2] s, x ≈ [0.033, 0, 0.033, 0] m, first post-reset velocity exactly zero. |
| `test_stalled_stream_cancels_mission` | Advance 6 s without a match | `TimeoutError` containing `odometry stopped` and one `interrupt(stop=True)` |
| `test_stalled_goal_has_deadline` | Keep measurements fresh but advance 301 s on one goal | `TimeoutError` containing `Navigation` and one stop request |
| `test_wheel_exit_blocks_mission` | Mock a missing wheel process | `RuntimeError` containing `process exited` before controller start |

</details>

<details>
<summary><strong>LiDAR synchronization and evaluation · 21 Python cases passed</strong></summary>

[LiDAR evaluation tests](../analysis/test_lidar_evaluation.py). The common fixture moves reference x from 10 to 11 m over 100 ms. Wheel x runs from 2 to 3 m with a 50 ms midpoint and a map start at x = 10 m. ICP poses at 25 and 75 ms have a deliberate 1 m lateral bias and π/2 yaw. Three scans occur at 25, 50 and 75 ms.

| Test | Setup | Expected assertion |
|---|---|---|
| `test_common_time_and_absolute_bias` | Interpolate both streams at ICP times | Rows at 25 and 75 ms, both x arrays [10.25, 10.75]. Wheel RMSE 0, ICP RMSE and final error 1 m, yaw RMSE 90°, path 0.5 m, publication ≈ 200/3%, frequency 20 Hz. |
| `test_wrap_and_heading_error` | Interpolate (0, 0, 179°) → (2, 4, −179°) halfway. Compare constant 179° reference with −179° ICP. | Midpoint (1, 2), absolute yaw ≈ 180°, heading RMSE ≈ 2° |
| `test_rotated_wheel_origin` | Pose (4, 6, π), wheel origin (4, 5, π/2), map start (−2, −1, 0) | Map pose ≈ (−1, −1, π/2) |
| `test_no_extrapolation_or_wide_gaps` | Timestamps 10 and 20 ns, limit 9 ns | Requests at 9, 15 and 21 return `None`. Exact time 20 returns (2, 2, 0). |
| `test_delayed_bracket_and_coverage` | Withhold final wheel sample, add ICP at 120 ms, then restore wheel data | One row initially, then 2 synchronized, 1 rejected and coverage ≈ 200/3% |
| `test_invalid_stream` (5) | After timestamp 1, append 1, 0, −1, a NaN value or an infinite value | Each raises `ValueError` |
| `test_invalid_gap` (4) | Set gap to 0, −1, NaN or +∞ | Each constructor call raises `ValueError` |
| `test_insufficient_data` (4) | Remove wheel, reference, ICP or scan data individually | Each evaluation raises `ValueError` |
| `test_isolated_publication_and_failure` | Seed wheel metrics, export LiDAR, then force plot failure | Exact `OUTPUTS` under `lidar/latest`. `RuntimeError` preserves both sets of metrics and leaves no staging directory. |
| `test_reset_precedes_icp_and_cleanup` | Mock reset, recorder, launch and supervision | Reset once before recorder → launch → run. Check simulation time, surface-only map, start (−1.999919, −0.500001), one SIGINT and one wait. |
| `test_icp_exit_prevents_export` | Mock ICP exit code 1 | `RuntimeError` containing `ICP node exited` and no export |

</details>

<details>
<summary><strong>Uncertainty characterization · 6 Python cases passed</strong></summary>

[Uncertainty tests](../analysis/test_uncertainty_summary.py). Positions are in metres. Yaw is stored in radians and expressed here in degrees for readability.

| Test | Setup and property | Expected assertion |
|---|---|---|
| `test_angle_wrap` | Normalize 181° | ≈ −179° |
| `test_local_motion_frame` | Move (0, 0) → (0, 2) at constant 90° heading | Local motion [2, 0, 0]. NumPy `atol=1e-12`, `rtol=1e-7`. |
| `test_wrapped_heading_interpolation` | CSV endpoints at 0 and 100 ms, x from 0 to 2, yaw 179° → −179° | At 50 ms, x ≈ 1 and wrapped yaw difference from π within `1e-10` rad |
| `test_reject_large_interpolation_gap` | Sample 100 ms between endpoints 0 and 200 ms | `ValueError` containing `gap` |
| `test_noise_statistics` | Residual rows (1, 2, 3), (3, 4, 5), (5, 6, 7) | Bias [3, 4, 5], every sample covariance entry 4, uncentered moment EᵀE/3 for residual matrix E. NumPy `rtol=1e-7`, `atol=0`. |
| `test_model_export` | Use (0.1, 0.2, 0.01), (0.2, 0.1, −0.01), (0, 0, 0) for both sensors and reload the YAML | Exact wheel interval 0.2 s, wheel count 3, LiDAR frame `map` and bias correction `False` |

The statistics fixture is collinear. Its planar covariance has only one nonzero eigenvalue. The illustration therefore uses the three **export** residuals. The cross marks their mean. The ellipse uses the eigenvectors and square roots of the eigenvalues of their x/y sample covariance. It illustrates one standard deviation along each principal axis. The export test checks YAML fields, not ellipse coverage or real sensor calibration.

</details>

<details>
<summary><strong>Reproduce the checks and regenerate the figure</strong></summary>

Run from the repository root in WSL with `proi_dev` running. Choose an unused ROS domain for the remapped reset test. No Gazebo session is required.

```bash
docker exec -it proi_dev bash
cd /workspace/data
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select sensor_models my_cool_project
source install/setup.bash
export ROS_DOMAIN_ID=98
ctest --test-dir build/sensor_models --output-on-failure -R '^test_(wheel_odometry|lidar_observation|icp)$'
python3 -m pytest -v analysis/test_wheel_evaluation.py analysis/test_lidar_evaluation.py analysis/test_uncertainty_summary.py
python3 docs/scripts/mathematical_tests.py
```

The [figure generator](scripts/mathematical_tests.py) compiles a temporary C++ program against the project headers. It replays the wheel and scan inputs and reads the `CompleteAlignment` setup from the test source. It runs the original solver at successive iteration limits, evaluates the wrapped interpolation fixture with `sample_poses` and passes the export residuals to `noise_statistics`. Matplotlib produces one [3200 × 2320 PNG](assets/m1/mathematical_tests.png). Robot outlines and direction arrows are schematic.

</details>

## Results

**Stationary run.** Over 14.008 s, 413 measurements matched with 100% wheel timestamp coverage. Position RMSE was `2.090439486e-08 m` and final drift was `2.641489569e-08 m`.

**Four-waypoint runs.** Each mission used the same goals. Nav2 can follow different trajectories and take different amounts of time, changing the error profile. These runs illustrate repeatability limits and do not constitute a statistically controlled comparison.

| Metric | Manual | Automated 1 | Automated 2 |
|---|---:|---:|---:|
| Duration (s) | 104.210 | 79.254 | 76.092 |
| Matched samples | 3066 | 2332 | 2239 |
| Ground truth distance (m) | 10.1340 | 10.2001 | 10.2784 |
| Wheel distance (m) | 10.1200 | 10.1836 | 10.2641 |
| Position RMSE (cm) | 2.504 | 3.345 | 1.877 |
| Heading RMSE (deg) | 0.358 | 0.511 | 0.392 |
| Maximum position error (cm) | 3.293 | 5.099 | 3.785 |
| Final drift (cm) | 3.036 | 4.710 | 3.559 |
| Wheel timestamp coverage | 100% | 100% | 100% |

### Representative plots — Automated 2

All three plots come from the same 76.092 s recording. Every one of the 2,239 wheel samples matched a reference timestamp. The reference stream contained 2,314 samples.

![Automated 2 reference and wheel trajectories aligned at the starting pose](assets/m1/trajectory.png)

![Automated 2 signed x and y errors and total position error over time](assets/m1/position_error.png)

![Automated 2 wrapped heading error in degrees over time](assets/m1/heading_error.png)

## Known limitations

- Gazebo provides continuous wheel angles under relatively ideal conditions. No explicit encoder quantization or additional noise model is applied.
- The observed errors describe these trajectories. They cannot establish a calibrated covariance or predict drift over a longer operating day.
- Exact matching depends on shared timestamps. Full wheel coverage can coexist with unmatched reference samples.
- Each successful evaluation replaces `latest`. Atomic replacement requires filesystem support for directory exchange.

## Lessons learned

One thing that surprised me was how accurate wheel odometry already was in Gazebo. After roughly 10 metres of travel in the first four-waypoint experiment, the position RMSE was only 2.50 cm. At first, I wondered whether sensor fusion was even necessary.

Then I thought about a warehouse robot travelling several kilometres in a working day. Drift can build up over a route, and even a small localization error can matter when a robot docks, connects to a charger or handles a pallet. I can’t extrapolate a day’s drift from a single 10-metre run.

I also realized how ideal the simulation is. Several sources of uncertainty are simplified or still need to be modelled and characterized.

- Wheel wear and unequal wheel diameters
- Encoder quantization
- Uneven floors
- Wheel slippage
- Changing payloads
- Mechanical calibration errors

That changed how I approached the project. Alongside accuracy under ideal conditions, I want to see how robust each algorithm remains as sensor uncertainty and operating conditions change.

Repeating the same four goals also gave me different results. That helped me see why recording and replaying identical sensor measurements with rosbag will matter when comparing KF, EKF and PF.

## Remaining M1 work

- Inspect the LiDAR configuration and model its observations.
- Investigate landmark-based observations and scan matching.
- Characterize sensor uncertainty and estimate covariance. Controlled straight-line, in-place rotation and circular motion experiments are deliberately deferred to M1.5.
- Finalize the sensor interfaces for M2 and complete the deferred manual interruption check.
