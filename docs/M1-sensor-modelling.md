# M1 — Sensor Modelling

[Project overview](../README.md) · [Evaluation guide](../analysis/lidar-evaluation.md) · [Documentation index](README.md)

**Completed for the M1 scope.** The Burger now provides wheel-derived motion and a LiDAR scan-to-map pose estimate. The [calibration file](../config/sensor_uncertainty.yaml) records their observed uncertainty in simulation. M2 sensor fusion remains planned.

[Sensor models](#sensor-models) · [Evaluation](#evaluation-and-synchronization) · [Calibration](#calibration-and-model-export) · [Numerical results](#operational-uncertainty) · [67 test cases](#mathematical-and-integration-tests) · [Trajectory results](#results)

## Sensor architecture

```mermaid
flowchart TD
    G[Gazebo Classic and Burger] -->|Joint states| W[Wheel integration]
    G -->|Scan| P[Cartesian points in base frame]
    M[Map server] -->|Occupied cell boundaries| I[Point-to-point ICP]
    P --> I
    W -->|Relative motion from wheel origin| I
    S[Configured initial pose] --> I
    W -->|Local odometry| E[Recorder and evaluator]
    I -->|Map pose at scan time| E
    G -->|World-state odometry| E
    E -->|Calibration windows| U[Residual statistics and YAML]
```

The experimental estimators publish no extra TF transforms. During missions, AMCL supplies Nav2 localization. Neither AMCL nor the Gazebo reference enters the ICP fit. The original demonstration filters run separately from M1 evaluation.

## Sensor models

### Differential-drive wheel odometry

The Burger differential-drive plugin in Gazebo ROS plugins 3.9.0 defaults to world-state odometry. The evaluator uses `/odom` as its reference. Its predefined covariance fields do not establish measured uncertainty.

The [wheel node](../src/sensor_models/src/wheel_odometry_node.cpp) reads continuous angles from `wheel_left_joint` and `wheel_right_joint` in `/joint_states`. The configured update rate is 30 Hz. The recorded Automated 2 interval was 34 ms. Velocity uses the actual positive timestamp difference.

The [model](../src/sensor_models/include/sensor_models/wheel_odometry.hpp) uses radius $r=0.033$ m and separation $b=0.160$ m. For each wheel $i$ (left L or right R), angular increments in radians give signed travel in metres. The mean gives centre displacement and the difference gives heading change.

```math
\Delta\phi_i=\phi_{i,k}-\phi_{i,k-1},\qquad \Delta s_i=r\,\Delta\phi_i
```

```math
\Delta s=\frac{\Delta s_R+\Delta s_L}{2},\qquad
\Delta\theta=\frac{\Delta s_R-\Delta s_L}{b}
```

The midpoint heading determines the direction of translation. Throughout this document, wrapping selects the principal angle.

```math
\theta_m=\theta_{k-1}+\frac{\Delta\theta}{2},\qquad
\mathrm{wrap}(a)=\mathrm{atan2}(\sin a,\cos a)
```

```math
\begin{aligned}
x_k &= x_{k-1}+\Delta s\cos\theta_m \\
y_k &= y_{k-1}+\Delta s\sin\theta_m \\
\theta_k &= \mathrm{wrap}(\theta_{k-1}+\Delta\theta)
\end{aligned}
```

```math
\Delta t=t_k-t_{k-1},\qquad v_k=\frac{\Delta s}{\Delta t},\qquad
\omega_k=\frac{\Delta\theta}{\Delta t}
```

`/wheel/odom` preserves the joint timestamp and reports pose in `wheel_odom` with child `base_footprint`. The `/wheel/reset_odometry` Trigger clears pose and history. The first valid sample establishes a baseline. Duplicate stamps are ignored and a backward clock jump reinitializes the node. Its zero covariance fields remain placeholders. Calibration is exported separately.

### LiDAR preprocessing and map points

[Scan conversion](../src/sensor_models/include/sensor_models/lidar_observation.hpp) rejects non-finite ranges and those outside the inclusive scan limits. Retaining each original beam index $i$ preserves its bearing even when earlier returns are discarded. For range $r_i$ and angular step $\Delta\alpha$,

```math
\alpha_i=\alpha_{\min}+i\,\Delta\alpha,\qquad
\mathbf{p}_i=\begin{bmatrix}r_i\cos\alpha_i \\ r_i\sin\alpha_i\end{bmatrix}
```

The [observation node](../src/sensor_models/src/lidar_observation_node.cpp) transforms scan points into `base_footprint` using the sensor mounting TF. It receives `/map` with a `/map_server/map` service fallback. The launcher selects the [world-aligned 1 cm map](../src/my_cool_project/maps/my_map_1cm_world.yaml). [Map extraction](../src/sensor_models/include/sensor_models/occupancy_map.hpp) transforms cell centres by the map origin and yaw. Evaluation defaults to occupied cells with value at least 65 and a four-connected neighbour equal to zero.

### Scan-to-map ICP

The robot must be stationary for ten consecutive wheel samples before reset. The [coordinator](../analysis/run_lidar_experiment.py) resets the wheels **before** launching ICP. The node records its first wheel pose on `/lidar/wheel_origin`. It combines the [configured map start](../src/my_cool_project/my_cool_project/initial_pose_publisher.py) near (−2.0, −0.5, 0) with relative wheel motion. Each scan uses the latest wheel pose within 0.1 s.

```math
T_{\mathrm{guess}}=T_{\mathrm{start}}\,T_{\mathrm{wheel},0}^{-1}\,T_{\mathrm{wheel},k}
```

1. **Correspondence.** Transform each scan point by the current estimate and find its nearest map point by squared Euclidean distance. Discard pairs farther than 0.30 m. At least three matches are required.
2. **Rigid correction.** For transformed source points $p_i$ and targets $q_i$, subtract the matched centroids and factor the cross-covariance by singular value decomposition. The determinant term prevents reflections.

```math
H=\sum_i(p_i-\bar p)(q_i-\bar q)^T=U\Sigma V^T
```

```math
D=\begin{bmatrix}1&0\\0&\det(VU^T)\end{bmatrix},\qquad
A=VDU^T,\qquad t=\bar q-A\bar p
```

3. **Iteration.** Left-compose the rotation $A$ and translation $t$ with the current pose, then recompute matches. The [solver](../src/sensor_models/include/sensor_models/icp_2d.hpp) rejects a non-finite or near-zero cross-covariance. Evaluation allows 30 iterations. Translation and absolute rotation corrections must both fall below 0.001 m and 0.001 rad respectively. The final fit must retain at least three matches.

Only converged poses are published on `/lidar/icp_pose` in `map` with the original scan timestamp. The fit RMSE describes point correspondence distances. Absolute localization error is measured separately against Gazebo.

## Evaluation and synchronization

See [launch commands](../README.md#launch-modes) and [LiDAR settings](../analysis/lidar-evaluation.md). Both mission evaluators use the same [four goals](../src/my_cool_project/my_cool_project/run_demo.py) and [controller](../src/my_cool_project/my_cool_project/demo_controller.py). The launcher waits for sensor data, AMCL and the map-to-odom transform before starting navigation. Failed or incomplete runs do not publish a new standard evaluation. Complete outputs are staged and exchanged atomically on Linux.

| Evaluation | Time base and frames | Output under `analysis/results/` |
|---|---|---|
| [Wheel only](../analysis/evaluate_wheel_odometry.py) | Exact intersection of integer nanosecond stamps. Each trajectory is expressed relative to its own first matched pose. Coverage is matches divided by wheel samples. | `latest/` |
| [LiDAR and wheel](../analysis/evaluate_lidar.py) | Use ICP timestamps. Transform wheel poses with the same origin and map start as ICP. Treat Gazebo world → map as identity for this map. Retain absolute ICP bias. | `lidar/latest/` |

For LiDAR evaluation, interpolate position linearly between surrounding samples and yaw along the shortest arc. With interpolation fraction $f$, the heading is

```math
\theta(t)=\mathrm{wrap}\bigl(\theta_a+f\,\mathrm{wrap}(\theta_b-\theta_a)\bigr),\qquad
f=\frac{t-t_a}{t_b-t_a}
```

Exact samples need no interpolation. Missing brackets and gaps over 0.1 s exclude rows. Invalid measurements, duplicate timestamps or time reversals invalidate the recording. Synchronization coverage counts usable ICP poses. Scan publication coverage counts recorded scans with a matching pose and includes startup losses.

For either estimator, compare position and wrapped heading with the reference at the same time. Wheel-only alignment uses the inverse initial rigid pose for each stream. Distances sum consecutive matched positions.

```math
e_{p,k}=\lVert p_k-p_{\mathrm{ref},k}\rVert_2,\qquad
e_{\theta,k}=\mathrm{wrap}(\theta_k-\theta_{\mathrm{ref},k})
```

```math
\mathrm{RMSE}(e)=\sqrt{\frac{1}{N}\sum_{k=1}^{N}e_k^2},\qquad
L=\sum_{k=2}^{N}\lVert p_k-p_{k-1}\rVert_2
```

Maximum and final errors use the largest and last position errors. Wheel-only evaluation also reports RMSE of the forward and angular velocity differences.

## Calibration and model export

Run the [Docker calibration examples](../README.md#calibration-runs) with one new `run_*` directory per trial. Each contains `experiment_window.csv` and `lidar/latest/`. The window selects the samples used for calibration. Raw files may also include startup data. Generated recordings stay outside Git.

| Mode | Protocol | Purpose |
|---|---|---|
| `stationary` | Five 30 s windows. Standalone map server, no AMCL or navigation. Wait for fresh matched samples, then allow 2 s of simulation warm-up. | Estimate variation at rest and check for unintended motion. Maximum reference displacement was below 1.86 µm in every window. |
| `mission_validation` | Three repetitions of the original four goals. Windows lasted 69.649, 68.835 and 69.848 s from the pre-start callback to the final matched sample. | Pool operational motion and pose residuals for the exported model. |

Use the same host shell and `batch` variable as in the README. Each command writes `uncertainty_summary.txt` in the supplied directory. The second also writes a **candidate** YAML under the batch, leaving the tracked configuration untouched. Model export requires mission-validation windows only.

```bash
docker exec proi_dev python3 analysis/summarize_uncertainty.py "$batch/stationary"
docker exec proi_dev python3 analysis/summarize_uncertainty.py "$batch/mission_validation" \
  --model-output "$batch/sensor_uncertainty.yaml"
```

### Wheel motion residuals and process covariance

The [summarizer](../analysis/summarize_uncertainty.py) resamples the two raw odometry streams on a 0.2 s grid inside each window. It unwraps yaw before interpolation and rejects extrapolation or interpolation across gaps greater than 100 ms. Each stream expresses translation in its own robot frame at the **start** of the interval. Let $B(a)$ denote a planar rotation by angle $a$.

```math
u_k=\begin{bmatrix}
B(-\theta_k)(p_{k+1}-p_k)\\
\mathrm{wrap}(\theta_{k+1}-\theta_k)
\end{bmatrix},\qquad
e^Q_k=u^{\mathrm{wheel}}_k-u^{\mathrm{ref}}_k
```

The yaw component of the residual is wrapped again. The sample covariance $Q$ describes **local motion error per 0.2 s**. It is distinct from accumulated trajectory error and from the wheel node’s message covariance.

### LiDAR residuals and measurement covariance

Each accepted ICP observation is compared with the synchronized map-frame reference inside the window. The sample covariance $R$ describes **absolute pose error per observation**.

```math
e^R_k=\begin{bmatrix}
x^{\mathrm{ICP}}_k-x^{\mathrm{ref}}_k\\
y^{\mathrm{ICP}}_k-y^{\mathrm{ref}}_k\\
\mathrm{wrap}(\theta^{\mathrm{ICP}}_k-\theta^{\mathrm{ref}}_k)
\end{bmatrix}
```

### Statistics

For either residual sequence, the bias is the sample mean. The covariance measures spread around that mean. Standard deviations are the square roots of the diagonal entries. Correlation removes units and shows how components vary together when both standard deviations are positive.

```math
\mu=\frac{1}{N}\sum_{k=1}^{N}e_k,\qquad
C=\frac{1}{N-1}\sum_{k=1}^{N}(e_k-\mu)(e_k-\mu)^T
```

```math
\sigma_i=\sqrt{C_{ii}},\qquad
\rho_{ij}=\frac{C_{ij}}{\sigma_i\sigma_j},\qquad
M=\frac{1}{N}\sum_{k=1}^{N}e_ke_k^T
```

The YAML also records the uncentered second moment $M$, which includes bias. The exported covariance uses the centred estimator. No bias correction is applied. The summary reports correlations separately.

## Operational uncertainty

These are the pooled residuals for the recorded windows. Wheel RMSE describes **one local step** and LiDAR RMSE describes **one map pose**. Comparing these numbers directly would mix two different quantities.

| Dataset | Wheel intervals | Wheel planar RMSE (mm) | ICP poses | ICP planar RMSE (mm) |
|---|---:|---:|---:|---:|
| Stationary, 5 runs | 750 | 0.0000374 | 752 | 1.788563 |
| Four waypoints, 3 runs | 1,041 | 0.157541 | 1,044 | 5.976032 |

The [checked-in YAML](../config/sensor_uncertainty.yaml) uses the **three mission runs only**. Its status is `preliminary_operational_calibration`. The tables below round the stored values. Rows and columns follow x, y, yaw. Wheel x/y are forward/lateral components. LiDAR x/y are map axes.

| Residual statistic | x (m) | y (m) | yaw (rad) |
|---|---:|---:|---:|
| Wheel bias | -1.325346e-5 | 1.833749e-6 | -6.248800e-6 |
| Wheel standard deviation | 1.525047e-4 | 3.749813e-5 | 1.486728e-3 |
| LiDAR bias | 2.075397e-3 | 3.510501e-5 | -1.226451e-3 |
| LiDAR standard deviation | 4.074582e-3 | 3.851279e-3 | 3.889078e-3 |

**Covariance matrices.** Position entries use m², position–yaw entries use m·rad and yaw variance uses rad².

| Matrix and row | x | y | yaw |
|---|---:|---:|---:|
| Q · x | 2.325767e-8 | 1.002798e-9 | -2.220290e-8 |
| Q · y | 1.002798e-9 | 1.406110e-9 | 2.933680e-8 |
| Q · yaw | -2.220290e-8 | 2.933680e-8 | 2.210361e-6 |
| R · x | 1.660222e-5 | 3.086574e-6 | 5.824330e-6 |
| R · y | 3.086574e-6 | 1.483235e-5 | -4.301556e-6 |
| R · yaw | 5.824330e-6 | -4.301556e-6 | 1.512493e-5 |

| Derived correlation | x–y | x–yaw | y–yaw |
|---|---:|---:|---:|
| Wheel | 0.17536 | -0.09793 | 0.52623 |
| LiDAR | 0.19669 | 0.36755 | -0.28719 |

The strongest of these correlations is between lateral wheel error and yaw error. Keeping the off-diagonal entries preserves that relationship. The summary also groups intervals by observed wheel speed and turn rate. The YAML pools samples across the route, so longer periods contribute more residuals.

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

### Wheel-only evaluation

**Earlier stationary check.** Over 14.008 s, 413 measurements matched with 100% wheel timestamp coverage. Position RMSE was `2.090439486e-08 m` and final drift was `2.641489569e-08 m`.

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

#### Representative plots — Automated 2

All three plots come from the same 76.092 s recording. Every one of the 2,239 wheel samples matched a reference timestamp. The reference stream contained 2,314 samples.

![Automated 2 reference and wheel trajectories aligned at the starting pose](assets/m1/trajectory.png)

![Automated 2 signed x and y errors and total position error over time](assets/m1/position_error.png)

![Automated 2 wrapped heading error in degrees over time](assets/m1/heading_error.png)

### LiDAR and wheel comparison on the 1 cm map

In the [saved evaluation](assets/m1/lidar/world_1cm/metrics.csv), all 353 ICP poses synchronized over 70.4 s at 5 Hz. Of 358 recorded scans, 353 had a matching pose (98.60%). This individual trajectory comparison is separate from the pooled calibration.

| Estimate | Position RMSE (mm) | Heading RMSE (°) | Final position error (mm) |
|---|---:|---:|---:|
| Wheel | 21.602 | 0.478 | 26.901 |
| ICP | 6.325 | 0.239 | 7.015 |

[Trajectory](assets/m1/lidar/world_1cm/trajectory.png) · [Position errors](assets/m1/lidar/world_1cm/position_error.png) · [Heading errors](assets/m1/lidar/world_1cm/heading_error.png)

## Limitations and implications for M2

- These measurements describe the simulated Burger, the selected map and three operational runs. Continuous joint angles omit encoder quantization. No additional artificial noise was injected into the wheel model.
- Wheel prediction initializes ICP, so process and observation errors may be correlated. The YAML contains separate within-sensor covariances. It does not estimate cross-sensor covariance or temporal independence.
- ICP statistics cover successful, synchronized poses. Failed alignments and map registration errors can affect performance. Validate residuals and outlier handling on held-out data before assuming a fixed observation model.
- M2 must account for the local motion frame and 0.2 s interval when propagating uncertainty. The map-frame observation has a measurable bias. Decide how to handle that bias before using the exported matrices.
- **Verification boundary.** Automated interruption checks passed during development. A manual Ctrl+C check of the full launcher and a fresh end-to-end rerun of every mode remain unverified in this audit. No M2 filter has consumed the calibration yet.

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
