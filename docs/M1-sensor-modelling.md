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

The [model tests](../src/sensor_models/test/test_wheel_odometry.cpp) cover integration, turning, reset and invalid parameters. The [evaluation tests](../analysis/test_wheel_evaluation.py) exercise synchronization, failure handling and safe replacement. A ROS service test checks the compiled node against synthetic joint messages. Automated interruption testing passed. Manual interruption testing is deferred.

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
