"""Summarize uncertainty across repeated calibration experiments."""

import argparse
from pathlib import Path

import numpy as np
import pandas as pd


def wrap(angle):
    return np.arctan2(np.sin(angle), np.cos(angle))


def load_residuals(run, window=None):
    if window is None:
        window = pd.read_csv(run / "experiment_window.csv").iloc[0]
    df = pd.read_csv(run / "lidar/latest/measurements.csv")

    df = df[df.time_ns.between(
        window.start_ns, window.end_ns
    )]

    if len(df) < 3:
        raise ValueError(f"{run}: insufficient measurements")

    gt = df[["x_gt", "y_gt", "yaw_gt"]].to_numpy()
    icp = df[["x_icp", "y_icp", "yaw_icp"]].to_numpy()

    errors = icp - gt
    errors[:, 2] = wrap(errors[:, 2])

    if not np.isfinite(errors).all():
        raise ValueError(f"{run}: invalid residuals")

    displacement = np.linalg.norm(
        gt[:, :2] - gt[0, :2], axis=1
    ).max()

    return errors, displacement


def sample_poses(path, stamps):
    df = pd.read_csv(path)

    t = df.time_ns.to_numpy(dtype=np.int64)
    poses = df[["x", "y", "yaw"]].to_numpy()

    if len(t) < 2 or np.any(np.diff(t) <= 0):
        raise ValueError(f"{path}: invalid timestamps")

    if not np.isfinite(poses).all():
        raise ValueError(f"{path}: invalid poses")

    if stamps[0] < t[0] or stamps[-1] > t[-1]:
        raise ValueError(f"{path}: extrapolation required")

    indices = np.searchsorted(t, stamps)

    for stamp, index in zip(stamps, indices):
        if t[index] != stamp:
            if t[index] - t[index - 1] > 100_000_000:
                raise ValueError(f"{path}: interpolation gap too large")

    poses[:, 2] = np.unwrap(poses[:, 2])

    return np.column_stack([
        np.interp(stamps - t[0], t - t[0], poses[:, j])
        for j in range(3)
    ])


def relative_motion(poses):
    delta = np.diff(poses, axis=0)

    c = np.cos(poses[:-1, 2])
    s = np.sin(poses[:-1, 2])

    dx = c * delta[:, 0] + s * delta[:, 1]
    dy = -s * delta[:, 0] + c * delta[:, 1]
    dyaw = wrap(delta[:, 2])

    return np.column_stack([dx, dy, dyaw])


def load_wheel_residuals(run, window=None):
    if window is None:
        window = pd.read_csv(run / "experiment_window.csv").iloc[0]

    stamps = np.arange(
        int(window.start_ns),
        int(window.end_ns) + 1,
        200_000_000,
        dtype=np.int64
    )

    if len(stamps) < 3:
        raise ValueError("Insufficient motion intervals")

    root = run / "lidar/latest"

    gt = sample_poses(root / "ground_truth_raw.csv", stamps)
    wheel = sample_poses(root / "wheel_odom_raw.csv", stamps)

    gt_motion = relative_motion(gt)
    wheel_motion = relative_motion(wheel)

    errors = wheel_motion - gt_motion
    errors[:, 2] = wrap(errors[:, 2])

    distance = np.linalg.norm(gt_motion[:, :2], axis=1).sum()

    yaw_change = np.degrees(gt_motion[:, 2].sum())

    return errors, distance, yaw_change


def statistics(errors):
    bias = errors.mean(axis=0)
    covariance = np.cov(errors, rowvar=False, ddof=1)
    sd = np.sqrt(np.diag(covariance))
    correlation = np.corrcoef(errors, rowvar=False)

    rmse = np.sqrt(
        np.mean(np.sum(errors[:, :2] ** 2, axis=1))
    )

    return (
        f"Samples: {len(errors)}\n"
        f"Bias [m, m, rad]: {bias}\n"
        f"Standard deviation [m, m, rad]: {sd}\n"
        f"Position RMSE [mm]: {rmse * 1000:.6f}\n"
        f"Covariance:\n{covariance}\n"
        f"Correlation:\n{correlation}\n"
    )


def classify_mission(run, window):
    stamps = np.arange(
        int(window.start_ns),
        int(window.end_ns) + 1,
        200_000_000,
        dtype=np.int64
    )

    raw = run / "lidar/latest"

    wheel = relative_motion(sample_poses(
        raw / "wheel_odom_raw.csv", stamps
    ))

    gt = relative_motion(sample_poses(
        raw / "ground_truth_raw.csv", stamps
    ))

    velocity = wheel[:, 0] / 0.2
    omega = wheel[:, 2] / 0.2

    moving = np.abs(velocity) >= 0.02
    rotating = np.abs(omega) >= 0.10

    labels = np.full(len(wheel), "low_speed", dtype="U24")

    labels[moving & ~rotating & (velocity > 0)] = "forward"
    labels[moving & ~rotating & (velocity < 0)] = "reverse"
    labels[~moving & rotating & (omega < 0)] = "clockwise"
    labels[~moving & rotating & (omega > 0)] = "counterclockwise"
    labels[moving & rotating] = "combined"

    wheel_errors = wheel - gt
    wheel_errors[:, 2] = wrap(wheel_errors[:, 2])

    df = pd.read_csv(raw / "measurements.csv")
    df = df[df.time_ns.between(
        window.start_ns, window.end_ns
    )]

    lidar_errors = (
        df[["x_icp", "y_icp", "yaw_icp"]].to_numpy()
        - df[["x_gt", "y_gt", "yaw_gt"]].to_numpy()
    )

    lidar_errors[:, 2] = wrap(lidar_errors[:, 2])

    indices = np.searchsorted(
        stamps, df.time_ns.to_numpy(), side="right"
    ) - 1

    inside = (indices >= 0) & (indices < len(labels))
    lidar_labels = labels[indices[inside]]
    lidar_errors = lidar_errors[inside]

    result = {}

    for mode in np.unique(labels):
        result[mode] = (
            wheel_errors[labels == mode],
            lidar_errors[lidar_labels == mode]
        )

    return result


def noise_statistics(errors):
    errors = np.asarray(errors, dtype=float)

    if errors.ndim != 2 or errors.shape[1] != 3 or len(errors) < 2:
        raise ValueError("Expected at least two 3D residuals")

    if not np.isfinite(errors).all():
        raise ValueError("Non-finite residuals")

    covariance = np.cov(errors, rowvar=False, ddof=1)

    return {
        "sample_count": len(errors),
        "bias": errors.mean(axis=0).tolist(),
        "standard_deviation": np.sqrt(np.diag(covariance)).tolist(),
        "covariance": covariance.tolist(),
        "uncentered_second_moment":
            (errors.T @ errors / len(errors)).tolist(),
    }


def export_noise_model(output, group, directory, run_count):
    import yaml

    model = {
        "schema_version": 1,
        "status": "preliminary_operational_calibration",
        "source": str(directory),
        "run_count": run_count,
        "state_order": ["x", "y", "yaw"],
        "state_units": ["m", "m", "rad"],
        "bias_correction_applied": False,
        "wheel_motion": {
            "frame": "local_robot",
            "interval_s": 0.2,
            "residual": "wheel_increment_minus_ground_truth_increment",
            **noise_statistics(np.concatenate(group["wheel"]))
        },
        "lidar_measurement": {
            "frame": "map",
            "residual": "icp_pose_minus_ground_truth_pose",
            **noise_statistics(np.concatenate(group["lidar"]))
        }
    }

    output.parent.mkdir(parents=True, exist_ok=True)

    output.write_text(yaml.safe_dump(model, sort_keys=False))

    print(f"Noise model saved to: {output}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--model-output", type=Path)
    args = parser.parse_args()

    runs = sorted(args.directory.glob("run_*"))

    if not runs:
        raise ValueError("No experiment runs found")

    groups = {}
    classified = {}
    summary = []

    for run in runs:
        windows = pd.read_csv(run / "experiment_window.csv")

        last_end = -1

        for _, window in windows.iterrows():
            mode = str(window["mode"])

            if window.start_ns < last_end:
                raise ValueError("Overlapping calibration windows")

            last_end = window.end_ns

            errors, displacement = load_residuals(run, window)
            wheel_errors, distance, yaw_change = \
                load_wheel_residuals(run, window)

            group = groups.setdefault(
                mode, {"lidar": [], "wheel": []}
            )

            group["lidar"].append(errors)
            group["wheel"].append(wheel_errors)

            if mode == "mission_validation":
                for label, (we, le) in classify_mission(
                    run, window
                ).items():
                    bucket = classified.setdefault(
                        label, {"wheel": [], "lidar": []}
                    )
                    if len(we):
                        bucket["wheel"].append(we)
                    if len(le):
                        bucket["lidar"].append(le)

            summary.append(
                f"=== {run.name}: {mode} ===\n"
                f"Maximum GT displacement [m]: {displacement:.6e}\n"
                f"Reference travel [m]: {distance:.6f}\n"
                f"Reference signed yaw change [deg]: {yaw_change:.4f}\n"
                + "\nLiDAR measurement uncertainty:\n"
                + statistics(errors)
                + "\nWheel motion uncertainty (dt = 0.2 s):\n"
                + statistics(wheel_errors)
            )

        if len(windows) > 1:
            raw = run / "lidar/latest/ground_truth_raw.csv"

            stamps = np.array([
                int(windows.start_ns.iloc[0]),
                int(windows.end_ns.iloc[-1])
            ], dtype=np.int64)

            poses = sample_poses(raw, stamps)
            net = poses[1, :2] - poses[0, :2]

            heading = np.degrees(
                wrap(poses[1, 2] - poses[0, 2])
            )

            summary.append(
                f"=== {run.name}: Return validation ===\n"
                f"Net displacement [m]: {np.linalg.norm(net):.6f}\n"
                f"Net heading change [deg]: {heading:.6f}\n"
            )

    for mode, group in groups.items():
        summary.append(
            f"=== Combined {mode}: LiDAR uncertainty ===\n"
            + statistics(np.concatenate(group["lidar"]))
        )

        summary.append(
            f"=== Combined {mode}: Wheel uncertainty ===\n"
            + statistics(np.concatenate(group["wheel"]))
        )

    for label, bucket in sorted(classified.items()):
        for sensor in ["wheel", "lidar"]:
            if bucket[sensor]:
                errors = np.concatenate(bucket[sensor])

                summary.append(
                    f"=== Classified {label}: {sensor} uncertainty ===\n"
                    + (
                        statistics(errors) if len(errors) >= 3
                        else f"Insufficient samples: {len(errors)}\n"
                    )
                )

    report = "\n".join(summary)
    output = args.directory / "uncertainty_summary.txt"
    output.write_text(report)

    print(report)
    print(f"Summary saved to: {output}")

    if args.model_output is not None:
        if set(groups) != {"mission_validation"}:
            raise ValueError(
                "Operational model export requires mission validation data"
            )

        export_noise_model(
            args.model_output,
            groups["mission_validation"],
            args.directory,
            len(runs)
        )


if __name__ == "__main__":
    main()
