#!/usr/bin/env python3

import math
from pathlib import Path
import ctypes
import os
from tempfile import TemporaryDirectory
from time import monotonic

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry


RESULTS = Path(__file__).resolve().parent / "results"
FILES = ("ground_truth_raw.csv", "wheel_odom_raw.csv", "measurements.csv",
         "metrics.csv", "trajectory.png", "position_error.png", "heading_error.png")


def publish_results(stage, latest, files=FILES):
    """Atomically exchange complete directories on the Linux workspace."""
    for name in files:
        path = stage / name
        if not path.is_file() or not path.stat().st_size:
            raise ValueError(f"Missing or empty output: {name}")
    if latest.is_symlink():
        raise ValueError("Refusing to replace a symlink")
    if not latest.exists():
        stage.rename(latest)
        return
    if not latest.is_dir():
        raise ValueError("Expected a results directory")
    # Linux renameat2(RENAME_EXCHANGE) leaves the old run at the temporary
    # path for cleanup. Unsupported filesystems fail without moving latest.
    libc = ctypes.CDLL(None, use_errno=True)
    at_fdcwd, exchange = -100, 2
    if libc.renameat2(at_fdcwd, os.fsencode(stage), at_fdcwd, os.fsencode(latest), exchange):
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error))


class WheelOdometryEvaluator(Node):

    def __init__(self):
        super().__init__("wheel_odometry_evaluator")

        # Independent measurement storage
        self.ground_truth = []
        self.wheel_odom = []

        self.matched = 0
        self.last_match = None
        self.indices = [0, 0]

        # Ground truth subscription
        self.gt_sub = self.create_subscription(
            Odometry,
            "/odom",
            self.ground_truth_callback,
            100
        )

        # Wheel odometry subscription
        self.wheel_sub = self.create_subscription(
            Odometry,
            "/wheel/odom",
            self.wheel_callback,
            100
        )

        # Recording status
        self.status_timer = self.create_timer(
            5.0,
            self.print_status
        )

        self.get_logger().info(
            "Wheel odometry evaluation started."
        )

    @staticmethod
    def extract_measurement(msg):

        # Simulation timestamp
        stamp = msg.header.stamp

        if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000:
            raise ValueError("Invalid simulation timestamp")
        time_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

        # Position
        position = msg.pose.pose.position

        # Quaternion
        q = msg.pose.pose.orientation

        # Convert quaternion to yaw
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        # Velocity
        linear_velocity = msg.twist.twist.linear.x
        angular_velocity = msg.twist.twist.angular.z

        return {
            "time_ns": time_ns,
            "x": position.x,
            "y": position.y,
            "yaw": yaw,
            "v": linear_velocity,
            "omega": angular_velocity
        }

    def ground_truth_callback(self, msg):
        self.record(self.ground_truth, msg)

    def wheel_callback(self, msg):
        self.record(self.wheel_odom, msg)

    def record(self, stream, msg):
        sample = self.extract_measurement(msg)
        if not all(math.isfinite(value) for value in sample.values()):
            raise ValueError("Non-finite odometry measurement")
        if stream and sample["time_ns"] <= stream[-1]["time_ns"]:
            raise ValueError("Non-increasing simulation timestamps")
        stream.append(sample)

        # Incremental exact matches for readiness and the live watchdog.
        i, j = self.indices
        while i < len(self.ground_truth) and j < len(self.wheel_odom):
            gt = self.ground_truth[i]["time_ns"]
            wheel = self.wheel_odom[j]["time_ns"]
            if gt == wheel:
                self.matched += 1
                self.last_match = monotonic()
            if gt <= wheel:
                i += 1
            if wheel <= gt:
                j += 1
        self.indices = [i, j]

    def export(self, root=RESULTS, before_publish=None):
        root.mkdir(parents=True, exist_ok=True)
        latest = root / "latest"
        with TemporaryDirectory(dir=root, prefix=".wheel-") as temp:
            self.output_dir = Path(temp)
            self.save_raw_data()
            data = self.evaluate()
            self.generate_plots(data)
            if before_publish:
                before_publish()
            publish_results(self.output_dir, latest)
        self.output_dir = latest
        print(f"Results directory: {latest}")
        return latest

    def print_status(self):

        self.get_logger().info(
            f"Ground truth samples: {len(self.ground_truth)} | "
            f"Wheel odometry samples: {len(self.wheel_odom)}"
        )

    def save_raw_data(self):

        gt_df = pd.DataFrame(self.ground_truth)
        wheel_df = pd.DataFrame(self.wheel_odom)

        gt_df.to_csv(
            self.output_dir / "ground_truth_raw.csv",
            index=False
        )

        wheel_df.to_csv(
            self.output_dir / "wheel_odom_raw.csv",
            index=False
        )

        print(f"Ground truth samples: {len(gt_df)}")
        print(f"Wheel odometry samples: {len(wheel_df)}")


    @staticmethod
    def normalize_angle(angle):
        return np.arctan2(np.sin(angle), np.cos(angle))

    @staticmethod
    def align_trajectory(df, suffix):

        # Extract original trajectory
        x = df[f"x_{suffix}"].to_numpy()
        y = df[f"y_{suffix}"].to_numpy()
        yaw = df[f"yaw_{suffix}"].to_numpy()

        # Initial robot pose
        x0 = x[0]
        y0 = y[0]
        yaw0 = yaw[0]

        # Remove initial translation
        dx = x - x0
        dy = y - y0

        # Rotate into initial robot coordinate frame
        df[f"x_{suffix}_aligned"] = (
            np.cos(yaw0) * dx + np.sin(yaw0) * dy
        )

        df[f"y_{suffix}_aligned"] = (
            -np.sin(yaw0) * dx + np.cos(yaw0) * dy
        )

        # Remove initial heading
        df[f"yaw_{suffix}_aligned"] = (
            WheelOdometryEvaluator.normalize_angle(yaw - yaw0)
        )

        return df

    def evaluate(self):

        gt = pd.DataFrame(self.ground_truth)
        wheel = pd.DataFrame(self.wheel_odom)

        if gt.empty or wheel.empty:
            raise ValueError("Insufficient measurements.")

        # Reject duplicate timestamps or simulation resets
        for name, data in [
            ("Ground truth", gt),
            ("Wheel odometry", wheel)
        ]:
            if not np.isfinite(data.to_numpy()).all() or (data["time_ns"] < 0).any():
                raise ValueError(f"{name}: invalid measurements")
            if (data["time_ns"].diff() <= 0).any():
                raise ValueError(f"{name}: non-increasing timestamps.")

        # Exact timestamp synchronization
        df = pd.merge(
            gt,
            wheel,
            on="time_ns",
            how="inner",
            suffixes=("_gt", "_wheel"),
            validate="one_to_one"
        )

        if len(df) < 2:
            raise ValueError("Insufficient synchronized measurements.")

        print("\n=== Synchronization ===")
        print(f"Ground truth samples: {len(gt)}")
        print(f"Wheel samples: {len(wheel)}")
        print(f"Matched samples: {len(df)}")
        print(f"Wheel coverage: {100 * len(df) / len(wheel):.2f}%")

        # Elapsed simulation time in seconds
        df["time_s"] = (
            df["time_ns"] - df["time_ns"].iloc[0]
        ) / 1e9

        # Align both trajectories
        df = self.align_trajectory(df, "gt")
        df = self.align_trajectory(df, "wheel")

        # Position errors
        df["error_x"] = (
            df["x_wheel_aligned"] - df["x_gt_aligned"]
        )

        df["error_y"] = (
            df["y_wheel_aligned"] - df["y_gt_aligned"]
        )

        df["error_position"] = np.hypot(
            df["error_x"],
            df["error_y"]
        )

        # Heading error
        df["error_yaw"] = self.normalize_angle(
            df["yaw_wheel_aligned"] -
            df["yaw_gt_aligned"]
        )

        # Velocity errors
        df["error_v"] = df["v_wheel"] - df["v_gt"]

        df["error_omega"] = (
            df["omega_wheel"] - df["omega_gt"]
        )

        # Calculate trajectory lengths
        gt_distance = np.hypot(
            np.diff(df["x_gt_aligned"]),
            np.diff(df["y_gt_aligned"])
        ).sum()

        wheel_distance = np.hypot(
            np.diff(df["x_wheel_aligned"]),
            np.diff(df["y_wheel_aligned"])
        ).sum()

        # Calculate evaluation metrics
        metrics = {
            "duration_s": df["time_s"].iloc[-1],
            "matched_samples": len(df),
            "gt_distance_m": gt_distance,
            "wheel_distance_m": wheel_distance,
            "rmse_x_m": np.sqrt(np.mean(df["error_x"]**2)),
            "rmse_y_m": np.sqrt(np.mean(df["error_y"]**2)),
            "rmse_position_m": np.sqrt(
                np.mean(df["error_position"]**2)
            ),
            "rmse_yaw_rad": np.sqrt(
                np.mean(df["error_yaw"]**2)
            ),
            "rmse_yaw_deg": np.degrees(
                np.sqrt(np.mean(df["error_yaw"]**2))
            ),
            "max_position_error_m": df["error_position"].max(),
            "final_drift_m": df["error_position"].iloc[-1],
            "rmse_velocity_m_s": np.sqrt(
                np.mean(df["error_v"]**2)
            ),
            "rmse_angular_velocity_rad_s": np.sqrt(
                np.mean(df["error_omega"]**2)
            )
        }

        # Save synchronized measurements
        df.to_csv(
            self.output_dir / "measurements.csv",
            index=False
        )

        # Save evaluation metrics
        pd.DataFrame([metrics]).to_csv(
            self.output_dir / "metrics.csv",
            index=False
        )

        print("\n=== Evaluation Results ===")

        for key, value in metrics.items():
            print(f"{key}: {value:.10g}")

        return df

    def generate_plots(self, df):

        if df is None or df.empty:
            return

        time = df["time_s"]

        # -----------------------------------------
        # 1. Trajectory comparison
        # -----------------------------------------
        fig, ax = plt.subplots(figsize=(10, 7))

        ax.plot(
            df["x_gt_aligned"],
            df["y_gt_aligned"],
            label="Ground truth",
            color="black",
            linewidth=2
        )

        ax.plot(
            df["x_wheel_aligned"],
            df["y_wheel_aligned"],
            label="Wheel odometry",
            color="tab:blue",
            linestyle="--",
            linewidth=1.5
        )

        ax.scatter(
            0, 0,
            color="green",
            label="Start",
            s=80,
            zorder=5
        )

        ax.scatter(
            df["x_gt_aligned"].iloc[-1],
            df["y_gt_aligned"].iloc[-1],
            color="red",
            marker="x",
            label="Ground truth end",
            s=100,
            zorder=5
        )

        ax.set_title("Ground Truth vs Wheel Odometry")
        ax.set_xlabel("X position [m]")
        ax.set_ylabel("Y position [m]")
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(True, alpha=0.3)
        ax.legend()

        fig.tight_layout()

        fig.savefig(
            self.output_dir / "trajectory.png",
            dpi=200
        )

        plt.close(fig)

        # -----------------------------------------
        # 2. Position errors
        # -----------------------------------------
        fig, axes = plt.subplots(
            3, 1,
            figsize=(10, 8),
            sharex=True
        )

        errors = [
            ("error_x", "X error [m]", "tab:blue"),
            ("error_y", "Y error [m]", "tab:orange"),
            ("error_position", "Position error [m]", "tab:red")
        ]

        for ax, (column, label, color) in zip(axes, errors):

            ax.plot(
                time,
                df[column],
                color=color,
                linewidth=1.2
            )

            ax.set_ylabel(label)
            ax.grid(True, alpha=0.3)

        axes[-1].set_xlabel("Simulation time [s]")

        fig.suptitle("Wheel Odometry Position Errors")
        fig.tight_layout()

        fig.savefig(
            self.output_dir / "position_error.png",
            dpi=200
        )

        plt.close(fig)

        # -----------------------------------------
        # 3. Heading error
        # -----------------------------------------
        fig, ax = plt.subplots(figsize=(10, 5))

        ax.plot(
            time,
            np.degrees(df["error_yaw"]),
            color="tab:purple",
            linewidth=1.2
        )

        ax.set_title("Wheel Odometry Heading Error")
        ax.set_xlabel("Simulation time [s]")
        ax.set_ylabel("Heading error [deg]")
        ax.grid(True, alpha=0.3)

        fig.tight_layout()

        fig.savefig(
            self.output_dir / "heading_error.png",
            dpi=200
        )

        plt.close(fig)



def main(args=None):
    # Only the standalone recorder treats Ctrl+C as a request to export.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = WheelOdometryEvaluator()
    try:
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            print("\nRecording stopped.")
            node.export()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
