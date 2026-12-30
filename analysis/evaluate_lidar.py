"""Absolute map-frame comparison at original ICP scan timestamps."""
from bisect import bisect_left
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from time import monotonic

import numpy as np
import pandas as pd
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from evaluate_wheel_odometry import FILES, RESULTS, plt, publish_results

OUTPUTS = FILES + ("icp_pose_raw.csv", "scan_timestamps.csv", "wheel_origin.csv")
COLUMNS = ["time_ns", "x", "y", "yaw"]
# Two nominal 34 ms intervals fit, three do not. Allow one missed update.
DEFAULT_GAP = 0.1


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def pose_values(pose):
    p, q = pose.position, pose.orientation
    if not all(map(math.isfinite, (p.x, p.y, p.z, q.w, q.x, q.y, q.z))):
        raise ValueError("Non-finite pose")
    if not math.isclose(math.hypot(q.w, q.x, q.y, q.z), 1, abs_tol=1e-3):
        raise ValueError("Invalid pose quaternion")
    yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
    return p.x, p.y, yaw


def stamp_ns(header):
    t = header.stamp
    if t.sec < 0 or t.nanosec >= 10**9:
        raise ValueError("Invalid simulation time")
    return t.sec * 10**9 + t.nanosec


def append_sample(stream, sample):
    if sample[0] < 0 or not all(map(math.isfinite, sample)):
        raise ValueError("Invalid sample")
    if stream and sample[0] <= stream[-1][0]:
        raise ValueError("Duplicate timestamp or simulation time reset")
    stream.append(sample)


def interpolate(stream, stamp, gap_ns):
    """Use only a measured pose or a bounded bracket, never extrapolate."""
    i = bisect_left(stream, (stamp,))
    if i < len(stream) and stream[i][0] == stamp:
        return stream[i][1:]
    if not i or i == len(stream):
        return None
    t, x, y, a = stream[i - 1]
    u, X, Y, b = stream[i]
    if not 0 < u - t <= gap_ns:
        return None
    f = (stamp - t) / (u - t)
    return x + f*(X-x), y + f*(Y-y), wrap(a + f*wrap(b-a))


def wheel_to_map(pose, origin, initial):
    """T_map_initial * inverse(T_wheel_origin) * T_wheel_current."""
    x, y, yaw = pose
    dx, dy = x - origin[0], y - origin[1]
    angle = initial[2] - origin[2]
    c, s = math.cos(angle), math.sin(angle)
    return initial[0] + c*dx - s*dy, initial[1] + s*dx + c*dy, wrap(yaw + angle)


class Recording:
    def __init__(self, initial, gap=DEFAULT_GAP):
        if not math.isfinite(gap) or gap <= 0:
            raise ValueError("Expected a finite positive interpolation gap")
        self.gap_ns = round(gap * 1e9)
        self.initial = initial
        self.origin = None
        self.gt, self.wheel, self.icp, self.scans = [], [], [], []
        self.rows = []
        self.processed = 0
        self.last_match = None

    def synchronize(self):
        if self.origin is None or not self.gt or not self.wheel:
            return
        while self.processed < len(self.icp):
            t, *icp = self.icp[self.processed]
            if t > min(self.gt[-1][0], self.wheel[-1][0]):
                break  # Wait for the right bracket on both streams.
            self.processed += 1
            if t < self.origin[0]:
                continue
            gt = interpolate(self.gt, t, self.gap_ns)
            wheel = interpolate(self.wheel, t, self.gap_ns)
            if gt is None or wheel is None:
                continue
            # Gazebo world -> map is identity for this world only.
            mapped = wheel_to_map(wheel, self.origin[1:], self.initial)
            self.rows.append((t, *gt, *mapped, *icp))
            self.last_match = monotonic()

    def evaluate(self):
        self.synchronize()
        if len(self.rows) < 2 or not self.scans:
            raise ValueError("Insufficient synchronized ICP poses or scans")
        names = ("gt", "wheel", "icp")
        df = pd.DataFrame(self.rows, columns=["time_ns"] +
                          [f"{axis}_{name}" for name in names for axis in COLUMNS[1:]])
        df["time_s"] = (df.time_ns - df.time_ns.iloc[0]) / 1e9
        published = {p[0] for p in self.icp}
        observed = sum(t in published for t, in self.scans)
        if not observed:
            raise ValueError("No matching scan and ICP timestamps")
        metrics = {
            "duration_s": df.time_s.iloc[-1],
            "gt_samples": len(self.gt), "wheel_samples": len(self.wheel),
            "icp_samples": len(self.icp), "scan_samples": len(self.scans),
            "scans_with_pose": observed,
            "scan_publication_pct": 100 * observed / len(self.scans),
            "observed_icp_hz": (len(self.icp)-1)*1e9 / (self.icp[-1][0]-self.icp[0][0]),
            "synchronized_samples": len(df),
            "rejected_icp_samples": len(self.icp) - len(df),
            "sync_coverage_pct": 100 * len(df) / len(self.icp),
            "max_gap_s": self.gap_ns / 1e9,
        }
        for name in names:
            x, y = df[f"x_{name}"], df[f"y_{name}"]
            metrics[f"{name}_distance_m"] = np.hypot(np.diff(x), np.diff(y)).sum()
            if name == "gt":
                continue
            err = np.hypot(x - df.x_gt, y - df.y_gt)
            yaw = (df[f"yaw_{name}"] - df.yaw_gt).map(wrap)
            df[f"{name}_position_error_m"] = err
            df[f"{name}_heading_error_rad"] = yaw
            rms = np.sqrt(np.mean(yaw**2))
            metrics.update({
                f"{name}_position_rmse_m": np.sqrt(np.mean(err**2)),
                f"{name}_heading_rmse_rad": rms,
                f"{name}_heading_rmse_deg": np.degrees(rms),
                f"{name}_mean_position_error_m": err.mean(),
                f"{name}_max_position_error_m": err.max(),
                f"{name}_final_position_error_m": err.iloc[-1],
            })
        if not all(map(math.isfinite, metrics.values())):
            raise ValueError("Non-finite evaluation result")
        return df, metrics

    def export(self, root=RESULTS, before_publish=None):
        root = Path(root) / "lidar"
        root.mkdir(parents=True, exist_ok=True)
        df, metrics = self.evaluate()
        with TemporaryDirectory(dir=root, prefix=".lidar-") as temp:
            stage = Path(temp)
            for filename, rows in [("ground_truth_raw", self.gt), ("wheel_odom_raw", self.wheel),
                                   ("icp_pose_raw", self.icp), ("wheel_origin", [self.origin])]:
                pd.DataFrame(rows, columns=COLUMNS).to_csv(stage / (filename + ".csv"), index=False)
            pd.DataFrame(self.scans, columns=["time_ns"]).to_csv(stage / "scan_timestamps.csv", index=False)
            df.to_csv(stage / "measurements.csv", index=False)
            pd.DataFrame([metrics]).to_csv(stage / "metrics.csv", index=False)
            plot(df, stage)
            if before_publish:
                before_publish()
            publish_results(stage, root / "latest", OUTPUTS)
        print("=== Synchronization ===")
        for key, value in metrics.items():
            print(f"{key}: {value:.10g}")
        print("Results directory:", root / "latest")
        return root / "latest"


def plot(df, stage):
    labels = {"gt": "Gazebo reference", "wheel": "Wheel odometry", "icp": "LiDAR ICP"}
    for kind in ("trajectory", "position_error", "heading_error"):
        fig, ax = plt.subplots(figsize=(10, 6))
        try:
            if kind == "trajectory":
                for name, label in labels.items():
                    ax.plot(df[f"x_{name}"], df[f"y_{name}"], label=label)
                ax.set(xlabel="Map x [m]", ylabel="Map y [m]", title="Map-frame trajectories")
                ax.set_aspect("equal", adjustable="datalim")
            else:
                heading = kind == "heading_error"
                for name in ("wheel", "icp"):
                    values = (np.degrees(df[f"{name}_heading_error_rad"]) if heading
                              else df[f"{name}_position_error_m"])
                    ax.plot(df.time_s, values, label=labels[name])
                ax.set(xlabel="Elapsed simulation time [s]", title="Error relative to Gazebo",
                       ylabel="Heading error [deg]" if heading else "Position error [m]")
            ax.grid(alpha=0.3)
            ax.legend()
            fig.tight_layout()
            fig.savefig(stage / (kind + ".png"), dpi=180)
        finally:
            plt.close(fig)


class LidarEvaluator(Node):
    def __init__(self, initial, gap):
        super().__init__("lidar_evaluator")
        self.data = Recording(initial, gap)
        self.create_subscription(Odometry, "/odom", self.reference, 100)
        self.create_subscription(Odometry, "/wheel/odom", self.odometry, 100)
        self.create_subscription(PoseStamped, "/lidar/icp_pose", self.estimate, 50)
        self.create_subscription(LaserScan, "/scan", self.scan, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, "/lidar/wheel_origin", self.origin,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    @property
    def matched(self):
        return len(self.data.rows)

    @property
    def last_match(self):
        return self.data.last_match

    def origin(self, msg):
        if self.data.origin is not None or msg.header.frame_id != "wheel_odom":
            raise ValueError("Unexpected ICP wheel origin")
        self.data.origin = (stamp_ns(msg.header), *pose_values(msg.pose))
        self.data.synchronize()

    def record(self, stream, header, pose):
        append_sample(stream, (stamp_ns(header), *pose_values(pose)))
        self.data.synchronize()

    def reference(self, msg):
        self.record(self.data.gt, msg.header, msg.pose.pose)

    def odometry(self, msg):
        if msg.header.frame_id != "wheel_odom" or msg.child_frame_id != "base_footprint":
            raise ValueError("Unexpected wheel odometry frames")
        self.record(self.data.wheel, msg.header, msg.pose.pose)

    def estimate(self, msg):
        if msg.header.frame_id != "map":
            raise ValueError("Expected map-frame ICP pose")
        self.record(self.data.icp, msg.header, msg.pose)

    def scan(self, msg):
        append_sample(self.data.scans, (stamp_ns(msg.header),))
