"""Start ICP after stationary wheel reset, then supervise the shared mission."""
from collections import deque
import math
import csv
from time import monotonic
import os
from pathlib import Path
import signal
import subprocess
import sys

from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
import rclpy
from rclpy.signals import SignalHandlerOptions

from evaluate_lidar import DEFAULT_GAP, LidarEvaluator, pose_values, stamp_ns
from my_cool_project.demo_controller import Controller
from my_cool_project.initial_pose_publisher import initial_pose
from run_wheel_experiment import check_wheel, request_shutdown, reset_wheel, run_mission, wait_for


def stationary_reset(pid):
    node = rclpy.create_node("wheel_stationary_check")
    stamps = deque(maxlen=10)

    def observe(msg):
        stamp = stamp_ns(msg.header)
        twist = msg.twist.twist
        if not (abs(twist.linear.x) < 0.002 and abs(twist.angular.z) < 0.01):
            stamps.clear()
            return
        if stamps and not 0 < stamp - stamps[-1] <= 100_000_000:
            stamps.clear()
        stamps.append(stamp)

    try:
        node.create_subscription(Odometry, "/wheel/odom", observe, 10)
        wait_for(node, lambda: len(stamps) == stamps.maxlen, pid, "stationary wheels")
    finally:
        node.destroy_node()
    reset_wheel(pid)


def icp_command(initial):
    params = dict(zip(("initial_x", "initial_y", "initial_yaw"), initial))
    params.update(use_sim_time="true",
                  map_surface_only=os.getenv("ICP_MAP_SURFACE_ONLY", "true").lower() == "true",
                  icp_max_iterations=int(os.getenv("ICP_MAX_ITERATIONS", "30")),
                  icp_translation_tolerance=float(os.getenv("ICP_TRANSLATION_TOLERANCE", "0.001")),
                  icp_rotation_tolerance=float(os.getenv("ICP_ROTATION_TOLERANCE", "0.001")))
    binary = Path(get_package_prefix("sensor_models")) / "lib/sensor_models/lidar_observation_node"
    cmd = [str(binary), "--ros-args"]
    for key, value in params.items():
        if key.startswith("icp_") and not (math.isfinite(value) and value > 0):
            raise ValueError(f"Invalid parameter {key}")
        cmd.extend(["-p", f"{key}:={value}"])
    return cmd


def stationary_experiment(node, pid, fresh, duration):
    """Observe stationary poses using simulation timestamps."""

    wait_for(
        node,
        lambda: fresh() and node.matched >= 2,
        pid,
        "fresh synchronized measurements"
    )

    def wait_until_stamp(target, description):
        def reached():
            if monotonic() - node.last_match > 5:
                raise TimeoutError("Synchronized measurements stopped")
            return fresh() and node.data.rows[-1][0] >= target

        wait_for(
            node, reached, pid, description,
            timeout=max(120, duration * 10)
        )

    warmup_end = node.data.rows[-1][0] + 2_000_000_000
    wait_until_stamp(warmup_end, "stationary warm-up")

    start_ns = node.data.rows[-1][0]
    end_ns = start_ns + round(duration * 1e9)

    print(f"Starting stationary experiment: {duration} s")
    wait_until_stamp(end_ns, "stationary recording")

    print("Stationary experiment completed.")
    return start_ns, end_ns


def supervise(node, pid, process):
    def alive():
        check_wheel(pid)
        if process.poll() is not None:
            raise RuntimeError("ICP node exited. Check lidar.log")

    def fresh():
        alive()
        d = node.data
        now = node.get_clock().now().nanoseconds
        return (d.origin is not None and d.rows and
                all(stream and abs(now - stream[-1][0]) < 1_000_000_000
                    for stream in (d.gt, d.wheel, d.scans, d.rows)))

    mode = os.getenv("PROI_LIDAR_EXPERIMENT", "mission")

    if mode == "mission":
        run_mission(node, Controller(node), pid, monitor=fresh)
        node.data.export(before_publish=alive)

    elif mode == "mission_validation":
        root = Path(os.environ["PROI_CALIBRATION_RUN_DIR"])
        root.mkdir(parents=True, exist_ok=False)

        start_ns = None

        def mark_start():
            nonlocal start_ns
            start_ns = node.get_clock().now().nanoseconds

        run_mission(
            node, Controller(node), pid,
            monitor=fresh, on_start=mark_start
        )

        end_ns = node.data.rows[-1][0]

        node.data.export(root=root, before_publish=alive)

        with (root / "experiment_window.csv").open("w") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["mode", "start_ns", "end_ns", "duration_s"]
            )
            writer.writerow([
                mode, start_ns, end_ns,
                (end_ns - start_ns) / 1e9
            ])

    elif mode == "stationary":
        duration = float(os.getenv("PROI_STATIONARY_DURATION_S", "30"))

        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("Invalid stationary duration")

        root = Path(os.environ["PROI_CALIBRATION_RUN_DIR"])
        root.mkdir(parents=True, exist_ok=False)

        start_ns, end_ns = stationary_experiment(
            node, pid, fresh, duration
        )

        node.data.export(root=root, before_publish=alive)

        with (root / "experiment_window.csv").open("w") as f:
            writer = csv.writer(f)
            writer.writerow(
                ["mode", "start_ns", "end_ns", "duration_s"]
            )
            writer.writerow(
                [mode, start_ns, end_ns, duration]
            )

    else:
        raise ValueError(f"Unknown experiment mode: {mode}")


def main(pid, logs):
    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"],
               signal_handler_options=SignalHandlerOptions.NO)
    try:
        stationary_reset(pid)
        initial = pose_values(initial_pose().pose.pose)
        node = LidarEvaluator(initial, float(os.getenv("LIDAR_MAX_GAP_S", DEFAULT_GAP)))
        try:
            with open(Path(logs) / "lidar.log", "w") as log:
                process = subprocess.Popen(icp_command(initial), stdout=log, stderr=subprocess.STDOUT)
                try:
                    supervise(node, pid, process)
                finally:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main(int(sys.argv[1]), sys.argv[2])
