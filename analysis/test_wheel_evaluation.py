"""Run in the sourced container on an isolated ROS_DOMAIN_ID, without Gazebo."""
import os
from pathlib import Path
import signal
import subprocess
from unittest.mock import Mock, patch

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger

from evaluate_wheel_odometry import FILES, WheelOdometryEvaluator
from run_wheel_experiment import POSES, run_mission, wait_for


@pytest.fixture
def recorder():
    rclpy.init()
    node = WheelOdometryEvaluator()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def sample(stamp):
    msg = Odometry()
    msg.header.stamp.sec = stamp
    msg.pose.pose.position.x = float(stamp)
    msg.pose.pose.orientation.w = 1.0
    return msg


def pairs(node):
    for stamp in (1, 2):
        node.ground_truth_callback(sample(stamp))
        node.wheel_callback(sample(stamp))
    assert node.matched == 2


def test_replace(recorder, tmp_path):
    pairs(recorder)
    latest = recorder.export(tmp_path)
    assert set(p.name for p in latest.iterdir()) == set(FILES)
    old = (latest / "metrics.csv").read_bytes()
    recorder.ground_truth_callback(sample(3))
    recorder.wheel_callback(sample(3))
    assert recorder.export(tmp_path) == latest
    assert (latest / "metrics.csv").read_bytes() != old
    assert list(tmp_path.iterdir()) == [latest]


@pytest.mark.parametrize("failure", ["missing", "no_match", "plot", "partial", "wheel_exit"])
def test_failed_export(recorder, tmp_path, failure):
    latest = tmp_path / "latest"
    latest.mkdir()
    (latest / "metrics.csv").write_text("previous")
    pairs(recorder)
    if failure == "missing":
        recorder.wheel_odom.clear()
    elif failure == "no_match":
        for row in recorder.wheel_odom:
            row["time_ns"] += 1
    elif failure == "plot":
        recorder.generate_plots = Mock(side_effect=RuntimeError("plot failed"))
    elif failure == "partial":
        recorder.generate_plots = Mock()
    guard = Mock(side_effect=RuntimeError("wheel exited")) if failure == "wheel_exit" else None
    with pytest.raises((ValueError, RuntimeError)):
        recorder.export(tmp_path, guard)
    assert (latest / "metrics.csv").read_text() == "previous"
    assert list(tmp_path.iterdir()) == [latest]


@pytest.mark.parametrize("stamp", [-1, 1, 2])
def test_bad_stamp(recorder, stamp):
    recorder.wheel_callback(sample(2))
    with pytest.raises(ValueError):
        recorder.wheel_callback(sample(stamp))


def test_missing_stream_blocks_mission(recorder):
    controller = Mock()
    recorder.ground_truth_callback(sample(1))
    with patch("run_wheel_experiment.monotonic", side_effect=[0, 31]):
        with pytest.raises(TimeoutError):
            run_mission(recorder, controller, os.getpid())
    controller.start.assert_not_called()


@pytest.mark.parametrize("result", ["COMPLETED", "FAILED", "STOPPED", "incomplete"])
def test_mission(recorder, result):
    pairs(recorder)
    controller = Mock(busy=True, index=0)

    def finish():
        controller.busy = False
        controller.state = "COMPLETED" if result == "incomplete" else result
        controller.index = 3 if result == "incomplete" else 4

    controller.tick.side_effect = finish

    def spin(*args, **kwargs):
        recorder.matched += 1

    with patch("run_wheel_experiment.rclpy.spin_once", side_effect=spin):
        if result == "COMPLETED":
            run_mission(recorder, controller, os.getpid())
        else:
            with pytest.raises(RuntimeError):
                run_mission(recorder, controller, os.getpid())
    controller.start.assert_called_once_with(POSES, selection=None)


def test_reset_service_and_baseline(recorder):
    from time import sleep

    pub = recorder.create_publisher(
        JointState, "/test_wheel/joints", 10
    )

    client = recorder.create_client(
        Trigger, "/test_wheel/reset"
    )

    binary = (
        Path(get_package_prefix("sensor_models"))
        / "lib/sensor_models/wheel_odometry_node"
    )

    received = []

    output_sub = recorder.create_subscription(
        Odometry,
        "/test_wheel/output",
        received.append,
        10
    )

    proc = subprocess.Popen([
        str(binary), "--ros-args",
        "-r", "joint_states:=/test_wheel/joints",
        "-r", "wheel/odom:=/test_wheel/output",
        "-r", "/wheel/reset_odometry:=/test_wheel/reset"
    ])

    def publish(t, angle):
        msg = JointState()
        msg.header.stamp.sec = t
        msg.name = ["wheel_left_joint", "wheel_right_joint"]
        msg.position = [angle, angle]
        pub.publish(msg)

    def until(check):
        wait_for(recorder, check, proc.pid, "test wheel data", 8)

    def publish_baseline(t, angle):
        # Repeated identical timestamps do not create extra motion.
        for _ in range(5):
            publish(t, angle)
            sleep(0.05)
            rclpy.spin_once(recorder, timeout_sec=0.01)

    def publish_and_wait(t, angle, expected_count):
        def ready():
            if len(received) >= expected_count:
                return True

            publish(t, angle)
            return False

        until(ready)
        assert len(received) == expected_count

    try:
        # Wait for the actual matched communication endpoints.
        until(lambda: client.service_is_ready()
              and pub.get_subscription_count() > 0
              and recorder.count_publishers("/test_wheel/output") > 0)

        publish_baseline(1, 0.0)
        publish_and_wait(2, 1.0, 1)

        assert received[0].pose.pose.position.x == pytest.approx(0.033)

        future = client.call_async(Trigger.Request())
        until(future.done)
        assert future.result().success

        publish_baseline(3, float("nan"))
        assert len(received) == 1

        publish_baseline(4, 100.0)
        publish_and_wait(5, 100.0, 2)
        publish_and_wait(6, 101.0, 3)

        publish_baseline(1, 50.0)
        publish_and_wait(2, 50.0, 4)

        assert [m.header.stamp.sec for m in received] == [2, 5, 6, 2]

        assert [m.pose.pose.position.x for m in received] == pytest.approx(
            [0.033, 0, 0.033, 0]
        )

        assert received[1].twist.twist.linear.x == 0

    finally:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)


def test_stalled_stream_cancels_mission(recorder):
    pairs(recorder)
    controller = Mock(busy=True, index=0)
    controller.interrupt.side_effect = lambda **kwargs: setattr(controller, "busy", False)
    start = recorder.last_match
    with patch("run_wheel_experiment.monotonic", side_effect=[start, start, start + 6, start + 6]):
        with pytest.raises(TimeoutError, match="odometry stopped"):
            run_mission(recorder, controller, os.getpid())
    controller.interrupt.assert_called_once_with(stop=True)


def test_stalled_goal_has_deadline(recorder):
    pairs(recorder)
    controller = Mock(busy=True, index=0)
    controller.interrupt.side_effect = lambda **kwargs: setattr(controller, "busy", False)
    start = recorder.last_match

    def receive(*args, **kwargs):
        recorder.last_match = start + 301

    with patch("run_wheel_experiment.monotonic", side_effect=[start, start, start, start + 301, start + 301]), \
            patch("run_wheel_experiment.rclpy.spin_once", side_effect=receive):
        with pytest.raises(TimeoutError, match="Navigation"):
            run_mission(recorder, controller, os.getpid())
    controller.interrupt.assert_called_once_with(stop=True)


def test_wheel_exit_blocks_mission(recorder):
    pairs(recorder)
    controller = Mock()
    with patch("run_wheel_experiment.os.kill", side_effect=ProcessLookupError):
        with pytest.raises(RuntimeError, match="process exited"):
            run_mission(recorder, controller, os.getpid())
    controller.start.assert_not_called()
