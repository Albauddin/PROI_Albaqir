"""Run the original Nav2 mission while recording independent wheel odometry."""
import os
import signal
import sys
from time import monotonic

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

from evaluate_wheel_odometry import WheelOdometryEvaluator
from my_cool_project.demo_controller import Controller
from my_cool_project.run_demo import POSES


interrupted = None


def request_shutdown(signum, frame):
    # Defer raising until outside rclpy's native message conversion.
    global interrupted
    interrupted = signum


def check_wheel(pid):
    if interrupted is not None:
        raise SystemExit(128 + interrupted)
    try:
        os.kill(pid, 0)
    except ProcessLookupError as exc:
        raise RuntimeError("Wheel odometry process exited") from exc


def wait_for(node, condition, pid, description, timeout=30):
    deadline = monotonic() + timeout
    while True:
        check_wheel(pid)
        if condition():
            return
        if monotonic() >= deadline:
            raise TimeoutError(f"Timed out waiting for {description}")
        rclpy.spin_once(node, timeout_sec=0.1)


def reset_wheel(pid):
    node = rclpy.create_node("wheel_reset_client")
    try:
        client = node.create_client(Trigger, "/wheel/reset_odometry")
        wait_for(node, client.service_is_ready, pid, "wheel reset service")
        future = client.call_async(Trigger.Request())
        wait_for(node, future.done, pid, "wheel reset response", 10)
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)
        print(response.message)
    finally:
        node.destroy_node()


def run_mission(node, controller, pid, monitor=None, on_start=None):
    """Drive the shared route only while the recorder supplies fresh matches."""
    def healthy():
        return monitor is None or monitor()

    def ready():
        return (healthy() and node.matched >= 2 and monotonic() - node.last_match < 1
                and controller.client.server_is_ready())

    wait_for(node, ready, pid, "two fresh synchronized samples and Nav2")
    print("Synchronized measurements received. Starting four-waypoint mission.")
    if on_start is not None:
        on_start()

    controller.start(POSES, selection=None)
    previous = -1
    try:
        while controller.busy:
            check_wheel(pid)
            now = monotonic()
            if not healthy() or now - node.last_match > 5:
                raise TimeoutError("Synchronized odometry stopped")
            if controller.index != previous:
                previous = controller.index
                deadline = now + 300
                print(f"Waypoint {previous + 1}/{len(POSES)}")
            if now >= deadline:
                raise TimeoutError("Navigation exceeded 300 seconds per waypoint")
            rclpy.spin_once(node, timeout_sec=0.05)
            controller.tick()
        if controller.state != "COMPLETED" or controller.index != len(POSES):
            raise RuntimeError(f"Mission failed: {controller.message}")
        # Include the end of the run and reject a stream lost near the last goal.
        count = node.matched
        wait_for(node, lambda: healthy() and node.matched > count, pid, "final synchronized pair", 5)
    finally:
        if controller.busy:
            controller.interrupt(stop=True)
            until = monotonic() + 2
            while controller.busy and monotonic() < until:
                controller.tick()
                rclpy.spin_once(node, timeout_sec=0.05)


def main(pid):
    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"],
               signal_handler_options=SignalHandlerOptions.NO)
    try:
        reset_wheel(pid)
        node = WheelOdometryEvaluator()
        try:
            run_mission(node, Controller(node), pid)
            # No executor is spinning during export. The recording is frozen.
            node.export(before_publish=lambda: check_wheel(pid))
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main(int(sys.argv[1]))
