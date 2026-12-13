#!/usr/bin/env python3
"""Start the installed debug node, exchange one synthetic frame and exit."""
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from nav_goal_ros.msg import DebugTrajectory, DirectionalCell, Observation


def flat_scan():
    msg = Observation()
    msg.header.frame_id = "map"
    msg.frame_seq = 1
    msg.pose.x = msg.pose.y = msg.goal.y = 0.1
    msg.goal.x = 2.1
    msg.gear = Observation.REVERSE
    for j in range(-10, 11):
        for i in range(-10, 21):
            msg.cells.append(DirectionalCell(x_m=(i + .5) / 5, y_m=(j + .5) / 5,
                                             scores=[.9] * 8, known_mask=255))
    return msg


def main():
    prefix = Path(get_package_prefix("nav_goal_ros"))
    node_path = prefix / "lib/nav_goal_ros/debug_node"
    config = prefix / "share/nav_goal_ros/config/debug.yaml"
    topic = f"/nav_goal_example_{os.getpid()}/"
    rclpy.init()
    sensor = rclpy.create_node("flat_sensor")
    pub = sensor.create_publisher(Observation, topic + "observation", 1)
    replies = []
    output = topic + "debug_trajectory"
    sensor.create_subscription(DebugTrajectory, output, replies.append, 1)
    with subprocess.Popen([node_path, "--ros-args", "--params-file", config,
                           "-r", "observation:=" + topic + "observation",
                           "-r", "debug_trajectory:=" + topic + "debug_trajectory"]) as child:
        def wait(ready):
            deadline = time.monotonic() + 10
            while not ready():
                if child.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("debug node exited or timed out")
                rclpy.spin_once(sensor, timeout_sec=.05)

        try:
            wait(lambda: pub.get_subscription_count() and sensor.count_publishers(output))
            frame = flat_scan()
            frame.header.stamp = sensor.get_clock().now().to_msg()
            pub.publish(frame)
            wait(lambda: replies)
            r = replies[0]
            if not (r.header == frame.header and r.frame_seq == frame.frame_seq
                    and r.status == r.MOVE and r.action == r.FORWARD and r.gear_changed
                    and r.gear_in == frame.gear and r.gear_out == Observation.FORWARD
                    and r.length_m == 2.0 and len(r.samples) > 1
                    and math.isclose(r.samples[-1].x, frame.goal.x)
                    and math.isclose(r.samples[-1].y, frame.goal.y)):
                raise RuntimeError(f"unexpected trajectory, status={r.status}, reason={r.reason}")
            print(f"PASS flat_scan seq={r.frame_seq} reverse->forward "
                  f"length_m={r.length_m} samples={len(r.samples)}")
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
            sensor.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
