"""Try the relay in the real ROS 2. Run it after building and sourcing the workspace:

    python3 test/ros/check_live.py

Two pretend robots start out of range and then meet. Message "far" must wait, and every
message must come out unchanged. Then once more with a simulated clock that starts late, as when
a bag begins to play.
"""

import os
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

SETTINGS = """
robots: [robot1, robot2]
positions: {topic: ground_truth}
share:
  - {topic: note, reliable: true}
  - {topic: scan, reliable: false}
radio: {range_m: 20, bandwidth_mbps: 10}
"""


def main():
    with tempfile.TemporaryDirectory() as folder:
        settings = Path(folder) / "radio.yaml"
        settings.write_text(SETTINGS)
        ok = True
        for test, extra in ((check, []), (check_late_clock, ["-p", "use_sim_time:=true"])):
            relay = subprocess.Popen(["ros2", "run", "fleet_radio", "relay", str(settings),
                                      "--ros-args", *extra], start_new_session=True)
            try:
                ok &= test()
            finally:
                os.killpg(relay.pid, signal.SIGINT)
                try:
                    relay.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(relay.pid, signal.SIGKILL)
                    ok = False
                    print("  FAIL the relay stops on Ctrl+C")
    print("PASSED" if ok else "FAILED")
    return 0 if ok else 1


def check():
    rclpy.init()
    node = rclpy.create_node("check_live")
    places = {r: node.create_publisher(Odometry, f"/{r}/ground_truth", 10)
              for r in ("robot1", "robot2")}
    note = node.create_publisher(String, "/robot1/note", 10)
    scan = node.create_publisher(LaserScan, "/robot1/scan", qos_profile_sensor_data)
    notes, scans, status = [], [], []
    node.create_subscription(String, "/robot2/radio/robot1/note",
                             lambda m: notes.append(m.data), 10)
    node.create_subscription(LaserScan, "/robot2/radio/robot1/scan", scans.append, 10)
    node.create_subscription(String, "/radio/status", status.append, 10)

    def run(seconds, apart):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            for robot, x in (("robot1", 0.0), ("robot2", apart)):
                msg = Odometry()
                msg.pose.pose.position.x = x
                places[robot].publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)

    def wait_for(test, apart, seconds=15):
        end = time.monotonic() + seconds
        while not test() and time.monotonic() < end:
            run(0.2, apart)
        return test()

    results = {}
    results["relay listens"] = wait_for(
        lambda: note.get_subscription_count() and scan.get_subscription_count()
        and all(p.get_subscription_count() for p in places.values()), 100.0)
    run(1, 100.0)
    note.publish(String(data="far"))
    run(2, 100.0)
    results["nothing arrives out of range"] = notes == []
    results["it arrives once they meet"] = wait_for(lambda: notes == ["far"], 5.0)
    sent = LaserScan(angle_min=-1.5, ranges=[1.0, 2.5, 4.0])
    sent.header.frame_id = "robot1/laser"
    note.publish(String(data="near"))
    scan.publish(sent)
    results["messages arrive in order"] = wait_for(lambda: notes == ["far", "near"], 5.0)
    results["a scan arrives unchanged"] = wait_for(lambda: scans == [sent], 5.0)
    results["status is published"] = wait_for(lambda: bool(status), 5.0)
    for name, good in results.items():
        print(f"  {'ok  ' if good else 'FAIL'} {name}")
    node.destroy_node()
    rclpy.shutdown()
    return all(results.values())


def check_late_clock():
    """A message sent before the clock starts must still arrive, and not block the radio."""
    rclpy.init()
    node = rclpy.create_node("check_late_clock")
    places = {r: node.create_publisher(Odometry, f"/{r}/ground_truth", 10)
              for r in ("robot1", "robot2")}
    note = node.create_publisher(String, "/robot1/note", 10)
    clock = node.create_publisher(Clock, "/clock", 10)
    notes = []
    node.create_subscription(String, "/robot2/radio/robot1/note",
                             lambda m: notes.append(m.data), 10)

    def wait_for(test, apart, start=None, seconds=10):
        begin = time.monotonic()
        while not test() and time.monotonic() < begin + seconds:
            for robot, x in (("robot1", 0.0), ("robot2", apart)):
                msg = Odometry()
                msg.pose.pose.position.x = x
                places[robot].publish(msg)
            if start:
                msg = Clock()
                msg.clock.sec = start + int(time.monotonic() - begin)
                clock.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
        return test()

    results = {"relay listens": wait_for(
        lambda: note.get_subscription_count()
        and all(p.get_subscription_count() for p in places.values()), 100.0)}
    note.publish(String(data="early"))
    wait_for(lambda: False, 100.0, seconds=2)
    wait_for(lambda: False, 100.0, start=1_760_000_000, seconds=2)
    results["nothing arrives out of range"] = notes == []
    results["a message from before the clock arrives"] = wait_for(
        lambda: notes == ["early"], 5.0, start=1_760_000_002)
    for name, good in results.items():
        print(f"  {'ok  ' if good else 'FAIL'} {name}")
    node.destroy_node()
    rclpy.shutdown()
    return all(results.values())


if __name__ == "__main__":
    sys.exit(main())
