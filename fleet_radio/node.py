"""The live radio: a ROS 2 node that stands between the robots.

    ros2 run fleet_radio relay radio.yaml
"""

import json
import signal
import sys
from collections import deque

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

from . import RadioError
from .config import Exchange, load
from .report import pairs, print_topics

POSITION_TYPES = {
    "nav_msgs/msg/Odometry": lambda m: m.pose.pose.position,
    "geometry_msgs/msg/PoseWithCovarianceStamped": lambda m: m.pose.pose.position,
    "geometry_msgs/msg/PoseStamped": lambda m: m.pose.position,
}

LONG = 24 * 3600 * 1_000_000_000  # a jump this far ahead means another recording, not a pause


class Relay(Node):
    def __init__(self, config):
        super().__init__("fleet_radio")
        self.config = config
        self.exchange = Exchange(config)
        self.listening = {}  # topic -> subscription, or None if it cannot be used
        self.senders = {}    # output topic -> publisher
        self.last = 0
        self.early = deque(maxlen=1000)  # heard before the clock started
        self.positions = {f"/{r}/{config.position_topic}": r for r in config.robots
                          } if config.position_topic else {}
        self.status = self.create_publisher(String, "/radio/status", 10)
        # Timers follow real time, so they keep going while a bag is paused.
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self.find_topics, clock=steady)
        self.create_timer(0.005, self.deliver, clock=steady)
        self.create_timer(1.0, self.report, clock=steady)
        self.get_logger().info(
            f"Radio for {', '.join(config.robots)}, sharing {', '.join(config.share)}")

    def find_topics(self):
        """Topics can appear at any time, so keep looking until all are found."""
        wanted = (set(self.exchange.inputs) | set(self.positions)) - set(self.listening)
        if not wanted:
            return
        for topic, types in self.get_topic_names_and_types():
            if topic not in wanted:
                continue
            if topic in self.positions:
                self.listen_position(topic, types[0])
            if topic in self.exchange.inputs:
                self.listen_shared(topic, types[0])

    def listen_position(self, topic, kind):
        if kind not in POSITION_TYPES:
            self.listening[topic] = None
            self.get_logger().error(f"{topic} is {kind}; positions must be one of "
                                    f"{', '.join(POSITION_TYPES)}")
            return
        robot, read = self.positions[topic], POSITION_TYPES[kind]

        def store(msg):
            p = read(msg)
            self.config.positions.set(robot, (p.x, p.y, p.z))

        self.listening[topic] = self.create_subscription(
            get_message(kind), topic, store, qos_profile_sensor_data)
        self.get_logger().info(f"Positions of {robot} from {topic}")

    def listen_shared(self, topic, kind):
        publishers = self.get_publishers_info_by_topic(topic)
        if not publishers:
            return  # someone is listening but nobody publishes yet; try again later
        try:
            message = get_message(kind)
        except (ModuleNotFoundError, AttributeError, ValueError):
            self.listening[topic] = None
            self.get_logger().error(f"{topic}: message type {kind} is not installed here")
            return
        # Ask for no more than every publisher offers, or nothing would come through.
        offered = [p.qos_profile for p in publishers]
        profile = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100)
        profile.reliability = (
            ReliabilityPolicy.RELIABLE
            if all(q.reliability == ReliabilityPolicy.RELIABLE for q in offered)
            else ReliabilityPolicy.BEST_EFFORT)
        profile.durability = (
            DurabilityPolicy.TRANSIENT_LOCAL
            if all(q.durability == DurabilityPolicy.TRANSIENT_LOCAL for q in offered)
            else DurabilityPolicy.VOLATILE)
        sender, name = self.exchange.inputs[topic]
        for receiver in self.config.robots:
            if receiver != sender:
                output = self.exchange.outputs[sender, receiver, name]
                self.senders[output] = self.create_publisher(message, output, 100)
        # raw=True hands over the bytes as they are, for any message type.
        self.listening[topic] = self.create_subscription(
            message, topic, lambda data: self.heard(topic, data), profile, raw=True)
        self.get_logger().info(f"{sender} shares {topic}")

    def heard(self, topic, data):
        self.early.append((topic, bytes(data)))
        self.time()

    def time(self):
        """The robots' clock, or 0 if nobody has published /clock yet.

        Messages that came before the clock are sent once it starts. If it jumps back, as when
        a bag repeats, or very far ahead, start afresh.
        """
        now = self.get_clock().now().nanoseconds
        if self.last and not self.last - 1_000_000_000 <= now <= self.last + LONG:
            self.get_logger().info("The clock jumped: starting again")
            self.exchange.reset()
            self.last = now
        if now <= 0 and not self.last:
            return 0
        self.last = max(self.last, now)
        while self.early:
            self.exchange.heard(self.last, *self.early.popleft())
        return self.last

    def deliver(self):
        now = self.time()
        if not now:
            return
        for _, topic, data, _ in self.exchange.due(now):
            self.senders[topic].publish(data)

    def report(self):
        links = []
        for a, b in pairs(self.config.robots):
            link = {"robots": [a, b]}
            seen = self.exchange.look(a, b, self.last)
            if seen:
                link.update(distance_m=round(seen[0], 2), walls=seen[1],
                            packets_lost=round(seen[2], 3))
            links.append(link)
        tallies = self.exchange.radio.tallies().values()
        self.status.publish(String(data=json.dumps({
            "links": links, "sent": sum(t.sent for t in tallies),
            "arrived": sum(t.arrived for t in tallies),
            "waiting": sum(t.waiting for t in tallies)})))


def main(args=None):
    plain = remove_ros_args(sys.argv if args is None else ["relay", *args])[1:]
    if len(plain) != 1:
        print("usage: ros2 run fleet_radio relay radio.yaml [--ros-args -p use_sim_time:=true]",
              file=sys.stderr)
        return 2
    try:
        config = load(plain[0])
        # Keep Ctrl+C for Python, so the summary below can still be printed.
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        node = Relay(config)
    except RadioError as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # `ros2 run` passes Ctrl+C on a second time
        print_topics(node.exchange.radio.tallies())
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
