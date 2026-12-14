"""The node's own logic, with a small stand-in for ROS 2.

This catches slips in the node, but cannot prove that it works with the real ROS 2.
test/ros/check_live.py does that.
"""

import importlib
import json
import sys
import types
from types import SimpleNamespace as Thing

import pytest

from fleet_radio.config import build


class FakeNode:
    def __init__(self, name):
        self.topics, self.made, self.subs, self.sent, self.clock, self.said = {}, {}, {}, [], 0, []

    def create_publisher(self, kind, topic, qos):
        self.made[topic] = kind
        return Thing(publish=lambda data: self.sent.append((topic, data)))

    def create_subscription(self, kind, topic, callback, qos, raw=False):
        self.subs[topic] = Thing(call=callback, qos=qos, raw=raw)
        return self.subs[topic]

    def create_timer(self, period, callback, clock=None):
        pass

    def get_topic_names_and_types(self):
        return [(topic, [kind]) for topic, (kind, _) in self.topics.items()]

    def get_publishers_info_by_topic(self, topic):
        return [Thing(qos_profile=q) for q in self.topics[topic][1]]

    def get_clock(self):
        return Thing(now=lambda: Thing(nanoseconds=self.clock))

    def get_logger(self):
        return Thing(info=self.said.append, error=self.said.append)


def get_message(kind):
    if kind.startswith("unknown"):
        raise ModuleNotFoundError(kind)
    return kind


@pytest.fixture
def node_module(monkeypatch):
    reliability = Thing(RELIABLE="reliable", BEST_EFFORT="best_effort")
    durability = Thing(TRANSIENT_LOCAL="latched", VOLATILE="volatile")
    parts = {
        "rclpy": {}, "rclpy.node": {"Node": FakeNode},
        "rclpy.clock": {"Clock": Thing, "ClockType": Thing(STEADY_TIME=1)},
        "rclpy.qos": {"DurabilityPolicy": durability, "ReliabilityPolicy": reliability,
                      "HistoryPolicy": Thing(KEEP_LAST=1), "QoSProfile": Thing,
                      "qos_profile_sensor_data": "sensor"},
        "rclpy.signals": {"SignalHandlerOptions": Thing(NO=0)},
        "rclpy.utilities": {"remove_ros_args": lambda a: a},
        "rosidl_runtime_py": {}, "rosidl_runtime_py.utilities": {"get_message": get_message},
        "std_msgs": {}, "std_msgs.msg": {"String": Thing},
    }
    for name, content in parts.items():
        module = types.ModuleType(name)
        module.__dict__.update(content)
        monkeypatch.setitem(sys.modules, name, module)
    monkeypatch.delitem(sys.modules, "fleet_radio.node", raising=False)
    yield importlib.import_module("fleet_radio.node")
    sys.modules.pop("fleet_radio.node", None)


GOOD = Thing(reliability="reliable", durability="volatile")
SENSOR = Thing(reliability="best_effort", durability="volatile")


@pytest.fixture
def relay(node_module):
    node = node_module.Relay(build({
        "robots": ["r1", "r2"], "positions": {"topic": "truth"},
        "share": [{"topic": "map", "reliable": True}], "radio": {"range_m": 20}}))
    node.clock = 100 * 10**9
    return node


def stand(relay, robot, x):
    place = Thing(pose=Thing(pose=Thing(position=Thing(x=x, y=0.0, z=0.0))))
    relay.subs[f"/{robot}/truth"].call(place)


def test_messages_wait_for_the_link_and_then_arrive(relay):
    relay.topics = {"/r1/map": ("std_msgs/msg/String", [GOOD])}
    relay.topics |= {f"/{r}/truth": ("nav_msgs/msg/Odometry", [GOOD]) for r in ("r1", "r2")}
    relay.find_topics()
    assert relay.subs["/r1/map"].raw is True
    assert relay.made["/r2/radio/r1/map"] == "std_msgs/msg/String"
    stand(relay, "r1", 0.0)
    stand(relay, "r2", 50.0)
    relay.subs["/r1/map"].call(b"bytes")
    relay.clock += 10**9
    relay.deliver()
    assert relay.sent == []
    stand(relay, "r2", 5.0)
    relay.clock += 10**9
    relay.deliver()
    assert relay.sent == [("/r2/radio/r1/map", b"bytes")]
    relay.report()
    topic, message = relay.sent[-1]
    status = json.loads(message.data)
    assert topic == "/radio/status" and status["arrived"] == 1
    assert status["links"][0]["distance_m"] == 5.0


def test_topics_may_appear_late_and_one_at_a_time(relay):
    relay.find_topics()
    relay.topics = {"/r1/map": ("std_msgs/msg/String", [])}  # a listener, no publisher yet
    relay.find_topics()
    assert not relay.subs
    relay.topics["/r1/map"][1].append(GOOD)
    relay.find_topics()
    relay.topics["/r2/map"] = ("std_msgs/msg/String", [GOOD])
    relay.find_topics()
    assert set(relay.subs) == {"/r1/map", "/r2/map"}


@pytest.mark.parametrize("offered, want", [
    ([GOOD], "reliable"), ([SENSOR], "best_effort"), ([GOOD, SENSOR], "best_effort")])
def test_it_asks_for_no_more_than_publishers_offer(relay, offered, want):
    relay.topics = {"/r1/map": ("std_msgs/msg/String", offered)}
    relay.find_topics()
    assert relay.subs["/r1/map"].qos.reliability == want


def test_unknown_types_are_reported_once(relay):
    relay.topics = {"/r1/map": ("unknown_msgs/msg/X", [GOOD]),
                    "/r1/truth": ("std_msgs/msg/String", [GOOD])}
    relay.find_topics()
    relay.find_topics()
    assert sum("not installed" in s for s in relay.said) == 1
    assert sum("positions must be" in s for s in relay.said) == 1


def test_messages_before_the_clock_starts_are_not_lost(relay):
    relay.topics = {"/r1/map": ("std_msgs/msg/String", [GOOD])}
    relay.find_topics()
    relay.config.positions.set("r1", (0, 0, 0))
    relay.config.positions.set("r2", (50, 0, 0))  # out of range, so the message has to wait
    relay.clock = 0
    relay.subs["/r1/map"].call(b"early")
    relay.deliver()
    relay.clock = 1_760_000_000 * 10**9  # /clock arrives, with an ordinary date
    relay.deliver()
    assert relay.sent == []
    relay.config.positions.set("r2", (1, 0, 0))
    relay.clock += 10**9
    relay.deliver()
    assert relay.sent == [("/r2/radio/r1/map", b"early")]


def test_a_clock_that_goes_back_to_zero_counts_as_not_started(relay):
    relay.topics = {"/r1/map": ("std_msgs/msg/String", [GOOD])}
    relay.find_topics()
    relay.deliver()
    relay.clock = 0
    relay.subs["/r1/map"].call(b"early")
    relay.deliver()
    assert relay.sent == [] and len(relay.early) == 1


def test_a_clock_that_jumps_far_ahead_starts_afresh(relay):
    relay.topics = {"/r1/map": ("std_msgs/msg/String", [GOOD])}
    relay.find_topics()
    relay.subs["/r1/map"].call(b"old recording")
    relay.clock = 1_760_000_000 * 10**9
    relay.config.positions.set("r1", (0, 0, 0))
    relay.config.positions.set("r2", (1, 0, 0))
    relay.subs["/r1/map"].call(b"new recording")
    relay.clock += 10**9
    relay.deliver()
    assert relay.sent == [("/r2/radio/r1/map", b"new recording")]


def test_a_repeating_bag_starts_afresh(relay):
    relay.topics = {"/r1/map": ("std_msgs/msg/String", [GOOD])}
    relay.find_topics()
    relay.subs["/r1/map"].call(b"old lap")
    relay.clock -= 50 * 10**9
    relay.config.positions.set("r1", (0, 0, 0))
    relay.config.positions.set("r2", (1, 0, 0))
    relay.subs["/r1/map"].call(b"new lap")
    relay.clock += 10**9
    relay.deliver()
    assert relay.sent == [("/r2/radio/r1/map", b"new lap")]
