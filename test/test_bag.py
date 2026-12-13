"""A recording sent through the radio, checked using only the finished files."""

import csv
from collections import defaultdict
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("rosbags")
from rosbags.highlevel import AnyReader  # noqa: E402
from rosbags.rosbag2 import StoragePlugin, Writer  # noqa: E402
from rosbags.typesys import Stores, get_typestore  # noqa: E402

from fleet_radio.cli import main  # noqa: E402

START = 1_760_000_000 * 10**9
SECONDS = 40
SETTINGS = """
positions: places
share:
  - {topic: scan, reliable: false}
  - {topic: map, reliable: true, keep_last: 0}
radio: {range_m: 20, wall_db: 100, bandwidth_mbps: 5, latency_ms: 4}
walls: [[10, -50, 10, 50]]
"""


def place(robot, t):
    """Robot a stands still. b drives off to 40 m and back. c is behind a wall."""
    s = (t - START) / 1e9
    return {"a": (0.0, 0.0), "b": (0.0, 40 - abs(40 - 2.0 * s)), "c": (12.0, 0.0)}[robot]


def read(path):
    out = defaultdict(list)
    with AnyReader([Path(path)]) as reader:
        for conn, t, raw in reader.messages():
            out[conn.topic].append((t, bytes(raw)))
    return out


@pytest.fixture(scope="module", params=["mcap", "sqlite3"])
def world(request, tmp_path_factory):
    folder = tmp_path_factory.mktemp(request.param)
    (folder / "places").mkdir()
    (folder / "radio.yaml").write_text(SETTINGS)
    store = get_typestore(Stores.ROS2_HUMBLE)
    kind = "std_msgs/msg/String"
    plugin = {"mcap": StoragePlugin.MCAP, "sqlite3": StoragePlugin.SQLITE3}[request.param]
    with Writer(folder / "bag", version=8, storage_plugin=plugin) as writer:
        topics = {}
        for k in range(SECONDS * 10):
            t = START + k * 100_000_000
            for robot in "abc":
                for topic, every, size in (("scan", 1, 300), ("map", 10, 5000), ("private", 5, 9)):
                    name = f"/{robot}/{topic}"
                    if name not in topics:
                        topics[name] = writer.add_connection(name, kind, typestore=store)
                    if k % every == 0:
                        text = f"{robot} {topic} {k} ".ljust(size, ".")
                        writer.write(topics[name], t,
                                     store.serialize_cdr(store.types[kind](data=text), kind))
    for robot in "abc":
        rows = []
        for k in range(SECONDS * 10 + 1):
            t = START + k * 100_000_000
            x, y = place(robot, t)
            rows.append(f"{t // 10**9}.{t % 10**9:09d} {x} {y} 0 0 0 0 1")
        (folder / "places" / f"{robot}.tum").write_text("\n".join(rows))
    assert main(["bag", str(folder / "radio.yaml"), str(folder / "bag"),
                 "-o", str(folder / "out")]) == 0
    return folder, read(folder / "bag"), read(folder / "out" / "bag")


def test_the_original_messages_are_untouched(world):
    _, before, after = world
    for topic, messages in before.items():
        assert after[topic] == messages


def test_only_shared_topics_and_reachable_robots(world):
    _, before, after = world
    assert set(after) - set(before) == {
        f"/{x}/radio/{y}/{t}" for x, y in ("ab", "ba") for t in ("scan", "map")}


def test_what_arrives_is_exactly_what_was_sent(world):
    _, before, after = world
    for x, y in ("ab", "ba"):
        for topic in ("scan", "map"):
            sent = {raw: t for t, raw in before[f"/{y}/{topic}"]}
            got = after[f"/{x}/radio/{y}/{topic}"]
            assert len({raw for _, raw in got}) == len(got)  # nothing twice
            assert all(t > sent[raw] + 4_000_000 for t, raw in got)


def test_nothing_arrives_while_out_of_range(world):
    _, _, after = world
    gap = []
    for topic in ("scan", "map"):
        for t, _ in after[f"/a/radio/b/{topic}"]:
            far = np.hypot(*np.subtract(place("a", t), place("b", t)))
            assert far < 20.5  # half a metre is driven between two looks at the link
            gap.append(t)
    gap = np.sort(gap)
    assert np.diff(gap).max() > 19e9  # 20 to 40 m and back, at 2 m/s


def test_reliable_messages_catch_up_after_the_gap(world):
    _, before, after = world
    assert len(after["/a/radio/b/map"]) == len(before["/b/map"])
    assert len(after["/a/radio/b/scan"]) < 0.5 * len(before["/b/scan"])


def test_tables_agree_with_the_bag(world):
    folder, before, after = world
    for row in csv.DictReader((folder / "out" / "messages.csv").open()):
        name = f"/{row['to']}/radio/{row['from']}/{row['topic']}"
        assert int(row["arrived"]) == len(after.get(name, ()))
        assert int(row["sent"]) == len(before[f"/{row['from']}/{row['topic']}"])
        assert int(row["sent"]) == sum(int(row[k]) for k in (
            "arrived", "out_of_range", "packet_lost", "replaced", "expired", "waiting"))
        if int(row["arrived"]):  # and they arrive at exactly the moment the radio says
            sent = {raw: t for t, raw in before[f"/{row['from']}/{row['topic']}"]}
            delays = [(t - sent[raw]) / 1e9 for t, raw in after[name]]
            assert max(delays) == pytest.approx(float(row["longest_delay_s"]), abs=0.001)
            assert np.median(delays) == pytest.approx(float(row["median_delay_s"]), abs=0.001)
    links = list(csv.DictReader((folder / "out" / "links.csv").open()))
    assert {(r["robot_a"], r["robot_b"], r["walls"]) for r in links} == {
        ("a", "b", "0"), ("a", "c", "1"), ("b", "c", "1")}
    assert (folder / "out" / "links.png").stat().st_size > 5000


def test_links_command(world, capsys):
    folder, _, _ = world
    assert main(["links", str(folder / "radio.yaml"), "-o", str(folder / "p.png")]) == 0
    text = capsys.readouterr().out
    assert "a - b" in text and (folder / "p.png").exists()


def test_mistakes(world, tmp_path, capsys):
    folder, _, _ = world
    settings, bag = str(folder / "radio.yaml"), str(folder / "bag")
    assert main(["bag", settings, bag, "-o", str(folder / "out")]) == 1
    assert "already exists" in capsys.readouterr().err
    assert main(["bag", settings, str(tmp_path / "none"), "-o", str(tmp_path / "x")]) == 1
    assert "no bag" in capsys.readouterr().err
    (folder / "other.yaml").write_text(SETTINGS.replace("scan", "x").replace("map", "y"))
    assert main(["bag", str(folder / "other.yaml"), bag, "-o", str(tmp_path / "x")]) == 1
    assert "None of the shared topics" in capsys.readouterr().err
    (folder / "live.yaml").write_text(
        "robots: [a, b]\npositions: {topic: truth}\nshare: [scan]\n")
    assert main(["bag", str(folder / "live.yaml"), bag, "-o", str(tmp_path / "x")]) == 1
    assert "only work in ROS 2" in capsys.readouterr().err
    assert not list(tmp_path.iterdir())
