"""Positions, walls and the settings file."""

import numpy as np
import pytest

from fleet_radio import RadioError
from fleet_radio.config import Exchange, build, load
from fleet_radio.world import Lines, Map, Tracks

ROOM = [[10, 0, 10, 20], [12, 0, 12, 20], [0, 30, 40, 30]]


def test_lines():
    walls = Lines(ROOM)
    assert walls.count((5, 5), (8, 9)) == 0
    assert walls.count((5, 5), (11, 5)) == 1
    assert walls.count((5, 5), (20, 5)) == walls.count((20, 5), (5, 5)) == 2
    assert walls.count((5, 5), (20, 40)) == 1 + 1  # over the top of one, through another
    assert walls.count((5, 5), (5, 5)) == 0


def test_a_line_of_sight_through_a_corner_crosses_one_wall():
    corner = Lines([[10, 0, 10, 10], [10, 10, 20, 10]])
    assert corner.count((5, 5), (15, 15)) == 1


def write_map(folder, solid, cell=0.05, origin=(-1, -2, 0)):
    """solid[row, column], with row 0 at the bottom as in the real world."""
    rows, columns = solid.shape
    picture = np.where(np.flipud(solid), 0, 254).astype(np.uint8)
    (folder / "m.pgm").write_bytes(b"P5\n# made by a test\n%d %d\n255\n" % (columns, rows)
                                   + picture.tobytes())
    (folder / "m.yaml").write_text(
        f"image: m.pgm\nresolution: {cell}\norigin: {list(origin)}\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    return Map(folder / "m.yaml")


def test_map(tmp_path):
    solid = np.zeros((100, 200), bool)
    solid[:60, 80:83] = True      # a wall at x = 3 m, from y = -2 to y = 1
    solid[:, 140:141] = True      # a thin one at x = 6 m, the full height
    solid[::2, 140:141] = False   # ... that the laser only saw in dots
    solid[:, 141:142] = ~solid[:, 140:141]
    walls = write_map(tmp_path, solid)
    assert walls.count((0, 0), (2.5, 0)) == 0
    assert walls.count((0, 0), (4, 0)) == walls.count((4, 0), (0, 0)) == 1
    assert walls.count((0, 2), (4, 2)) == 0   # above the first wall
    assert walls.count((0, 0), (8, 0)) == 2
    assert walls.count((6.02, -1.9), (6.02, 2.9)) == 1  # along a dotted wall, still one
    assert walls.count((-50, 0), (50, 0)) == 2          # partly off the map


def test_bad_maps(tmp_path):
    with pytest.raises(RadioError, match="Cannot read the map"):
        Map(tmp_path / "none.yaml")
    (tmp_path / "m.yaml").write_text("image: m.png\nresolution: 0.05\norigin: [0, 0, 0]\n")
    (tmp_path / "m.png").write_bytes(b"\x89PNG")
    with pytest.raises(RadioError, match="must be a binary .pgm"):
        Map(tmp_path / "m.yaml")


def test_tracks(tmp_path):
    (tmp_path / "a.tum").write_text("# t x y z\n1760000000.100000000 0 0 0 0 0 0 1\n"
                                    "1760000001.100000000 10 0 2 0 0 0 1\n")
    t0 = 1760000000_100000000
    tracks = Tracks({"a": tmp_path / "a.tum"})
    assert np.allclose(tracks.at("a", t0 + 250_000_000), (2.5, 0, 0.5))
    assert np.allclose(tracks.at("a", 0), (0, 0, 0))
    assert np.allclose(tracks.at("a", 2 * t0), (10, 0, 2))
    assert tracks.span == (t0, t0 + 10**9)
    (tmp_path / "b.tum").write_text("1.0 2 3\n")
    with pytest.raises(RadioError, match="line 1"):
        Tracks({"b": tmp_path / "b.tum"})


LIVE = {"robots": ["r1", "r2", "r3"], "positions": {"topic": "truth"}, "share": ["scan"]}


def test_smallest_settings():
    exchange = Exchange(build(LIVE))
    assert exchange.inputs == {f"/r{k}/scan": (f"r{k}", "scan") for k in (1, 2, 3)}
    assert exchange.outputs["r1", "r2", "scan"] == "/r2/radio/r1/scan"
    assert len(exchange.outputs) == 6


def test_nothing_gets_through_until_positions_are_known():
    exchange = Exchange(build({**LIVE, "share": [{"topic": "scan", "reliable": True}]}))
    exchange.heard(0, "/r1/scan", b"abc")
    assert exchange.due(10**9) == []
    exchange.config.positions.set("r1", (0, 0, 0))
    exchange.config.positions.set("r2", (1, 0, 0))
    assert [(topic, data) for _, topic, data, _ in exchange.due(2 * 10**9)] == [
        ("/r2/radio/r1/scan", b"abc")]


def test_own_topic_names():
    config = build({**LIVE, "input": "/out/{from}/{topic}", "output": "/in/{to}/{from}/{topic}"})
    exchange = Exchange(config)
    assert "/out/r1/scan" in exchange.inputs
    assert exchange.outputs["r1", "r2", "scan"] == "/in/r2/r1/scan"


@pytest.mark.parametrize("change, text", [
    ({"radio": {"rang_m": 5}}, "Unknown setting 'rang_m'"),
    ({"radio": {"range_m": 0}}, "must be a number above 0"),
    ({"radio": {"bandwidth_mbps": "fast"}}, "must be a number"),
    ({"radio": {"shared_channel": "yes please"}}, "must be true or false"),
    ({"radio": {"always_lost": 1}}, "below 1"),
    ({"share": []}, "'share' is empty"),
    ({"share": [{"reliable": True}]}, "needs a 'topic'"),
    ({"share": [{"topic": "a", "keep_lats": 3}]}, "Unknown setting 'keep_lats'"),
    ({"robots": None}, "must list the 'robots'"),
    ({"robots": ["r1"]}, "at least two robots"),
    ({"robots": ["r1", "r1"]}, "its own name"),
    ({"positions": "nowhere"}, "no folder"),
    ({"walls": [[1, 2, 3]]}, "four numbers"),
    ({"output": "/{to}/{topic}"}, "must contain {from}"),
    ({"colour": "blue"}, "Unknown setting 'colour'"),
])
def test_mistakes_in_the_settings(change, text):
    with pytest.raises(RadioError, match=text):
        Exchange(build({**LIVE, **change}))


def test_unreadable_settings(tmp_path):
    with pytest.raises(RadioError, match="Cannot read"):
        load(tmp_path / "none.yaml")
    (tmp_path / "bad.yaml").write_text("a: [1, 2")
    with pytest.raises(RadioError, match="not valid YAML"):
        load(tmp_path / "bad.yaml")
