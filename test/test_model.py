"""The radio against results worked out by hand. No ROS and no files needed."""

import numpy as np
import pytest

from fleet_radio.model import SECOND, TICK, Radio, Rule, Signal

ALL = Rule(keep_last=0)
ONCE = Rule(reliable=False, keep_last=0)


def radio(loss=0.0, **settings):
    """1 Mbps and 1250-byte packets: each packet takes exactly 10 ms."""
    settings = {"bandwidth_mbps": 1.0, "packet_bytes": 1250, "latency_ms": 0, **settings}
    return Radio(loss if callable(loss) else lambda a, b, t: loss, **settings)


def outcomes(tally):
    return (tally.arrived + tally.out_of_range + tally.packet_lost + tally.replaced
            + tally.expired + tally.waiting)


def test_a_message_takes_its_size_divided_by_the_bandwidth():
    r = radio(latency_ms=7)
    r.send(0, "a", "b", "map", 125_000, "hello", ALL)  # one megabit
    assert r.advance(SECOND + 7_000_000 - 1) == []
    got, = r.advance(SECOND + 7_000_000)
    assert (got.t, got.payload, got.sender, got.receiver) == (1_007_000_000, "hello", "a", "b")


def test_robots_share_one_channel_or_have_their_own():
    for shared, last in ((True, 2 * SECOND), (False, SECOND)):
        r = radio(shared_channel=shared)
        r.send(0, "a", "b", "map", 125_000, None, ALL)
        r.send(0, "c", "d", "map", 125_000, None, ALL)
        assert max(m.t for m in r.advance(9 * SECOND)) == last


def test_a_small_message_is_not_stuck_behind_a_huge_one():
    r = radio()
    r.send(0, "a", "b", "map", 1_250_000, None, ALL)  # ten seconds of sending
    r.send(0, "a", "b", "alarm", 10, None, ALL)
    assert r.advance(SECOND)[0].topic == "alarm"


def test_sending_once_needs_every_packet_to_get_through():
    r = radio(0.1)
    for k in range(4000):
        r.send(k * SECOND, "a", "b", "scan", 5 * 1250, None, ONCE)
    r.advance(5000 * SECOND)
    tally = r.tallies()["a", "b", "scan"]
    assert tally.arrived / 4000 == pytest.approx(0.9 ** 5, abs=0.025)
    assert tally.arrived + tally.packet_lost == 4000


def test_resending_always_gets_there_but_costs_airtime():
    r = radio(0.5)
    r.send(0, "a", "b", "map", 2000 * 1250, None, ALL)
    assert len(r.advance(1000 * SECOND)) == 1
    tally = r.tallies()["a", "b", "map"]
    assert tally.airtime_ns / (2000 * 10_000_000) == pytest.approx(2.0, rel=0.1)


def test_reliable_waits_for_a_link_and_sending_once_does_not():
    r = radio(lambda a, b, t: 1.0 if t < 10 * SECOND else 0.0)
    r.send(0, "a", "b", "map", 100, "kept", ALL)
    r.send(0, "a", "b", "scan", 100, "gone", ONCE)
    got = r.advance(20 * SECOND)
    assert [m.payload for m in got] == ["kept"]
    assert 10 * SECOND <= got[0].t <= 10 * SECOND + TICK + 10_000_000
    assert r.tallies()["a", "b", "scan"].out_of_range == 1


def test_a_robot_in_range_is_served_while_another_is_not():
    r = radio(lambda a, b, t: 1.0 if b == "far" else 0.0)
    r.send(0, "a", "far", "map", 100, None, ALL)
    r.advance(SECOND)
    r.send(SECOND + 1, "a", "near", "map", 100, None, ALL)
    got, = r.advance(2 * SECOND)
    assert got.receiver == "near" and got.t == SECOND + 1 + 10_000_000  # at once, not next look


def test_keep_last_holds_the_newest():
    r = radio(lambda a, b, t: 1.0 if t < SECOND else 0.0)
    for k in range(10):
        r.send(k, "a", "b", "pose", 10, k, Rule(keep_last=3))
    assert [m.payload for m in r.advance(5 * SECOND)] == [7, 8, 9]
    assert r.tallies()["a", "b", "pose"].replaced == 7


def test_keep_last_never_cuts_off_a_message_being_sent():
    r = radio()
    r.send(0, "a", "b", "map", 125_000, "first", Rule(keep_last=1))
    for k in range(5):
        r.send(100_000_000 + k, "a", "b", "map", 10, k, Rule(keep_last=1))
    assert [m.payload for m in r.advance(5 * SECOND)] == ["first", 4]


def test_old_messages_expire():
    r = radio(lambda a, b, t: 1.0 if t < 10 * SECOND else 0.0)
    r.send(0, "a", "b", "map", 10, "old", Rule(expire_s=5, keep_last=0))
    r.send(8 * SECOND, "a", "b", "map", 10, "new", Rule(expire_s=5, keep_last=0))
    assert [m.payload for m in r.advance(20 * SECOND)] == ["new"]
    assert r.tallies()["a", "b", "map"].expired == 1


def test_jitter_never_reorders_a_topic():
    r = radio(jitter_ms=500)
    for k in range(50):
        r.send(k * 20_000_000, "a", "b", "pose", 10, k, ALL)
    assert [m.payload for m in r.advance(60 * SECOND)] == list(range(50))


def busy_day(seed, shared, polls):
    """Random traffic over links that come and go. Returns all arrivals and tallies."""
    rng = np.random.default_rng(seed)

    def loss(a, b, t):
        phase = (t // SECOND + len(a + b) + ord(a[0]) * 3 + ord(b[0])) % 7
        return (0.0, 0.0, 0.1, 0.3, 0.7, 1.0, 1.0)[phase]

    r = radio(loss, shared_channel=shared, jitter_ms=3, seed=seed)
    rules = {"map": Rule(keep_last=4), "scan": Rule(reliable=False, keep_last=2),
             "pose": Rule(keep_last=0, expire_s=3)}
    events = sorted((int(t), k) for k, t in enumerate(rng.integers(0, 40 * SECOND, 400)))
    extra = np.random.default_rng(99).integers(0, 60 * SECOND, polls)
    got = []
    for t, k in sorted([*events, *((int(t), None) for t in extra)], key=lambda e: e[0]):
        if k is None:
            got += r.advance(t)
            continue
        a, b = np.random.default_rng(k).permutation(["r1", "q2", "p33"])[:2]
        topic = ("map", "scan", "pose")[k % 3]
        r.send(t, str(a), str(b), topic, 50 + 37 * (k % 400), k, rules[topic])
    got += r.advance(60 * SECOND)
    return r, [(m.t, m.sender, m.receiver, m.topic, m.payload) for m in got]


@pytest.mark.parametrize("shared", [True, False])
@pytest.mark.parametrize("seed", range(4))
def test_how_often_you_look_changes_nothing(seed, shared):
    _, rarely = busy_day(seed, shared, polls=0)
    _, often = busy_day(seed, shared, polls=3000)
    assert sorted(rarely) == sorted(often) and len(rarely) > 100


@pytest.mark.parametrize("shared", [True, False])
def test_every_message_is_accounted_for_and_airtime_is_real(shared):
    for seed in range(4):
        r, got = busy_day(seed, shared, polls=50)
        tallies = r.tallies()
        assert sum(t.sent for t in tallies.values()) == 400
        assert all(outcomes(t) == t.sent for t in tallies.values())
        assert sum(t.arrived for t in tallies.values()) == len(got)
        for sender in ("r1", "q2", "p33"):
            used = sum(t.airtime_ns for k, t in tallies.items() if shared or k[0] == sender)
            assert used <= 61 * SECOND


def test_a_different_seed_gives_different_luck():
    assert busy_day(1, True, 0)[1] != busy_day(2, True, 0)[1]


def test_signal():
    s = Signal(range_m=30, fading=3, wall_db=6, margin_db=10)
    losses = [s.loss(d) for d in (0, 1, 10, 15, 20, 25, 29.9, 30, 100)]
    assert losses == sorted(losses)
    assert losses[:2] == [0, 0] and losses[-2:] == [1, 1] and 0.99 < losses[-3] < 1
    # With fading 3, a 9.03 dB wall halves the range: 30 * log10(2) = 9.03.
    halved = Signal(range_m=30, fading=3, wall_db=30 * np.log10(2))
    assert halved.loss(12, walls=1) == pytest.approx(halved.loss(24))
    assert halved.loss(15, walls=1) == 1
    assert Signal(always_lost=0.02).loss(1) == pytest.approx(0.02)
