"""The radio itself. Plain Python: no ROS, no files. All times are whole nanoseconds.

Give it messages with send() and collect what arrives with advance(). The result depends
only on what was sent and when, and on the seed, never on how often advance() is called.
"""

import heapq
import zlib
from collections import deque
from dataclasses import dataclass, field

import numpy as np

SECOND = 1_000_000_000
TICK = SECOND // 20    # how often link quality is looked at again
SLICE = SECOND // 200  # longest turn on the air before another message gets one


@dataclass(frozen=True)
class Signal:
    """Turns distance and walls into the share of packets lost.

    The signal fades by 10 * fading * log10(distance), the usual rule of thumb, and by
    wall_db for every wall. At range_m in the open nothing gets through any more. Links
    with more than margin_db to spare are perfect, apart from always_lost.
    """

    range_m: float = 30.0
    fading: float = 3.0
    wall_db: float = 6.0
    margin_db: float = 10.0
    always_lost: float = 0.0

    def loss(self, distance, walls=0):
        spare = 10 * self.fading * np.log10(self.range_m / max(distance, 0.01))
        spare -= self.wall_db * walls
        if spare <= 0:
            return 1.0
        weak = max(0.0, 1 - spare / self.margin_db) ** 2
        return float(self.always_lost + (1 - self.always_lost) * weak)


@dataclass(frozen=True)
class Rule:
    """How one topic is sent."""

    reliable: bool = True    # resend lost packets and wait for a link, or send just once
    keep_last: int = 10      # newest messages to hold while waiting (ROS's default); 0 = all
    expire_s: float = 0.0    # give up after this long; 0 = never


@dataclass
class Tally:
    """What happened to the messages of one topic on one link."""

    sent: int = 0
    arrived: int = 0
    out_of_range: int = 0    # sent once, with no link at that moment
    packet_lost: int = 0     # sent once, and a piece went missing
    replaced: int = 0        # pushed out by newer ones (keep_last)
    expired: int = 0         # too old (expire_s)
    waiting: int = 0         # still in the queue or on the air
    bytes_sent: int = 0
    bytes_arrived: int = 0
    airtime_ns: int = 0
    delays_ns: list = field(default_factory=list)


@dataclass
class Arrival:
    t: int
    sender: str
    receiver: str
    topic: str
    sent: int
    size: int
    payload: object


class _Message:
    __slots__ = ("sent", "size", "payload", "left", "started", "broken")

    def __init__(self, sent, size, payload, packets):
        self.sent, self.size, self.payload, self.left = sent, size, payload, packets
        self.started = self.broken = False


class _Stream:
    """One topic from one robot to another. Its messages arrive in order."""

    def __init__(self, key, rule, seed):
        self.key, self.rule = key, rule
        self.queue, self.tally = deque(), Tally()
        # Own random numbers, so adding a robot or topic leaves the others' luck alone.
        self.rng = np.random.default_rng([seed, zlib.crc32("\0".join(key).encode())])
        self.last_arrival = 0


class _Channel:
    """Something only one message piece can use at a time."""

    def __init__(self):
        self.free_at = 0
        self.blocked = False
        self.streams = deque()


class Radio:
    def __init__(self, loss_at, *, bandwidth_mbps=20.0, latency_ms=2.0, jitter_ms=0.0,
                 shared_channel=True, packet_bytes=1400, seed=1):
        """loss_at(sender, receiver, t) gives the share of packets lost, 0 to 1."""
        self.loss_at = loss_at
        self.packet_bytes = packet_bytes
        self.packet_ns = packet_bytes * 8 / (bandwidth_mbps * 1e6) * SECOND
        self.latency, self.jitter = round(latency_ms * 1e6), round(jitter_ms * 1e6)
        self.shared_channel, self.seed = shared_channel, seed
        self.streams, self.channels = {}, {}
        self.in_flight, self.count = [], 0

    def send(self, t, sender, receiver, topic, size, payload=None, rule=Rule()):
        self._run(t)
        key = sender, receiver, topic
        channel = self.channels.setdefault("all" if self.shared_channel else sender, _Channel())
        stream = self.streams.get(key)
        if stream is None:
            stream = self.streams[key] = _Stream(key, rule, self.seed)
            channel.streams.append(stream)
        packets = max(1, -(-size // self.packet_bytes))
        stream.queue.append(_Message(t, size, payload, packets))
        stream.tally.sent += 1
        stream.tally.bytes_sent += size
        if rule.keep_last:
            fresh = [m for m in stream.queue if not m.started]
            if len(fresh) > rule.keep_last:
                stream.queue.remove(fresh[0])
                stream.tally.replaced += 1
        if channel.blocked or channel.free_at < t:
            channel.free_at, channel.blocked = max(t, 0), False

    def advance(self, t):
        """Everything that has arrived by time t, in order."""
        self._run(t)
        out = []
        while self.in_flight and self.in_flight[0][0] <= t:
            arrival = heapq.heappop(self.in_flight)[2]
            tally = self.streams[arrival.sender, arrival.receiver, arrival.topic].tally
            tally.arrived += 1
            tally.bytes_arrived += arrival.size
            tally.delays_ns.append(arrival.t - arrival.sent)
            out.append(arrival)
        return out

    def tallies(self):
        """{(sender, receiver, topic): Tally}"""
        flying = [(a.sender, a.receiver, a.topic) for _, _, a in self.in_flight]
        for key, stream in self.streams.items():
            stream.tally.waiting = len(stream.queue) + flying.count(key)
        return {key: stream.tally for key, stream in self.streams.items()}

    def _run(self, t):
        for channel in self.channels.values():
            while channel.free_at <= t and self._turn(channel):
                pass

    def _turn(self, channel):
        """Give the next stream a turn on the air. False if there is nothing to send."""
        now = channel.free_at
        waiting = False
        for _ in range(len(channel.streams)):
            stream = channel.streams[0]
            channel.streams.rotate(-1)
            loss = self._clean(stream, now)
            if not stream.queue:
                continue
            if loss >= 1:
                waiting = True
                continue
            self._transmit(channel, stream, now, loss)
            return True
        if waiting:  # nobody in range: look again a little later
            channel.free_at, channel.blocked = (now // TICK + 1) * TICK, True
        return waiting

    def _clean(self, stream, now):
        """Drop what can no longer be sent and return the link's packet loss."""
        rule, queue = stream.rule, stream.queue
        while rule.expire_s and queue and now - queue[0].sent > rule.expire_s * SECOND:
            queue.popleft()
            stream.tally.expired += 1
        if not queue:
            return 1.0
        loss = self.loss_at(stream.key[0], stream.key[1], now // TICK * TICK)
        if loss >= 1 and not rule.reliable:
            stream.tally.out_of_range += len(queue)
            queue.clear()
        return loss

    def _transmit(self, channel, stream, now, loss):
        message, tally = stream.queue[0], stream.tally
        packets = min(message.left, max(1, int(SLICE / self.packet_ns)))
        lost = int(stream.rng.binomial(packets, loss)) if loss > 0 else 0
        airtime = max(1, round(packets * self.packet_ns))
        message.started = True
        message.left -= packets - lost if stream.rule.reliable else packets
        message.broken |= lost > 0 and not stream.rule.reliable
        channel.free_at, channel.blocked = now + airtime, False
        tally.airtime_ns += airtime
        if message.left:
            return
        stream.queue.popleft()
        if message.broken:
            tally.packet_lost += 1
            return
        t = channel.free_at + self.latency
        if self.jitter:
            t += int(stream.rng.integers(0, self.jitter + 1))
        t = stream.last_arrival = max(t, stream.last_arrival)
        arrival = Arrival(t, *stream.key, message.sent, message.size, message.payload)
        self.count += 1
        heapq.heappush(self.in_flight, (t, self.count, arrival))