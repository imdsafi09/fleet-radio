"""Read the settings file and build the radio from it."""

import json
from dataclasses import dataclass, field, fields
from pathlib import Path

import numpy as np
import yaml

from . import RadioError
from .model import Radio, Rule, Signal
from .world import Latest, Lines, Map, NoWalls, Tracks

RADIO_KEYS = ("bandwidth_mbps", "latency_ms", "jitter_ms", "shared_channel", "packet_bytes")


@dataclass
class Config:
    robots: list
    share: dict                      # topic -> Rule
    positions: object
    position_topic: str = ""         # for live positions, e.g. ground_truth
    signal: Signal = field(default_factory=Signal)
    walls: object = field(default_factory=NoWalls)
    radio: dict = field(default_factory=dict)
    seed: int = 1
    input: str = "/{from}/{topic}"
    output: str = "/{to}/radio/{from}/{topic}"


def _only(section, data, allowed):
    """Catch spelling mistakes, which would otherwise quietly do nothing."""
    if not isinstance(data, dict):
        raise RadioError(f"{section} in the settings must hold 'name: value' lines.")
    for key in data:
        if key not in allowed:
            raise RadioError(f"Unknown setting '{key}' in {section}. "
                             f"Choose from: {', '.join(allowed)}.")


def _check(section, data, positive=()):
    for key, value in data.items():
        if key == "topic":
            continue
        if key in ("shared_channel", "reliable"):
            if not isinstance(value, bool):
                raise RadioError(f"'{key}' in {section} must be true or false, not {value!r}.")
        elif (isinstance(value, bool) or not isinstance(value, (int, float)) or value < 0
              or (key in positive and value == 0)):
            raise RadioError(f"'{key}' in {section} must be a number"
                             f"{' above 0' if key in positive else ', 0 or more'}, not {value!r}.")


def load(path):
    path = Path(path)
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    except OSError as error:
        raise RadioError(f"Cannot read {path}: {error.strerror}.") from None
    except yaml.YAMLError as error:
        raise RadioError(f"{path} is not valid YAML:\n{error}") from None
    return build(data, path.parent)


def build(data, folder="."):
    """Settings as a dictionary -> Config. File names are relative to `folder`."""
    folder = Path(folder)
    _only("the settings file", data,
          ("robots", "positions", "share", "radio", "walls", "seed", "input", "output"))
    for needed in ("positions", "share"):
        if needed not in data:
            raise RadioError(f"The settings need a '{needed}' part.")

    radio = data.get("radio") or {}
    signal_keys = tuple(f.name for f in fields(Signal))
    _only("'radio'", radio, signal_keys + RADIO_KEYS)
    _check("'radio'", radio, ("range_m", "fading", "margin_db", "bandwidth_mbps", "packet_bytes"))
    signal = Signal(**{k: v for k, v in radio.items() if k in signal_keys})
    radio = {k: v for k, v in radio.items() if k not in signal_keys}
    if signal.always_lost >= 1:
        raise RadioError("'always_lost' is a share of packets and must be below 1, like 0.02.")

    share = {}
    for item in data["share"] or ():
        item = {"topic": item} if isinstance(item, str) else item
        _only("'share'", item, ("topic", "reliable", "keep_last", "expire_s"))
        _check("'share'", item)
        if not item.get("topic"):
            raise RadioError("Every entry in 'share' needs a 'topic'.")
        share[str(item["topic"]).strip("/")] = Rule(
            **{k: v for k, v in item.items() if k != "topic"})
    if not share:
        raise RadioError("'share' is empty: list the topics robots send each other.")

    robots, positions, topic = _positions(data["positions"], data.get("robots"), folder)
    if len(robots) < 2 or len(set(robots)) != len(robots):
        raise RadioError("A radio needs at least two robots, each with its own name.")

    walls = data.get("walls")
    if not walls:
        walls = NoWalls()
    elif isinstance(walls, str):
        walls = Map(folder / walls)
    else:
        walls = Lines(walls)

    config = Config(robots, share, positions, topic, signal, walls, radio,
                    int(data.get("seed", 1)))
    for name, needed in (("input", ("{from}", "{topic}")),
                         ("output", ("{from}", "{to}", "{topic}"))):
        pattern = str(data.get(name, getattr(config, name)))
        if any(part not in pattern for part in needed):
            raise RadioError(f"'{name}' must contain {' and '.join(needed)}.")
        setattr(config, name, pattern)
    return config


def _positions(where, robots, folder):
    """Positions are a folder of .tum files, a bag2fleet folder, or a live topic."""
    robots = [str(r).strip("/") for r in robots] if robots else None
    if isinstance(where, dict):
        _only("'positions'", where, ("topic",))
        if not robots:
            raise RadioError("With live positions, the settings must list the 'robots'.")
        return robots, Latest(), str(where["topic"]).strip("/")
    place = folder / str(where)
    if (place / "fleet.json").is_file():
        fleet = json.loads((place / "fleet.json").read_text(encoding="utf-8"))
        robots = robots or [r["name"] for r in fleet["robots"]]
        place = place / "answers"
    if not place.is_dir():
        raise RadioError(f"There is no folder {place} to read positions from.")
    robots = robots or sorted(p.stem for p in place.glob("*.tum"))
    return robots, Tracks({r: place / f"{r}.tum" for r in robots}), ""


def _fill(pattern, **names):
    for key, value in names.items():
        pattern = pattern.replace("{" + key + "}", value)
    return "/" + pattern.strip("/")


class Exchange:
    """The radio plus topic names. Both the bag mode and the ROS 2 node use this."""

    def __init__(self, config):
        self.config = config
        self.inputs = {_fill(config.input, **{"from": r, "topic": t}): (r, t)
                       for r in config.robots for t in config.share}
        self.outputs = {(a, b, t): _fill(config.output, **{"from": a, "to": b, "topic": t})
                        for a in config.robots for b in config.robots if a != b
                        for t in config.share}
        names = [*self.inputs, *self.outputs.values()]
        if len(set(names)) < len(names):
            raise RadioError("'input' and 'output' give two topics the same name.")
        self.reset()

    def reset(self):
        self.cache = {}
        self.radio = Radio(self.loss, seed=self.config.seed, **self.config.radio)

    def look(self, a, b, t):
        """(distance in m, walls between, share of packets lost), or None if unknown."""
        here, there = self.config.positions.at(a, t), self.config.positions.at(b, t)
        if here is None or there is None:
            return None
        distance = float(np.linalg.norm(here - there))
        walls = self.config.walls.count(here, there)
        return distance, walls, self.config.signal.loss(distance, walls)

    def loss(self, a, b, t):
        key = (a, b) if a < b else (b, a)  # the link is as good one way as the other
        when, loss = self.cache.get(key, (None, 1.0))
        if when != t:
            seen = self.look(*key, t)
            loss = 1.0 if seen is None else seen[2]
            self.cache[key] = t, loss
        return loss

    def heard(self, t, topic, data, extra=None):
        """A robot published something: send it to every other robot."""
        sender, name = self.inputs[topic]
        for receiver in self.config.robots:
            if receiver != sender:
                self.radio.send(t, sender, receiver, name, len(data), (data, extra),
                                self.config.share[name])

    def due(self, t):
        """[(time, output topic, data, extra)] for everything that has arrived by time t."""
        return [(a.t, self.outputs[a.sender, a.receiver, a.topic], *a.payload)
                for a in self.radio.advance(t)]
