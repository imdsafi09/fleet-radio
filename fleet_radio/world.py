"""Where the robots are, and which walls stand between them."""

from pathlib import Path

import numpy as np
import yaml

from . import RadioError


class Tracks:
    """Positions read from files: `time x y z ...` on each line, time in seconds."""

    def __init__(self, files):
        self.tracks = {robot: _read_tum(path) for robot, path in files.items()}

    def at(self, robot, t):
        """Position at time t (ns). Before and after the recording the robot stands still."""
        times, places = self.tracks[robot]
        return np.array([np.interp(t - times[0], times - times[0], places[:, k])
                         for k in range(3)])

    @property
    def span(self):
        return (min(int(t[0]) for t, _ in self.tracks.values()),
                max(int(t[-1]) for t, _ in self.tracks.values()))


class Latest:
    """Positions that come in live. Unknown until a robot is first heard of."""

    def __init__(self):
        self.places = {}

    def set(self, robot, xyz):
        self.places[robot] = np.array(xyz, float)

    def at(self, robot, t):
        return self.places.get(robot)


def _read_tum(path):
    times, places = [], []
    try:
        lines = Path(path).read_text(encoding="utf-8-sig").splitlines()
    except OSError as error:
        raise RadioError(f"Cannot read {path}: {error.strerror}.") from None
    for number, line in enumerate(lines, 1):
        parts = line.split("#")[0].replace(",", " ").split()
        if not parts:
            continue
        try:
            seconds, _, part = parts[0].partition(".")
            # Keep every digit: a float cannot hold today's date in nanoseconds.
            times.append(int(seconds) * 1_000_000_000 + int((part + "0" * 9)[:9])
                         if "e" not in parts[0].lower() else round(float(parts[0]) * 1e9))
            places.append([float(v) for v in parts[1:4]])
            if len(places[-1]) != 3:
                raise ValueError
        except ValueError:
            raise RadioError(f"{path}, line {number}: expected 'time x y z ...'.") from None
    if not times:
        raise RadioError(f"{path} has no positions in it.")
    order = np.argsort(times, kind="stable")
    return np.array(times, np.int64)[order], np.array(places)[order]


class NoWalls:
    def count(self, a, b):
        return 0


class Lines:
    """Walls drawn as straight lines: x0, y0, x1, y1 in metres."""

    def __init__(self, lines):
        try:
            self.lines = np.array(lines, float).reshape(-1, 4)
        except ValueError:
            raise RadioError("Each wall needs four numbers: [x0, y0, x1, y1].") from None

    def count(self, a, b):
        ax, ay, dx, dy = a[0], a[1], b[0] - a[0], b[1] - a[1]
        x, y = self.lines[:, 0] - ax, self.lines[:, 1] - ay
        ex, ey = self.lines[:, 2] - self.lines[:, 0], self.lines[:, 3] - self.lines[:, 1]
        cross = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            along = (x * ey - y * ex) / cross   # along the line of sight
            wall = (x * dy - y * dx) / cross    # along the wall
        # Half-open, so a line of sight through a corner crosses one wall, not two.
        hit = (cross != 0) & (along >= 0) & (along <= 1) & (wall >= 0) & (wall < 1)
        return int(hit.sum())


class Map:
    """Walls from a saved ROS map (a .yaml file and its .pgm picture)."""

    def __init__(self, path):
        path = Path(path)
        try:
            info = yaml.safe_load(path.read_text(encoding="utf-8"))
            picture = _read_pgm(path.parent / info["image"])
            self.cell = float(info["resolution"])
            self.origin = np.array(info["origin"][:2], float)
            turned = float(info["origin"][2]) if len(info["origin"]) > 2 else 0.0
            dark = picture if info.get("negate") else 1 - picture
            self.solid = np.flipud(dark > float(info.get("occupied_thresh", 0.65)))
        except OSError as error:
            raise RadioError(f"Cannot read the map {error.filename}: {error.strerror}.") from None
        except (KeyError, TypeError, ValueError, yaml.YAMLError) as error:
            raise RadioError(f"{path} is not a usable ROS map: {error}") from None
        if turned:
            raise RadioError(f"{path}: maps with a turned origin are not supported.")

    def count(self, a, b):
        a, b = np.asarray(a[:2], float), np.asarray(b[:2], float)
        steps = int(np.linalg.norm(b - a) / self.cell * 3) + 2
        points = a + np.linspace(0, 1, steps)[:, None] * (b - a)
        cells = np.floor((points - self.origin) / self.cell).astype(int)
        rows, columns = self.solid.shape
        inside = ((cells >= 0) & (cells < (columns, rows))).all(axis=1)
        solid = np.zeros(steps, bool)
        solid[inside] = self.solid[cells[inside, 1], cells[inside, 0]]
        spots = np.flatnonzero(solid)
        if not len(spots):
            return 0
        # Laser maps show a wall as broken dots. Gaps under 30 cm belong to one wall.
        gap = 0.3 / max(np.linalg.norm(b - a) / (steps - 1), 1e-9)
        return 1 + int((np.diff(spots) > max(gap, 1)).sum())


def _read_pgm(path):
    """A grey picture as 0 (black) to 1 (white)."""
    data = Path(path).read_bytes()
    if data[:2] != b"P5":
        raise ValueError(f"{Path(path).name} must be a binary .pgm picture")
    fields, at = [], 2
    while len(fields) < 3:
        while data[at:at + 1].isspace():
            at += 1
        if data[at:at + 1] == b"#":
            at = data.index(b"\n", at)
            continue
        end = at
        while not data[end:end + 1].isspace():
            end += 1
        fields.append(int(data[at:end]))
        at = end
    width, height, top = fields
    kind = np.uint8 if top < 256 else np.dtype(">u2")
    return np.frombuffer(data, kind, width * height, at + 1).reshape(height, width) / top