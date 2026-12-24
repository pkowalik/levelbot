"""Drive a grid over the floor and measure its height at each point."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

import numpy as np

from .controller import Controller
from .planner import Room, reachable
from .reader import NoLine
from .vision import NoFix

RECHECK = 12          # go back to the home spot after this many points
MOVED = 0.8           # mm: more change than this at home means the laser moved


@dataclass
class FloorMap:
    """Heights in mm. 0 is the floor at the home spot, and up is positive."""
    room: list
    points: list = field(default_factory=list)      # [x, y, height]
    missed: list = field(default_factory=list)      # [x, y, why]
    home: list = field(default_factory=list)
    laser: list = field(default_factory=list)
    drift: list = field(default_factory=list)       # home readings, mm

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self)) + "\n")

    @classmethod
    def load(cls, path):
        return cls(**json.loads(Path(path).read_text()))


def grid(room, spacing: float, clearance: float):
    """Points in rows, up one and down the next."""
    xs, ys = [p[0] for p in room], [p[1] for p in room]

    def steps(a, b):
        n = max(1, math.ceil((b - a - 2 * clearance) / spacing))
        return np.linspace(a + clearance, b - clearance, n + 1)

    out = []
    for i, y in enumerate(steps(min(ys), max(ys))):
        row = [(float(x), float(y)) for x in steps(min(xs), max(xs)) if reachable(x, y, room, clearance - 1)]
        out += row[::-1] if i % 2 else row
    if len(out) < 9:
        raise ValueError("The room is too small for that spacing")
    return out


def laser_spot(room) -> tuple[float, float]:
    """A good place for the laser: near the middle of the room, so nowhere is far
    from it, but off the exact centre line so it doesn't sit on a row of points."""
    xs, ys = [p[0] for p in room], [p[1] for p in room]
    cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
    free = [(x, y) for x in np.arange(min(xs) + 300, max(xs) - 299, 50) for y in np.arange(min(ys) + 300, max(ys) - 299, 50)
            if reachable(x, y, room, 300)]
    if not free:
        raise ValueError("The room is too small for the laser and the robot")
    x, y = min(free, key=lambda p: math.hypot(p[0] - cx, p[1] - cy))
    return float(x), float(y)


def clear_of_laser(room, laser, legs: float = 110.0) -> Room:
    """The room with the laser's tripod in it, so the robot steers round it."""
    out = Room(room)
    x, y = laser
    out.objects = (*getattr(room, "objects", ()), [(x - legs, y - legs), (x + legs, y - legs), (x + legs, y + legs), (x - legs, y + legs)])
    return out


class Mapper:
    def __init__(self, ctl: Controller, reader, laser):
        self.ctl, self.reader, self.laser = ctl, reader, laser
        self.since_fix = self.lost = 0

    def read(self) -> float:
        """Turn the window to the laser and read the line. A small turn each way
        is tried if something thin is in the beam."""
        c = self.ctl
        c.face(*self.laser)
        for turn in (0.0, 0.10, -0.20):
            if turn:
                c.turn(turn)
            try:
                line = self.reader.read()
            except NoLine as e:
                miss = e
                continue
            if abs(line.tilt_deg) > 3:
                raise NoLine("The robot is leaning. Is there grit under a wheel?")
            return line.height
        raise miss

    def look(self) -> bool:
        """Check the position with photos. A few mm is close enough for a height map.
        Some corners see too few markers. The wheels are good for a few more points,
        so the robot carries on and looks again at the next one."""
        before = self.ctl.pose
        try:
            self.ctl.fix(good_mm=1.5, max_mm=6.0)
        except NoFix:
            self.lost += 1
            if self.lost > 8:
                raise
            self.ctl.pose = (*before[:2], self.ctl.pose[2])
            return False
        self.since_fix = self.lost = 0
        return True

    def go(self, x, y):
        c = self.ctl
        c.travel(x, y, self.look)
        self.since_fix += 1
        if self.since_fix >= 4 and self.look() and math.hypot(x - c.pose[0], y - c.pose[1]) > 25:
            c.travel(x, y, self.look)

    def run(self, room, points) -> FloorMap:
        c, p = self.ctl, self.ctl.progress
        todo = list(points)
        m = FloorMap(room=[list(q) for q in room], laser=list(self.laser))
        p.state, p.lines, p.total_mm, p.message = "measuring", len(todo), float(len(todo)), ""
        raw, homes = [], []
        try:
            c.link.pen(False)
            c.fix(max_mm=6.0)
            mid = np.mean(points, axis=0)
            home = min(todo, key=lambda q: math.hypot(q[0] - mid[0], q[1] - mid[1]))
            m.home = list(home)

            def check():
                self.go(*home)
                homes.append((len(raw), self.read()))

            check()
            for i, (x, y) in enumerate(todo):
                p.line = i + 1
                try:
                    self.go(x, y)
                    raw.append((c.pose[0], c.pose[1], self.read()))
                except (NoLine, NoFix) as e:
                    m.missed.append([x, y, str(e)])
                p.drawn_mm = i + 1.0
                c._hold()
                if (i + 1) % RECHECK == 0 or i == len(todo) - 1:
                    check()
                    if abs(homes[-1][1] - homes[-2][1]) > MOVED:
                        raise NoLine(f"The reading at the home spot changed by {homes[-1][1] - homes[-2][1]:+.1f} mm. "
                                     "Has the laser moved? Start again")
            if len(raw) < 0.6 * len(todo):
                raise NoLine("Too many points were missed. Check the laser and the window")
            p.state = "done"
        except Exception as e:
            p.state, p.message = "stopped", str(e)
            raise
        at, val = [h[0] for h in homes], [h[1] for h in homes]
        # Lower on the window means a higher floor. Slow drift is shared out between checks.
        m.points = [[x, y, float(np.interp(i, at, val)) - r] for i, (x, y, r) in enumerate(raw)]
        m.drift = [float(v) for v in val]
        return m


def average(a: FloorMap, b: FloorMap) -> FloorMap:
    """Two runs with the laser turned half way round between them. Its tilt
    error points the other way the second time, so most of it cancels."""
    if math.dist(a.laser, b.laser) > 60:
        raise ValueError("The laser must stand on the same spot for both runs")
    q = np.array(b.points)
    out = []
    for x, y, h in a.points:
        d = np.hypot(q[:, 0] - x, q[:, 1] - y)
        if d.min() < 60:
            out.append([x, y, (h + q[d.argmin(), 2]) / 2])
    if len(out) < 0.6 * len(a.points):
        raise ValueError("The two runs don't cover the same points")
    # Both were zeroed at home, so zero the average there again
    k = min(out, key=lambda p: math.dist(p[:2], a.home))[2]
    m = FloorMap(room=a.room, points=[[x, y, h - k] for x, y, h in out], missed=a.missed, home=a.home,
                 laser=a.laser, drift=a.drift + b.drift)
    return m


def laser_tilt(a: FloorMap, b: FloorMap) -> float:
    """How far out the laser is, in mm per metre, from two half-turned runs."""
    q = np.array(b.points)
    rows, diff = [], []
    for x, y, h in a.points:
        d = np.hypot(q[:, 0] - x, q[:, 1] - y)
        if d.min() < 60:
            rows.append([x, y, 1])
            diff.append(h - q[d.argmin(), 2])
    c, *_ = np.linalg.lstsq(np.array(rows, float), np.array(diff), rcond=None)
    return float(math.hypot(c[0], c[1]) * 1000 / 2)
