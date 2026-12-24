"""Measure where the wall markers are."""

from __future__ import annotations

import math

import numpy as np

from .controller import Controller
from .planner import path_is_clear, reachable
from .vision import Tag, View, survey


def look_around(ctl: Controller, n: int = 10) -> list[View]:
    views, turned = [], 0.0
    for i in range(n):
        views.append(View(ctl.camera.tags(), turned))
        if i < n - 1:
            turned += ctl.turn(2 * math.pi / n)
    ctl.turn(2 * math.pi - turned)
    return views


def run_survey(ctl: Controller, rough: dict[int, Tag], marks, stops, ask_place):
    """Visit the stops, then stand on each floor mark. ask_place(name) waits
    while you stand the pen tip on a mark, facing the middle of the room.
    Everything is in plan coordinates."""
    cx, cy = (sum(p[k] for p in marks) / len(marks) for k in (0, 1))
    views, odo, at, rolls = [], [], {}, []

    def place(k):
        ask_place("ABCDEFGH"[k])
        x, y = marks[k]
        ctl.pose = (x, y, math.atan2(cy - y, cx - x))
        at[len(odo)] = marks[k]
        odo.append(ctl.pose)
        views.append(look_around(ctl))

    place(0)
    for x, y in stops:
        ctl.face(x, y)
        d = math.hypot(x - ctl.pose[0], y - ctl.pose[1])
        ctl._wheels(d, d, ctl.cfg.travel_speed)
        rolls.append((len(odo) - 1, len(odo)))
        odo.append(ctl.pose)
        views.append(look_around(ctl))
    for k in range(1, len(marks)):
        place(k)
    return survey(views, odo, rough, ctl.cfg, at, rolls)


def floor_marks(grid) -> list[tuple[float, float]]:
    """Three spots that make the biggest triangle."""
    a = min(grid, key=lambda p: (p[1], p[0]))
    b = max(grid, key=lambda p: math.dist(p, a))
    c = max(grid, key=lambda p: abs((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])))
    return [(float(x), float(y)) for x, y in (a, b, c)]


def survey_stops(room, margin: float, start, count: int = 5) -> list[tuple[float, float]]:
    """Spots spread as widely as possible, each reachable in a straight run
    from the one before."""
    xs, ys = [p[0] for p in room], [p[1] for p in room]
    free = [(x, y) for x in np.arange(min(xs) + margin, max(xs), 150)
            for y in np.arange(min(ys) + margin, max(ys), 150) if reachable(x, y, room, margin)]
    picked = [start]
    for _ in range(count):
        ok = [p for p in free if path_is_clear(picked[-1], p, room, margin - 60)]
        if not ok:
            break
        picked.append(max(ok, key=lambda p: min(math.dist(p, q) for q in picked)))
    return [(float(x), float(y)) for x, y in picked[1:]]


def tags_on_walls(room, height: float = 150.0, offset: float = 1.0) -> dict[int, Tag]:
    """Suggested marker spots: two on each long wall, one on each short one.
    The defaults suit cards taped flat to the wall."""
    out, area = {}, sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(room, room[1:] + room[:1]))
    pts = list(room) if area > 0 else list(room)[::-1]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        length = math.dist(a, b)
        if length < 600:
            continue
        ux, uy = (b[0] - a[0]) / length, (b[1] - a[1]) / length
        nx, ny = -uy, ux  # into the room
        spots = [0.5] if length <= 2500 else [0.25, 0.75]
        for t in spots:
            out[len(out)] = Tag(a[0] + ux * length * t + nx * offset,
                                a[1] + uy * length * t + ny * offset, height, math.atan2(ny, nx))
    return out
