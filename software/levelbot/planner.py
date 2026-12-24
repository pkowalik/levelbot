"""Turn a plan into an ordered list of lines the robot can reach."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .plan import Plan, Segment


@dataclass
class Job:
    draw: list[Segment]
    skipped: list[Segment]  # too close to a wall for the robot's body

    @property
    def draw_length(self) -> float:
        return sum(s.length for s in self.draw)

    @property
    def skipped_length(self) -> float:
        return sum(s.length for s in self.skipped)


def _dist_to_edge(px, py, a, b) -> float:
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    n = dx * dx + dy * dy
    t = 0.0 if n == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / n))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def inside(px: float, py: float, poly) -> bool:
    hit = False
    for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]):
        if (y0 > py) != (y1 > py) and px < (x1 - x0) * (py - y0) / (y1 - y0) + x0:
            hit = not hit
    return hit


class Room(list):
    """A wall outline, plus the outlines of things standing in the room."""
    objects: tuple = ()


def with_stands(room, tags, deep: float = 105.0, wide: float = 160.0) -> Room:
    """Add the printed marker stands, which the robot must steer round. Each
    stand reaches `deep` out from the wall, 60 mm of it behind the marker."""
    out, objects = Room(room), []
    for t in tags.values():
        nx, ny = math.cos(t.yaw), math.sin(t.yaw)
        near, far, h = -60.0, deep - 60.0, wide / 2
        objects.append([(t.x + nx * d - ny * s, t.y + ny * d + nx * s)
                        for d, s in ((near, -h), (far, -h), (far, h), (near, h))])
    out.objects = tuple(objects)
    return out


def reachable(px: float, py: float, room, clearance: float) -> bool:
    if not room:
        return True

    def clear(poly):
        return all(_dist_to_edge(px, py, a, b) >= clearance - 1e-6
                   for a, b in zip(poly, poly[1:] + poly[:1]))

    return inside(px, py, room) and clear(list(room)) and all(
        clear(o) and not inside(px, py, o) for o in getattr(room, "objects", ()))


def clip_to_room(seg: Segment, room, clearance: float):
    """Split one line into the parts the pen can and can't reach."""
    if not room or seg.length == 0:
        return [seg], []
    n = max(2, int(seg.length / 5.0) + 1)
    flags = [reachable(*seg.point(i / n), room, clearance) for i in range(n + 1)]

    def edge(i):  # refine the boundary between samples i and i+1
        lo, hi = i / n, (i + 1) / n
        want = flags[i]
        for _ in range(20):
            mid = (lo + hi) / 2
            if reachable(*seg.point(mid), room, clearance) == want:
                lo = mid
            else:
                hi = mid
        return (lo + hi) / 2

    ok, bad, start = [], [], 0.0
    for i in range(n + 1):
        last = i == n
        if last or flags[i] != flags[i + 1]:
            end = 1.0 if last else edge(i)
            part = Segment(*seg.point(start), *seg.point(end), seg.layer)
            if part.length > 1.0:
                (ok if flags[i] else bad).append(part)
            start = end
    return ok, bad


def merge_collinear(segs: list[Segment], tol: float = 0.2) -> list[Segment]:
    """Join lines that continue each other, so the robot makes fewer stops."""
    segs = list(segs)
    merged = True
    while merged:
        merged = False
        for i in range(len(segs)):
            for j in range(i + 1, len(segs)):
                m = _join(segs[i], segs[j], tol)
                if m:
                    segs[i] = m
                    segs.pop(j)
                    merged = True
                    break
            if merged:
                break
    return segs


def _join(a: Segment, b: Segment, tol: float) -> Segment | None:
    if a.layer != b.layer:
        return None
    for p in (a, a.reversed()):
        for q in (b, b.reversed()):
            if math.hypot(p.x1 - q.x0, p.y1 - q.y0) > tol:
                continue
            whole = Segment(p.x0, p.y0, q.x1, q.y1, a.layer)
            if whole.length < max(p.length, q.length):
                continue  # doubles back
            off = abs((whole.x1 - whole.x0) * (p.y1 - whole.y0)
                      - (whole.y1 - whole.y0) * (p.x1 - whole.x0)) / whole.length
            if off <= tol:
                return whole
    return None


def order_nearest(segs: list[Segment], start=(0.0, 0.0)) -> list[Segment]:
    left, out, (x, y) = list(segs), [], start
    while left:
        i, flip = min(
            ((i, f) for i in range(len(left)) for f in (False, True)),
            key=lambda c: math.hypot(
                (left[c[0]].x1 if c[1] else left[c[0]].x0) - x,
                (left[c[0]].y1 if c[1] else left[c[0]].y0) - y))
        s = left.pop(i)
        s = s.reversed() if flip else s
        out.append(s)
        x, y = s.x1, s.y1
    return out


def make_job(plan: Plan, clearance: float, start=(0.0, 0.0)) -> Job:
    ok, bad = [], []
    for seg in merge_collinear(plan.segments):
        a, b = clip_to_room(seg, plan.room, clearance)
        ok += a
        bad += b
    return Job(order_nearest(ok, start), bad)


def path_is_clear(a, b, room, clearance: float) -> bool:
    n = max(1, int(math.dist(a, b) / 20))
    return all(reachable(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n,
                         room, clearance) for i in range(n + 1))


def route(a, b, room, clearance: float) -> list[tuple[float, float]]:
    """Way points from a to b that keep the body off the walls.

    A straight run is used when it fits. Otherwise a grid search finds a way
    round corners in L-shaped rooms."""
    if not room or path_is_clear(a, b, room, clearance):
        return [b]
    import heapq
    step = 50.0
    ix = lambda p: (round((p[0] - a[0]) / step), round((p[1] - a[1]) / step))
    xy = lambda c: (a[0] + c[0] * step, a[1] + c[1] * step)
    goal = ix(b)
    heap, came, cost = [(0.0, (0, 0))], {(0, 0): None}, {(0, 0): 0.0}
    while heap:
        _, c = heapq.heappop(heap)
        if max(abs(c[0] - goal[0]), abs(c[1] - goal[1])) <= 1 and path_is_clear(xy(c), b, room, clearance):
            pts = [b]
            while c is not None:
                pts.append(xy(c))
                c = came[c]
            pts.reverse()
            out, i = [], 0  # drop way points that a straight run can skip
            while i < len(pts) - 1:
                j = len(pts) - 1
                while j > i + 1 and not path_is_clear(pts[i], pts[j], room, clearance):
                    j -= 1
                out.append(pts[j])
                i = j
            return out
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                n = (c[0] + dx, c[1] + dy)
                g = cost[c] + math.hypot(dx, dy)
                if (dx or dy) and g < cost.get(n, 1e18) and path_is_clear(xy(c), xy(n), room, clearance):
                    cost[n], came[n] = g, c
                    heapq.heappush(heap, (g + math.hypot(n[0] - goal[0], n[1] - goal[1]), n))
    raise ValueError(f"No clear path to ({b[0]:.0f}, {b[1]:.0f}) mm")
