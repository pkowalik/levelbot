"""Work out where a floor is too high or too low, and by how much."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

INCH, FOOT = 25.4, 304.8

# (straightedge length, biggest gap allowed), mm. These are commonly quoted
# limits. The product's own instructions come first.
LIMITS = {
    "large-tile": [(10 * FOOT, INCH / 8), (2 * FOOT, INCH / 16)],
    "tile": [(10 * FOOT, INCH / 4), (1 * FOOT, INCH / 16)],
    "plank": [(10 * FOOT, INCH * 3 / 16)],
}


@dataclass
class Surface:
    xs: np.ndarray
    ys: np.ndarray
    z: np.ndarray          # rows are y. nan outside the measured area
    cell: float


@dataclass
class Spot:
    kind: str              # "high" or "low"
    x: float
    y: float
    mm: float              # the most it is out, always positive
    area: float            # m2
    mask: np.ndarray


def surface(points, cell: float = 50.0) -> Surface:
    from scipy.interpolate import griddata
    p = np.array(points, float)
    xs = np.arange(p[:, 0].min(), p[:, 0].max() + cell / 2, cell)
    ys = np.arange(p[:, 1].min(), p[:, 1].max() + cell / 2, cell)
    gx, gy = np.meshgrid(xs, ys)
    return Surface(xs, ys, griddata(p[:, :2], p[:, 2], (gx, gy), method="linear"), cell)


def gap_under(z: np.ndarray) -> float:
    """The biggest gap under a straightedge laid along evenly spaced heights.
    It rests on the two high points that carry it, like a real one."""
    n = len(z)
    hull = []
    for i in range(n):
        while len(hull) >= 2:
            a, b = hull[-2], hull[-1]
            if (z[b] - z[a]) * (i - a) <= (z[i] - z[a]) * (b - a):
                hull.pop()
            else:
                break
        hull.append(i)
    return float((np.interp(np.arange(n), hull, z[hull]) - z).max())


def worst_gap(s: Surface, length: float, turns: int = 8):
    """Try a straightedge all over the floor, in several directions.
    Returns (gap in mm, middle x, middle y, angle in degrees)."""
    from scipy.ndimage import map_coordinates
    best = (0.0, 0.0, 0.0, 0.0)
    size = max(s.z.shape) * s.cell
    use = min(length, size)
    n = max(3, int(use / s.cell) + 1)
    t = (np.arange(n) - (n - 1) / 2) * s.cell
    hole = np.isnan(s.z)
    z = np.where(hole, 0.0, s.z)
    step = max(1, int(150 / s.cell))
    for k in range(turns):
        a = math.pi * k / turns
        for i in range(0, len(s.ys), step):
            for j in range(0, len(s.xs), step):
                r, c = i + t * math.sin(a) / s.cell, j + t * math.cos(a) / s.cell
                ok = (r >= 0) & (r <= z.shape[0] - 1) & (c >= 0) & (c <= z.shape[1] - 1)
                if ok.sum() < max(3, 0.5 * n):
                    continue
                r, c = r[ok], c[ok]
                if hole[np.rint(r).astype(int), np.rint(c).astype(int)].any():
                    continue
                g = gap_under(map_coordinates(z, [r, c], order=1))
                if g > best[0]:
                    best = (g, float(s.xs[j]), float(s.ys[i]), math.degrees(a))
    return best


def target_plane(s: Surface, level: bool = False) -> np.ndarray:
    """The flat surface to work towards. It follows the floor's own slope unless
    level is True. Rows of outliers pull on it less than in a plain average."""
    gx, gy = np.meshgrid(s.xs, s.ys)
    ok = ~np.isnan(s.z)
    a = np.stack([gx[ok], gy[ok], np.ones(ok.sum())], axis=1)
    if level:
        a = a[:, 2:]
    z, w = s.z[ok], np.ones(ok.sum())
    for _ in range(15):
        c, *_ = np.linalg.lstsq(a * w[:, None], z * w, rcond=None)
        r = np.abs(z - a @ c)
        w = np.sqrt(1 / np.maximum(1, r / 1.5))
    out = np.full(s.z.shape, np.nan)
    out[ok] = a @ c
    return out


def spots(s: Surface, plane: np.ndarray, limit: float, smallest: float = 0.01) -> list[Spot]:
    """Patches more than `limit` mm away from the plane."""
    from scipy.ndimage import label
    d = np.nan_to_num(s.z - plane)
    out = []
    for kind, m in (("high", d > limit), ("low", d < -limit)):
        marks, n = label(m)
        for k in range(1, n + 1):
            one = marks == k
            area = one.sum() * s.cell ** 2 / 1e6
            if area < smallest:
                continue
            i, j = np.unravel_index(np.argmax(np.where(one, np.abs(d), 0)), d.shape)
            out.append(Spot(kind, float(s.xs[j]), float(s.ys[i]), float(abs(d[i, j])), area, one))
    return sorted(out, key=lambda q: -q.mm)


def fill_litres(s: Surface, plane: np.ndarray) -> float:
    """Patching compound to bring every low place up to the plane."""
    return float(np.nansum(np.clip(plane - s.z, 0, None)) * s.cell ** 2 / 1e6)


def pour_litres(s: Surface, over: float = 3.0) -> tuple[float, float]:
    """Self-leveler to cover the whole measured floor dead level, `over` mm above
    its highest point. Returns litres and the height of the finished floor."""
    top = float(np.nanmax(s.z)) + over
    return float(np.nansum(top - s.z) * s.cell ** 2 / 1e6), top


def outline(s: Surface, spot: Spot) -> list[tuple[float, float]]:
    """A simple closed outline round a spot, for the pen. No dents, so it's quick to draw."""
    from scipy.spatial import ConvexHull
    ii, jj = np.nonzero(spot.mask)
    h = s.cell / 2
    p = np.concatenate([np.stack([s.xs[jj] + a, s.ys[ii] + b], 1) for a in (-h, h) for b in (-h, h)])
    return [(float(x), float(y)) for x, y in p[ConvexHull(p).vertices]]


def marks(s: Surface, found: list[Spot]):
    """Lines for the pen: an outline round each spot, with a cross in the
    middle of a high one."""
    from .plan import Segment
    out = []
    for q in found:
        p = outline(s, q)
        out += [Segment(*a, *b, q.kind.upper()) for a, b in zip(p, p[1:] + p[:1])]
        if q.kind == "high":
            out += [Segment(q.x - 40, q.y - 40, q.x + 40, q.y + 40, "HIGH"),
                    Segment(q.x - 40, q.y + 40, q.x + 40, q.y - 40, "HIGH")]
    return [g for g in out if g.length > 5]
