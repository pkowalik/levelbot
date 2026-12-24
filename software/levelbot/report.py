"""A one-page report that opens in any browser, with nothing loaded from the web."""

from __future__ import annotations

import html
import math

import numpy as np

from . import flatness as fl

LOW, MID, HIGH = (31, 98, 163), (246, 243, 235), (217, 95, 24)


def color(v: float, full: float) -> str:
    t = max(-1.0, min(1.0, v / full))
    end = HIGH if t > 0 else LOW
    return "#%02x%02x%02x" % tuple(round(m + (e - m) * abs(t)) for m, e in zip(MID, end))


def feet(mm: float) -> str:
    f, i = divmod(round(mm / fl.INCH), 12)
    return f"{f}' {i}\""


def inches(mm: float) -> str:
    n = round(mm / fl.INCH * 32)
    if n == 0:
        return "0 in"
    whole, part = divmod(n, 32)
    if not part:
        return f"{whole} in"
    g = math.gcd(part, 32)
    return f"{f'{whole} ' if whole else ''}{part // g}/{32 // g} in"


def heat_svg(m, s, dev, found, full: float, note: str = "") -> str:
    xs, ys = [p[0] for p in m.room], [p[1] for p in m.room]
    x0, y1 = min(xs) - 60, max(ys) + 60
    w, h = max(xs) - x0 + 60, y1 - min(ys) + 60
    X, Y = lambda v: round(v - x0, 1), lambda v: round(y1 - v, 1)
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w:.0f} {h:.0f}" font-family="system-ui,sans-serif">',
         '<polygon fill="#fff" stroke="#2b2b2b" stroke-width="24" points="'
         + " ".join(f"{X(x)},{Y(y)}" for x, y in m.room) + '"/>']
    c = s.cell
    for i, y in enumerate(s.ys):
        for j, x in enumerate(s.xs):
            if not np.isnan(dev[i, j]):
                o.append(f'<rect x="{X(x - c / 2)}" y="{Y(y + c / 2)}" width="{c + 1:.0f}" height="{c + 1:.0f}" '
                         f'fill="{color(dev[i, j], full)}"/>')
    for x, y, _ in m.points:
        o.append(f'<circle cx="{X(x)}" cy="{Y(y)}" r="7" fill="#2b2b2b" opacity=".35"/>')
    for x, y, *_ in m.missed:
        o.append(f'<path d="M{X(x) - 18} {Y(y) - 18}l36 36m0 -36l-36 36" stroke="#8a8a8a" stroke-width="7"/>')
    for n, q in enumerate(found, 1):
        p = " ".join(f"{X(a)},{Y(b)}" for a, b in fl.outline(s, q))
        o.append(f'<polygon points="{p}" fill="none" stroke="#1a1a1a" stroke-width="9"/>'
                 f'<circle cx="{X(q.x)}" cy="{Y(q.y)}" r="50" fill="#1a1a1a"/><text x="{X(q.x)}" y="{Y(q.y) + 22}" '
                 f'font-size="62" font-weight="700" fill="#fff" text-anchor="middle">{n}</text>')
    if m.laser:
        o.append(f'<circle cx="{X(m.laser[0])}" cy="{Y(m.laser[1])}" r="34" fill="#1f8a4c"/>')
    return "\n".join(o + ["</svg>"])


def plan_svg(room, points, laser=None, lines=()) -> str:
    """What the robot is about to do, for the control page."""
    xs, ys = [p[0] for p in room], [p[1] for p in room]
    x0, y1 = min(xs) - 60, max(ys) + 60
    X, Y = lambda v: round(v - x0, 1), lambda v: round(y1 - v, 1)
    o = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {max(xs) - x0 + 60:.0f} {y1 - min(ys) + 60:.0f}">',
         '<polygon fill="#fff" stroke="#2b2b2b" stroke-width="24" points="' + " ".join(f"{X(x)},{Y(y)}" for x, y in room) + '"/>']
    o += [f'<circle cx="{X(x)}" cy="{Y(y)}" r="22" fill="#d95f18"/>' for x, y in points]
    o += [f'<line x1="{X(s.x0)}" y1="{Y(s.y0)}" x2="{X(s.x1)}" y2="{Y(s.y1)}" stroke="#d95f18" stroke-width="14"/>' for s in lines]
    if laser:
        o.append(f'<circle cx="{X(laser[0])}" cy="{Y(laser[1])}" r="60" fill="#1f8a4c"/>')
    return "\n".join(o + ["</svg>"])


def build(m, use: str = "large-tile", level: bool = False, note: str = "") -> tuple[str, dict]:
    s = fl.surface(m.points)
    plane = fl.target_plane(s, level)
    limits = fl.LIMITS[use]
    limit = max(1.0, limits[0][1] / 2)
    found = fl.spots(s, plane, limit)
    dev = s.z - plane
    checks = [(length, allowed, *fl.worst_gap(s, length)) for length, allowed in limits]
    patch = fl.fill_litres(s, plane)
    pour, _ = fl.pour_litres(s)
    ok = all(c[2] <= c[1] for c in checks)
    size = max(np.ptp(s.xs), np.ptp(s.ys))
    full = max(3.0, float(np.nanpercentile(np.abs(dev), 99)))
    esc = html.escape
    rows = "".join(f"<tr><td>{n}<td>{'Grind down' if q.kind == 'high' else 'Fill up'}<td>{inches(q.mm)} ({q.mm:.1f} mm)"
                   f"<td>{q.area * 10.764:.1f} sq ft<td>{feet(q.x)} across, {feet(q.y)} up</tr>" for n, q in enumerate(found, 1))
    tests = "".join(f"<tr><td>{inches(length) if length < 300 else f'{length / fl.FOOT:.0f} ft'} straightedge<td>{inches(a)}"
                    f"<td>{inches(g)} ({g:.1f} mm)<td class={'ok' if g <= a else 'bad'}>{'Within the limit' if g <= a else 'Over the limit'}</tr>"
                    for length, a, g, *_ in checks)
    short = ("<p class=note>The room is shorter than the longest straightedge, so that check used the longest run that fits.</p>"
             if size < limits[0][0] else "")
    page = f"""<!doctype html><html lang=en><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>Floor report</title><style>
body{{margin:0;background:#f4f2ec;color:#222;font:16px/1.5 system-ui,sans-serif}}main{{max-width:860px;margin:auto;padding:24px 18px}}
h1{{margin:0 0 4px;font-size:30px}}h2{{margin:30px 0 8px;font-size:20px}}svg{{width:100%;height:auto;background:#fff;border-radius:8px}}
table{{border-collapse:collapse;width:100%;background:#fff;border-radius:8px}}td,th{{text-align:left;padding:9px 12px;border-bottom:1px solid #e6e2d8}}
.big{{font-size:21px;font-weight:600}}.ok{{color:#1c7040;font-weight:600}}.bad{{color:#b3401b;font-weight:600}}.note{{color:#5e5a50}}
.key{{height:16px;border-radius:4px;background:linear-gradient(90deg,{color(-full, full)},{color(0, full)},{color(full, full)})}}
.scale{{display:flex;justify-content:space-between}}@media print{{body{{background:#fff}}}}</style><main>
<h1>Floor report</h1><p class="big {'ok' if ok else 'bad'}">{'The measured floor is within the limits you chose.' if ok else 'The measured floor is over the limits you chose.'}</p>
{f'<p class=note><b>{esc(note)}</b></p>' if note else ''}
{heat_svg(m, s, dev, found, full)}
<div class=key style="margin-top:12px"></div><div class=scale><span>{inches(full)} low</span><span>flat</span><span>{inches(full)} high</span></div>
<p class=note>Compared with {'a level' if level else "a flat surface that follows the floor's own slope"}. Dots were measured. Gray crosses were missed. The green dot is the laser.</p>
<h2>Straightedge check</h2><table><tr><th>Test<th>Limit<th>Worst gap found<th>Result</tr>{tests}</table>{short}
<h2>Spots to fix</h2>{f'<table><tr><th>No.<th>Do this<th>Most it is out<th>Size<th>Where</tr>{rows}</table>' if found else '<p>None over ' + inches(limit) + '.</p>'}
<h2>Materials, with nothing for waste</h2><p>Patch the low places: about {patch / 3.785:.1f} gallons ({patch:.0f} litres).<br>
Or pour the whole measured area dead level, 1/8 in over its highest point: about {pour / 3.785:.0f} gallons ({pour:.0f} litres).</p>
<p class=note>These come from points {_spacing(m):.0f} mm apart, so a small bump between points can be missed. The robot reads to about 0.5 mm near the laser,
and the laser's own error adds to that further away. The strip beside each wall isn't measured. Check the spots with a real straightedge before you grind or pour,
and follow the flooring maker's own limits.</p></main></html>"""
    return page, {"ok": ok, "checks": checks, "spots": found, "surface": s, "dev": dev, "patch": patch, "pour": pour}


def _spacing(m) -> float:
    p = np.array(m.points)[:, :2]
    d = np.hypot(*(p[:, None] - p[None]).transpose(2, 0, 1)) + np.eye(len(p)) * 1e9
    return float(np.median(d.min(1)))


def csv(m) -> str:
    return "x_mm,y_mm,height_mm\n" + "".join(f"{x:.0f},{y:.0f},{h:.2f}\n" for x, y, h in m.points)
