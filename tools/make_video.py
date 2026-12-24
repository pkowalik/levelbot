"""Make the demo video from a simulated run.

    pip install ./software cairocffi     (ffmpeg must be installed too)
    python tools/make_video.py docs/simulation.mp4
"""

import bisect
import math
import subprocess
import sys

import cairocffi as cairo
import numpy as np

from levelbot import flatness as fl
from levelbot import mapping, report, sim
from levelbot.config import RobotConfig
from levelbot.plan import load_room

W, H, FPS = 1280, 720, 30
INTRO, RUN, OUTRO = 2.5, 30.0, 6.0
INK, GRAY, PAPER, ORANGE, GREEN = (0.1, 0.1, 0.12), (0.42, 0.44, 0.47), (0.965, 0.957, 0.937), (0.85, 0.37, 0.09), (0.12, 0.6, 0.3)


def rgb(h):
    return tuple(int(h[i:i + 2], 16) / 255 for i in (1, 3, 5))


def main(out_file, seed=1):
    cfg = RobotConfig()
    room = load_room(size="12x10ft")
    log = []

    def record(w, ctl):
        if log:
            return
        log.append(("turn", w.pose, w.pose, 0.0, 0.01))
        real = w.move

        def move(*a):
            before, t = w.pose, w.seconds
            out = real(*a)
            turn = abs(w.pose[2] - before[2])
            log.append(("move", before, w.pose, w.seconds, math.dist(before[:2], w.pose[:2]) / 100 + 0.25 * turn))
            return out
        w.move = move

    read = mapping.Mapper.read

    def noted(self):
        v = read(self)
        w = self.reader.world
        if w is first[0]:
            log.append(("read", w.pose, w.pose, w.seconds, 0.5))
        return v
    first = []
    mapping.Mapper.read = noted

    def on_run(w, ctl):
        first.append(w)
        record(w, ctl)

    m, err, _ = sim.simulate(room, cfg, seed=seed, on_run=on_run)
    page, info = report.build(m)
    s, dev, spots, laser = info["surface"], info["dev"], info["spots"], m.laser
    full = max(3.0, float(np.nanpercentile(np.abs(dev), 99)))
    ends = np.cumsum([e[4] for e in log])
    # each measured cell appears once the robot has read a point near it
    when = np.full(dev.shape, np.inf)
    gx, gy = np.meshgrid(s.xs, s.ys)
    best = np.full(dev.shape, 1e9)
    for e, end in zip(log, ends):
        if e[0] == "read":
            d = np.hypot(gx - e[1][0], gy - e[1][1])
            near = d < best - 1
            best[near], when[near] = d[near], end
    x1, y1 = room[2]
    k = 620 / max(x1, y1)
    X, Y = lambda x: 50 + x * k, lambda y: 50 + (620 + y1 * k) / 2 - y * k
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H)
    c = cairo.Context(surf)

    def text(x, y, t, size, color=INK, bold=False):
        c.select_font_face("Inter", cairo.FONT_SLANT_NORMAL, cairo.FONT_WEIGHT_BOLD if bold else cairo.FONT_WEIGHT_NORMAL)
        c.set_font_size(size)
        c.set_source_rgb(*color)
        c.move_to(x, y)
        c.show_text(t)

    def frame(prog, intro=False, outro=False):
        c.set_source_rgb(*PAPER)
        c.paint()
        c.rectangle(X(0), Y(y1), x1 * k, y1 * k)
        c.set_source_rgb(1, 1, 1)
        c.fill_preserve()
        c.set_source_rgb(*INK)
        c.set_line_width(7)
        c.stroke()
        now = prog * ends[-1]
        i = min(bisect.bisect_left(ends, now), len(log) - 1)
        kind, a, b, secs, cost = log[i]
        f = min(1.0, max(0.0, 1 - (ends[i] - now) / cost)) if cost else 1.0
        x, y, th = (p + (q - p) * f for p, q in zip(a, b))
        if not intro:
            h = s.cell / 2
            for r, q in zip(*np.nonzero((when <= now) & ~np.isnan(dev))):
                c.rectangle(X(s.xs[q] - h) - .3, Y(s.ys[r] + h) - .3, s.cell * k + .6, s.cell * k + .6)
                c.set_source_rgb(*rgb(report.color(dev[r, q], full)))
                c.fill()
        # the laser and its beam
        lx, ly = X(laser[0]), Y(laser[1])
        if kind == "read" and not (intro or outro):
            c.move_to(lx, ly)
            c.line_to(X(x), Y(y))
            c.set_source_rgba(*GREEN, 0.8)
            c.set_line_width(3)
            c.stroke()
        c.new_path()
        c.arc(lx, ly, 8, 0, 7)
        c.set_source_rgb(*GREEN)
        c.fill()
        if outro:
            for n, q in enumerate(spots[:2], 1):
                c.new_path()
                for px, py in fl.outline(s, q):
                    c.line_to(X(px), Y(py))
                c.close_path()
                c.set_source_rgb(*INK)
                c.set_line_width(3)
                c.stroke()
                text(X(q.x) - 22, Y(q.y) + 6, "HIGH" if q.kind == "high" else "LOW", 18, INK, True)
        else:
            c.save()
            c.translate(X(x), Y(y))
            c.rotate(-th)
            c.scale(k, k)
            c.set_source_rgb(0.16, 0.16, 0.18)
            for q in (-1, 1):
                c.rectangle(-40, q * 80 - 6, 80, 12)
                c.fill()
            c.new_path()
            for sx, sy, d in ((1, 1, 0), (-1, 1, 90), (-1, -1, 180), (1, -1, 270)):
                c.arc(sx * 55, sy * 55, 40, math.radians(d), math.radians(d + 90))
            c.close_path()
            c.set_source_rgb(*ORANGE)
            c.fill()
            c.set_source_rgb(0.16, 0.16, 0.18)
            c.rectangle(-98, -45, 98, 90)
            c.fill()
            c.set_source_rgb(0.9, 0.95, 0.9)
            c.rectangle(-4, -30, 12, 60)
            c.fill()
            c.restore()
        L = 720
        text(L, 98, "LevelBot", 54, bold=True)
        text(L, 136, "A 3D-printed robot that maps", 24, GRAY)
        text(L, 166, "the high and low spots in a floor", 24, GRAY)
        done = sum(1 for e, t in zip(log[:i + 1], ends) if e[0] == "read" and t <= now) if not intro else 0
        what = "Ready" if intro else "Finished" if outro else {"read": "Reading the laser line"}.get(kind, "Moving")
        text(L, 250, what, 34, ORANGE, True)
        c.set_source_rgb(0.87, 0.86, 0.83)
        c.rectangle(L, 274, 480, 12)
        c.fill()
        c.set_source_rgb(*ORANGE)
        c.rectangle(L, 274, 480 * prog, 12)
        c.fill()
        text(L, 322, f"{min(done, len(m.points))} of {len(m.points)} points", 24)
        text(L, 356, f"{int(secs // 60)} min of robot time, sped up here", 24)
        g = cairo.LinearGradient(L, 0, L + 480, 0)
        for t, col in ((0, report.color(-full, full)), (.5, report.color(0, full)), (1, report.color(full, full))):
            g.add_color_stop_rgb(t, *rgb(col))
        c.rectangle(L, 410, 480, 18)
        c.set_source(g)
        c.fill()
        text(L, 456, f"{report.inches(full)} low", 20)
        text(L + 380, 456, f"{report.inches(full)} high", 20)
        if outro:
            for n, q in enumerate(spots[:2]):
                text(L, 520 + 38 * n, f"{'Grind' if q.kind == 'high' else 'Fill'} {report.inches(q.mm)} at the {q.kind} spot", 26, bold=True)
        text(L, 664, "SIMULATION. No robot has been built yet.", 21, (0.75, 0.16, 0.16), True)

    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr0", "-s", f"{W}x{H}", "-r", str(FPS),
                           "-i", "-", "-c:v", "libx264", "-crf", "20", "-pix_fmt", "yuv420p", "-movflags", "+faststart", out_file],
                          stdin=subprocess.PIPE)
    n0, n1, n2 = (int(v * FPS) for v in (INTRO, RUN, OUTRO))
    for n in range(n0 + n1 + n2):
        frame(min(1.0, max(0.0, (n - n0) / n1)), n < n0, n >= n0 + n1)
        surf.flush()
        ff.stdin.write(bytes(surf.get_data()))
    ff.stdin.close()
    if ff.wait():
        sys.exit("ffmpeg failed")
    print(f"Saved {out_file}")


if __name__ == "__main__":
    main(sys.argv[1])
