"""A simulated robot, laser and uneven floor, for trying jobs without hardware.

The simulated robot is imperfect on purpose. Its wheels, camera mounting and
marker map all differ from what the software believes, its wheels slip a
little, and its laser isn't quite level. The error it reports comes from those
faults, so it is an estimate for a well-built robot and not a measurement of a
real one."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from .config import RobotConfig
from .link import arc_pose
from .reader import Line, NoLine
from .vision import Tag, project, tag_corners


@dataclass
class Faults:
    wheel_scale: float = 1.0015   # wheels 0.15 % bigger than the settings say
    track_scale: float = 1.004
    left_right: float = 0.0004    # one wheel slightly larger than the other
    slip: float = 0.001           # random slip per move, fraction of distance
    pixel_noise: float = 0.3
    cam_shift: float = 1.0        # camera sits 1 mm from where we think
    cam_pitch_err: float = 0.4    # degrees
    cam_yaw_err: float = 0.8      # degrees
    laser_tilt: float = 0.25      # mm per metre
    laser_tilt_dir: float = 0.7   # radians
    laser_cone: float = 0.05      # mm per metre, the same all the way round
    read_noise: float = 0.15      # mm
    read_scale: float = 1.004     # the reader's scale is a little off
    drift: float = 0.15           # mm per hour, as the tripod settles


@dataclass
class SimWorld:
    cfg: RobotConfig
    tags: dict[int, Tag]
    pose: tuple[float, float, float]
    faults: Faults = field(default_factory=Faults)
    seed: int = 1
    floor: object = None          # height(x, y) in mm
    laser: tuple = (0.0, 0.0)
    laser_turned: bool = False
    laser_height: float = 217.0
    knock: float = 0.0            # mm, set this to pretend that somebody kicked the tripod

    def __post_init__(self):
        self.rng = np.random.default_rng(self.seed)
        f, c = self.faults, self.cfg
        self.true = replace(c, wheel_diameter=c.wheel_diameter * f.wheel_scale,
                            track_width=c.track_width * f.track_scale,
                            cam_forward=c.cam_forward + f.cam_shift,
                            cam_left=c.cam_left - f.cam_shift,
                            cam_height=c.cam_height + f.cam_shift,
                            cam_pitch_deg=c.cam_pitch_deg + f.cam_pitch_err,
                            cam_yaw_deg=c.cam_yaw_deg + f.cam_yaw_err)
        self.believed = c.wheel_diameter
        self.down = False
        self.ink: list[list[tuple[float, float]]] = []
        self.seconds = 0.0
        self.trail = [self.pose]

    # The same calls PicoLink and PiCamera offer.
    def move(self, left, right, speed):
        k = self.link_cfg().steps_per_mm
        nl, nr = round(left * k), round(right * k)
        if nl == nr == 0:
            return 0.0, 0.0
        f = self.faults
        grow = self.true.wheel_diameter / self.link_cfg().wheel_diameter
        slip = self.rng.normal(0, f.slip, 2)
        tl = nl / k * grow * (1 - f.left_right / 2 + slip[0])
        tr = nr / k * grow * (1 + f.left_right / 2 + slip[1])
        n = max(1, int(max(abs(tl), abs(tr)) / 10))
        for _ in range(n):
            self.pose = arc_pose(self.pose, tl / n, tr / n, self.true.track_width)
            if self.down:
                self.ink[-1].append(self.pose[:2])
        self.trail.append(self.pose)
        self.seconds += max(abs(tl), abs(tr)) / speed + speed / self.cfg.accel
        return nl / k, nr / k

    def link_cfg(self) -> RobotConfig:
        return self.cfg

    def pen(self, down):
        if down and not self.down:
            self.ink.append([self.pose[:2]])
        if down != self.down:
            self.seconds += 0.35
        self.down = down

    def tags_seen(self) -> dict[int, np.ndarray]:
        out = {}
        x, y, th = self.pose
        for i, t in self.tags.items():
            facing = math.cos(t.yaw) * (x - t.x) + math.sin(t.yaw) * (y - t.y)
            dist = math.hypot(x - t.x, y - t.y)
            # Skip markers seen edge-on or too small to read.
            if facing < 0.35 * dist or self.cfg.fx * self.cfg.tag_size / dist < 35:
                continue
            px = project(tag_corners(t, self.cfg.tag_size), self.pose, self.true)
            if np.isnan(px).any() or px.min() < 5 or px[:, 0].max() > self.cfg.image_width - 5 \
                    or px[:, 1].max() > self.cfg.image_height - 5:
                continue
            out[i] = px + self.rng.normal(0, self.faults.pixel_noise, (4, 2))
        self.seconds += 2.5
        return out


class SimCamera:
    def __init__(self, world: SimWorld):
        self.world = world

    def tags(self):
        return self.world.tags_seen()


class SimReader:
    """Gives the height that the line would be read at."""

    def __init__(self, world: SimWorld):
        self.world = world

    def read(self) -> Line:
        w, f = self.world, self.world.faults
        x, y, th = w.pose
        lx, ly = w.laser
        dx, dy = x - lx, y - ly
        if abs((math.atan2(-dy, -dx) - th + math.pi) % (2 * math.pi) - math.pi) > 0.35:
            raise NoLine("The window isn't facing the laser")
        turn = math.pi if w.laser_turned else 0.0
        far = math.hypot(dx, dy) / 1000
        beam = (w.laser_height + w.knock + f.drift * w.seconds / 3600 + f.laser_cone * far
                + f.laser_tilt * far * math.cos(math.atan2(dy, dx) - f.laser_tilt_dir - turn))
        # The window is above the axle, so it rides at the average of the two wheels.
        half = w.cfg.track_width / 2
        l, r = (w.floor(x - s * half * math.sin(th), y + s * half * math.cos(th)) for s in (1, -1))
        up = (beam - (l + r) / 2 - w.cfg.window_centre) * f.read_scale + w.rng.normal(0, f.read_noise)
        w.seconds += 1.5
        if abs(up) > w.cfg.window_half:
            raise NoLine("The line is too near the edge of the window. Raise or lower the laser")
        return Line(up, math.degrees(math.atan2(l - r, 2 * half)), 0.05)


def bumpy_floor(room, seed: int = 1):
    """A made-up slab: a slope, a long wave, one hump, one dip and small ripples."""
    rng = np.random.default_rng(seed + 50)
    xs, ys = [p[0] for p in room], [p[1] for p in room]
    x0, y0, w, h = min(xs), min(ys), max(xs) - min(xs), max(ys) - min(ys)
    a, b = rng.uniform(-1.2, 1.2, 2)                    # mm per metre
    hump = (x0 + w * rng.uniform(0.25, 0.4), y0 + h * rng.uniform(0.6, 0.72), rng.uniform(5, 7), rng.uniform(380, 480))
    dip = (x0 + w * rng.uniform(0.6, 0.75), y0 + h * rng.uniform(0.25, 0.4), -rng.uniform(5, 7), rng.uniform(420, 560))
    waves = [(rng.uniform(0.1, 0.35), rng.uniform(0, 2 * math.pi), rng.uniform(700, 1600), rng.uniform(0, 6)) for _ in range(5)]

    def height(x, y):
        z = a * (x - x0) / 1000 + b * (y - y0) / 1000
        for cx, cy, up, wide in (hump, dip):
            z = z + up * np.exp(-((x - cx) ** 2 + (y - cy) ** 2) / (2 * wide ** 2))
        for up, way, length, phase in waves:
            z = z + up * np.sin(2 * math.pi * (x * math.cos(way) + y * math.sin(way)) / length + phase)
        return z

    return height


def simulate(room, cfg: RobotConfig, laser=None, spacing: float = 305.0, seed: int = 1, turned: bool = True,
             faults: Faults | None = None, floor=None, on_run=None):
    """Map a made-up floor. Returns the map, the errors in mm at each point, and the worlds."""
    from .controller import Controller
    from .jobs import tags_on_walls
    from .mapping import Mapper, average, clear_of_laser, grid, laser_spot
    tags = tags_on_walls(room)
    floor = floor or bumpy_floor(room, seed)
    laser = laser or laser_spot(room)
    around = clear_of_laser(room, laser)
    points = grid(around, spacing, cfg.body_radius + 15)
    rng = np.random.default_rng(seed + 200)
    # Markers as well as a survey leaves them
    known = {i: replace(t, x=t.x + rng.normal(0, 1), y=t.y + rng.normal(0, 1), yaw=t.yaw + rng.normal(0, 0.003))
             for i, t in tags.items()}
    maps, worlds = [], []
    for half in ((False, True) if turned else (False,)):
        mid = np.mean(points, axis=0)
        start = min(points, key=lambda p: math.dist(p, mid))
        w = SimWorld(cfg, tags, (*start, 0.8), faults or Faults(), seed + 7 * half, floor=floor, laser=laser,
                     laser_turned=half, laser_height=217 + float(floor(*laser)) + rng.uniform(-6, 6))
        # Settings as the survey and calibration leave them: close, but not perfect
        near = replace(w.true, wheel_diameter=w.true.wheel_diameter * 1.0003, track_width=w.true.track_width * 0.9995,
                       cam_yaw_deg=w.true.cam_yaw_deg + 0.03, cam_pitch_deg=w.true.cam_pitch_deg - 0.05)
        w.cfg = near
        ctl = Controller(near, w, SimCamera(w), known, around)
        ctl.pose = (start[0] + 15, start[1] - 10, 0.83)
        worlds.append(w)
        if on_run:
            on_run(w, ctl)
        maps.append(Mapper(ctl, SimReader(w), laser).run(room, points))
    m = average(*maps) if turned else maps[0]
    p = np.array(m.points)
    real = floor(p[:, 0], p[:, 1])
    err = p[:, 2] - real
    return m, err - err.mean(), worlds
