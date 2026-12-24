"""Work out where the robot is from the AprilTag markers it can see.

World frame: x and y on the floor, z up, millimetres.
Robot pose: (x, y, heading) of the pen tip. Heading 0 looks along +x."""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

from .config import RobotConfig


@dataclass
class Tag:
    """A marker's centre, and the direction its printed face points."""
    x: float
    y: float
    z: float
    yaw: float


@dataclass
class View:
    """What one photo saw. turn is how far the robot had rotated since the
    first photo of this fix, according to the motors."""
    corners: dict[int, np.ndarray]  # tag id -> 4x2 pixels
    turn: float = 0.0


def load_tags(path: str | Path) -> dict[int, Tag]:
    return {int(k): Tag(**v) for k, v in json.loads(Path(path).read_text()).items()}


def save_tags(path: str | Path, tags: dict[int, Tag]) -> None:
    Path(path).write_text(json.dumps({k: vars(t) for k, t in tags.items()}, indent=2) + "\n")


def tag_corners(tag: Tag, size: float) -> np.ndarray:
    """World corners in the detector's order: top left, top right, bottom
    right, bottom left, as seen by someone facing the marker."""
    h = size / 2
    # Facing the marker, its right-hand side is 90 degrees anticlockwise
    # from the way the marker faces.
    rx, ry = -math.sin(tag.yaw), math.cos(tag.yaw)
    return np.array([[tag.x + s * h * rx, tag.y + s * h * ry, tag.z + v * h]
                     for s, v in ((-1, 1), (1, 1), (1, -1), (-1, -1))])


def project(points: np.ndarray, pose, cfg: RobotConfig) -> np.ndarray:
    """Pixels for world points. Points behind the camera come back as nan."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    ox = x + cfg.cam_forward * c - cfg.cam_left * s
    oy = y + cfg.cam_forward * s + cfg.cam_left * c
    d = points - np.array([ox, oy, cfg.cam_height])
    look = th + math.radians(cfg.cam_yaw_deg)
    c, s = math.cos(look), math.sin(look)
    fwd = d[:, 0] * c + d[:, 1] * s
    left = -d[:, 0] * s + d[:, 1] * c
    up = d[:, 2]
    p = math.radians(cfg.cam_pitch_deg)
    zc = fwd * math.cos(p) + up * math.sin(p)
    yc = -(up * math.cos(p) - fwd * math.sin(p))
    xc = -left
    zc = np.where(zc > 1.0, zc, np.nan)
    a, b = xc / zc, yc / zc
    k1, k2, p1, p2, k3 = cfg.dist
    r2 = a * a + b * b
    k = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    u = a * k + 2 * p1 * a * b + p2 * (r2 + 2 * a * a)
    v = b * k + p1 * (r2 + 2 * b * b) + 2 * p2 * a * b
    return np.stack([cfg.fx * u + cfg.cx, cfg.fy * v + cfg.cy], axis=1)


PIXEL = 0.4  # expected error of a marker corner in a photo, pixels
TURN_SLIP = 0.003  # radians, expected error in one turn between photos


class NoFix(RuntimeError):
    """The robot can't tell where it is well enough to draw."""


@dataclass
class Fix:
    pose: tuple[float, float, float]
    rms_px: float
    sigma_mm: float
    sigma_rad: float
    tags: int


def locate(views: list[View], tags: dict[int, Tag], guess, cfg: RobotConfig,
           max_rms_px: float = 3.0, max_sigma_mm: float = 1.5) -> Fix:
    """Best pose for a set of photos taken while turning on the spot.

    guess may be None when the robot has no idea where it is."""
    used = [v for v in views if any(i in tags for i in v.corners)]
    obs = [(tag_corners(tags[i], cfg.tag_size), px, v.turn, k)
           for k, v in enumerate(used) for i, px in v.corners.items() if i in tags]
    ids = {i for v in views for i in v.corners if i in tags}
    if len(ids) < 2:
        raise NoFix(f"Only {len(ids)} known marker(s) in view. At least 2 are needed.")

    # Wheels slip a little on each turn, so every later photo may be off by
    # a few thousandths of a radian. Those small errors are solved for too.
    def pixels(p):
        out = []
        for world, px, turn, k in obs:
            slip = p[2 + k] * TURN_SLIP if k else 0.0
            r = project(world, (p[0], p[1], p[2] + turn + slip), cfg) - px
            out.append(np.nan_to_num(r, nan=3000.0).ravel())
        return np.concatenate(out)

    def residual(p):
        return np.concatenate([pixels(p) / PIXEL, p[3:]])

    if guess is not None:
        starts = [guess]
    else:
        xs = [tags[i].x for i in ids]
        ys = [tags[i].y for i in ids]
        starts = [(x, y, a) for x in np.linspace(min(xs), max(xs), 4)[0:4]
                  for y in np.linspace(min(ys) - 500, max(ys) + 500, 4)
                  for a in np.arange(0, 2 * math.pi, math.pi / 3)]
    best = None
    for s in starts:
        extra = len(used) - 1
        r = least_squares(residual, [*s, *[0.0] * extra], x_scale=[100, 100, 0.1] + [1.0] * extra, loss="soft_l1", f_scale=1.0)
        if best is None or r.cost < best.cost:
            best = r
    rms = float(np.sqrt(np.mean(pixels(best.x) ** 2)))
    if rms > max_rms_px:
        raise NoFix(f"Photos and marker map disagree by {rms:.1f} px. Has a marker moved?")
    try:
        cov = np.linalg.inv(best.jac.T @ best.jac) * max(rms / PIXEL, 0.5) ** 2
    except np.linalg.LinAlgError as e:
        raise NoFix("The visible markers don't pin down a position") from e
    sigma = float(math.sqrt(max(np.linalg.eigvalsh(cov[:2, :2]))))
    if sigma > max_sigma_mm:
        raise NoFix(f"Position is only good to about {sigma:.1f} mm here. Add a marker.")
    x, y, th = best.x[:3]
    return Fix((float(x), float(y), wrap(float(th))), rms, sigma, float(math.sqrt(cov[2, 2])), len(ids))


def heading(corners: dict[int, np.ndarray], tags: dict[int, Tag], pose, cfg: RobotConfig) -> float | None:
    """Exact direction from one photo, when the position is already known.
    One marker is enough. Returns None if there isn't one."""
    obs = [(tag_corners(tags[i], cfg.tag_size), px) for i, px in corners.items() if i in tags]
    if not obs:
        return None

    def residual(p):
        return np.concatenate([np.nan_to_num(
            project(w, (pose[0], pose[1], p[0]), cfg) - px, nan=3000.0)[:, 0] for w, px in obs])

    r = least_squares(residual, [pose[2]], x_scale=0.01, loss="soft_l1", f_scale=1.0)
    if abs(wrap(r.x[0] - pose[2])) > 0.1:
        return None  # nonsense, trust the motors instead
    return wrap(float(r.x[0]))


def survey(stops: list[list[View]], odo: list[tuple[float, float, float]],
           rough: dict[int, Tag], cfg: RobotConfig, marks: dict[int, tuple[float, float]],
           rolls: list[tuple[int, int]], max_sigma_mm: float = 2.5) -> tuple[dict[int, Tag], RobotConfig]:
    """Measure the marker positions with the robot itself.

    You stand the pen tip on a few floor marks whose plan positions you
    measured by tape. marks gives those positions by stop number. The robot
    takes photos there and at a few more stops. This solves for every marker
    and every stop together, and at the same time for how the camera is
    really mounted, how far apart the wheels are and how big they are.

    odo holds a starting guess for each stop. rolls lists the pairs of stops
    joined by one straight run, whose lengths are used as measurements too.
    Returns the markers and improved settings."""
    ids = sorted({i for st in stops for v in st for i in v.corners})
    missing = [i for i in ids if i not in rough]
    if missing:
        raise NoFix(f"No rough position given for marker(s) {missing}")
    n = len(stops)
    shots = [(s, v) for s, st in enumerate(stops) for v in st]
    m = len(shots)
    obs = [(s, i, v.turn, px, k) for k, (s, v) in enumerate(shots) for i, px in v.corners.items()]

    def unpack(p):
        poses = p[:3 * n].reshape(n, 3)
        t = p[3 * n:3 * n + 4 * len(ids)].reshape(len(ids), 4)
        # How far each setting is from its starting value, with the spread
        # we expect: wheel spacing 1 %, camera tilt 1 degree, camera 3 mm.
        e = p[-4 - m:-m]
        c = replace(cfg, track_width=cfg.track_width * (1 + 0.01 * e[0]),
                    cam_pitch_deg=cfg.cam_pitch_deg + e[1],
                    cam_forward=cfg.cam_forward + 3 * e[2], cam_left=cfg.cam_left + 3 * e[3])
        return poses, {i: Tag(*t[k]) for k, i in enumerate(ids)}, c

    def residual(p):
        poses, tg, c = unpack(p)
        out = []
        for s, i, turn, px, k in obs:
            x, y, th = poses[s]
            th += TURN_SLIP * p[k - m]
            r = project(tag_corners(tg[i], c.tag_size),
                        (x, y, th + turn * cfg.track_width / c.track_width), c) - px
            out.append(np.nan_to_num(r, nan=3000.0).ravel() / PIXEL)
        for k, spot in marks.items():  # good to about 0.5 mm each way
            out.append((poses[k][:2] - np.array(spot)) / 0.5)
        # Straight runs between stops, by the motors: good to 0.1 % plus 0.5 mm,
        # once the wheel size (known to 0.3 % at first) is solved for.
        for a, b in rolls:
            want = math.dist(odo[a][:2], odo[b][:2])
            got = math.dist(poses[a][:2], poses[b][:2])
            out.append([(got - want * (1 + 0.003 * p[-5 - m])) / (0.5 + 0.001 * want)])
        out.append(p[-5 - m:])
        return np.concatenate(out)

    p0 = np.concatenate([np.array(odo, float).ravel(),
                         np.array([[rough[i].x, rough[i].y, rough[i].z, rough[i].yaw] for i in ids]).ravel(),
                         np.zeros(5 + m)])
    scale = np.concatenate([np.tile([100, 100, 0.1], n), np.tile([100, 100, 100, 0.1], len(ids)), np.ones(5 + m)])
    r = least_squares(residual, p0, x_scale=scale, max_nfev=100)  # plain fit to get close
    r = least_squares(residual, r.x, x_scale=scale, loss="soft_l1", f_scale=1.0, max_nfev=100)
    rms = PIXEL * float(np.sqrt(np.mean(residual(r.x)[:-5 - m - len(rolls) - 2 * len(marks)] ** 2)))
    if rms > 2.0:
        raise NoFix(f"The survey didn't settle ({rms:.1f} px). Check the rough marker positions.")
    cov = np.linalg.pinv(r.jac.T @ r.jac)
    t = 3 * n
    worst = max(math.sqrt(cov[t + 4 * k, t + 4 * k] + cov[t + 4 * k + 1, t + 4 * k + 1])
                for k in range(len(ids)))
    if worst > max_sigma_mm:
        raise NoFix(f"The survey only places markers to about {worst:.1f} mm. "
                    "Use three floor marks, spread as far apart as you can.")
    _, found, better = unpack(r.x)
    return found, better


def detect(image: np.ndarray) -> dict[int, np.ndarray]:
    """Find AprilTag 36h11 markers in a photo."""
    import cv2
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    d = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), p)
    corners, ids, _ = d.detectMarkers(image)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(np.asarray(ids).ravel(), corners)}


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi
