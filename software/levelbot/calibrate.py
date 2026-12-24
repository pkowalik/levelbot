"""Self-calibration using the wall markers."""

from __future__ import annotations

import math
from dataclasses import replace

from .config import RobotConfig
from .controller import Controller
from .vision import wrap


def calibrate_drive(ctl: Controller, run: float = 800.0, repeats: int = 3) -> RobotConfig:
    """Find the true wheel size, wheel spacing and camera aim.

    The robot drives straight runs and spins between marker fixes, then
    compares what it asked for with what the markers say happened. Needs
    about 1 m clear in front of the robot."""
    cfg = ctl.cfg
    dist, spin, aim = [], [], []
    for _ in range(repeats):
        a = ctl.fix()
        dl, dr = ctl._wheels(run, run, cfg.draw_speed)
        b = ctl.fix()
        dx, dy = b.pose[0] - a.pose[0], b.pose[1] - a.pose[1]
        dist.append(math.hypot(dx, dy) / ((dl + dr) / 2))
        mid = a.pose[2] + wrap(b.pose[2] - a.pose[2]) / 2
        aim.append(wrap(math.atan2(dy, dx) - mid))
        ctl._wheels(-run, -run, cfg.travel_speed)
        c = ctl.fix()
        turned = sum(ctl.turn(math.pi / 2) for _ in range(12))
        d = ctl.fix()
        true = turned + wrap(d.pose[2] - c.pose[2] - turned)
        spin.append(true / turned)
    k = sorted(dist)[repeats // 2]
    s = sorted(spin)[repeats // 2]
    yaw = sorted(aim)[repeats // 2]
    # Until now the robot's idea of "forward" was off by this angle, and the
    # camera position was measured in that skewed frame. Turn it to match.
    f, l = cfg.cam_forward, cfg.cam_left
    cs, sn = math.cos(-yaw), math.sin(-yaw)
    # A spin turns less than asked when the wheels are farther apart than
    # the settings say, and more when the wheels are bigger.
    return replace(cfg, wheel_diameter=cfg.wheel_diameter * k,
                   track_width=cfg.track_width * k / s,
                   cam_forward=f * cs - l * sn, cam_left=f * sn + l * cs,
                   cam_yaw_deg=cfg.cam_yaw_deg - math.degrees(yaw))


def calibrate_camera(images, squares=(11, 8), square_mm: float = 20.0, marker_mm: float = 15.0):
    """Lens calibration from photos of a ChArUco board (see `levelbot print-board`)."""
    import cv2
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
    board = cv2.aruco.CharucoBoard(squares, square_mm, marker_mm, d)
    det = cv2.aruco.CharucoDetector(board)
    obj, img, size = [], [], None
    for im in images:
        size = im.shape[1::-1]
        cc, ci, _, _ = det.detectBoard(im)
        if ci is not None and len(ci) >= 12:
            o, i = board.matchImagePoints(cc, ci)
            obj.append(o)
            img.append(i)
    if len(obj) < 10:
        raise ValueError(f"The board was clear in only {len(obj)} photos. At least 10 are needed.")
    rms, K, dist, _, _ = cv2.calibrateCamera(obj, img, size, None, None)
    return rms, K, dist.ravel()[:5]
