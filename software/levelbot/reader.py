"""Read the laser line on the robot's frosted window.

The laser is the fixed, level reference. When the robot rolls onto a high
spot it rises, so the line lands lower on the window. The picture is tall:
row 0 is the top of the window."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import RobotConfig


class NoLine(RuntimeError):
    """The laser line isn't clear enough to measure."""


@dataclass
class Line:
    height: float      # mm above the middle of the window
    tilt_deg: float    # how far the robot leans sideways
    spread: float      # mm, how well the pieces of the line agree


def find_line(image: np.ndarray, cfg: RobotConfig, strips: int = 24) -> Line:
    """Find the line's height at the middle of the window, to a fraction of a pixel."""
    img = np.asarray(image, float)
    if img.ndim == 3:
        # Whichever color the laser is, it stands out against the average.
        k = int(np.argmax([np.percentile(img[..., c], 99.9) - np.median(img[..., c]) for c in range(3)]))
        img = img[..., k]
    h, w = img.shape
    img = img[:, w // 10: w - w // 10]
    x0, n = w // 10, img.shape[1] // strips
    if n < 4:
        raise NoLine("The photo is too small")
    xs, ys = [], []
    for i in range(strips):
        col = img[:, i * n:(i + 1) * n].mean(axis=1)
        col = col - np.median(col)
        noise = 1.5 * np.median(np.abs(col)) + 0.5
        smooth = np.convolve(col, np.ones(9) / 9, "same")
        top = int(np.argmax(smooth))
        peak = smooth[top]
        if peak < max(12.0, 8 * noise):
            continue
        lo = hi = top
        while lo > 0 and smooth[lo - 1] > 0.35 * peak:
            lo -= 1
        while hi < h - 1 and smooth[hi + 1] > 0.35 * peak:
            hi += 1
        if hi - lo > 0.12 * h or lo == 0 or hi == h - 1:
            continue                     # a lamp or a reflection, not a line
        part = np.clip(col[lo:hi + 1] - 0.2 * peak, 0, None)
        xs.append(x0 + (i + 0.5) * n)
        ys.append(float((part * np.arange(lo, hi + 1)).sum() / part.sum()))
    if len(xs) < strips // 2:
        raise NoLine("Can't see the laser line on the window")
    x, y = np.array(xs) - w / 2, np.array(ys)
    pairs = [(y[j] - y[i]) / (x[j] - x[i]) for i in range(len(x)) for j in range(i + 1, len(x))]
    slope = float(np.median(pairs))
    level = float(np.median(y - slope * x))
    off = np.abs(y - slope * x - level)
    good = off < max(1.5, 3 * float(np.median(off)))
    if good.sum() < strips // 2:
        raise NoLine("There is more than one line on the window. Block reflections and try again")
    slope, level = np.polyfit(x[good], y[good], 1)
    spread = float(np.std(y[good] - slope * x[good] - level)) * cfg.reader_mm_per_px
    if spread > 0.4:
        raise NoLine("The line on the window is ragged. Is something in the beam?")
    px = (h - 1) / 2 - level
    mm = px * cfg.reader_mm_per_px
    mm += cfg.reader_curve * mm * mm
    if abs(mm) > cfg.window_half:
        raise NoLine("The line is too near the edge of the window. Raise or lower the laser")
    return Line(float(mm), math.degrees(math.atan(-slope)), spread)


def fit_scale(pairs) -> tuple[float, float]:
    """mm per pixel and curve, from (mm, pixels from the middle) pairs read off a ruler."""
    p = np.array(pairs, float)
    if len(p) < 4 or np.ptp(p[:, 0]) < 40:
        raise ValueError("Give at least four marks, spread over 40 mm or more")
    # mm + offset = k * px + curve * (k * px)^2, and the ruler's own zero is free
    a = np.stack([p[:, 1], p[:, 1] ** 2, np.ones(len(p))], axis=1)
    c, *_ = np.linalg.lstsq(a, p[:, 0], rcond=None)
    left = p[:, 0] - a @ c
    if np.abs(left).max() > 0.4:
        raise ValueError(f"The marks disagree by {np.abs(left).max():.1f} mm. Check what you typed")
    k = abs(float(c[0]))
    return k, float(c[1]) / k ** 2 * (1 if c[0] > 0 else -1)


class UsbReader:
    """The camera behind the window, turned on its side so the picture is tall."""

    def __init__(self, cfg: RobotConfig):
        import cv2
        self.cv2, self.cfg = cv2, cfg
        self.cam = cv2.VideoCapture(cfg.reader_device, cv2.CAP_V4L2)
        self.cam.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cam.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        self.cam.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        self.cam.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1)
        self.cam.set(cv2.CAP_PROP_EXPOSURE, cfg.reader_exposure)
        if not self.cam.isOpened():
            raise RuntimeError("Can't open the reader camera")

    def photo(self):
        for _ in range(4):               # throw away frames from before the robot stopped
            self.cam.grab()
        ok, img = self.cam.read()
        if not ok:
            raise RuntimeError("The reader camera sent no picture")
        way = self.cv2.ROTATE_90_COUNTERCLOCKWISE if self.cfg.reader_flip else self.cv2.ROTATE_90_CLOCKWISE
        return self.cv2.rotate(img, way)

    def read(self) -> Line:
        lines = []
        for _ in range(5):
            try:
                lines.append(find_line(self.photo(), self.cfg))
            except NoLine as e:
                miss = e
        if len(lines) < 3:
            raise miss
        lines.sort(key=lambda q: q.height)
        if lines[-1].height - lines[0].height > 0.6:
            raise NoLine("The line is moving. Is the laser steady?")
        return lines[len(lines) // 2]
