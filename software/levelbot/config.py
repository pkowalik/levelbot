"""Robot settings. All lengths are millimetres and all angles are radians
unless the name says otherwise. Your own values live in robot.json."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, fields
from pathlib import Path


@dataclass
class RobotConfig:
    # Drive. Run `levelbot calibrate-drive` and save the results here.
    wheel_diameter: float = 80.0
    track_width: float = 160.0
    motor_steps: int = 200
    microsteps: int = 16
    invert_left: bool = False
    invert_right: bool = True

    # Body: the farthest point of the robot from the pen tip.
    body_radius: float = 125.0

    # Camera lens position measured from the pen tip.
    cam_forward: float = 89.0
    cam_left: float = 0.0
    cam_height: float = 62.0
    cam_pitch_deg: float = 10.0  # positive looks up
    cam_yaw_deg: float = 0.0  # positive looks left; found by calibrate-drive

    # Camera intrinsics (Camera Module 3 Wide, full resolution).
    # Run `levelbot calibrate-camera` to replace these starting values.
    image_width: int = 4608
    image_height: int = 2592
    fx: float = 1964.0
    fy: float = 1964.0
    cx: float = 2304.0
    cy: float = 1296.0
    dist: tuple = (0.0, 0.0, 0.0, 0.0, 0.0)

    # Wall markers.
    tag_size: float = 120.0  # black square, outside edge to outside edge

    # Motion.
    travel_speed: float = 100.0
    draw_speed: float = 60.0
    turn_speed: float = 60.0  # wheel speed while turning
    accel: float = 150.0
    max_chunk: float = 400.0  # stop and re-check position this often

    # The reader: a frosted window that the laser line lands on, and a USB camera behind it.
    # Run `levelbot calibrate-reader` to replace the scale.
    reader_mm_per_px: float = 0.053
    reader_curve: float = 0.0  # small correction for the lens, per mm
    window_centre: float = 217.0  # mm above the floor
    window_half: float = 40.0  # use only this much above and below the centre
    reader_flip: bool = False  # change this if the reading falls when the laser is raised
    reader_device: int = 0
    reader_exposure: int = 20

    # Pen lift servo pulse widths, microseconds.
    pen_up_us: int = 1100
    pen_down_us: int = 1700

    @property
    def steps_per_mm(self) -> float:
        return self.motor_steps * self.microsteps / (math.pi * self.wheel_diameter)

    @classmethod
    def load(cls, path: str | Path | None) -> "RobotConfig":
        if path is None or not Path(path).exists():
            return cls()
        data = json.loads(Path(path).read_text())
        known = {f.name for f in fields(cls)}
        unknown = set(data) - known
        if unknown:
            raise ValueError(f"Unknown settings in {path}: {', '.join(sorted(unknown))}")
        if "dist" in data:
            data["dist"] = tuple(data["dist"])
        cfg = cls(**data)
        for name in ("wheel_diameter", "track_width", "tag_size", "fx", "fy", "body_radius"):
            if getattr(cfg, name) <= 0:
                raise ValueError(f"{name} must be greater than zero")
        return cfg

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(asdict(self), indent=2) + "\n")
