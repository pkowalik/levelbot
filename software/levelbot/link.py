"""Talk to the Pico motor board over USB serial, and take photos."""

from __future__ import annotations

import math
import time

from .config import RobotConfig


class Stopped(RuntimeError):
    """The stop button was pressed, or a stop was asked for."""


class PicoLink:
    def __init__(self, cfg: RobotConfig, port: str = "/dev/ttyACM0"):
        import serial
        self.cfg = cfg
        self.ser = serial.Serial(port, 115200, timeout=1.0)
        time.sleep(0.5)
        self.ser.reset_input_buffer()
        hello = self._ask("V", 3.0)
        if not hello.startswith("LEVELBOT"):
            raise RuntimeError(f"Unexpected reply from the motor board: {hello!r}")
        self.motors(True)

    def motors(self, on: bool) -> None:
        """Idle motors get hot enough to soften the plastic, so turn them off while waiting."""
        self._ask(f"E {int(on)}")

    def _ask(self, line: str, timeout: float = 2.0) -> str:
        self.ser.write((line + "\n").encode())
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            reply = self.ser.readline().decode(errors="replace").strip()
            if not reply:
                continue
            if reply.startswith("STOP"):
                raise Stopped("Stop button pressed")
            if reply.startswith("ERR"):
                raise RuntimeError(f"Motor board refused {line!r}: {reply}")
            return reply
        raise TimeoutError(f"No reply from the motor board to {line!r}")

    def move(self, left_mm: float, right_mm: float, speed: float) -> tuple[float, float]:
        """Roll the wheels. Returns the distances actually commanded, since
        motors move in whole steps."""
        k = self.cfg.steps_per_mm
        nl, nr = round(left_mm * k), round(right_mm * k)
        if nl == nr == 0:
            return 0.0, 0.0
        sl = -nl if self.cfg.invert_left else nl
        sr = -nr if self.cfg.invert_right else nr
        dist = max(abs(nl), abs(nr)) / k
        limit = dist / speed + 2 * speed / self.cfg.accel + 3.0
        self._ask(f"M {sl} {sr} {round(speed * k)} {round(self.cfg.accel * k)}", limit)
        return nl / k, nr / k

    def pen(self, down: bool) -> None:
        self._ask(f"P {self.cfg.pen_down_us if down else self.cfg.pen_up_us}")
        time.sleep(0.35)

    def halt(self) -> None:
        """Stop at once, from any thread. The board reads this mid-move."""
        self.ser.write(b"S\n")

    def close(self) -> None:
        try:
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            for line in (f"P {self.cfg.pen_up_us}", "E 0"):
                try:
                    self._ask(line)
                except (Stopped, TimeoutError, RuntimeError):
                    pass
        finally:
            self.ser.close()


class PiCamera:
    """Camera Module 3 Wide at full size with the focus locked, so the
    calibration stays true."""

    def __init__(self, cfg: RobotConfig):
        from libcamera import controls
        from picamera2 import Picamera2
        self.cam = Picamera2()
        self.cam.configure(self.cam.create_still_configuration(
            main={"size": (cfg.image_width, cfg.image_height), "format": "YUV420"}, buffer_count=1))
        self.cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": 0.5})
        self.cam.start()
        self.h, self.w = cfg.image_height, cfg.image_width
        time.sleep(1.5)

    def photo(self):
        time.sleep(0.3)  # let the body stop rocking
        self.cam.capture_array("main")  # drop a frame that may show motion
        return self.cam.capture_array("main")[: self.h, : self.w]

    def tags(self):
        from .vision import detect
        return detect(self.photo())


def arc_pose(pose, left: float, right: float, track: float):
    """Where the pen tip ends up after the wheels roll these distances."""
    x, y, th = pose
    d, a = (left + right) / 2, (right - left) / track
    if abs(a) < 1e-9:
        return x + d * math.cos(th), y + d * math.sin(th), th
    r = d / a
    return (x + r * (math.sin(th + a) - math.sin(th)),
            y - r * (math.cos(th + a) - math.cos(th)), th + a)
