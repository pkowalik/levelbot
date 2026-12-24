"""Drive the robot: find position, travel, and draw marks.

The pen sits on the line between the wheels, so turning on the spot leaves
the tip where it is. That lets the robot look around the room in the middle
of a line and carry on without a visible join."""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass, field

from .config import RobotConfig
from .link import Stopped, arc_pose
from .plan import Segment
from .planner import Job, reachable, route
from .vision import Fix, NoFix, Tag, View, heading, locate, wrap


# Turns between photos: three ways round the room, then the gaps between.
LOOKS = [math.radians(d) for d in (120, 120, -60, -120, -120, 0)]


@dataclass
class Progress:
    state: str = "idle"
    line: int = 0
    lines: int = 0
    drawn_mm: float = 0.0
    total_mm: float = 0.0
    message: str = ""
    pose: tuple[float, float, float] | None = None
    fixes: list[Fix] = field(default_factory=list)


class Controller:
    def __init__(self, cfg: RobotConfig, link, camera, tags: dict[int, Tag], room=None):
        self.cfg, self.link, self.camera, self.tags = cfg, link, camera, tags
        self.room = room or []
        self.pose: tuple[float, float, float] | None = None
        self.progress = Progress()
        self.stop_flag = threading.Event()
        self.go_flag = threading.Event()
        self.go_flag.set()

    # --- basic moves -----------------------------------------------------
    def _check(self):
        if self.stop_flag.is_set():
            raise Stopped("Stopped from the control page")

    def _wheels(self, left, right, speed):
        self._check()
        dl, dr = self.link.move(left, right, speed)
        if self.pose:
            self.pose = arc_pose(self.pose, dl, dr, self.cfg.track_width)
            self.progress.pose = self.pose
        return dl, dr

    def turn(self, angle: float) -> float:
        s = angle * self.cfg.track_width / 2
        dl, dr = self._wheels(-s, s, self.cfg.turn_speed)
        return (dr - dl) / self.cfg.track_width

    def face(self, x: float, y: float):
        self.turn(wrap(math.atan2(y - self.pose[1], x - self.pose[0]) - self.pose[2]))

    def aim(self, x: float, y: float):
        """Face a point, then check the direction with a photo and correct
        it. This matters most: 5 thousandths of a radian is 3 mm at the end
        of a 600 mm run."""
        self.face(x, y)
        for _ in range(2):
            h = heading(self.camera.tags(), self.tags, self.pose, self.cfg)
            if h is None:
                return
            self.pose = (*self.pose[:2], h)
            off = wrap(math.atan2(y - self.pose[1], x - self.pose[0]) - h)
            if abs(off) < 0.0008:
                return
            self.turn(off)

    # --- position --------------------------------------------------------
    def fix(self, good_mm: float = 0.3, max_mm: float = 1.5) -> Fix:
        """Take three to six photos, turning between them, until the position is
        known to good_mm, or at worst to max_mm. The robot finishes facing the way it started."""
        views, turned, last = [], 0.0, None
        start = self.pose
        for n, step in enumerate(LOOKS):
            self._check()
            views.append(View(self.camera.tags(), turned))
            try:
                last = locate(views, self.tags, start, self.cfg, max_rms_px=4.0, max_sigma_mm=max_mm)
                if n >= 2 and last.sigma_mm <= good_mm:
                    break
            except NoFix as e:
                last = last if isinstance(last, Fix) else e
            if n < len(LOOKS) - 1:
                turned += self.turn(step)
        if turned:
            self.turn(wrap(-turned))
        if not isinstance(last, Fix):
            raise last or NoFix("No markers seen")
        # The motors turn in whole steps, so add back any part step left over.
        left = 0.0
        if turned and self.pose and start:
            left = wrap(self.pose[2] - start[2])
        self.pose = (last.pose[0], last.pose[1], wrap(last.pose[2] + left))
        self.progress.pose = self.pose
        self.progress.fixes.append(last)
        return last

    # --- travel and draw ---------------------------------------------------
    def travel(self, x: float, y: float, look=None):
        for wx, wy in route(self.pose[:2], (x, y), self.room, self._body()):
            while math.hypot(wx - self.pose[0], wy - self.pose[1]) > 5.0:
                self.face(wx, wy)
                d = math.hypot(wx - self.pose[0], wy - self.pose[1])
                leg = min(d, 2 * self.cfg.max_chunk)
                self._wheels(leg, leg, self.cfg.travel_speed)
                if leg < d:
                    (look or self.fix)()

    def _body(self) -> float:
        # A little slack so a line that starts right at the limit is allowed.
        return self.cfg.body_radius - 10.0

    def draw(self, seg: Segment):
        self.travel(seg.x0, seg.y0)
        self.fix()
        # Nudge onto the start point if the first try missed it.
        for _ in range(3):
            d = math.hypot(seg.x0 - self.pose[0], seg.y0 - self.pose[1])
            if d <= 0.7:
                break
            back = abs(wrap(math.atan2(seg.y0 - self.pose[1], seg.x0 - self.pose[0]) - self.pose[2])) > math.pi / 2
            if back:
                self.turn(wrap(math.atan2(self.pose[1] - seg.y0, self.pose[0] - seg.x0) - self.pose[2]))
            else:
                self.face(seg.x0, seg.y0)
            self._wheels(-d if back else d, -d if back else d, self.cfg.turn_speed / 2)
            self.fix()
        ux, uy = (seg.x1 - seg.x0) / seg.length, (seg.y1 - seg.y0) / seg.length
        while True:
            along = (self.pose[0] - seg.x0) * ux + (self.pose[1] - seg.y0) * uy
            remain = seg.length - along
            if remain < 0.5:
                break
            chunk = remain if remain < 1.3 * self.cfg.max_chunk else self.cfg.max_chunk
            tx, ty = seg.x0 + ux * (along + chunk), seg.y0 + uy * (along + chunk)
            self.aim(tx, ty)
            d = math.hypot(tx - self.pose[0], ty - self.pose[1])
            self._check()
            self.link.pen(True)
            try:
                self._wheels(d, d, self.cfg.draw_speed)
            finally:
                self.link.pen(False)
            self.progress.drawn_mm += chunk
            self._hold()
            if chunk < remain:
                self.fix()
            else:
                break

    def _hold(self):
        if not self.go_flag.is_set():
            was, self.progress.state = self.progress.state, "paused"
            while not self.go_flag.wait(0.2):
                self._check()
            self.progress.state = was

    def run(self, job: Job):
        p = self.progress
        p.state, p.lines, p.total_mm, p.message = "drawing", len(job.draw), job.draw_length, ""
        try:
            self.link.pen(False)
            self.fix()
            if self.room and not reachable(self.pose[0], self.pose[1], self.room, self._body() - 15):
                raise NoFix("The robot thinks it is outside the room. Check the markers and the plan.")
            for i, seg in enumerate(job.draw):
                p.line = i + 1
                self.draw(seg)
            p.state = "done"
        except (Stopped, NoFix, ValueError, TimeoutError) as e:
            p.state, p.message = "stopped", str(e)
            raise
