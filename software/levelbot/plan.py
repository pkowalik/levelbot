"""Read a floor plan into straight line segments, in millimetres.

Two formats are supported:
  * DXF, the export format of AutoCAD, SketchUp, FreeCAD, LibreCAD and QCAD
  * JSON, a small hand-written format shown in examples/
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from pathlib import Path

INCH = 25.4
UNIT_MM = {"mm": 1.0, "cm": 10.0, "m": 1000.0, "in": INCH, "ft": 12 * INCH}
# DXF $INSUNITS codes.
DXF_UNITS = {1: "in", 2: "ft", 4: "mm", 5: "cm", 6: "m"}


@dataclass(frozen=True)
class Segment:
    x0: float
    y0: float
    x1: float
    y1: float
    layer: str = "0"

    @property
    def length(self) -> float:
        return math.hypot(self.x1 - self.x0, self.y1 - self.y0)

    def point(self, t: float) -> tuple[float, float]:
        return self.x0 + (self.x1 - self.x0) * t, self.y0 + (self.y1 - self.y0) * t

    def reversed(self) -> "Segment":
        return Segment(self.x1, self.y1, self.x0, self.y0, self.layer)


@dataclass
class Plan:
    segments: list[Segment] = field(default_factory=list)
    room: list[tuple[float, float]] = field(default_factory=list)  # wall outline

    def bounds(self) -> tuple[float, float, float, float]:
        xs = [p for s in self.segments for p in (s.x0, s.x1)] + [p[0] for p in self.room]
        ys = [p for s in self.segments for p in (s.y0, s.y1)] + [p[1] for p in self.room]
        if not xs:
            raise ValueError("The plan is empty")
        return min(xs), min(ys), max(xs), max(ys)

    def total_length(self) -> float:
        return sum(s.length for s in self.segments)


def load_room(path: str | Path | None = None, size: str | None = None, units: str | None = None):
    """The wall outline, from a file or from a size like 12x10ft or 3.6x3m."""
    if size:
        m = re.fullmatch(r"\s*([\d.]+)\s*[xX×]\s*([\d.]+)\s*(mm|cm|m|in|ft)\s*", size)
        if not m:
            raise ValueError("Give the size like 12x10ft or 3.6x3m")
        k = UNIT_MM[m[3]]
        w, h = float(m[1]) * k, float(m[2]) * k
        if not (1000 <= w <= 20000 and 1000 <= h <= 20000):
            raise ValueError("Each side must be between 1 m and 20 m")
        return [(0.0, 0.0), (w, 0.0), (w, h), (0.0, h)]
    if not path:
        raise ValueError("Give a room file, or a size like --size 12x10ft")
    path = Path(path)
    kind = path.suffix.lower()
    if kind not in (".json", ".dxf"):
        raise ValueError(f"Can't read {path.suffix} files. Use a JSON or DXF file, or --size")
    room = (_load_json(path) if kind == ".json" else _load_dxf(path, units, "ROOM")).room
    if len(room) < 3:
        raise ValueError("No room outline was found. In a DXF, put it on a layer called ROOM")
    return room


def load_plan(path: str | Path, units: str | None = None, layers: list[str] | None = None,
              room_layer: str = "ROOM") -> Plan:
    path = Path(path)
    kind = path.suffix.lower()
    if kind == ".json":
        plan = _load_json(path)
    elif kind == ".dxf":
        plan = _load_dxf(path, units, room_layer)
    else:
        raise ValueError(f"Can't read {path.suffix} files. Export the plan as DXF or write JSON.")
    if layers:
        plan.segments = [s for s in plan.segments if s.layer in layers]
    plan.segments = [s for s in plan.segments if s.length > 1.0]
    if not plan.segments:
        raise ValueError("No lines to draw were found in the plan")
    return plan


def _load_json(path: Path) -> Plan:
    data = json.loads(path.read_text())
    k = UNIT_MM[data.get("units", "mm")]
    plan = Plan(room=[(x * k, y * k) for x, y in data.get("room", [])])
    for item in data.get("lines", []):
        pts = item["points"]
        if item.get("closed"):
            pts = pts + [pts[0]]
        for a, b in zip(pts, pts[1:]):
            plan.segments.append(
                Segment(a[0] * k, a[1] * k, b[0] * k, b[1] * k, item.get("layer", "0")))
    return plan


def _load_dxf(path: Path, units: str | None, room_layer: str) -> Plan:
    try:
        import ezdxf
        from ezdxf import path as dxfpath
    except ImportError as e:
        raise RuntimeError("Reading DXF needs ezdxf: pip install ezdxf") from e
    doc = ezdxf.readfile(path)
    if units is None:
        units = DXF_UNITS.get(doc.header.get("$INSUNITS", 0))
        if units is None:
            raise ValueError("This DXF doesn't say what units it uses. Add --units in, ft, mm, cm or m.")
    k = UNIT_MM[units]
    plan = Plan()
    for e in doc.modelspace().query("LINE LWPOLYLINE POLYLINE ARC CIRCLE ELLIPSE SPLINE"):
        # 0.5 mm sag keeps door swings smooth without thousands of tiny moves.
        pts = [(p.x * k, p.y * k) for p in dxfpath.make_path(e).flattening(0.5 / k)]
        if e.dxf.layer.upper() == room_layer.upper():
            closed = len(pts) > 1 and math.dist(pts[0], pts[-1]) < 1.0
            plan.room = pts[:-1] if closed else pts
            continue
        for a, b in zip(pts, pts[1:]):
            plan.segments.append(Segment(*a, *b, e.dxf.layer))
    return plan
