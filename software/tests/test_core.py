import json
import math
from dataclasses import replace

import numpy as np
import pytest

from levelbot.config import RobotConfig
from levelbot.link import arc_pose
from levelbot.plan import Segment, load_plan
from levelbot.planner import clip_to_room, merge_collinear, make_job, order_nearest, path_is_clear, route
from levelbot.vision import NoFix, Tag, View, detect, locate, project, tag_corners

SQUARE = [(0, 0), (3000, 0), (3000, 3000), (0, 3000)]
TAGS = {0: Tag(1500, 0, 150, math.pi / 2), 1: Tag(3000, 1500, 150, math.pi),
        2: Tag(1500, 3000, 150, -math.pi / 2), 3: Tag(0, 1500, 150, 0.0)}


def test_json_units(tmp_path):
    f = tmp_path / "p.json"
    f.write_text(json.dumps({"units": "ft", "lines": [{"points": [[0, 0], [10, 0]]}]}))
    assert load_plan(f).segments[0].length == pytest.approx(3048)


def test_dxf(tmp_path):
    ezdxf = pytest.importorskip("ezdxf")
    doc = ezdxf.new()
    doc.header["$INSUNITS"] = 1
    m = doc.modelspace()
    m.add_line((0, 0), (120, 0), dxfattribs={"layer": "WALLS"})
    m.add_arc((0, 0), 30, 0, 90, dxfattribs={"layer": "DOORS"})
    m.add_lwpolyline([(0, 0), (120, 0), (120, 120)], close=True, dxfattribs={"layer": "ROOM"})
    f = tmp_path / "p.dxf"
    doc.saveas(f)
    p = load_plan(f)
    assert len(p.room) == 3
    wall = [s for s in p.segments if s.layer == "WALLS"]
    assert wall[0].length == pytest.approx(3048)
    arc = sum(s.length for s in p.segments if s.layer == "DOORS")
    assert arc == pytest.approx(math.pi / 2 * 762, rel=0.002)
    assert load_plan(f, layers=["WALLS"]).segments == wall


def test_dxf_without_units_is_refused(tmp_path):
    ezdxf = pytest.importorskip("ezdxf")
    doc = ezdxf.new()
    doc.header["$INSUNITS"] = 0
    doc.modelspace().add_line((0, 0), (10, 0))
    f = tmp_path / "p.dxf"
    doc.saveas(f)
    with pytest.raises(ValueError, match="units"):
        load_plan(f)


def test_clip_keeps_body_off_walls():
    ok, bad = clip_to_room(Segment(0, 1000, 3000, 1000), SQUARE, 125)
    assert len(ok) == 1 and len(bad) == 2
    assert ok[0].x0 == pytest.approx(125, abs=0.1)
    assert ok[0].x1 == pytest.approx(2875, abs=0.1)
    assert ok[0].length + sum(b.length for b in bad) == pytest.approx(3000, abs=0.1)


def test_merge_and_order():
    s = merge_collinear([Segment(0, 0, 100, 0), Segment(200, 0, 100, 0), Segment(200, 0, 200, 50)])
    assert sorted(x.length for x in s) == [50, 200]
    o = order_nearest(s, (200, 60))
    assert (o[0].x0, o[0].y0) == (200, 50)


def test_route_goes_round_an_inside_corner():
    room = [(0, 0), (3000, 0), (3000, 1000), (1000, 1000), (1000, 3000), (0, 3000)]
    a, b = (2700, 500), (500, 2700)
    assert not path_is_clear(a, b, room, 125)
    pts = [a] + route(a, b, room, 125)
    assert pts[-1] == b
    assert all(path_is_clear(p, q, room, 125) for p, q in zip(pts, pts[1:]))


def test_turning_on_the_spot_keeps_the_pen_still():
    x, y, th = arc_pose((10, 20, 0.3), -50, 50, 160)
    assert (x, y) == pytest.approx((10, 20))
    assert th == pytest.approx(0.3 + 100 / 160)


def _views(pose, cfg, turns=(0.0,), noise=0.0):
    rng = np.random.default_rng(0)
    out = []
    for t in turns:
        seen = {}
        for i, tag in TAGS.items():
            px = project(tag_corners(tag, cfg.tag_size), (pose[0], pose[1], pose[2] + t), cfg)
            if not np.isnan(px).any() and px.min() > 0 and px[:, 0].max() < cfg.image_width \
                    and px[:, 1].max() < cfg.image_height:
                seen[i] = px + rng.normal(0, noise, (4, 2)) if noise else px
        out.append(View(seen, t))
    return out


def test_locate_without_a_guess():
    cfg = RobotConfig(dist=(0.02, -0.01, 0.001, -0.001, 0.0))
    pose = (1200.0, 800.0, 0.7)
    fix = locate(_views(pose, cfg, (0, 2.0944, 4.1888)), TAGS, None, cfg)
    assert fix.pose == pytest.approx(pose, abs=1e-3)


def test_locate_refuses_one_marker_and_a_moved_marker():
    cfg = RobotConfig()
    views = _views((1200, 800, 0.7), cfg, (0, 2.0944, 4.1888))
    one = [View({k: v for k, v in views[0].corners.items() if k == next(iter(views[0].corners))})]
    with pytest.raises(NoFix):
        locate(one, TAGS, (1200, 800, 0.7), cfg)
    moved = dict(TAGS)
    moved[2] = replace(TAGS[2], x=TAGS[2].x + 60)
    with pytest.raises(NoFix):
        locate(views, moved, (1200, 800, 0.7), cfg)


def test_detector_agrees_with_the_camera_model():
    """Draw a real marker into a photo and check its corners land where
    project() says, in the same order."""
    cv2 = pytest.importorskip("cv2")
    cfg = RobotConfig()
    pose, tag = (1500.0, 1000.0, math.pi / 2), TAGS[2]
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    n = 800
    art = cv2.aruco.generateImageMarker(d, 2, n)
    want = project(tag_corners(tag, cfg.tag_size), pose, cfg).astype(np.float32)
    src = np.array([[0, 0], [n, 0], [n, n], [0, n]], np.float32) - 0.5
    H = cv2.getPerspectiveTransform(src, want)
    img = cv2.warpPerspective(art, H, (cfg.image_width, cfg.image_height), flags=cv2.INTER_AREA,
                              borderValue=255)
    got = detect(img)
    assert list(got) == [2]
    assert np.abs(got[2] - want).max() < 1.0


def test_job_reports_what_it_skips(tmp_path):
    f = tmp_path / "p.json"
    f.write_text(json.dumps({"room": SQUARE, "lines": [{"points": [[50, 50], [2950, 50]]},
                                                        {"points": [[500, 500], [2500, 500]]}]}))
    job = make_job(load_plan(f), 125)
    assert job.draw_length == pytest.approx(2000)
    assert job.skipped_length == pytest.approx(2900)


def test_stands_are_steered_round():
    from levelbot.planner import with_stands
    tag = Tag(1500, 59.2, 90.7, math.pi / 2)
    room = with_stands(SQUARE, {0: tag})
    ok, bad = clip_to_room(Segment(300, 180, 2700, 180), room, 125)
    assert len(ok) == 2 and len(bad) == 1  # passes the wall, but not the stand
    a, b = (1000, 180), (2000, 180)
    pts = [a] + route(a, b, room, 125)
    assert len(pts) > 2 and all(path_is_clear(p, q, room, 125) for p, q in zip(pts, pts[1:]))
