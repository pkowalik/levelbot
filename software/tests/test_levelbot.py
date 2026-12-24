"""Tests that need no robot."""
import json
import math
import threading
import urllib.error
import urllib.request

import numpy as np
import pytest

from levelbot import flatness as fl
from levelbot import report
from levelbot.cli import main
from levelbot.config import RobotConfig
from levelbot.controller import Controller
from levelbot.link import PicoLink, Stopped
from levelbot.mapping import FloorMap, Mapper, clear_of_laser, grid, laser_spot, laser_tilt
from levelbot.plan import Plan, load_room
from levelbot.planner import make_job, reachable
from levelbot.reader import Line, NoLine, find_line, fit_scale
from levelbot.sim import Faults, SimReader, SimWorld, simulate
from levelbot.web import serve

ROOM = load_room(size="10x9ft")
CFG = RobotConfig()


def photo(row, slope=0.0, h=1920, w=1080, thick=18.0, bright=170.0, noise=3.0, seed=1):
    y, x = np.mgrid[0:h, 0:w]
    img = 14 + bright * np.exp(-((y - row - slope * (x - w / 2)) ** 2) / (2 * thick ** 2))
    img = img + np.random.default_rng(seed).normal(0, noise, img.shape)
    out = np.zeros((h, w, 3), np.uint8)
    out[..., 1] = np.clip(img, 0, 255)
    return out


# Reading the line

@pytest.mark.parametrize("mm", [-35, -12.4, 0, 3.3, 36])
def test_line_height(mm):
    q = find_line(photo((1920 - 1) / 2 - mm / CFG.reader_mm_per_px), CFG)
    assert q.height == pytest.approx(mm, abs=0.05)
    assert abs(q.tilt_deg) < 0.05


def test_line_tilt():
    q = find_line(photo(960, slope=math.tan(math.radians(-2))), CFG)
    assert q.tilt_deg == pytest.approx(2, abs=0.1)
    assert q.height == pytest.approx(0, abs=0.06)


def test_a_part_hidden_line_still_reads():
    img = photo(900)
    img[:, 300:480] = 14
    assert find_line(img, CFG).height == pytest.approx(((1919) / 2 - 900) * 0.053, abs=0.08)


@pytest.mark.parametrize("img", [
    photo(960, bright=0.0),
    np.full((1920, 1080, 3), 255, np.uint8),
    photo(20),
    photo(1905),
    photo(960, thick=300.0),
])
def test_bad_photos_are_refused(img):
    with pytest.raises(NoLine):
        find_line(img, CFG)


def test_two_lines_are_refused():
    a, b = photo(700), photo(1100)
    img = a.copy()
    img[:, ::2] = 14
    img[:, :540], img[:, 540:] = a[:, :540], b[:, 540:]
    with pytest.raises(NoLine):
        find_line(img, CFG)


@pytest.mark.parametrize("way", [1, -1])
def test_ruler_scale(way):
    k, curve = 0.0521, 2e-4
    pairs = []
    for mm in range(-40, 41, 10):
        px = np.roots([curve * k * k, k, -mm])
        px = float(px[np.argmin(np.abs(px))].real)
        pairs.append((way * mm + 150, px))
    got, bend = fit_scale(pairs)
    assert got == pytest.approx(k, rel=1e-3) and bend == pytest.approx(curve, rel=0.02)
    pairs[3] = (pairs[3][0] + 5, pairs[3][1])
    with pytest.raises(ValueError):
        fit_scale(pairs)


# Flatness sums

def test_gap_under_a_straightedge():
    assert fl.gap_under(np.array([0, 0, -3, 0, 0.0])) == pytest.approx(3)      # a dip
    assert fl.gap_under(np.array([0, 1, 2, 3, 4.0])) == pytest.approx(0)       # a plain slope
    z = np.array([0, 0, 0, 0, 6, 0, 0, 0, 0.0])                                # it rocks on a hump
    assert fl.gap_under(z) == pytest.approx(4.5)


def flat_points(f, size=3000, step=300):
    v = np.arange(0, size + 1, step)
    return [[float(x), float(y), float(f(x, y))] for x in v for y in v]


def test_a_sloping_flat_floor_passes():
    s = fl.surface(flat_points(lambda x, y: 0.01 * x - 0.004 * y))
    assert fl.worst_gap(s, 3048)[0] < 0.01
    assert fl.spots(s, fl.target_plane(s), 1.0) == []
    assert fl.spots(s, fl.target_plane(s, level=True), 1.0)


def test_finds_a_hump_and_a_dip():
    def f(x, y):
        return (6 * np.exp(-((x - 800) ** 2 + (y - 2100) ** 2) / (2 * 250 ** 2))
                - 5 * np.exp(-((x - 2100) ** 2 + (y - 900) ** 2) / (2 * 250 ** 2)))
    s = fl.surface(flat_points(f, step=150))
    found = fl.spots(s, fl.target_plane(s), 1.6)
    assert [q.kind for q in found] == ["high", "low"]
    assert math.hypot(found[0].x - 800, found[0].y - 2100) < 120
    assert math.hypot(found[1].x - 2100, found[1].y - 900) < 120
    assert found[0].mm == pytest.approx(6, abs=0.8)


def test_leveler_volume():
    s = fl.surface(flat_points(lambda x, y: 0.0))
    litres, top = fl.pour_litres(s, 3.0)
    assert top == 3.0 and litres == pytest.approx(3.05 * 3.05 * 3, rel=0.01)


# Rooms and routes

def test_room_sizes():
    assert load_room(size="12x10ft")[2] == pytest.approx((3657.6, 3048))
    for bad in ("12", "12x10", "0.1x3m", "axbft"):
        with pytest.raises(ValueError):
            load_room(size=bad)
    with pytest.raises(ValueError):
        load_room()


def test_the_grid_keeps_off_walls_and_laser():
    laser = laser_spot(ROOM)
    around = clear_of_laser(ROOM, laser)
    pts = grid(around, 305, 140)
    assert len(pts) > 60
    for x, y in pts:
        assert reachable(x, y, around, 125)
        assert math.dist((x, y), laser) > 200


# Whole runs

@pytest.fixture(scope="module")
def runs():
    return [simulate(ROOM, CFG, seed=s, turned=True) for s in (1, 2)]


def test_heights_are_close(runs):
    for m, err, _ in runs:
        assert np.percentile(np.abs(err), 95) < 0.6 and np.abs(err).max() < 1.2
        assert len(m.points) > 60 and not m.missed


def test_turning_the_laser_cancels_its_tilt():
    bad = Faults(laser_tilt=0.8)
    _, one, _ = simulate(ROOM, CFG, seed=1, turned=False, faults=bad)
    _, two, _ = simulate(ROOM, CFG, seed=1, turned=True, faults=bad)
    assert np.abs(two).max() < 0.5 * np.abs(one).max()


def test_the_robot_never_hits_a_wall_or_the_laser(runs):
    for _, _, worlds in runs:
        for w in worlds:
            for x, y, _ in w.trail:
                assert min(x, y, ROOM[2][0] - x, ROOM[2][1] - y) > 105
                assert math.dist((x, y), w.laser) > 215


def test_a_kicked_laser_is_noticed():
    def kick(w, ctl):
        real = w.move

        def move(*a):
            if w.seconds > 900:
                w.knock = 2.0
            return real(*a)
        w.move = move
    with pytest.raises(NoLine, match="laser moved"):
        simulate(ROOM, CFG, seed=1, turned=False, on_run=kick)


def test_a_leaning_robot_is_not_trusted():
    class Reader:
        def read(self):
            return Line(0.0, 5.0, 0.01)
    ctl = Controller(CFG, SimWorld(CFG, {}, (500, 500, 0)), None, {})
    ctl.pose = (500, 500, 0)
    with pytest.raises(NoLine, match="leaning"):
        Mapper(ctl, Reader(), (1500, 1500)).read()


def test_the_reader_must_face_the_laser():
    w = SimWorld(CFG, {}, (500, 500, math.pi), floor=lambda x, y: 0 * x, laser=(1500, 500))
    with pytest.raises(NoLine):
        SimReader(w).read()


def test_laser_tilt_estimate():
    pts = [[x, y, 0.0005 * x] for x in range(0, 3001, 500) for y in range(0, 3001, 500)]
    turned = [[x, y, -0.0005 * x] for x, y, _ in pts]
    a, b = (FloorMap(ROOM, p, home=[0, 0], laser=[0, 0]) for p in (pts, turned))
    assert laser_tilt(a, b) == pytest.approx(0.5, abs=0.01)


# Report, files, marks and the command line

def test_report_and_marks(runs, tmp_path):
    m = runs[0][0]
    m.save(tmp_path / "a.json")
    assert FloorMap.load(tmp_path / "a.json").points == m.points
    page, info = report.build(m, note="<b>")
    assert "&lt;b&gt;" in page and "http://" not in page.replace("http://www.w3.org", "") and info["spots"]
    lines = fl.marks(info["surface"], info["spots"])
    job = make_job(Plan(lines, ROOM), CFG.body_radius)
    assert job.draw
    assert report.csv(m).count("\n") == len(m.points) + 1


def test_inches():
    assert report.inches(25.4) == "1 in"
    assert report.inches(3.175) == "1/8 in"
    assert report.inches(27) == "1 1/16 in"
    assert report.feet(3048 / 2) == "5' 0\""


def test_command_line(tmp_path, capsys, monkeypatch):
    monkeypatch.chdir(tmp_path)
    assert main(["simulate", "--size", "8x7ft", "--once"]) == 0
    assert "SIMULATION" in (tmp_path / "floor.html").read_text()
    assert main(["plan-laser", "--size", "8x7ft"]) == 0
    assert main(["plan-markers", "--size", "8x7ft"]) == 0
    assert main(["simulate"]) == 1
    assert "size" in capsys.readouterr().err


# The link and the control page

class FakeSerial:
    def __init__(self, replies):
        self.sent, self.replies = [], replies

    def write(self, b):
        self.sent.append(b.decode().strip())

    def readline(self):
        return (self.replies.pop(0) + "\n").encode() if self.replies else b""


def test_stop_button():
    link = PicoLink.__new__(PicoLink)
    link.cfg, link.ser = CFG, FakeSerial(["STOP"])
    with pytest.raises(Stopped):
        link.move(10, 10, 60)


def test_web_page_needs_the_key():
    ctl = Controller(CFG, None, None, {})
    started = []
    server, key = serve(ctl, lambda: started.append(1), "<svg/>", "127.0.0.1", 0)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    with pytest.raises(urllib.error.HTTPError):
        urllib.request.urlopen(urllib.request.Request(base + "/go", method="POST"))
    assert not started
    ask = urllib.request.Request(base + "/go", method="POST", headers={"X-LevelBot-Key": key})
    assert urllib.request.urlopen(ask).status == 200 and started
    s = urllib.request.Request(base + "/status", headers={"X-LevelBot-Key": key})
    assert json.loads(urllib.request.urlopen(s).read())["state"] == "idle"
    server.shutdown()


@pytest.mark.parametrize("rise, flips, code", [(5.0, False, 0), (-5.1, True, 0), (1.0, False, 1)])
def test_an_upside_down_camera_is_caught(tmp_path, monkeypatch, rise, flips, code):
    from levelbot import reader
    seen = iter([Line(10.0, 0, 0), Line(10.0 - rise, 0, 0)])

    class Fake:
        def __init__(self, cfg):
            pass

        def read(self):
            return next(seen)
    monkeypatch.setattr(reader, "UsbReader", Fake)
    monkeypatch.setattr("builtins.input", lambda *a: "")
    f = tmp_path / "robot.json"
    assert main(["--config", str(f), "check-reader"]) == code
    assert RobotConfig.load(f).reader_flip is flips
