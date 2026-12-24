"""Command line: `levelbot <command>`. Run `levelbot <command> -h` for help."""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import threading
from pathlib import Path

from . import __version__
from .config import RobotConfig


STAND = (90.7, 59.2)  # marker centre height and distance from the wall, on a printed stand


def _room_args(p):
    p.add_argument("room", nargs="?", help="room outline, .json or .dxf")
    p.add_argument("--size", help="use a plain rectangle, like 12x10ft or 3.6x3m")
    p.add_argument("--units", choices=["mm", "cm", "m", "in", "ft"], help="units of a DXF that doesn't say")
    p.add_argument("--stands", action="store_true", help="markers are on printed stands, so steer round them")


def _map_args(p):
    p.add_argument("--laser", metavar="X,Y", help="where the laser stands, mm (default near the middle)")
    p.add_argument("--spacing", type=float, default=305.0, help="mm between points (default 305, 1 ft)")


def _report_args(p):
    p.add_argument("--use", choices=["large-tile", "tile", "plank"], default="large-tile")
    p.add_argument("--level", action="store_true", help="compare with dead level, not with the floor's own slope")
    p.add_argument("--report", default="floor.html")


def _room(a, tags=None):
    from .jobs import tags_on_walls
    from .plan import load_room
    from .planner import with_stands
    room = load_room(a.room, a.size, a.units)
    return with_stands(room, tags or tags_on_walls(room, *STAND)) if a.stands else room


def _xy(text):
    try:
        x, y = (float(v) for v in text.split(","))
    except ValueError:
        raise ValueError(f"Give a place like 1200,900, not {text!r}") from None
    return x, y


def _warn():
    print("Before you start: block every stair and hole with a fixed board, 100 mm or higher. LevelBot can't see them.")
    print("Keep children and pets out of the room while the laser is on.")


def _job(a, room, cfg):
    from .mapping import clear_of_laser, grid, laser_spot
    laser = _xy(a.laser) if a.laser else laser_spot(room)
    around = clear_of_laser(room, laser)
    if not 100 <= a.spacing <= 1000:
        raise ValueError("Spacing must be from 100 to 1000 mm")
    return laser, around, grid(around, a.spacing, cfg.body_radius + 15)


def _say(info, path):
    for length, allowed, gap, *_ in info["checks"]:
        print(f"  {length / 304.8:.0f} ft straightedge: worst gap {gap:.1f} mm, limit {allowed:.1f} mm. "
              + ("Within the limit" if gap <= allowed else "OVER THE LIMIT"))
    for n, q in enumerate(info["spots"], 1):
        print(f"  {n}. {q.kind} spot, {q.mm:.1f} mm, near x {q.x:.0f} y {q.y:.0f}")
    print(f"Report saved to {path}")


def cmd_simulate(a, cfg):
    import numpy as np
    from .report import build
    from .sim import simulate
    room = _room(a)
    laser, _, points = _job(a, room, cfg)
    print(f"Mapping {len(points)} points on a made-up floor...")
    m, err, worlds = simulate(room, cfg, laser, a.spacing, a.seed, not a.once)
    e = np.abs(err)
    page, info = build(m, a.use, a.level, note="SIMULATION. This is a made-up floor, not a real one.")
    Path(a.report).write_text(page)
    print(f"Simulated height error: half under {np.median(e):.1f} mm, 95 % under {np.percentile(e, 95):.1f} mm, "
          f"worst {e.max():.1f} mm. About {sum(w.seconds for w in worlds) / 60:.0f} min of robot time.")
    print("This is a simulation with typical build faults, not a measurement of your robot.")
    _say(info, a.report)


def cmd_plan_laser(a, cfg):
    laser, _, points = _job(a, _room(a), cfg)
    print(f"Stand the laser at x {laser[0]:.0f}, y {laser[1]:.0f} mm, with its level line {cfg.window_centre:.0f} mm up.")
    print(f"The robot will measure {len(points)} points.")


def cmd_report(a, cfg):
    from .mapping import FloorMap, average, laser_tilt
    from .report import build, csv
    if len(a.maps) > 2:
        raise ValueError("Give one map, or two made with the laser turned half way round")
    maps = [FloorMap.load(p) for p in a.maps]
    m = maps[0]
    if len(maps) == 2:
        print(f"The laser is out by about {laser_tilt(*maps):.2f} mm per metre. Averaging cancels most of that.")
        m = average(*maps)
    page, info = build(m, a.use, a.level)
    Path(a.report).write_text(page)
    if a.csv:
        Path(a.csv).write_text(csv(m))
    _say(info, a.report)


def cmd_print_markers(a, cfg):
    from .prints import marker_cards
    marker_cards(a.out, a.count, cfg.tag_size, a.paper)
    print(f"Saved {a.out}. Print at 100 % and check the 100 mm bar with a ruler.")


def cmd_print_board(a, cfg):
    from .prints import calibration_board
    calibration_board(a.out, a.paper)
    print(f"Saved {a.out}. Print at 100 % and tape it to something flat.")


def cmd_plan_markers(a, cfg):
    from .jobs import tags_on_walls
    from .vision import save_tags
    tags = tags_on_walls(_room(a), *(STAND if a.stands else ()))
    save_tags(a.out, tags)
    for i, t in tags.items():
        print(f"  marker {i}: x {t.x:6.0f}  y {t.y:6.0f} mm")
    print(f"Put the markers near these spots. Within 100 mm is fine. Saved to {a.out}.")


def _robot(cfg, a):
    from .link import PicoLink, PiCamera
    return PicoLink(cfg, a.port), PiCamera(cfg)


def cmd_calibrate_camera(a, cfg):
    import cv2
    from .calibrate import calibrate_camera
    if a.photos:
        images = [cv2.imread(str(p), cv2.IMREAD_GRAYSCALE) for p in sorted(Path(a.photos).glob("*.[jp][pn]g"))]
    else:
        from .link import PiCamera
        cam, images = PiCamera(cfg), []
        print("Hold the board so it fills different parts of the picture, tilted differently each time.")
        for i in range(a.count):
            input(f"Photo {i + 1} of {a.count}: hold still and press Enter ")
            images.append(cam.photo().copy())
    rms, K, dist = calibrate_camera(images)
    print(f"Average error {rms:.2f} px")
    if rms > 1.5:
        raise ValueError("That's too high. Check that the board is flat and take sharper photos.")
    cfg.fx, cfg.fy, cfg.cx, cfg.cy = (float(v) for v in (K[0, 0], K[1, 1], K[0, 2], K[1, 2]))
    cfg.dist = tuple(float(v) for v in dist)
    cfg.save(a.config)
    print(f"Saved to {a.config}")


def cmd_survey(a, cfg):
    from .controller import Controller
    from .jobs import run_survey, survey_stops
    from .vision import load_tags, save_tags
    room = _room(a, load_tags(a.markers))
    marks = [tuple(float(v) for v in m.split(",")) for m in a.mark]
    if len(marks) < 3 or any(len(m) != 2 for m in marks):
        raise ValueError("Give three floor marks, like --mark 300,300 --mark 2700,300 --mark 300,2700")
    rough = load_tags(a.markers)
    link, cam = _robot(cfg, a)
    try:
        ctl = Controller(cfg, link, cam, {})
        stops = survey_stops(room, cfg.body_radius + 60, marks[0])

        def place(name):
            link._ask("E 0")
            input(f"Stand the pen tip on mark {name}, robot facing the middle of the marks, then press Enter ")
            link._ask("E 1")

        found, better = run_survey(ctl, rough, marks, stops, place)
    finally:
        link.close()
    save_tags(a.out, found)
    better.save(a.config)
    print(f"{len(found)} markers measured. Saved to {a.out} and {a.config}.")


def cmd_calibrate_drive(a, cfg):
    from .calibrate import calibrate_drive
    from .controller import Controller
    from .vision import load_tags
    link, cam = _robot(cfg, a)
    try:
        ctl = Controller(cfg, link, cam, load_tags(a.markers))
        print(f"The robot will drive {a.run:.0f} mm forward and back three times. Clear the way.")
        input("Press Enter to start ")
        better = calibrate_drive(ctl, a.run)
    finally:
        link.close()
    for name, new, old in (("wheel", better.wheel_diameter, cfg.wheel_diameter),
                           ("track", better.track_width, cfg.track_width)):
        if abs(new / old - 1) > 0.05:
            raise ValueError(f"The {name} result is {100 * (new / old - 1):+.1f} % off. "
                             "Check the wiring and markers. Nothing was saved.")
    better.save(a.config)
    print(f"Wheels {better.wheel_diameter:.3f} mm, spacing {better.track_width:.3f} mm. Saved to {a.config}.")


def cmd_where(a, cfg):
    from .controller import Controller
    from .vision import load_tags
    link, cam = _robot(cfg, a)
    try:
        ctl = Controller(cfg, link, cam, load_tags(a.markers))
        f = ctl.fix()
    finally:
        link.close()
    print(f"x {f.pose[0]:.1f}  y {f.pose[1]:.1f} mm, heading {math.degrees(f.pose[2]):.2f} degrees "
          f"({f.tags} markers, about {f.sigma_mm:.1f} mm)")


def cmd_bench(a, cfg):
    """Check wiring before the first drive."""
    import time
    from .link import PicoLink
    print("Hold the robot so its wheels are off the bench.")
    input("Press Enter to start ")
    link = PicoLink(cfg, a.port)
    turn = math.pi * cfg.wheel_diameter
    try:
        for name, l, r in (("LEFT", turn, 0.0), ("RIGHT", 0.0, turn)):
            print(f"The {name} wheel should turn once, rolling forward.")
            link.move(l, r, cfg.turn_speed)
            time.sleep(1)
        print("The pen should go down, then up.")
        link.pen(True)
        time.sleep(1.5)
        link.pen(False)
        print("Now press the red stop button while both wheels turn.")
        try:
            link.move(4 * turn, 4 * turn, cfg.turn_speed)
            print("The wheels weren't stopped. If you pressed the button, check its wiring before going on.")
        except Exception as e:
            print(f"Stopped: {e}")
    finally:
        link.close()
    print(f"If a wheel rolled backward, change invert_left or invert_right in {a.config}.")
    if not Path(a.config).exists():
        cfg.save(a.config)
        print(f"Made {a.config} with the starting settings.")


def cmd_pen(a, cfg):
    from .link import PicoLink
    link = PicoLink(cfg, a.port)
    link.pen(a.where == "down")
    link.ser.close()  # leaves the pen where it is
    print(f"Pen is {a.where}")


def cmd_calibrate_reader(a, cfg):
    from .reader import UsbReader, fit_scale
    print("Take the front frame off, and tape a steel ruler upright on the frosted sheet, mm side out.")
    cam = UsbReader(cfg)
    img = cam.photo()
    cam.cv2.imwrite(a.photo, img)
    h = img.shape[0]
    print(f"Photo saved to {a.photo}. Open it on your computer. In an image program, find the row (y) of each mark.")
    print("The bottom of the ruler may be up or down. Enter pairs like 100 312, and a blank line to finish.")
    pairs = []
    while True:
        text = input("ruler mm, photo row: ").strip()
        if not text:
            break
        mm, row = (float(v) for v in text.replace(",", " ").split())
        pairs.append((mm, (h - 1) / 2 - row))
    k, curve = fit_scale(pairs)
    if not 0.03 < k < 0.09:
        raise ValueError(f"{k:.4f} mm per pixel can't be right. Check the numbers")
    cfg.reader_mm_per_px, cfg.reader_curve = k, curve
    cfg.save(a.config)
    print(f"{k:.5f} mm per pixel. Saved to {a.config}")


def cmd_line(a, cfg):
    from .reader import UsbReader
    cam = UsbReader(cfg)
    if a.photo:
        cam.cv2.imwrite(a.photo, cam.photo())
    q = cam.read()
    print(f"The line is {q.height:+.2f} mm from the middle of the window. The robot leans {q.tilt_deg:+.1f} degrees.")


def cmd_check_reader(a, cfg):
    """Prove that up is up. If the camera is upside down, high spots show as low ones."""
    from .reader import UsbReader
    read = UsbReader(cfg).read
    print("Stand the robot still, with its window facing the laser and the laser line on it.")
    input("Press Enter to read ")
    low = read().height
    print("Now put something 5 mm thick under both wheels and the caster ball. Don't move the laser.")
    input("Press Enter to read ")
    rise = low - read().height            # when the robot rises, the line lands lower
    print(f"The robot says it rose {rise:+.1f} mm.")
    if 3.5 <= rise <= 6.5:
        print("Good. It's the right way up.")
    elif -6.5 <= rise <= -3.5:
        cfg.reader_flip = not cfg.reader_flip
        cfg.reader_curve = -cfg.reader_curve
        cfg.save(a.config)
        print(f"The camera is upside down. That's corrected now in {a.config}. Run this check again.")
    else:
        raise ValueError("That should be about 5 mm. Calibrate the reader again before you map anything")


def _serve(cfg, a, ctl, link, svg, job):
    """Run job() in the background, with the control page in front."""
    from .link import Stopped
    from .reader import NoLine
    from .vision import NoFix
    from .web import serve
    begun = threading.Event()

    def work():
        try:
            link.motors(True)
            job()
        except (Stopped, NoFix, NoLine, ValueError, TimeoutError, RuntimeError, OSError) as e:
            ctl.progress.state, ctl.progress.message = "stopped", str(e)
            print(f"Stopped: {e}")
        finally:
            link.close()

    def start():
        if not begun.is_set():
            begun.set()
            threading.Thread(target=work, daemon=True).start()

    link.motors(False)                    # they'd heat up while you walk over
    server, key = serve(ctl, start, svg, port=a.web_port)
    print(f"Open http://{socket.gethostname()}.local:{a.web_port}/#{key} on your phone and press Start.")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        ctl.stop_flag.set()
        link.halt()
        print("\nStopped")


def cmd_map(a, cfg):
    from .controller import Controller
    from .mapping import Mapper
    from .reader import UsbReader
    from .report import plan_svg
    from .vision import load_tags
    tags = load_tags(a.markers)
    room = _room(a, tags)
    laser, around, points = _job(a, room, cfg)
    print(f"The laser must stand at x {laser[0]:.0f}, y {laser[1]:.0f} mm. {len(points)} points to measure.")
    if Path(a.out).exists():
        raise ValueError(f"{a.out} is already there. Choose another name with --out")
    _warn()
    link, cam = _robot(cfg, a)
    ctl = Controller(cfg, link, cam, tags, around)

    def job():
        m = Mapper(ctl, UsbReader(cfg), laser).run(room, points)
        m.save(a.out)
        ctl.progress.message = f"Saved to {a.out}"
        print(f"{len(m.points)} points saved to {a.out}. {len(m.missed)} missed.")

    _serve(cfg, a, ctl, link, plan_svg(room, points, laser), job)


def cmd_mark(a, cfg):
    from . import flatness as fl
    from .controller import Controller
    from .mapping import FloorMap, average
    from .plan import Plan
    from .planner import make_job
    from .report import build, plan_svg
    from .vision import load_tags
    tags = load_tags(a.markers)
    room = _room(a, tags)
    maps = [FloorMap.load(p) for p in a.maps]
    m = average(*maps) if len(maps) == 2 else maps[0]
    _, info = build(m, a.use, a.level)
    if not info["spots"]:
        print("There are no spots to mark.")
        return
    job = make_job(Plan(fl.marks(info["surface"], info["spots"]), room), cfg.body_radius)
    _warn()
    link, cam = _robot(cfg, a)
    ctl = Controller(cfg, link, cam, tags, room)
    _serve(cfg, a, ctl, link, plan_svg(room, [], None, job.draw), lambda: ctl.run(job))


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="levelbot", description=__doc__)
    p.add_argument("--version", action="version", version=__version__)
    p.add_argument("--config", default="robot.json", help="your robot's settings (default robot.json)")
    sub = p.add_subparsers(dest="cmd", required=True)

    def add(name, fn, help):
        s = sub.add_parser(name, help=help, description=help)
        s.set_defaults(fn=fn)
        return s

    s = add("simulate", cmd_simulate, "map a made-up floor with a simulated robot")
    _room_args(s)
    _map_args(s)
    _report_args(s)
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--once", action="store_true", help="one run only, without turning the laser")
    s = add("report", cmd_report, "turn one or two maps into a report")
    s.add_argument("maps", nargs="+", help="map.json files")
    _report_args(s)
    s.add_argument("--csv", help="also save the points to this file")
    s = add("plan-laser", cmd_plan_laser, "say where to stand the laser")
    _room_args(s)
    _map_args(s)
    s = add("line", cmd_line, "read the laser line once")
    s.add_argument("--photo", help="save what the reader camera sees")
    s = add("calibrate-reader", cmd_calibrate_reader, "measure the reader's scale with a ruler")
    s.add_argument("--photo", default="reader.png")
    add("check-reader", cmd_check_reader, "prove that the reader is the right way up")
    s = add("print-markers", cmd_print_markers, "make a PDF of the wall markers")
    s.add_argument("--count", type=int, default=8)
    s.add_argument("--paper", choices=["letter", "a4"], default="letter")
    s.add_argument("--out", default="markers.pdf")
    s = add("print-board", cmd_print_board, "make a PDF of the camera calibration board")
    s.add_argument("--paper", choices=["letter", "a4"], default="letter")
    s.add_argument("--out", default="board.pdf")
    s = add("plan-markers", cmd_plan_markers, "suggest where to stand the markers")
    _room_args(s)
    s.add_argument("--out", default="rough_markers.json")

    hw = argparse.ArgumentParser(add_help=False)
    hw.add_argument("--port", default="/dev/ttyACM0", help="the Pico's USB port")
    hw.add_argument("--markers", default="markers.json")

    s = add("calibrate-camera", cmd_calibrate_camera, "measure the lens")
    s.add_argument("--count", type=int, default=20)
    s.add_argument("--photos", help="use a folder of photos in place of the camera")
    for name, fn, help in (("survey", cmd_survey, "measure the marker positions with the robot"),
                           ("calibrate-drive", cmd_calibrate_drive, "measure the wheels"),
                           ("bench", cmd_bench, "check the motors, pen and stop button"),
                           ("pen", cmd_pen, "move the pen up or down and leave it there"),
                           ("where", cmd_where, "show where the robot thinks it is"),
                           ("map", cmd_map, "measure the floor"),
                           ("mark", cmd_mark, "draw the high and low spots on the floor")):
        s = sub.add_parser(name, help=help, description=help, parents=[hw])
        s.set_defaults(fn=fn)
        if name in ("survey", "map", "mark"):
            _room_args(s)
        if name == "survey":
            s.set_defaults(markers="rough_markers.json")
            s.add_argument("--mark", action="append", default=[], metavar="X,Y",
                           help="position of a floor mark in mm. Give three.")
            s.add_argument("--out", default="markers.json")
        if name == "pen":
            s.add_argument("where", choices=["up", "down"])
        if name == "calibrate-drive":
            s.add_argument("--run", type=float, default=800.0)
        if name in ("map", "mark"):
            s.add_argument("--web-port", type=int, default=8080)
        if name == "map":
            _map_args(s)
            s.add_argument("--out", default="map-a.json")
        if name == "mark":
            _report_args(s)
            s.add_argument("--maps", nargs="+", required=True, help="one or two map files")

    a = p.parse_args(argv)
    try:
        a.fn(a, RobotConfig.load(a.config))
    except (ValueError, RuntimeError, OSError, json.JSONDecodeError) as e:
        print(f"levelbot: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
