# Software setup

You need the Raspberry Pi with its cameras, the Pico, and a computer on the same Wi-Fi.

## 1. Load the Pico

1. Put [MicroPython](https://micropython.org/download/RPI_PICO/) on the Pico: hold BOOTSEL, plug it in, and drop the `.uf2` file onto the drive that appears.
2. Open [Thonny](https://thonny.org), then save `firmware/pico/main.py` to the Pico as `main.py`.

## 2. Load the Raspberry Pi

1. Use Raspberry Pi Imager to write **Raspberry Pi OS Lite (64-bit)**. In its settings, set the name to `levelbot`, add your Wi-Fi and turn on SSH.
2. From your computer, run `ssh YOURNAME@levelbot.local`, using the user name you chose.
3. Install the software:

```bash
sudo apt update
sudo apt install -y git python3-venv python3-picamera2 python3-opencv python3-scipy python3-serial
git clone https://github.com/pkowalik/levelbot.git
cd levelbot
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
pip install ezdxf
pip install --no-deps ./software
levelbot --version
```

If a command says OpenCV has no `ArucoDetector`, run `pip install "opencv-python-headless>=4.7"`.

## 3. Check the wiring, wheels off the ground

```bash
levelbot bench
levelbot pen down
levelbot pen up
```

- Each wheel should turn once, forward. If one goes backward, change `invert_left` or `invert_right` in `robot.json`.
- The motors must stop when you press the red button. Don't go on until they do.
- Set each driver's current to about 0.5 A, following its maker's guide. The motors must stay under 45 °C (113 °F) after 30 minutes, since hot motors soften PLA.

## 4. Calibrate the front camera, once

```bash
levelbot print-board
levelbot calibrate-camera
```

Print the board at 100 %, tape it to something flat, and take 20 photos at different tilts.

## 5. Calibrate the reader, once

1. Tape a steel ruler upright on the frosted sheet, then run:

```bash
levelbot calibrate-reader
```

2. Copy `reader.png` to your computer and open it in an image program. For each ruler mark, type the millimetres and the picture row it sits on. Give at least four marks, spread over 40 mm or more.
3. Take the ruler off and turn the laser on. Then prove that the camera is the right way up:

```bash
levelbot check-reader
```

It asks you to put a 5 mm shim under both wheels and the caster. **Don't skip this.** With the camera upside down, the robot would tell you to grind the low spots.

## 6. Set up the room

1. Sweep the floor. A crumb under a wheel is a bump.
2. **Block every stair and floor opening** with a fixed board at least 100 mm (4 in) high.
3. Print `hardware/print-on-paper/markers-letter.pdf` at 100 %. Check that its bar measures 100 mm.
4. Tape the markers flat to the walls, with their centers 150 mm up. This says where:

```bash
levelbot plan-markers --size 12x10ft
```

5. Mark three points on the floor, spread into a big triangle, and measure each from the left and bottom walls. Then let the robot measure the markers:

```bash
levelbot survey --size 12x10ft --mark 300,300 --mark 3300,2700 --mark 3300,300
```

6. The first time, and after changing tires:

```bash
levelbot calibrate-drive
```

For a room that isn't a plain rectangle, use a JSON or DXF outline in place of `--size`. See `examples/l-shaped-room.json`.

## 7. Set up the laser

```bash
levelbot plan-laser --size 12x10ft
```

1. Stand the laser there, with only its level line on.
2. Set the line 217 mm (8 1/2 in) above the floor, within 30 mm. Check the height on a card, never by looking toward the laser.
3. Stand the robot near the middle of the room, facing the right-hand wall, and run `levelbot line`. It should find the line.

## 8. Map the floor

```bash
levelbot map --size 12x10ft --out map-a.json
```

Open the printed link on your phone and press **Start**. STOP on the phone relies on Wi-Fi, so keep the red button in reach.

**Then do it again with the laser turned half way round on its tripod**, on the same spot:

```bash
levelbot map --size 12x10ft --out map-b.json
levelbot report map-a.json map-b.json
```

The second run cancels most of the laser's own tilt, and the report tells you how far out the laser is. Leave the second run out only for a rough look.

Open `floor.html` on your computer or phone. Useful extras:

| Add | What it does |
|---|---|
| `--use tile` | Limits for tile under 15 in: 1/4 in over 10 ft |
| `--use plank` | A common limit for plank floors: 3/16 in over 10 ft |
| `--level` | Compare with dead level, not with the floor's own slope |
| `--csv points.csv` | Save every height for a spreadsheet |

## 9. Mark the spots

```bash
levelbot mark --size 12x10ft --maps map-a.json map-b.json
```

It draws round each spot, with a cross in the high ones. **Check them with a straightedge before you grind or pour.**
