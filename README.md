# LevelBot

**A 3D-printed robot that finds the high and low spots in your floor before you tile it.**

Stand a laser level in the room and press Start. LevelBot rolls over the floor, reads the laser line at every foot, and gives you a color map: what to grind, what to fill, and by how much.

![LevelBot robot](docs/images/robot.png)

> **Status: first design, not yet built.** The parts, code and instructions are complete, but nobody has printed or driven one. Accuracy figures come from simulation. Want to be first? [Tell us how it goes](CONTRIBUTING.md).

## What it does

- Maps a **12 × 10 ft room at 142 points** in about an hour per run
- Checks the floor against **straightedge limits**, such as 1/8 in over 10 ft for large tile
- Tells you **how much patch or self-leveler** the floor needs
- **Draws round the bad spots** on the floor with a marker
- Uses an ordinary **class 2 laser level**, one you can keep using for other jobs
- Works from **your phone's browser**, with no app or account

[![LevelBot mapping a floor in simulation](docs/images/simulation.gif)](docs/simulation.mp4)

*A simulated run on a made-up floor, sped up. No real robot is shown. [Watch the full video](docs/simulation.mp4).*

## Try it without a robot

You need Python 3.9 or newer.

```bash
git clone https://github.com/pkowalik/levelbot.git
cd levelbot
pip install ./software
levelbot simulate --size 12x10ft
```

Open `floor.html` to see the report.

## Build one

| Step | Guide |
|---|---|
| 1. Buy the parts, about $310 plus a laser level | [Parts list with store links](docs/PARTS.md) |
| 2. Print the parts, about 900 g of PLA | [Print settings](#print-settings) |
| 3. Put it together | [Assembly](docs/ASSEMBLY.md) |
| 4. Load the software and calibrate | [Setup](docs/SETUP.md) |

**Main components:** Raspberry Pi Zero 2 W, Raspberry Pi Pico, Camera Module 3 Wide, Arducam B0468 USB camera, two NEMA 17 pancake motors, two TMC2209 drivers, an MG90S servo, an MGN9 rail and a USB-C power bank. Store links for each are in the [parts list](docs/PARTS.md).

## Print settings

All parts use 0.2 mm layers and fit a 210 × 210 mm bed. STL files are already turned the right way up. There are ready-made plates in [`hardware/3mf`](hardware/3mf).

| File | Copies | Walls | Infill |
|---|---|---|---|
| `chassis.stl` | 1 | 4 | 25 % |
| `shell.stl` | 1 | 3 | 20 % |
| `bridge.stl` | 1 | 5 | 40 % |
| `handle.stl` | 1 | 5 | 40 % |
| `reader_body.stl`, matte black or dark gray | 1 | 4 | 30 % |
| `reader_back.stl`, matte black or dark gray | 1 | 4 | 40 % |
| `front_frame.stl` | 1 | 4 | 30 % |
| `holder.stl`, `pen_clamp.stl` | 1 each | 4 | 40 % |
| `wheel.stl` | 2 | 4 | 40 % |
| `caster_cup.stl` | 1 | 4 | 50 % |
| `camera_bracket.stl` | 1 | 3 | 30 % |
| `front_skid.stl` | 1 | 4 | 40 % |
| `tag_board.stl` (optional stand) | 1 each | 3 | 15 % |
| `tag_foot.stl` (optional stand) | 2 each | 3 | 15 % |

The strength estimates assume PLA. Warm motors can soften it, so keep the motor current low as the guide says. PETG copes better with heat, but nobody has checked its strength here.

STEP files for changing a part are in [`hardware/step`](hardware/step).

![Inside LevelBot](docs/images/inside.png)

## How accurate is it?

In 12 simulated rooms, 95 % of the heights were within 0.3 mm when the laser was turned half way round for a second run. **A real one will do worse.** Our estimate for a careful build is about ±0.5 mm near the laser and ±1.5 to 2 mm at 16 ft. [Details, and how to test yours](docs/ACCURACY.md).

## Safety

- **It can't see stairs or holes and will drive off them.** Block every one with a fixed board at least 100 mm (4 in) high, and stay with it.
- **The laser line is at a small child's or pet's eye level.** Use a class 2 laser only, never class 3R. Close the room while it's on.
- **Test the red stop button before every use.** It's meant to cut power to the motors only. The computer stays on.
- **Lift the power bank out to charge it**, and unplug it after use. Strap it in, since nothing else holds it if the robot tips.
- Keep people out while it runs. It's low, quiet and easy to trip on.
- The caster ball could choke a small child. This isn't a toy.
- Run `levelbot check-reader` once after you build it. If the reader camera is upside down, high spots show as low ones.
- **Old floors can hold asbestos or lead.** Have them tested before you grind.
- Have someone qualified check the design and the wiring before you power it up.

## Limits

- Bumps smaller than the grid can be missed. The default is a point every foot.
- It can't measure the 5 1/2 in strip beside each wall.
- It needs a clean, bare, hard floor. Lips over about 1/8 in may stop it.
- **Check the spots with a real straightedge before you grind or pour.** Follow the flooring maker's own limits, and don't use the map for structural decisions.

## How it works

1. **The laser is the ruler.** Its line is level all round the room. When the robot rolls onto a high spot it rises, so the line lands lower on its frosted window.
2. **A camera behind the window** finds the middle of the line to a fraction of a pixel.
3. **Paper markers on the walls** tell the robot where it is, using the code from [Snapline](https://github.com/pkowalik/snapline).
4. **It goes back to a home spot** every 12 points. If the reading there changes by more than 0.8 mm, someone moved the laser, and it stops.
5. **A second run with the laser turned round** cancels most of the laser's own tilt.

The window sits right above the axle, so turning to face the laser doesn't change the spot being measured.

## License

[Apache 2.0](LICENSE) for the code, the design files and the guides. You can build, change and sell it.
