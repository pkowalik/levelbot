# Accuracy

**No robot has been built or measured yet.** Everything here comes from simulation.

## What the simulation says

A 12 × 10 ft room with 142 points, 12 times with different made-up floors and random errors:

| Height error | Laser turned half way for a second run | One run only |
|---|---|---|
| Half of the points are within | 0.1 mm | 0.2 mm |
| 95 % are within, worst run | 0.3 mm | 0.7 mm |
| The single worst point | 0.5 mm | 1.1 mm |

One run takes about 54 minutes of robot time.

## Expect a real one to be worse

The simulation is kind to the robot. Our own estimate for a careful build is **about ±0.5 mm near the laser, and ±1.5 to 2 mm at 5 m** (16 ft). Two runs should help at a distance.

The biggest limit is the laser. One rated ±0.3 mm per metre can be 1.5 mm out at 5 m all by itself. For 1/8 in over 10 ft, keep the laser near the middle of the room and always do both runs.

## Faults it includes

Laser tilt of 0.25 mm per metre, a slight cone in its line, a tripod that settles, reading noise, a reader scale 0.4 % off, wheel slip, markers 1 mm out of place, and small camera errors.

## Faults it leaves out

Grit under a wheel, a rough or dusty floor, bright sunlight, a thick or broken line far from the laser, a loose reader, warm plastic, and a laser that needs service.

## What it can't see

- **Bumps smaller than the grid.** The default is a point every foot. Use `--spacing 150` for more detail, at about four times the time.
- **The strip beside each wall**, about 140 mm (5 1/2 in) wide.
- **Lips over about 3 mm.** They may stop the robot.

## Test yours

1. Measure one spot ten times, driving off and back. The readings should agree within 0.5 mm.
2. Put a flat 5 mm sheet under the robot. It should read 5 mm higher.
3. Check three high and three low spots with a straightedge and feeler gauges.
