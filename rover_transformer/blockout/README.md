# M0 block-out: backpack cab vs chest cab

This block-out tests how each cab idea transforms and how it looks, using boxes and cylinders only. It is milestone M0 from [STUDY.md](../STUDY.md). It answers three questions:

1. Does every stroke clear?
2. Do all six wheels land level on the ground?
3. Does the result read as a complete long-nose truck?

The design is at x1.6 Rover scale: the robot is about 377 tall to the head. Mechanism ideas come from [MECHANISMS.md](../MECHANISMS.md).

Three layouts were built:

| Layout | Cab | How it transforms |
|---|---|---|
| **A** | Rigid hollow backpack cab, Relay-style | The legs lie face-up. The upper body turns 180° at the waist. The cab slides 74 down the back over the pelvis. The chest flips up like a visor and slides down the nose to become the grille. The shoulder pods ride a diagonal rail down and in to become the front wheels and fenders. The forearms become the fuel boxes. |
| **A+** | As A, but the cab is two nested shells | The roof shell pulls out 34 at the start of the cab stroke, so the backpack is 34 thinner in robot mode. Uses the nested-sheet idea. |
| **B** | Chest cab: the torso itself is the cab, upright | The chest slides out 80 on an inclined rail and pulls three nested hood shells out of the hollow torso. The pods swing on parallelogram links to the front axle and stay upright. The arms fold behind the cab. The pelvis slides up and back into the hollow cab. The legs swing back 90°. |

![Comparison of A, A+ and B](compare.png)

## Results

From [`report.md`](report.md), which lists every stroke and its swept check:

| | A: backpack cab | A+: telescoping backpack cab | B: chest cab |
|---|---:|---:|---:|
| Strokes | 19 | 20 | 16 |
| Strokes that move several kinds of part at once | 0 | 0 | 4 |
| Longest single slide | 80 | 80 | 80 |
| Robot upper body depth, chest to back | 152 | **118** | **100** |
| Truck W × L × H, body | 170 × 373 × 138 | 170 × 373 × 138 | 175 × 374 × 136 |
| Truck height with stacks | 158 | 158 | 166 |
| Collisions: robot / truck / swept during strokes | 0 / 0 / 0 | 0 / 0 / 0 | 0 / 0 / 0 |

For scale, the Rover's own torso is 96 deep at x1.6. Relay's robot is 151 deep.

What the block-out shows:

- **Wheels.** All three layouts put the six wheels on the ground with level axles. The front axle is 67 behind the bumper face. The tandem axles are 185 and 242 behind the front axle, 57 apart, and B lands within 1 mm of A. The Rover's legs already give the right wheelbase, so A needs no thigh telescope.
- **Truck look.** A and A+ give a cohesive long-nose tractor: a continuous hood, a one-piece cab with windscreen and side windows, fenders with flares, fuel boxes, a flat deck and a 5th wheel. B's truck has five problems:
  - the hood is shorter and stepped;
  - the windscreen is an open hole, because the hood shells pass through it;
  - the head sits under a hole in the roof;
  - the links and grey thighs show behind the front wheels;
  - the folded arms make pods behind the cab that are wider than the cab.
- **Robot look.** B keeps the Rover's slim side profile and A does not: A adds a 52-deep backpack. A+ cuts that to 18 more than B. From the front, all three show the same Rover chest, head and shoulder wheels.
- **Mechanism risk.** B has the fewest strokes and the most coupled motion, but its parts travel long distances on few supports:
  - each pod hangs on 51 mm links through a 180° swing;
  - the grille and three shells ride one 80 mm rail;
  - the legs face down in truck mode, so the four shin wheels need 22 mm slots to reach the ground, because the Rover's wheels sit at the back of the shins.

  A and A+ use short, simple moves: the longest is the 80 mm chest slide, which is well supported along the torso top.
- **Stacks.** In B the stacks never move, because the torso stays upright. In A they ride inside the cab. In A+ they plug onto the backpack corners and move to the truck sockets.

**Recommendation: A+** gives the clean truck of A with a robot only 18 deeper than B. Before M1 adds the Rover surfacing, two things should happen:

- merge strokes with the couplings listed in MECHANISMS.md section 6;
- slide the heels about 20 into the greaves, to shorten the rear overhang.

## Sheets

Each sheet shows the truck (side, three-quarter, front, rear, top), the transformation stages, and the robot (front, side, back, three-quarter, rear three-quarter).

![Concept A](concept_a.png)
![Concept A+](concept_a_plus.png)
![Concept B](concept_b.png)

## What M0 does not check

- **Clearances.** Parts may touch at zero gap. M1 adds the 0.3 mm print-in-place gaps and real pins.
- **Strength.** Wall thickness, pin sizes and print orientation are not checked.
- **Balance and stability.** Robot balance and how the truck rolls are not checked.
- **Handling.** Whether each stroke is easy to reach with your fingers is not checked.

The swept check samples each stroke at 8 points and reports any exact intersection over 0.5 mm³ between parts that move relative to each other. Stacks are moved by hand, so that step is not swept.

## Files and how to run

Run this from this folder, with the environment from the repository's `requirements.txt`:

```bash
python run.py
```

It rewrites `report.md` and the four PNGs in about 3 seconds.

| File | Contents |
|---|---|
| `kin.py` | The kit: parts built from manifold3d solids, strokes (hinge, slide, re-plug, and coupled strokes), mirrored left and right parts, swept collision checks, meshes for drawing |
| `common.py` | Parts shared by all layouts: legs with wheels, knee shields, deck wings, heels and toes; the chest; the shoulder pod; the arm; the stacks |
| `concept_a.py` | Layouts A and A+ (`build(collapsible=True)` gives A+) |
| `concept_b.py` | Layout B |
| `sheets.py` | Matplotlib sheets |
| `run.py` | Checks, report and figures |
| `palette.py` | Colours taken from the truck references |

Coordinates are authored in robot mode: X across the body, −Y is the robot's front, Z is up, and the feet are on Z = 0. Each layout's set-down transform `m.S` maps the final pose into truck coordinates, where −Y is forward and the wheels sit on Z = 0.
