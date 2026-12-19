# Rover Mk II → truck: study and plan

Goal: keep the look of the Rover Mk II robot (`optimus-robot/`) and borrow the proven transformation scheme from Relay Prime v17 (`optimus_new/relay-v17/`). The result should be a robot that folds into a truck that reads as a complete truck.

This document records what was measured and what it implies. It also proposes a plan, and lists the decisions needed before modelling starts. Nothing in either existing design has been changed.

All dimensions are in mm. "×1.6" means the Rover scaled to the Relay robot's height (235 → 377 mm).

**Update (M0).** The follow-up work is in two documents:

- [MECHANISMS.md](MECHANISMS.md): a catalogue of joints, hollow housings, folding and nesting sheets, multi-joint parts and coupled motions, with FDM print-in-place clearances and a truck specification mixed from the three supplied references.
- [blockout/README.md](blockout/README.md): the M0 block-out of three layouts (backpack cab, telescoping backpack cab, chest cab), each with a swept collision check of every stroke.

The recommendation is now the telescoping backpack cab (A+).

## 1. The two designs

| | Rover Mk II | Relay Prime v17 |
|---|---|---|
| Robot size (W × D × H) | 168 × 78 × 235 | 238 × 151 × 377 |
| Truck size (W × L × H) | none | 159 × 350 × 172 |
| Printed parts | 21 | 90 pieces in 62 moving groups |
| Joints | 14 body pivots: neck, waist ±30°, shoulder, elbow, wrist, hip, knee, ankle; 6 wheels | 45 reversible strokes plus the final set-down |
| Fasteners | 20 M3 screws as pivots | PLA pins and slides, optional M3/M4 steel |
| Verification | static poses, joint sweeps | joint axes, swept collisions at 0.08 and 0.20 mm, exact overlaps, balance, insertion planner, STEP round trip |

![Rover and Relay robots at true size and at equal height](study/compare_robots.png)

## 2. How Relay transforms

The part-by-part mapping below was measured from the v17 robot and truck GLBs, which contain the same 62 named groups in both poses.

| Robot region | Truck role | Mechanism |
|---|---|---|
| Chest (grille, bumper corners, fog pads) | Grille and front bumper | A 50 mm swing link turns the chest 180° up and over to the nose |
| Inside the torso top | Hood | Slides 42 mm forward to meet the grille |
| Shoulders with front wheels | Front wheel arches | Fender spikes fold; arches turn 90°; runners slide down 30 mm and in 31 mm |
| Torso | Chassis under the hood and cab | Upper body turns 180° about the truck's long axis |
| Backpack | Cab | Mast extends 62 mm; cab opens 90°, turns 180° and seats 65 mm down |
| Arms | Side steps and fuel tanks | Blasters and fists retract; elbows straighten; forearms twist; arms slide 28 mm into torso pockets |
| Head | Hidden under the hood | Drops 44 mm through the collar |
| Waist and thighs | Chassis behind the cab | Thighs telescope 50 mm into the shins |
| Knees | 5th-wheel coupling | Knee plates turn 180° |
| Shins with two wheels each | Rear tandem deck | Stay almost still; legs straighten 12° at the hips |
| Feet and toes | Rear end | Toes retract 36 mm |

The design principles worth keeping:

1. Parts are authored in truck coordinates, so the truck is exact and the robot is the posed state.
2. The legs barely move, so the rear tandem is rigid and strong.
3. The cab is a separate backpack, so the robot's chest is free to be the truck's nose.
4. Every stroke is a single hinge or a single slide, so `relay.check` and `relay.fit` can verify each one.

## 3. Why the Rover robot looks better

These are measured at equal height (Rover ×1.6 against Relay).

- **Stronger V-taper.** The Rover's shoulder span is 269 against 238, but its torso is only 106 wide against 138. Its dogleg shoulder blades rise above head height.
- **A compact chest.** The Rover chest is a sculpted 4-vane radiator flanked by orange intakes. The Relay chest is a full-width truck grille, which reads as a truck front bolted onto a robot.
- **Slimmer side profile.** The Rover is 125 deep against 151, because it has no backpack.
- **Longer legs.** The Rover's hip sits at 59% of its height against Relay's 54%.
- **Layered armour.** The Rover uses sculpted layers: the white Y-frame shins, dogleg blades and swept hip fairings. Relay uses flat boxy panels.

## 4. Relay truck: what works and what doesn't

- **Keep:** the front half. The hood, grille, front arches, cab and stacks read clearly as a semi tractor.
- **Fix the middle section:** between the cab and the tandem it shows mechanism, including the waist block, lock bolts, hex nuts and black voids.
- **Fix the rear deck:** it is leg armour, so it is lumpy and the 5th wheel is buried among the knee plates.
- **Fix the rear end:** it is two separate boot blocks.

The new truck needs a continuous chassis line and a flat rear deck, with side boxes that cover the gap between the axles.

## 5. Feasibility proxy

I re-posed the Rover's existing parts rigidly into the Relay layout, at ×1.6 scale. The torso and upper arms were split by a plane to stand in for future separate parts. The Relay cab is used as a placeholder because the Rover has none. This is a layout check only: there is no collision checking, and the cut edges are rough.

![Relay truck, Rover laid down as-is, Rover target-layout proxy](study/truck_proxies.png)

| Measure (×1.6) | Rover laid down as-is | Target-layout proxy | Relay v17 | Target |
|---|---:|---:|---:|---:|
| Overall width | 269 | 231 | 159 | about 165 |
| Front wheels, outer width | 250 | 218 | 146 | about 160 |
| Rear tandem, outer width | 182 | 182 | 134 | about 165 |
| Length | 391 | 417 | 350 | 350–365 |
| Height to cab roof | 126, with no cab | 131 | 121 (172 with stacks) | about 125 |
| Wheel diameter | 53–55 | 53–55 | 49 | 54, all six equal |
| Front axle to the two rear axles | — | 234 / 290 | 160 / 217 | about 170 / 225 |

To regenerate the figures and these numbers, run `study/tools/sheet1.py`, then `sheet2.py`, then `sheet3.py` from inside `study/tools`, using the `requirements.txt` environment.

## 6. What the Rover already provides

- **Six wheels in truck positions.** Two are on the shoulders, for the front axle. Two are on each shin, for the rear tandem, spaced 56 apart at ×1.6, which is a realistic tandem gap.
- **The shoulder joint can double as the front axle.** The shoulder wheel centre sits within 8 mm (native) of the shoulder pivot axis, which is horizontal across the body, just as a truck axle is.
- **A waist swivel on the right axis.** It turns about the vertical axis, as Relay's 180° turn does. Only its range needs to grow, from ±30° to 180°.
- **A chest that already looks like a truck face.** It has a radiator grille, orange intakes with amber slits that can act as headlamps, and a white bar that can be the bumper.
- **Gauntlets that can be fuel tanks.** Laid along the body, they land between the front wheel and the tandem (section 5 figure). Their twin barrels read as tank or exhaust detail.
- **A torso the right width for the cab.** At ×1.6 the torso is 106 wide, exactly the width of the Relay cab.
- **Spare leg length.** The legs give more wheelbase than needed. A thigh telescope of about 40–50 mm, as Relay uses, brings the length to target.

## 7. Required changes to the robot

These are ordered from most to least visible in robot mode.

1. **Scale ×1.6** (robot about 377 tall, truck about 355 long). Relay's verified pin, slide and bore sizes and its 240 mm plates then carry over. At 235 the transformation joints would be too small for FDM.
2. **New backpack cab**, about 106 × 83 × 45 on a mast, like Relay's. It is hidden behind the tall shoulder blades from the front. The Rover's orange heat-exchanger panels become its outer skin, so the back still reads as the Rover. The side profile gains about 40 mm of depth.
3. **Split the chest from the torso.** The radiator, intakes and white bar move onto a swing link and become the nose. The torso gets a head cavity and a sliding hood panel.
4. **Split the upper arm at the shoulder crown.**
   - The crown, blades and wheel become a front fender pod. It needs slides to move forward beside the nose and about 40 mm inward to the front track.
   - The bicep, gauntlet and fist fold back along the chassis as a side box and step.
   - The dogleg blades get two fold hinges so they lie over the fender, like Relay's crests and tips.
5. **Wheels:** all axles level in truck mode, and one common diameter.
   - The shoulder wheels lose their 14° tilt.
   - The shin wheel tilt is set to match the leg splay, so the wheels come level when the legs straighten.
6. **Hips get an abduction hinge**, about 16°. It keeps the A-stance in robot mode and makes the legs parallel and touching in truck mode.
7. **Thighs telescope into the greaves**, about 40–50 mm with lock bolts. This is Relay's mechanism.
8. **Greaves about 8 mm narrower per side, with deeper wheel wells.** This brings the rear from 182 to about 165. The knee shield (Y-frame) flips 180° to show the 5th wheel.
9. **Boots split into heel and toe.** The toe retracts about 35 mm, and the heel forms the rear bumper with tail lamps and mud flaps.
10. **The head retracts into the torso** on a slide, about 45 mm.
11. **Joints:** the M3 screw pivots become Relay-style pins, slides and detents, with the optional steel hardware from Relay's BOM.

## 8. Draft transformation sequence (about 33 strokes)

This is adapted from Relay's 45 strokes. It is shorter because the Rover's wheels already sit on the arms and legs, and it already has a waist swivel.

| # | Phase | Stroke |
|---|---|---|
| 1 | Legs | Close both hips 16° until the shins touch |
| 2–3 | Waist | Turn the upper body 180° (two 90° halves) |
| 4–5 | Cab | Extend the cab mast; open the cab 90° |
| 6–8 | Arms | Retract the fists; straighten the elbows; twist the forearms so the barrels face out |
| 9–11 | Arms | Release the bicep from the shoulder pod; fold the arms back; slide them in as side boxes |
| 12 | Head | Lower the helmet into the torso |
| 13–16 | Nose | Swing the chest out, over and down; seat it as the grille (4 × 45°) |
| 17–18 | Hood | Slide the hood forward; raise the intake lamps into the fender line |
| 19–20 | Fenders | Fold the inner blade; fold the outer dogleg blade flat |
| 21–22 | Fenders | Slide the pods forward to the front axle; slide them in to the track |
| 23–25 | Cab | Close the cab; turn it 180°; seat it on the chassis |
| 26 | Rear | Retract the boot toes |
| 27 | Rear | Flip the knee shields to expose the 5th wheel |
| 28–30 | Rear | Unlock; telescope the thighs into the greaves; lock |
| 31–33 | Finish | Set the heel bumpers; level the axles; set the truck on its wheels |

Every stroke stays a single hinge or slide, so Relay's verification tools (`joints`, `check`, `fit`, `verify`) can be reused.

## 9. Target truck

- **Type:** a conventional long-nose tractor like Relay's, with 3 axles (6×4). Length about 355, width about 165, cab roof about 125, all six wheels Ø54.
- **Layout from front to rear:**
  - Rover radiator grille and white bumper
  - orange hood with intake headlamps
  - orange fender pods with folded blades
  - orange cab
  - side boxes made from the gauntlets
  - flat green rear deck with the 5th wheel
  - heel bumpers with tail lamps
- **Colours:** the Rover palette. Orange cab and front, forest-green rear deck, white and silver trim, amber lamps.

## 10. How it would be built

- A new `rover_transformer/` package in build123d 0.13.
- It ports the Rover's surfacing helpers (`skin`, `slab`, `stack`, `tyre`) from build123d 0.10.
- It reuses Relay's kit: the `STAGES` and `frames` kinematics, the joint and sweep checkers (`surface.cpp`), the exact-overlap and balance checks, `printkit`, and the insertion planner.

Milestones:

- **M0 block-out:** boxes and cylinders only, to prove proportions and every stroke clears.
- **M1** robot surfacing.
- **M2** truck surfacing.
- **M3** full verification.
- **M4** print kit: plates, bore gauges and bench trials.

Matplotlib handles quick checks during M0; Sculta or Crucible handle the review renders.

## 11. Open decisions

1. **Scale.** Decided: ×1.6, robot about 377 tall.
2. **Cab.** Tested in the M0 block-out ([blockout/README.md](blockout/README.md)):
   - The backpack cab gives the clean truck.
   - The chest cab gives the slimmest robot but a weaker truck, and its mechanisms travel further on fewer supports.
   - Recommended: the telescoping backpack cab (A+). To be confirmed before M1.
3. **Exhaust stacks.** Decided: kept, and removable. A+ plugs them onto the backpack corners in robot mode and behind the cab in truck mode.
4. **Truck style.** Decided: conventional long nose.
5. **Truck reference images.** Three references were supplied in chat; they are summarised in MECHANISMS.md section 8. They are not committed to the repository.
