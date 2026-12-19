# Model F: reference truck → Rover Mk II

Model F starts clean from the toy truck reference sheet. The truck is modelled first, part by part, then transformed the way video 2 does it. After that, a few parts are restyled so the robot reads as Rover Mk II.

Open `Truck_to_Rover.html` in a browser for the interactive viewer. It has a slider over the 16 steps, paint and part-group modes, and tables showing where each part goes.

## Files

| file | what it is |
|---|---|
| `geom.py` | frame, palette and sculpting helpers (prisms, ribs, rods, the detailed wheel) |
| `model_f.py` | every part in truck pose, the 16 strokes, and the swept-pocket carve for the shoulders |
| `viewer_f.py` | builds `Truck_to_Rover.html` and runs the collision checks |
| `viewer_f_template.html` | WebGL2 viewer template |
| `f_text.py` | viewer words: part mapping, Rover touches, joints, notes |
| `shots.js` | stills from the viewer (Playwright) |
| `dbg.py` | part boxes and overlap boxes at any step |
| `renders/` | truck vs reference sheet, robot views vs Rover Mk II, step sequence |

To rebuild:

```bash
python viewer_f.py
```

To render stills:

```bash
NODE_PATH=$(npm root -g) node shots.js Truck_to_Rover.html out t3q:T:29:14 r3q:R:30:8
```

## Frame

All parts are authored in truck pose, in mm:

- X is lateral, with +X = side A.
- Y = 0 at the front bumper and increases toward the rear.
- Z = 0 on the ground.

In truck mode the robot lies face down: robot up is −Y and robot front is −Z.

## Transformation (video 2)

1. The nose halves (fender, front wheel, headlamp box, bumper half) slide out 28 mm.
2. The nose halves flip up 90° to become the shoulders.
3. The upper arms (the red steps under the doors) slide 31 mm out of the cab sides into the shoulders, and the shoulders close in 12 mm.
4. The rear tandem wheels pivot 180° to the middle of the legs.
5. The elbows straighten.
6. The arms swing out 6°.
7. The rear chassis splits into the legs (6° per hip).
8. The forearm front plates telescope 9 mm out of the gauntlets and lock (new, suitcase-handle slider).
9. The clear stacks slide 30 mm down the gauntlets.
10. Turn the toy over: the underside is the robot front.
11. The toe flaps unfold from under the shins. The rear gold blocks are the heels.
12. The grille swings out and over onto the chest on two links (180° and 90°).
13. The hood centre panel slides 45 mm into the cab.
14. The shoulder wings (red plates lying on the fender tops) flip up 80° into Rover Mk II shoulder wings.
15. The head pops 13 mm up out of the chest on a captive neck post.
16. Stand up. The cab is the backpack.

## Truck details (matched to the reference photos)

`renders/truck_before_after.jpg` shows each view three ways: the reference photo, before this pass, and after.

- Nose:
  - round bumper tubes with angular end blocks and sideways tow stubs
  - a deep chrome grille frame with two knobs over five rounded bars
  - a push-bar centre with tow hooks
  - fenders with a rounded shoulder (true arc) and chrome headlamp brows
  - a silver chevron where the hood meets the grille
- Rear:
  - finned gold radiators standing 8 mm proud
  - tail-lamp bars
  - a round tow port and tow box between the leg halves
  - a cab back made of rows of sculpted red panels
  - a cab body and roof cap with rounded edges, and leg halves with a rounded outer top edge
- Sides:
  - a chrome grid box behind the red step
  - raked door windows with silver badges, door outlines and roof drip rails
  - a windshield frame with a centre post, A-pillars, header and wiper cowl
  - a panel seam along each hood/fender crease
  - recessed panels and a groove on the deck sides, hood-side louvres
  - a raised centre spine down the deck that hides the seam between the leg halves
- Stacks and wheels:
  - stack heat shields with a lattice brace
  - lugged tyre shoulders, rim lips and lug nuts

## Rover Mk II touches

- Shoulder wings: hinged red plates with silver chevrons that lie flat as fender panels in truck mode and flip up into swept wings.
- Toes: light-grey stripes either side of the amber bar.
- Helmet: blue, with tall raked antennae, a silver faceplate, a cyan visor and amber ear lamps.
- Chest: angular red flank plates around the grille, with a light-grey collar edge, amber strips and vents.
- Gauntlets: big blue forearm blocks with a telescoping red armour plate and yellow disc, as on the toy.
- Thighs and hips: grey rounded thigh columns, a blue hip skirt with gold stripes, grey knee cylinders.
- Legs: light-grey thigh plates and chevron-V shin armour with amber stripes.
- Abdomen: blue and grey plates.

Red/blue only.

## Checks (from `viewer_f.py`)

- Swept collision check, 8 samples per stroke, 2 mm³ tolerance: clear.
- Truck mode contacts: none.
- Robot mode contacts: none.
- Truck: 365 L × 164 W × 132 H mm (137 mm to the stack tops).
- Robot: 245 W × 159 D × 331 H mm.

The joint recipes (dovetail sliders, knuckles, universals, captive neck slider, wheel axles) are listed in the viewer. They are design only: nothing has been printed or tested yet.

The viewer shades chrome and silver as reflective metal, and gives the red, blue and gold paint a glossy clear coat.
