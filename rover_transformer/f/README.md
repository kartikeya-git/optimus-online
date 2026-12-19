# Model F: reference truck → Rover Mk II

Model F starts clean from the toy truck reference sheet. The truck is modelled first, part by part, then transformed the way video 2 does it. After that, a few parts are restyled so the robot reads as Rover Mk II.

Open `Truck_to_Rover.html` in a browser for the interactive viewer. It has a slider over the 18 steps, paint and part-group modes, and tables showing where each part goes.

## Files

| file | what it is |
|---|---|
| `geom.py` | frame, palette and sculpting helpers (prisms, ribs, rods, the detailed wheel) |
| `model_f.py` | every part in truck pose, the 18 strokes, and the swept-pocket carve for the shoulders |
| `viewer_f.py` | builds `Truck_to_Rover.html` and runs the collision checks |
| `viewer_f_template.html` | WebGL2 viewer template |
| `f_text.py` | viewer words: part mapping, Rover touches, joints, notes |
| `shots.js` | stills from the viewer (Playwright) |
| `dbg.py` | part boxes and overlap boxes at any step |
| `renders/` | truck vs reference sheet, robot vs the front reference photos, robot views vs Rover Mk II, arms vs video 2, step sequence |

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

1. The nose halves (fender, front wheel, headlamp box, bumper half) slide out 28 mm and forward 6 mm, as the toy's do.
2. The arm bars slide 11 mm out of the cab sides.
3. The upper arms (the red steps under the doors) telescope 28 mm shut, like a suitcase handle: two rails on the elbow carriage slide up through the shoulder block and latch.
4. The rear tandem wheels pivot 180° to the middle of the legs.
5. The forearms (the blue panels behind the cab, carrying the stacks) swing down 90° off the cab corners.
6. The stacks telescope: the slim upper tubes slide 35 mm into the thick lower tubes.
7. The legs slide 3.4 mm apart on the hip rails and latch (suitcase-handle slider), so the robot has a gap between its legs.
8. The rear chassis splits into the legs (6° per hip).
9. The forearm front plates slide 6 mm out of the gauntlets and lock (suitcase-handle slider).
10. Turn the toy over: the underside is the robot front.
11. The toe flaps unfold from under the shins. The rear gold blocks are the heels.
12. The ankle plates slide 6.4 mm out of the shins over the empty toe pockets and click into a detent (suitcase-handle slider).
13. The grille swings out and over onto the chest on two links (180° and 90°).
14. The hood centre panel slides 45 mm into the cab.
15. The head pops 6 mm up out of the chest on a captive neck post.
16. Stand up. The cab is the backpack.
17. The shoulders close in 6 mm beside the head.
18. The shoulders drop 37 mm over the upper arms. The nose halves keep their truck orientation, as on the video 2 toy: bumper and tow hooks on top, wheel on the outer face, hood and its chevrons at the back, the red lower fascia (slots and sockets) at the front.

## Torso and legs (matched to the front reference photos)

- Grille: the link pivot on the chest moved 4 mm, so the robot grille sits 8 mm higher, right under the chin. The head pops up 6 mm (was 13), so it sits lower between the shoulders.
- Abdomen: grey ribbed plates with a light-grey centre spine show below the grille.
- Pelvis: a blue band with a raised crotch plate, chiselled hip recesses and silver hip caps. The gold bars are gone.
- Thighs: a slim silver thigh with chiselled rings and a piston, a blue hip-skirt panel with a gold stripe on the outer side, and a blue inner strip.
- Legs: they slide apart on hip rails, so there is a gap between them as on the reference.
- Knees: a sculpted blue kneecap stands proud of each shin.
- Shins: a faceted blue shin guard with a V ridge that flares toward the ankle, with the silver mesh pad set into it and three square vents cut through.
- Ankles: a blue plate stored inside each shin slides out over the toe pocket, so the ankle is solid instead of hollow; it has cut-in grooves, a round boss and recessed bolts.
- Feet: a raised toe cap over a lowered instep, a wide outer instep block (it stows in a wider slot under the truck's rear), and an angled ankle guard on the outer corner.

## Arms and shoulders (matched to video 2, frames 33–75 s)

- Shoulders: the whole nose half, upright, wheel outboard, bumper end on top with the tow hooks at the outer corner. The red lower fascia under each headlamp (new; in truck mode it is the red panel between the grille and the wheel, as in the photos) is the shoulder's front face, with three dark slots and two sockets.
- Upper arm: hidden inside the hollow nose half except a short red bicep and the grey elbow clevis.
- Forearm: wide blue gauntlet with a light plate and yellow disc on its sliding front plate, an amber light, a grey fist with a through-hole for a weapon, and an outer guard that reaches up past the elbow.
- Stacks: on a blue bracket and backing plate down the outer side of each gauntlet, caps at the fist. In truck mode the bracket and plate are the blue panel the stacks stand on.

## Truck details (matched to the reference photos)

`renders/truck_before_after.jpg` shows each view three ways: the reference photo, before this pass, and after.

- Nose:
  - round bumper tubes with grooves, angular end blocks and chunky C tow hooks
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
  - two-part stacks (thick lower tube, slim upper tube) with chiselled mesh heat shields and a chrome clamp, on a blue panel
  - lugged tyre shoulders, rim lips and lug nuts

## Rover Mk II touches

- Feet: blue, with chiselled grooves, a grey centre plate and bolts (front reference).
- Helmet: blue, with tall raked antennae, a silver faceplate, yellow eyes, a gold crest stripe and blue ear discs (front reference).
- Chest: red round the grille; a silver housing with two stacked gold lamps each side and three black stripes below (front reference).
- Gauntlets: red cuff band with an amber light.
- Thighs and hips: grey rounded thigh columns, a blue hip skirt with gold stripes, grey knee cylinders.
- Legs: blue knee armour, a chiselled silver mesh pad and a blue vent block with three square holes on each shin (front reference).
- Abdomen: grey plates with grooves and bolts.

Red/blue only.

## Checks (from `viewer_f.py`)

- Swept collision check, 8 samples per stroke, 2 mm³ tolerance: clear.
- Truck mode contacts: none.
- Robot mode contacts: none.
- Truck: 365 L × 168 W × 132 H mm (132 mm to the stack tops).
- Robot: 212 W × 159 D × 335 H mm.

The joint recipes (dovetail sliders, suitcase-handle telescopes with latches, knuckles, universals, captive neck slider, wheel axles) are listed in the viewer. They are design only: nothing has been printed or tested yet.

The viewer shades chrome and silver as reflective metal, and gives the red, blue and gold paint a glossy clear coat.
