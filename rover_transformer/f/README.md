# Model F: reference truck → Rover Mk II

Model F starts clean from the toy truck reference sheet. The truck is modelled first, part by part, then transformed the way video 2 does it. After that, the robot's parts are being swapped one by one for the real Rover Mk II kit parts. The waist (pelvis), legs and shin wheels are done.

Open `Truck_to_Rover.html` in a browser for the interactive viewer. It has a slider over the 19 steps, paint and part-group modes, and tables showing where each part goes.

## Files

| file | what it is |
|---|---|
| `geom.py` | frame, palette and sculpting helpers (prisms, ribs, rods, the detailed wheel) |
| `model_f.py` | every part in truck pose, the 19 strokes, and the swept-pocket carve for the shoulders |
| `rover_parts.py` | loads Rover Mk II kit parts exactly (print STL as the solid, painted GLB surfaces for display) and maps the kit colours to red/blue |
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
4. The shin wheels flip up 180° on swing arms (as in video 2). Each arm's hinge is set 4.25° off square, so the one flip lifts the wheel 50–55 mm off the road to beside the shin and also turns its axle from square (truck) to the Rover's 8.5° lean (robot).
5. The shin wheels slide in along their leaning axles into the wells and latch.
6. The forearms (the blue panels behind the cab, carrying the stacks) swing down 90° off the cab corners.
7. The stacks telescope: the slim upper tubes slide 35 mm into the thick lower tubes.
8. The forearm front plates slide 6 mm out of the gauntlets and lock (suitcase-handle slider).
9. Turn the toy over: the underside is the robot front.
10. The feet swing out from under the shins: the ankles unfold 90° about the Rover's own ankle axle.
11. The feet slide 16 mm out on their ankle tracks, in line with the shins.
12. The feet slide 28 mm back, under the ankles.
13. The ankles retract 10 mm up into the greaves (suitcase-handle slider) and latch. The boot can only leave its seat straight down the shin, which is why the fold needs steps 11–13.
14. The grille swings out and over onto the chest on two links (180° and 90°).
15. The hood centre panel slides 45 mm into the cab.
16. The head pops 6 mm up out of the chest on a captive neck post.
17. Stand up. The cab is the backpack.
18. The shoulders close in 6 mm beside the head.
19. The shoulders drop 37 mm over the upper arms. The nose halves keep their truck orientation, as on the video 2 toy: bumper and tow hooks on top, wheel on the outer face, hood and its chevrons at the back, the red lower fascia (slots and sockets) at the front.

Steps 4–5 and 10–13 are new with the Rover legs. The old steps for the rear tandem wheel pivot, the hip-rail slide, the leg split, the toe flaps and the ankle plates are gone.

## Waist and legs: Rover Mk II parts, swapped in exactly

- Waist = kit `03_Pelvis`, on the torso at the leg scale, grown into a housing for the hips (the video's M-shaped skirt): the outer wings are 28% wider beyond |x| = 14 kit mm (the centre block stays put so it clears the thighs), 25% deeper front to back, and 12% taller, hung down from its top edge. It replaces the old blue pelvis band, and in truck mode it fills the deck between the cab and the legs. Limits: any taller and the wing tips hit the greave tops; any wider (above 30%) and the truck-mode forearms hit it.

- Thigh = kit `07_Thigh`, shin = `08_Greave`, foot = `09_Boot`, shin wheels = `11_UpperWheel` and `12_LowerWheel`, sides A and B. These are the kit's own meshes (`rover_parts.py`), not re-modelled: the watertight print STL, moved back into the assembled pose, is the collision solid, and the kit's painted GLB surfaces are what the viewer draws.
- Scale: uniform 1.15 (hip to sole 160 mm), to fit the current torso. The kit hip axle sits at truck Y 208.
- Shin wheels: scaled a further 1.22 on their own centres (radius 19.7 → 24 mm; the front wheels are 29), moved 6.9 mm out along their axles, and spread apart along the shin (upper 6.9 mm up, lower 2.3 mm down) so the bigger tyres clear the greave and each other.
- Colours: the kit palette is mapped orange → red, green → blue, dark green → navy; whites, greys, gold and black are kept.
- Robot mode is the kit's assembled pose exactly (apart from the wheel size and spread above): wheels at 8.5° camber, boots on the kit ankle axle.
- Truck mode: the robot lies face down, so the greave backs are the rear deck. The four shin wheels stand on the road with their axles square. The boots are folded 90° under the greaves, sole 11.6 mm off the ground, and the boot heels are the truck's rear end.
- Added volume (new parts, blue, rigid on the kit parts, cut to hug them with a 0.5 mm print gap), after the video 2 toy:
  - Thigh armour on each thigh: a broad outer thigh plate in robot mode. In truck mode it is the deck side beside the pelvis, with a recessed gold /// panel, square deck pockets, grooves and bolts, plus a deck strip over the thigh top. Its outer face stops at X 54, so the forearm swinging down and the flipping wheel both clear it.
  - Calf plate on each greave: calf armour in robot mode, and in truck mode the deck over the calves, with six square pockets, a rib, bolts and a gold tail strip.
- Removed with the old legs: the hip rails and leg split, the toe flaps and ankle plates, and the truck-rear details that were built on them (gold radiators, tail-lamp bars, tow box, deck centre spine, deck side panels).
- Still to adjust:
  - The dark grey outer face of each greave still shows between the deck and the wheels in truck mode. A cover there would block the robot-mode wheel wells.
  - The leg section sits well below the cab roof.
  - The rear face is the greave ends and boot heels, with no lamps.
  - The gap between the legs is open from above in truck mode.

## Torso (matched to the front reference photos)

- Grille: the link pivot on the chest moved 4 mm, so the robot grille sits 8 mm higher, right under the chin. The head pops up 6 mm (was 13), so it sits lower between the shoulders.
- Abdomen: grey ribbed plates with a light-grey centre spine show below the grille.
- Pelvis: a blue band with a raised crotch plate, chiselled hip recesses and silver hip caps. The gold bars are gone.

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
  - a cab back made of rows of sculpted red panels
  - a cab body and roof cap with rounded edges
  - the gold radiators, tail-lamp bars and tow box were on the old legs and are gone for now (see Legs above)
- Sides:
  - a chrome grid box behind the red step
  - raked door windows with silver badges, door outlines and roof drip rails
  - a windshield frame with a centre post, A-pillars, header and wiper cowl
  - a panel seam along each hood/fender crease
  - hood-side louvres
- Stacks and wheels:
  - two-part stacks (thick lower tube, slim upper tube) with chiselled mesh heat shields and a chrome clamp, on a blue panel
  - lugged tyre shoulders, rim lips and lug nuts

## Rover Mk II touches

- Legs and shin wheels: the kit parts themselves (see Legs above).
- Helmet: blue, with tall raked antennae, a silver faceplate, yellow eyes, a gold crest stripe and blue ear discs (front reference).
- Chest: red round the grille; a silver housing with two stacked gold lamps each side and three black stripes below (front reference).
- Gauntlets: red cuff band with an amber light.
- Abdomen: grey plates with grooves and bolts.

Red/blue only.

## Checks (from `viewer_f.py`)

- Swept collision check, 8 samples per stroke, 2 mm³ tolerance: clear.
- Truck mode contacts: none.
- Robot mode contacts: none.
- Truck: 383 L × 170 W × 132 H mm (132 mm to the stack tops). It is 16 mm longer than before, because the boot heels stick out past the greaves.
- Robot: 212 W × 133 D × 335 H mm.

The joint recipes (dovetail sliders, the ankle L-track, suitcase-handle telescopes with latches, knuckles, universals, captive neck slider, wheel axles and rails) are listed in the viewer. They are design only: nothing has been printed or tested yet.

The viewer shades chrome and silver as reflective metal, and gives the red, blue and gold paint a glossy clear coat.
