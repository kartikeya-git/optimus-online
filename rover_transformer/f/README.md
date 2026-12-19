# Model F: reference truck → Rover Mk II

Model F starts clean from the toy truck reference sheet. The truck is modelled first, part by part, then transformed the way video 2 does it. After that, the robot's parts are being swapped one by one for the real Rover Mk II kit parts. The legs and shin wheels are done.

Open `Truck_to_Rover.html` in a browser for the interactive viewer. It has a slider over the 21 steps, paint and part-group modes, and tables showing where each part goes.

## Files

| file | what it is |
|---|---|
| `geom.py` | frame, palette and sculpting helpers (prisms, ribs, rods, the detailed wheel) |
| `model_f.py` | every part in truck pose, the 21 strokes, and the swept-pocket carve for the shoulders |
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
4. The shin wheels slide out along their axles (upper 4 mm, lower 14 mm; the lower one has to clear the boot).
5. The shin wheels ride up their rails beside the shins (54 and 59 mm), off the road and level with their wells.
6. The shin wheels tilt 8.5° to the Rover's camber.
7. The shin wheels slide in along their tilted axles into the wells and latch.
8. The forearms (the blue panels behind the cab, carrying the stacks) swing down 90° off the cab corners.
9. The stacks telescope: the slim upper tubes slide 35 mm into the thick lower tubes.
10. The forearm front plates slide 6 mm out of the gauntlets and lock (suitcase-handle slider).
11. Turn the toy over: the underside is the robot front.
12. The feet swing out from under the shins: the ankles unfold 90° about the Rover's own ankle axle.
13. The feet slide 16 mm out on their ankle tracks, in line with the shins.
14. The feet slide 28 mm back, under the ankles.
15. The ankles retract 10 mm up into the greaves (suitcase-handle slider) and latch. The boot can only leave its seat straight down the shin, which is why the fold needs steps 13–15.
16. The grille swings out and over onto the chest on two links (180° and 90°).
17. The hood centre panel slides 45 mm into the cab.
18. The head pops 6 mm up out of the chest on a captive neck post.
19. Stand up. The cab is the backpack.
20. The shoulders close in 6 mm beside the head.
21. The shoulders drop 37 mm over the upper arms. The nose halves keep their truck orientation, as on the video 2 toy: bumper and tow hooks on top, wheel on the outer face, hood and its chevrons at the back, the red lower fascia (slots and sockets) at the front.

Steps 4–7 and 12–15 are new with the Rover legs. The old steps for the rear tandem wheel pivot, the hip-rail slide, the leg split, the toe flaps and the ankle plates are gone.

## Legs: Rover Mk II parts, swapped in exactly

- Thigh = kit `07_Thigh`, shin = `08_Greave`, foot = `09_Boot`, shin wheels = `11_UpperWheel` and `12_LowerWheel`, sides A and B. These are the kit's own meshes (`rover_parts.py`), not re-modelled: the watertight print STL, moved back into the assembled pose, is the collision solid, and the kit's painted GLB surfaces are what the viewer draws.
- Scale: uniform 1.15 (hip to sole 160 mm), to fit the current torso. The kit hip axle sits at truck Y 208.
- Colours: the kit palette is mapped orange → red, green → blue, dark green → navy; whites, greys, gold and black are kept.
- Robot mode is the kit's assembled pose exactly: wheels in their wells at 8.5° camber, boots on the kit ankle axle.
- Truck mode: the robot lies face down, so the greave backs are the rear deck. The four shin wheels stand on the road with their axles square. The boots are folded 90° under the greaves, sole 11.6 mm off the ground, and the boot heels are the truck's rear end.
- Removed with the old legs: the hip rails and leg split, the toe flaps and ankle plates, and the truck-rear details that were built on them (gold radiators, tail-lamp bars, tow box, deck centre spine, deck side panels).
- Still to adjust:
  - The Rover thigh is slimmer than the old one, so the deck is open between the cab and the shins, and the hip discs show.
  - The rear wheels (r 19.7 mm) are smaller than the front ones (r 29 mm).
  - The leg section sits well below the cab roof.
  - The rear face is the greave ends and boot heels, with no lamps.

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
- Truck: 383 L × 168 W × 132 H mm (132 mm to the stack tops). It is 16 mm longer than before, because the boot heels stick out past the greaves.
- Robot: 212 W × 133 D × 335 H mm.

The joint recipes (dovetail sliders, the ankle L-track, suitcase-handle telescopes with latches, knuckles, universals, captive neck slider, wheel axles and rails) are listed in the viewer. They are design only: nothing has been printed or tested yet.

The viewer shades chrome and silver as reflective metal, and gives the red, blue and gold paint a glossy clear coat.
