# Model F: reference truck → Rover Mk II

Model F starts clean from the toy truck reference sheet. The truck is modelled first, part by part, then transformed the way video 2 does it. After that, the robot's parts are being swapped one by one for the real Rover Mk II kit parts. The waist (pelvis), legs, shin wheels, helmet, fists and shoulder (front) wheels are done. Still to swap: upper arms, gauntlets and the cab (chest).

Open `Truck_to_Rover.html` in a browser for the interactive viewer. It has a slider over the 16 steps, paint and part-group modes, and tables showing where each part goes.

## Files

| file | what it is |
|---|---|
| `geom.py` | frame, palette and sculpting helpers (prisms, ribs, rods, the detailed wheel) |
| `model_f.py` | every part in truck pose, the 16 strokes, and the swept-pocket carve for the shoulders |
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

1. The nose halves (fender, front wheel, headlamp box, bumper half) slide out 28 mm and forward 6 mm, as the toy's do. Each is held by a shoulder pin (Ø6.4, fixed to the nose half) that runs through a slot in the chest and cab.
2. The arm bars slide 11 mm out of the cab sides.
3. The upper arms (the red steps under the doors) telescope 28 mm shut, like a suitcase handle: two rails on the elbow carriage slide up through the shoulder block and latch.
4. The shin wheels flip up 180° on their swing arms (as in video 2). Each arm's hinge is set 4.25° off square, so the one flip lifts the wheel 50–55 mm off the road to beside the shin and also turns its axle from square (truck) to the Rover's 8.5° lean (robot). The arm is a plate between tyre and greave, pinned to the greave by a stud with a mushroom head, so the wheel is attached all the way round.
5. The shin wheels slide in along their arm axles into the wells and latch.
6. The forearms (the blue panels behind the cab, carrying the stacks) swing down 90° off the cab corners.
7. The stacks telescope: the slim upper tubes slide 35 mm into the thick lower tubes.
8. The forearm front plates slide 6 mm out of the gauntlets and lock (suitcase-handle slider).
9. Turn the toy over: the underside is the robot front.
10. The legs slide 7 mm apart on their hip axles, out of the skirt housing, and click into a detent. In truck mode they sit pushed together inside the pelvis (the M skirt) so the two legs meet and the deck is closed down the middle.
11. The grille swings out and over onto the chest on two links (180° and 90°).
12. The hood centre panel slides 45 mm into the cab.
13. The head pops 6 mm up out of the chest on a captive neck post.
14. Stand up. The cab is the backpack.
15. The shoulders close in 6 mm beside the head.
16. The shoulders drop 37 mm over the upper arms, the pins sliding down their slots. The nose halves keep their truck orientation, as on the video 2 toy: bumper and tow hooks on top, wheel on the outer face, hood and its chevrons at the back, the red lower fascia (slots and sockets) at the front.

Steps 4–5 and 10 are new with the Rover legs. The boots are rigid on the greaves: the old four-step foot fold is gone (once the wheels sit 3.5 mm further out, the boots clear everything in truck mode), as are the rear tandem pivot, toe flaps and ankle plates.

## Legs join on the waist

- Each leg rides on its **hip axle**, on the kit's own hip axis (truck Y 208, Z 66, along X). The axle (Ø4.4, grey) is fixed in the pelvis centre block and runs through the thigh's hip bore (opened to Ø5.6) to a mushroom head outboard of the thigh. The thigh slides 7 mm inward on it in truck mode and rotates on it as the robot's hip. The head is the outward stop at the kit pose.
- The pelvis is the **housing**: a pocket is cut in it from the exact swept shape of the thigh, its armour and the hip skirt over that 7 mm slide (`carve_exact`). The kit's painted surface is patched to show the pocket.
- In truck mode the shins meet with a 0.6 mm gap, the thigh-top and calf decks meet on the centreline with a 1 mm gap, and the hip skirt rides with the leg. The truck is 168 mm wide (was 177).

## Nothing floats

Every moving part is modelled with the link that holds it, not just a parent in the kinematic tree: wheel swing arms and studs, shoulder pins, grille links, telescope rails, forearm carriages. `attach.py` checks it: at 7 samples through each of the 16 steps, each part must lie within 1.5 mm of some part outside its own subtree (or be held by a child that does). Result: attached throughout. The collision sweep alone cannot catch a floating part, which is why this check exists.

## Side view: no gaps (legs filled like the reference)

Three sculpted parts, all cut to hug the kit meshes and carved from the swept paths of what moves past them:
- **Hip skirt** (`hskirt_`, on the torso): blue deck side under the thigh armour from the stack block back to the first wheel, down to the bumper line, with a recessed panel and gold ///. Robot mode: a hip guard in front of the upper thigh. Notched where the forearm and swing arm 1 pass.
- **Calf cover** (`ccov_`, on the greave): covers the dark greave face above the wheel arms. The wheel and arm sweeps are carved out of it, so the wheels sit in arches.
- **Tail pieces** (`tail_`, on each boot): gold radiator and red tail lamps on the flat boot heel.

## Helmet: Rover Mk II part, swapped in exactly

- Head = kit `02_Helmet` at the leg scale (1.15), kit colours, on our captive neck post and stop collar. Its neck pivot sits where the old sculpted helmet's base was, so it hides in the chest in truck mode and pops up 6 mm in step 13 as before. No collisions, no truck change.

## Fists: Rover Mk II parts, swapped in exactly

- Fists = kit `06_Fist_A/B` at the leg scale, kit colours, on our wrist rings. They are set in the kit's own robot orientation (the forearm is authored in that frame) with the fist top on the wrist, then folded with the forearm. In truck mode they are the knuckle blocks at the top of each forearm beside the stacks, where the old grey fists were.

## Shoulder wheels: Rover Mk II parts, swapped in exactly

- Front wheels = kit `10_ShoulderWheel_A/B`, kit colours, scaled uniformly to the truck's front-wheel radius (29 mm; ×1.75) and set on our axle, outer face out. The truck keeps its size and now has matching kit wheels front and rear; in robot mode they are the Rover's shoulder wheels on the outer face of each shoulder.
- Cuts made by the arm sweep through the nose halves now also show on the kit surfaces (`patch_display`).

## Waist and legs: Rover Mk II parts, swapped in exactly

- Waist = kit `03_Pelvis`, on the torso at the leg scale, grown into a housing for the hips (the video's M-shaped skirt): the outer wings are 28% wider beyond |x| = 14 kit mm (the centre block stays put so it clears the thighs), 25% deeper front to back, and 12% taller, hung down from its top edge. It replaces the old blue pelvis band, and in truck mode it fills the deck between the cab and the legs. Limits: any taller and the wing tips hit the greave tops; any wider (above 30%) and the truck-mode forearms hit it.

- Thigh = kit `07_Thigh`, shin = `08_Greave`, foot = `09_Boot`, shin wheels = `11_UpperWheel` and `12_LowerWheel`, sides A and B. These are the kit's own meshes (`rover_parts.py`), not re-modelled: the watertight print STL, moved back into the assembled pose, is the collision solid, and the kit's painted GLB surfaces are what the viewer draws.
- Scale: uniform 1.15 (hip to sole 160 mm), to fit the current torso. The kit hip axle sits at truck Y 208.
- Shin wheels: scaled a further 1.22 on their own centres (radius 19.7 → 24 mm; the front wheels are 29), moved 10.4 mm out along their axles (a swing-arm plate sits between tyre and greave), and spread apart along the shin (upper 6.9 mm up, lower 2.3 mm down) so the bigger tyres clear the greave and each other.
- Colours: the kit palette is mapped orange → red, green → blue, dark green → navy; whites, greys, gold and black are kept.
- Robot mode is the kit's assembled pose exactly (apart from the wheel size and spread above): wheels at 8.5° camber, boots rigid on the greaves.
- Truck mode: the robot lies face down, so the greave backs are the rear deck. The four shin wheels stand on the road with their axles square. The boots stay as they are, soles on the rear face, and the boot heels are the truck's rear end.
- Added volume (new parts, blue, rigid on the kit parts, cut to hug them with a 0.5 mm print gap), after the video 2 toy:
  - Thigh armour on each thigh: a broad outer thigh plate in robot mode. In truck mode it is the deck side beside the pelvis, with a recessed gold /// panel, square deck pockets, grooves and bolts, plus a deck strip over the thigh top. Its outer face stops at X 54, so the forearm swinging down and the flipping wheel both clear it.
  - Calf plate on each greave: calf armour in robot mode, and in truck mode the deck over the calves, with six square pockets, a rib, bolts and a gold tail strip.
- Removed with the old legs: the hip rails and leg split, the toe flaps and ankle plates, and the truck-rear details that were built on them (gold radiators, tail-lamp bars, tow box, deck centre spine, deck side panels).
- Still to adjust:
  - The dark grey greave face still shows in a thin band (Z 48–56 mm) between the calf cover and the tyres, where the wheel arms sweep.
  - The leg section sits well below the cab roof.
  - The rear face is the boot heels, each with a gold radiator grille and two red tail lamps (in robot mode: a heel plate).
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
- Helmet: the kit helmet (see above).
- Chest: red round the grille; a silver housing with two stacked gold lamps each side and three black stripes below (front reference).
- Gauntlets: red cuff band with an amber light.
- Abdomen: grey plates with grooves and bolts.

Red/blue only.

## Checks (from `viewer_f.py`)

- Swept collision check, 8 samples per stroke, 2 mm³ tolerance: clear.
- Truck mode contacts: none.
- Robot mode contacts: none.
- Truck: 370 L × 168 W × 131 H mm (131 mm to the stack tops). The rear wheels still sit outside the swing arms, so the rear is a little wider than the cab.
- Robot: 212 W × 133 D × 339 H mm.

The joint recipes (dovetail sliders, swing-arm studs and shoulder pins, suitcase-handle telescopes with latches, knuckles, universals, captive neck slider, wheel axles and rails) are listed in the viewer. They are design only: nothing has been printed or tested yet.

The viewer shades chrome and silver as reflective metal, and gives the red, blue and gold paint a glossy clear coat.
