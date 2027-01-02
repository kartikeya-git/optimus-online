# Rover Mk II build and transformation guide

This is the living reference for model H, the print-in-place Rover Mk II truck that transforms into the robot. Update it every time a joint, part or step changes; section 11 is the change log.

**The target is the two new sheets of 2026-12-25**, one for the truck and one for the robot (the top rows of `renders/truck_front.jpg` and `renders/robot_step18.jpg`). They replace all older sheets. The model is brought to them in stages. Done: the truck's front with the chest, abs, shoulders and exhausts (stage 1); the truck's rear body, the legs, the skirt and the feet (stage 2); the leg sides, the arms and the head (stage 3). Section 1.4 lists what still differs.

**Contents**
1. Overview and status
2. What you need (parts list)
3. Printing
4. After printing: freeing the joints, fitting the magnets
5. Transformation: truck → robot
6. Transformation: robot → truck
7. Joint catalogue (type, clearance, click, strength, range)
8. Posing: ranges, presets, limits
9. Moving parts (hierarchy)
10. Checks: how and what was verified
11. Change log and tracking

Files: `model_h.py` (geometry and joints), `pose_check_h.py` (all checks, writes `renders/pose_report.txt`), `viewer_h.py` (builds `Truck_to_Rover.html`), `shots_h.js` (still renders), `lock_diagram_h.py` (lock cross-sections), `waist_check_h.py` (load, stress and balance estimates, writes `renders/waist_report.txt`), `README.md` (design notes).

---

## Model I (current model)

Model I has new legs, hips, skirt, shoulders, arms, chest, back, head and neck on the frame of model H. The sections after this one describe model H; where the two differ, this section holds.

![Model I](renders/model_i_chest.jpg)

### THE RULE for every change from here on

1. **What does not have to move is printed as one piece with its neighbour.**
2. **Every hinge, slide and turntable is printed in place, together with the parts it joins.** That gives better joints and needs no assembly.
3. **As few printed pieces as possible.** Only what cannot be printed in place is put together, and then with a snap: no glue, no tools.
4. Screws, magnets and Lego or Technic style snap locks are allowed, for assembly and for the transformation, where they make a joint better.
5. **Every part that moves in the transformation clicks at its rest positions.**

### Files

`model_i.py` puts it together (`build()`). Shapes: `legs_i.py`, `hips_i.py`, `arms_i.py`, `chest_i.py`, `head_i.py` (head, neck, folding light bar, turntable), `stops_i.py` (hinge pins, end stops, waist lock, magnets), `merge_i.py` (what is fused), `front_i.py` (the truck's front), `hands_i.py` (hands and gauntlets), `exhaust_i.py` (the four exhausts, the back plate), `skirt_i.py` (the skirt's plates), `body_i.py` (the panels that close the truck), `smooth_i.py` (bonnet, door and forearm in one surface each), `arms2_i.py` (slim arms), `torso2_i.py` (the V of chest, waist and back, the windows' shape), `legs2_i.py` (mechanical thighs and shins), `arms3_i.py` (the forearm slides on a rail at the elbow), `hips2_i.py` (hips, skirt, belt, flanks beside the grille), `trim2_i.py` (shoulder lip, shoulder link, elbow, back, leftovers), `mech_i.py` (armour behind the shoulders, fins, hubs, pistons), `core_i.py` (the core and its place under the truck), `truck_i.py` (the truck's filled corners and plain colours), `free_i.py` (a tool: where a part has room through the whole fold; it trims new plates so that they never meet anything), `shoulders_i.py` (shoulders, the hood's sides, all four exhausts), `doors_i.py` (windshield doors, chest cover, the removable core), `heels_i.py` (soles and heels), `cube_i.py` (the shoulder as a compact block, the bare upper arm), `compact_i.py` (the shorter cab), `snap_i.py` (the clicks), `paint_i.py` (the colours), `print_i.py` (the two prints). Tests: `check_i.py`, `fine_i.py` (collisions in fine steps), `hold_i.py`, `clicks_i.py`, `balance_i.py`, `strength_i.py`, `walls_i.py`; results in `renders/model_i_tests.txt`.

### What you need

| Item | Qty | Spec | Where |
|---|---|---|---|
| Filament | about 470 g for each half if solid, plus supports; the core about 1.5 g | PLA or PLA+ | `print/front_half.3mf`, `print/rear_half.3mf`, `print/core.3mf` (optional) |
| Disc magnets | 4 | 6 mm x 2 mm | inner faces of the legs, 2 a leg: one high on the shin, one on the foot |

### Printing: two pieces

![The two prints](renders/model_i_print.jpg)

| Print | What it is | Moving parts | On the bed | How it lies |
|---|---|---|---|---|
| `front_half.3mf` | torso, arms, head | 46 | 203 x 106 mm, 138 mm high | on its back, arms pulled out, headlight blocks swung back (as after step 6), the exhausts standing in their tanks |
| `rear_half.3mf` | waist and legs | 48 | 128 x 69 mm, 203 mm high | standing on its feet (as after step 15) |
| `core.3mf` | the core for the chest | 1 | 34 x 12 mm, 6 mm high | on its back; a little support under the handles |

- Each file is one object with a part for each colour (orange, green, silver, white, black, red). Do not split it into separate objects and do not let the slicer drop it to the bed again: the gaps between the parts are the joints.
- 0.4 mm nozzle, 0.12 to 0.16 mm layers, 3 walls, no elephant foot. Gaps are 0.3 mm in most joints and 0.13 mm round the click bumps; the tightest spots are 0.04 mm (between hood and grille) and 0.05 mm (between the chest plates and the windshield frame), both short. Both prints were counted: 46 and 48 separate bodies, one for each moving part.
- Tree supports, **blocked inside the joints**. Most of the support stands under the arms and the hood of the front half and under the skirt of the rear half. Soluble support is best for the head, which lies inside the closed cab.
- Section 3 has the reasons behind the settings.

### After printing

1. Take the supports out, then free the joints one after the other, a little at a time, from the body outwards. A click bump is 0.13 to 0.15 mm high (the back skirt's flap clicks only lightly); the first few turns are stiff.
2. Press the magnets in: **north out on one leg, south out on the other**, so the legs pull together in the truck.
3. **Put the halves together:** bring the rear half to step 15 and the front half to step 7 (the exhausts come off at steps 3 and 38). Hold the torso over the waist, its round foot over the bore, and push straight down until the finger in the bore's back wall clicks over the foot's flange. It needs no tool. To take it apart, press the finger back with a thin blade through the slot beside it and pull.
4. Go on with step 16.

### Folding, truck to robot, 63 steps

1. Core: pull it down off its two studs under the truck.
2. Core: lay it aside.
3. Long exhausts: pull the front one of each side up out of the side tank and set it aside.
4. Long exhausts: they wait beside the truck.
5. Arms: each side of the truck (fender with the hood's side piece, wheel, step, door and side panel) slides 39.2 mm out: 24.2 on its shoulder shaft and 15 along its shoulder pin.
6. Flanks: each headlight block swings 90 degrees back on its pivot beside the grille.
7. Flanks: push each one 11 mm forward and 6 mm up, clear of the windshield's foot.
8. Thighs: each hollow shin slides 52 mm down off its thigh; the knee, with its V bracket, comes out of its top end (detents at both ends).
9. Side skirts: each slides 8.8 mm out on its hanger, clear of the leg; the ends of its two bars leave the shaft over the torso's feet, and the torso is free to lift.
10. Side skirts: flare out 10 degrees, clear of the thighs.
11. Waist: the torso lifts 29 mm on its post, up off the skirt that joins it to the legs.
12. Stance: each leg slides 4.4 mm outwards along its hip pin.
13. Hips: each leg swings down 90 degrees on its hip pin in the skirt (the hip pawl clicks every 15 degrees).
14. Hip lock: push each leg the last 1.6 mm out, and the lock dogs engage.
15. Back skirt: each green plate swings 270 degrees up out of the deck, back and down behind its hip, and its flap hangs 26 degrees out. The grey arm on its back now reaches out under the torso's place.
16. Waist latch: pull the grey plate on the skirt's back 28 degrees out; its hook opens.
17. Chest: the whole nose (hood, grille and headlights) folds 90 degrees up in front of the windshield.
18. Chest: the upper cab turns 180 degrees, and the nose turns with it to the robot's front; the cab behind it is the backpack.
19. Shoulders: the shoulder link swings the whole side back and up beside the cab; it stays level.
20. Shoulder lock: push each side back in 2.5 mm; the wing on the shaft drops into its socket in the cab.
21. Waist: the torso turns 180 degrees on the skirt; this also brings it over the legs.
22. Waist lock: the torso drops 5 mm onto the skirt: its feet sink into their sockets, its back lands on the back skirt's two arms, and it can't turn any more.
23. Waist latch: press the grey plate back in; its hook closes over the bar under the torso, which can't lift off any more.
24. Grille: it folds 90 degrees on its hinge at the front of the hood, and hangs in front of the raised hood.
25. Nose: the rear half of the hood swings down on its hinge in front of the windshield, and lowers the front half with the grille below the windows: the robot's abs. The two halves of the hood close flat on each other behind it.
26. Flanks: push each one 12 mm back into the bay beside the waist until it clicks. They are the sides of the waist.
27. Windshield: the frame tips 48 degrees forward on its hinge until it clicks, and stands upright with both doors on it: the chest. The light bar and the front of the roof go with it and stand up over the head.
28. Calves: the two long deck plates on the back of each shin fold 180 degrees in on their hinges and lie side by side; their sculpted undersides are the robot's calves.
29. Wheels: the carriage with both wheels and their mudguard slides 20 mm up its two slots on each leg, off the road and round to the back.
30. Claws: each foot's claws slide 29 mm forward out of the foot (detents at both ends).
31. Claws: the two outer claws of each foot swing 16 degrees apart.
32. Heels: the end of the deck slides 15 mm back out of each foot on its carriage.
33. Soles: each deck end swings down, round and up under the foot until it clicks: it is the sole, and behind the foot a low heel.
34. Arms: each side turns 90 degrees down on the shoulder joint: fender on top with the wheel behind it, forearm hanging.
35. Bumper: each half folds 180 degrees round and lies flat behind its shoulder.
36. Shoulder caps: an orange block rises 9 mm out of each shoulder, level with its edge: the top of the cube.
37. Mudguards: the top of each, with the front corner, slides 17 mm in under the hood's side on its rail until it clicks: the shoulder is a cube, and below it the upper arm is free.
38. Short exhausts: pull the rear one of each side up out of the side tank.
39. Short exhausts: turn it round, its curve to the back, and hold it beside the shoulder.
40. Short exhausts: push it onto the square marker lamp on the side of the shoulder until it clicks.
41. Forearms: each lower cab door turns 180 degrees on the hinge at its lower edge and lies beside the tank, under the elbow: the inner half of the forearm.
42. Fists: each fist slides 17 mm out of the end of the forearm.
43. Forearms: pull each one 15 mm down out of the elbow until it clicks; the upper arm shows.
44. Arms: bend each elbow 30 degrees, clear of the legs.
45. Stance: swing each leg 11 degrees to the side and roll its foot 11 degrees in, one click each: the robot stands with its feet apart, soles flat.
46. Roof: the rear strip of the hatch opens 180 degrees back on its hinge.
47. Head: head, neck and collar swing 90 degrees up out of the cab as one, until the collar clicks level across the opening.
48. Chest cover: the light bar with the front of the roof turns 53 degrees back until it clicks. It lies flat from the windshield to the neck and closes the gap.
49. Chest decks: slide the two silver plates 13 mm forward out from under the roof: they close the wells behind the lamps.
50. Chest doors: open the two halves of the windshield all the way until they click.
51. Chest plates: fold the plate out of the back of each door until it clicks: it closes the gap above the door.
52. Core: turn it upright and lift it.
53. Core: bring it round to the front.
54. Core: hold it in front of the open chest.
55. Core: push it between the two side plates until it clicks: it sits right behind the doors.
56. Chest doors: close them until they click, 16 degrees open: the chest stands in a V.
57. Backpack: push it 9.8 mm in until it clicks. The vents, the block between them and both exhausts slide into the room the head has left, and the back is flat.
58. Back plate: fold the guard on the backpack half a turn down until it clicks. It covers the shafts of the shoulders; its two studs now point back.
59. Long exhausts: take them round behind the robot.
60. Long exhausts: turn the one for the right side a quarter and hold it behind the back.
61. Long exhausts: push it onto the right stud of the back plate until it clicks: it stands upright on the back.
62. Long exhausts: turn the one for the left side a quarter and hold it behind the back.
63. Long exhausts: push it onto the left stud of the back plate until it clicks: it stands upright on the back.

Steps 53 to 56 are one move of the hand: pick the core up and push it in. The same goes for the exhausts (38 to 40, 60 to 64). The robot also works without the core.

Back to the truck: the same steps in reverse. **Take the core out first:** in the truck the head lies where it sits; the core goes under the belly.

### Head and neck (`head_i.py`)

![Head](renders/model_i_head.jpg)

- **One unit.** Head, neck and collar are printed together and swing 90° out of the cab in one move. Nothing telescopes. The head turns on the neck with a click every 30°. The hinge lies 1.7 mm lower and further back since the roof came down; the head stands as high as before, 3.4 mm further back.
- **Head.** Modelled after the user's own sheet (front view and turnaround, in the Rover's colours). Proportions measured from the front view: 18.4 wide over the brow, 22.6 over the ears, chin to crest 22 (drawing units; `SC` = 1.10 makes it 4 % larger than the heads before, as wide as the cab allows: 24.9 mm). Only the depth and the lean of the blades are fitted to the cab.
  - *crest:* silver rims, green sides, a green frame round ten level slats, two orange strips beside its foot, a small block between the eyes;
  - *brow:* a wing a side sweeps from the crest's foot up and round the temple, with a bright edge and a silver corner block. Behind it two tapered pegs with silver caps;
  - *side blades:* four-sided, silver, widest low down, an orange panel in the facet that looks forward and out;
  - *ears:* round silver disc, an orange ring let into it, a hub; below it an orange clip;
  - *cheeks:* solid blocks, not plates. A front face (`cheek`) with the slanted vent goes back 2 units; then a sharp corner; then a side (`side_`) that runs 5 units back to the ear. A thick silver beam with a groove lies along the top of that side; below it the green jaw stands .75 deeper with a raised panel. A green edge and a real gap part the block from the mask;
  - *mask:* two planes with a ridge, a V lip, two slots, a chin block of its own; below a slanting fold the jaw turns back (its corner 1.1 deeper), with a darker panel let into that plane; orange eyes deep under the brow;
  - *back:* a framed vent with a silver lip, two slanted orange lamps, a silver band across, a window in the crest's end.
  - `COL` in `head_i.py` sets the colours of slats, eyes, accents and trim. 1 kg on a blade makes 11 MPa. The crest's top has a dark recess: in the truck it lies behind the slot in the windshield's post.
  - The windshield and the light bar are hollowed round the stowed head in small steps (`still` in `front_i.lid_and_bar`): 0.3 mm clearance.
- **Neck.** After the same sheet, 13.5 mm long, under the middle of the head. A dark column with rings; five stepped throat plates in front, a spine of blocks behind; a side has a slanted pipe with two orange bands beside the throat, a ribbed cable, and two thinner pipes behind.
- **Collar.** One piece with the neck. In front a low silver bar whose two wings rise beside the throat, each with a bolt; a green block behind each wing; a silver band that climbs round the sides to the back and leaves the spine free; below it a green skirt in flat planes that flares out to 25.8 mm, with an arch in each side. It is as wide as the opening in the chest allows; the sheet's skirt is wider. The two hinge arms are green too, so they read as part of it.
- **Light bar.** The six roof lamps are the chest's cover on the robot, see *Chest front* below. In the truck they are the visor over the windshield.
- **Turntable.** To make room for a deep head the turntable between the two cabs is upside down: the upper cab's disc (27 mm) hangs through the lower cab's deck into the hollow below, and the face lies in it.

### The truck's front (`front_i.py`)

![The truck's front](renders/model_i_front.jpg)

The front is new; the robot is not. Every part that shows on the robot lands where it stood before, and the 44 steps are the same (the shoulders changed later, see `shoulders_i.py`). Only the shoulders are 6 mm wider a side, with the truck.

- **Proportions.** The roof is 5 mm lower (87 mm, was 92). The front is 13 mm wider (115 mm, was 102), as wide as the rear wheels. The windshield leans 50° back (38° before), with glass of the same size.
- **Hood: no hinge in sight.** Flat panels that meet in hairlines of 0.25 to 0.3 mm. Under each seam a tongue or a lip of the neighbour closes the gap, so it shows the body's colour, not a dark slot. The hinges:

| Hinge | Where it is |
|---|---|
| Hood middle, front to rear half | two small links, 2.3 mm wide, lie flush in the surface; one axis under the rear half, one under the front half (pins 1.6 mm thick) |
| Hood side panels | none: the outer half slides in under the inner half (see Shoulders) |
| Grille to hood | under the hood's front lip |

- **How a flush hinge can fold flat.** The two halves of the hood fold face to face. One axis for that has to lie in the surface, and its eyes stand out of it. Two axes need not: `AR_` and `AF_` lie 2.1 mm behind, before and below the old axis (`FOLD`); a quarter turn about each is exactly the old half turn about `FOLD`. So the grille lands where it always did. Folded, the halves stay 1 mm apart: the edges need that room to turn. `kin.During` tells the model in which part of a step a joint turns.
- **`FOLD`, `GRL` and `HX` belong together:** change one and the grille or the windshield no longer lands where it belongs on the robot.
- **Roof.** The hatch is as wide as the flat of the roof and as high; its hinge and the neck's lie in a low step at the back. The windshield has a flat header up to the visor, and its centre post is one dark column, so the slot in it does not stand out.
- **Deck.** The deck plates' long hinges were round barrels. They are flat rails now, 0.25 mm above the plates and in their colour, that frame the deck's vents (`deck_hinges`).
- **Headlights.** Two square lenses in a bright frame; the frame and a slatted lens run round the corner onto the fender.
- **Bumper.** Body-coloured panels, bright corner guards with two tubes, a tow bar. The halves part in the slot of the tow bar's clevis.
- **Corners.** The mudguard fills the corner between hood and door; a dark block on the lower cab closes the gap under the windshield's foot.
- **Exhausts.** The pipes are 14 mm longer than before (`LONG` in `shields`), with a band round them: 115 mm above the road in the truck. The heat shield has clean blind holes (the old mesh had 60,000 triangles and tore in the 3D preview).

### Colours (`paint_i.py`)

Runs last and changes colours only, never a shape. One table (`RULES`): part, from which colours, to which colour, which of its pieces.

| Colour | Where |
|---|---|
| Orange | cab, shoulders, arms, plates over the ankles, trim of the rear mudguards, backs of the calves; on the head the eyes, the strips beside the crest, blade panels, ear rings, rear lamps; rings on the neck's pistons |
| Green | helmet, shins, deck, the long plate below the belt and the tail plate, fields on the shoulders' backs |
| White (`#EEF0ED`) | thighs, knees, all lamps and markers of the truck. Everything that was gold or amber (`WHITE`) |
| Silver (`#A9B0B7`) | bright armour and trim: mask, grille, frames, exhausts, hip boxes, belt, side plates, packs behind the cab, rims, fists (`SILVER`, `plate`) |
| Gunmetal (`#444A51`) | all mechanics under the armour: shoulder links, upper arms, elbows, waist, hip joints, channels in the thighs, slats (`MECH`, `gun`). New on 2027-01-02: in the user's pictures bright armour lies over dark mechanics; before, both were nearly the same grey |
| Black | only tyres, window glass, the hollows behind slats and grilles, and the neck's column (as on the head's sheet) |
| Red | tail lamps |

Seven colours in all; the front half needs five filaments, the rear half six, the core four (counted at export).

### Chest, abs, waist and back (`chest_i.py`)

- *Windshield.* A frame with two doors, see *Chest front* below. It leans 50° back in the truck and tips 48° forward to stand on the robot where it always stood.
- *Abs.* The grille is smaller (28.6 mm high) and its slats run through in one piece, in three groups of three. It stands on the robot exactly where it stood with the old hood.
- *Flanks.* The headlight blocks swing back on a pivot beside the grille and slide into the bays beside the waist.
- *Backpack.* The vents, the block between them and the two exhaust posts are one part. It slides 9.8 mm in on two tongues a side, into the room the head has left, so the back is flat.
- *Exhausts (`exhaust_i.py`).* Two a side; in the truck they stand in one line on the side tank, the long one in front, the short one behind it. All four are loose and plugged by hand: a round pin with a click ring in the tank, square studs on the robot. Nothing slides or swings on them any more (two arms, two rails and two pipes less).
  - *Short ones:* on the side of the shoulder, on a square stud that is the side marker lamp in the truck. They move with the arm.
  - *Long ones:* upright on the back, 28 mm from the middle, lower than the short ones. Further out the raised arms would hit them. (Crossed like two swords was tried and turned down by the user.)
- *Back plate (`bplate`).* In the truck a U-shaped guard that frames the louvres behind the cab. On the robot it folds half a turn down and covers the shafts the shoulders swing on; its two studs then point back and carry the long exhausts. Its legs end 40.5 mm from the middle: further out the bumper halves swing past.

![The shoulders](renders/model_i_shoulders.jpg)

![The chest front](renders/model_i_doors.jpg)

**Chest front (`doors_i.py`).** After the user's pictures of 2027-01-01 (chest windows, open chest, core). Our own shapes and colours, no emblem.
- *Doors.* Each half of the windshield is a door on an upright hinge at its outer edge. The window is a plain rectangle (30.5 x 20.3 mm of glass to see, measured; before, its lower edge ran up 1 mm to the outer corner). The borders are facets: the upper one slopes, the lower one leans back towards the glass and carries two green plates, an edge runs up the middle border. The lower border is cut away in the middle for the abs. In the truck the doors are closed: only a hairline of 0.3 mm shows, and a plug on the nose's arm fills the slot in the middle. On the robot they click 16° open; with the glass's own 5° the halves stand 21° back from the middle, a strong V. They open to 95° and click there.
- *Header and plates.* The frame's header is flat and level with the roof, so the truck has no peak there (until 2027-01-01 it was a V-shaped brow). On the robot a plate folds 123° out of the back of each door and closes the gap between door and header; two decks slide 13 mm forward from under the roof and close the wells behind the lamps.
- *Light bar.* Four flat lamps.
- *Glass.* One pane a side with rounded corners (radius 2.8 mm), its outer edge leaning in 3 mm towards the sill, after the user's picture of 2027-01-02 (a plain rectangle before). The corners are closed with the frame's own colour just below its face. One slim black wiper each, with a 16 mm blade; its pivot sits on the outer green plate of the lower border (user's request). All of it is fused to the door.
- *Turned down.* A version with the frame leaning 16° back, slanted windows and a ribbed keel between them was built and taken back at the user's request: "keep it as before".
- *Cover.* The hatch over the head is parted across. Its front half is one piece with the light bar. On the robot this piece turns only 53° back (before: the bar folded 180° and left a wide gap) and lies from the brow to the neck, lamps to the front. It can't be longer: its rear edge has to pass under the chin.
- *Chamber.* Behind the doors two silver side plates stand on the frame, with vents and a window. They hold the core.
- *Core* (`core.3mf`). Our own design: a cut white crystal in an orange ring with three clamps, cooling slots round the ring, a silver handle on each side with engraved lines and bolts; 34 x 12 x 6 mm. It snaps between the side plates right behind the doors. In the truck it lies under the belly between the rear wheels, pressed onto two studs (one on each leg) that go through its handles; 7.5 mm above the road.
- *Clicks.* Doors: a bump on each door's upper edge in two dimples under the header (closed, V), and a cam on the hinge for the open end.

![The core under the truck, turned over](renders/model_i_core.jpg)

**Soles and heels (`heels_i.py`).** The end of the truck's deck stood upright behind each foot, a flat panel. Now its middle is the foot's sole: it slides 15 mm out on its carriage, swings 270° down and round and lies in the hollow the claws have left, level with the ground. Its last third stays behind the foot as a low heel with the tail lamps. Where the panel was, the back of the foot is sculpted: a silver spine, orange fins on green. Two narrow strips of the old panel stay on the foot; their upper ends are cut back so that the ankle can turn. Two folding plates a foot are gone.

**Shoulders (`shoulders_i.py`, `cube_i.py`).** After the user's pictures of 2027-01-01: a compact block above a bare mechanical upper arm, without emblem and without a gun.
- *Block.* 41 mm tall in orange, 35 mm wide: a plate with a small slot, a silver band with two round lamps at its lower edge. Below the band a silver louvre (on the truck a vent across the hood's side and the mudguard). Before, the whole hood side and the mudguard hung on the arm: 98 mm from the cap to the lower end.
- *How it gets compact.* The mudguard ends behind the top of the wheel, as on the user's truck pictures, so nothing hangs in front of the upper arm. Its top, with the front corner beside the headlights, slides 17 mm in under the hood's side. The cap rises only 9 mm, level with the block's edge; the bent arm with the two pipe ends is gone.
- *Upper arm.* Free between block and elbow: grooves in flat steps and a piston, in silver.
- *Order:* cap up first, then the mudguard in.

**A shorter cab (`compact_i.py`).** Everything in front (hood, cab, chest, head, shoulders) stands 9 mm (`D`) further back over the rear half: the truck is 260 mm long (269 before), and 17 mm of the upper door show between the pillar and the exhausts (26 before). The room comes from the empty space between the cab's turntable and its rear wall, the chest's rear wall (8.6 mm thick, now about 3), the backpack's block and the upper arm, which is 9 mm shorter. Head and neck keep their place behind the windshield; they did not have to move into the chest's doors. On the robot the upper body stands 9 mm further forward over the hips and the torso is 9 mm thinner.
- The step runs after all other shapes. Every place on a front part that is written in the old drawing (clicks in `snap_i.py`) goes through `compact_i.at`.

![Gauntlet, hand and skirt](renders/model_i_gauntlet.jpg)

**Hands and gauntlets (`hands_i.py`).**
- *Gauntlet.* Narrower than before (its outer face 45.6 mm from the truck's middle) and tapered to the wrist, all long edges cut off. In front two fins with a channel of silver ribs between them, on the truck's door; the outer face has a field of slanted ribs with a piston and a round cap at the elbow. The outer half is solid. The two sockets in which the exhausts stand in the truck sit in a plain angular block near the wrist, under the front plate. Shape: `arms2_i.py`.
- *Hand.* Four fingers in three flat segments each, a thumb across them, an orange plate on the back. Between them a plain round hole of 5 mm, front to back, for small toy accessories. It slides in and out of the forearm as before.

**Behind and below (`mech_i.py`, `skirt_i.py`).**
- *Shoulders from behind.* An armour plate covers the mechanism of each shoulder, with a green field, slots and a joint cap. The shaft that still shows beside it is ribbed like an actuator.
- *Waist and elbows.* Cooling fins fill the hollows behind the pistons, hexagonal hubs close the elbows. The fins stand 1.3 mm clear of everything: closer, they carried the torso and reached 93 MPa.
- *Skirt.* One set of plates in flat planes, green with an orange band at one height and a silver edge: two with a keel in front, two long ones at the sides, two behind.

**The truck's seams (`truck_i.py`).** Cab and nose are plain orange: the grey tiles, strips and hinge knuckles on them took the body's colour. Open corners are filled by whichever part can carry the filling through the whole fold: the wheel arch, the corners between grille and hood, the gap under the windshield, the corner below the pillar.

**One bonnet (`smooth_i.py`).** The bonnet is made of five moving parts at three heights: middle 57, side panel 55, outer piece 50 mm. The side panel was a raised block with two round holes, a slot and a frame. Now it slopes in one plane from the middle's edge down to the outer piece, which slides in below it on the robot; the slots and lines of all five are planed off and filled. The grille's corners are cut off straight, its lip closes the hole behind it. What stays visible are the joints themselves, hairlines of 0.3 mm: one across the middle with its two small links, two lengthwise on each side. On the robot the side panel is the front of the shoulder, now one plain sloping face.

**One closed body (`body_i.py`).** The cab and the rear used to be two blocks with a gap between them, and one could look into the truck in several places. Every opening was measured with rays and points, and each is closed by a panel that grows out of the part next to it. Nothing moves that did not move before, so the steps are the same. Which part can carry a panel was searched by testing each opening against every part in every position of the fold and the poses.
- *Rear body to exhausts, and the bed's sides:* one green wall with a slanted front edge and three louvres, in front of the shin's mechanics, on the mudguard. It goes back with the wheels on the robot and carries no load of the leg.
- *Deck:* it runs forward to the cab (on the hip), its cross seam and the slit along its middle are filled.
- *Cab:* the black recess at each side is a wall with a rectangular window, a mirror and a sill that slopes down to the door (on the chest); the sides run round the rear corners (on the pack); the roof runs back to the rear wall.
- *The cab's side is one plane* from the windshield to the rear corner; no lines, no strips. Its window starts right behind the windshield's pillar, its front edge parallel to it, with the mirror on the pillar (until 2027-01-02 it stood 20 mm further back, at the exhausts: user's request). The door lies right below it, with its handle at the rear. The wall's foot leans in to the door, which has to lie 5 mm further in. A lid closes the trench between roof and side wall, a filler the hole beside the lamp bar. All of it is one colour.
- *Rear corners:* the robot's shoulder block swings through them, 25.7 to 38.7 mm from the arm's axis. That ring is cut as one smooth arc, and a wall further in, out of its reach, closes the view.
- *Front wheels:* the arch goes on behind the wheel, with a wall on its inner side, on the crown. (On the fender the same panel hung by an edge of 2 mm².)
- *Nothing touches:* `free_i.Room` finds the room for a panel, looking at a slide every 4 mm. Then `free_i.clear` goes over every new panel against every part, in the steps of the final check (0.8 mm, joints every degree), and cuts only where something still comes near.

![Chest, waist and arms](renders/model_i_v_front.jpg)

![The back](renders/model_i_v_back.jpg)

**Slim arms, a V-shaped torso, mechanical legs (`arms2_i.py`, `torso2_i.py`, `legs2_i.py`).** After four pictures of the user (2027-01-02). Our own shapes and colours; no joint moved, no step was added.
- *Arms.* The armour behind each shoulder ends at a slant above the upper arm. Below it the upper arm shows as what it is: a slim chamfered column with ribs, pistons and a cable. Forearm: see *Gauntlet*.
- *Front.* Below each window a silver band, its outer corner cut off; below that an orange flank that narrows to the waist. Band and upper flank sit on the headlight blocks, the lower flank on the waist, because the bumper half swings through there. Across the robot is forward on the truck: wider than 30 mm from the middle they would stick out of the nose, so they end flush with the grille's frame and are its cheeks there. The dark opening in the band is the way of the grille's arm.
- *Back.* Two orange shoulder blades with a round cap each, a ribbed silver drum between them (backpack); the guard's legs cut off at a slant; the lower back in orange plates with a silver spine of small stacked plates that runs down to the waist.
- *Thighs.* An armour plate in front with a ladder field and a cross seam, between two channels 6 mm deep with a piston each; a round cap at the hip; plates with slots behind; a coil spring on the inner side.
- *Shins.* A strut with a coil spring on each flank beside the ladder, broad hubs at the knee. Only added, nothing cut: the shin carries the leg.

![Hips and skirt](renders/model_i_hips2.jpg)

**Second round: longer arms, hips and skirt (`arms3_i.py`, `hips2_i.py`, `trim2_i.py`).** The user, 2027-01-02: hips and skirt like the pictures, refine the rest "much much better"; shoulders, arms and folding may change as long as the truck keeps its look. Measured against the pictures, the shoulders were as wide as they should be (0.7 of the chest), but the arms about 28 mm too short, with hardly any upper arm to see.
- *Longer arms.* The elbow is a part of its own now (`farm_`, the carriage) with a T-shaped rail that runs inside the forearm's solid outer half (`tank_`, the truck's side tank, which carries door and fist). The forearm slides 15 mm down on it: one more step (43), a click at each end, both ends of the slot closed. In the truck nothing changes. The elbow barrel and the upper arm show as dark mechanics between shoulder and forearm.
- *Hip boxes (`fskirt_`).* A wide bright box with a dark slot, two bolts and bevelled edges; below it a narrower dark plate, set back. They could not grow forward: door and fist pass there in the truck. So everything is carved into their old thickness.
- *Belt and centre plate (`waist`).* A framed window with slats; below it a long green plate that tapers, with a ridge and two lines. Behind, a green tail plate under the bright latch.
- *Side plates (`sskirt_`).* Long and tapered, all edges bevelled, with a slit that shows a rod over ribs.
- *Packs behind (`hipj_`).* One bright box each, with a dark window and two small lights. In the truck they are the silver catwalks behind the cab.
- *Lower back (`bskirt_`).* One clean orange flank each, in a V towards the tail.
- *Flanks beside the grille.* Band and flank lie in one plane and are drawn inside the room that stays free through the whole fold (a map of that room shows where), so no passing part bites into their edges any more.
- *Everything else behind the plates* is gunmetal.

**What the tests found, and what was changed**

| Found | Changed |
|---|---|
| Calf and heel plates had no pins: the room for their knuckles had cut the pins away | real 1.6 mm pins, thicker knuckles |
| The mudguard's top and the fist could shift out of place on the robot | a rail on the shoulder; the fist stops 1.2 mm earlier, with its wrist inside the sleeve |
| Shoulder: 37 to 39 MPa with 1 kg on the hand, over the 25 MPa limit | shaft 11.8 mm without grooves (was 10.4 with), 3 mm deeper in the body, pin 9 mm (was 6): 13 to 21 MPa |
| Hip post: 36 MPa with a 6 kg press and a 1 kg shove | 10 mm post (was 6), thicker neck, 6 mm hip pin (was 4.8): 25 MPa; 9 MPa with the press alone |
| Four of the six poses fell over | new click positions; all stand now but Kick |
| One foot could not turn beside the other | claws spread 16° (was 20°), heel corners cut off |
| Window panel: 50 MPa where it joins the strip with the roof lamps, with 1 kg on its far end | that joint is twice as deep and runs the whole width: 8 MPa |
| Flank: 51 MPa, its slot left 0.5 mm of wall | shorter pin, 3 mm of wall: 20 MPa |
| The chest had thin plates and films (5.9 % of its surface under 0.5 mm) | removed or filled: 2.0 % |
| **The test of what holds each part was too kind:** it let a part be held by things that hang on that part itself. The corrected test found that the hinge pins of the nose and of the hood's fold had been missing since model H, that the shin, heel, claws and wheel carriage had clicks but no hard end stop, and that the backpack's tongues had been cut away | `stops_i.py`: both pins, a peg in a closed groove for each slide, a longer pin for the front wheel's arm; tongues restored. Nothing comes off now |
| The window panels' hinges touched the chest, so they would have printed as one piece | 0.3 mm of room; a test of all neighbouring pairs (now in `print_i.py`) |
| The gap test missed point contacts: a rail rib of each exhaust, the gauntlet plates and the light bar touched, so five joints would have printed fused | the test measures true distances now and counts the loose bodies in each print; the faces are set back (`snap_i.free`): 39 and 50 bodies, as many as moving parts |
| New front: the windshield's hinge eyes stood on the thin glass, 35 MPa | their foot reaches down to the thick frame: 11 MPa |
| New front: the thicker hood had cut the rib off the torso's rear wall, 30 MPa | a recess under the hood for the rib, and the centre hinge split in two so that the torso's foot passes between: 23 MPa |
| The check of the last fold steps had been cut off by a time limit without saying so | the check is ten times faster and says "done" at its end; all steps run and are clear |
| Raised arms hit the long exhausts at their first place, 38 mm from the middle | they stand 28 mm from the middle |
| New fins at the waist touched the torso and carried it: 93 MPa | 1.3 mm of room: 25 MPa |
| With the exhausts further back the lunge tipped at 1.8° | its rear ankle stays straight: 6.7° |
| The CAD preview showed the left short exhaust 13 mm off | a sign for mirrored parts with a slanted axis |
| The truck's new side wall sat on the shin: 39 MPa beside the knee (20 without it; seen only on a 0.6 mm grid, on 0.8 mm it read 29) | the wall moved to the mudguard, which carries no load of the leg: the shin is at 18 |
| The panel behind the front wheel hung on the fender by an edge of 2 mm² | it continues the wheel arch on the crown, over the arch's whole section |
| New panels met their neighbours between the positions the search looks at: up to 35 mm³ with the arm raised 8° | a second, fine pass over every new panel (`free_i.clear`) |
| The full build ran out of memory (over 12 GB) once the panels were in | the search for room looks only at the convex hulls of the panels; the step that loosens neighbours for printing (`snap_i.free`) closes in on the tight spots instead of growing whole parts: 1.5 GB for both |
| The cavity under the windshield's corner was closed on the crown first: on the robot that hung under the shoulder as a ragged stub | the chest's wall goes on down to the door |
| A skin over the bonnet's middle to hide its two links: the rear half has no room for it when it folds | left out; the links stay visible as two small outlines |
| A cuff round the wrist: in the truck the side skirt lies where it would be | left out; the tank ends at the wrist instead |
| The search for room took 13 GB again at the wheel arch | it unites the copies of a passing part six at a time and simplifies in between: 1.5 GB |
| With the longer arm the shoulder link reached 26 MPa (21.6 before): decorative ribs were cut right through its neck | the grooves filled, the neck a little broader: 18 MPa, less than before |
| The forearm's rail broke through the slanted outer wall near its end, as two frayed slits | the slant is flatter there: a full wall |
| The new plates below the chest windows stuck out of the truck's nose as ragged blocks: across the robot is forward on the truck | they end 30 mm from the middle, flush with the grille's frame |
| The forearm's slanted edge had cut the exhausts' two sockets open at the side: in the truck they could have slid out sideways. The test listed it among the parts that are meant to come off | a closed block round both sockets; `hold_i.py` now names every exhaust that has more than one way out |
| The first version of that block was two round barrels side by side: on a forearm they looked like a gun | one angular block, the holes under the front plate |
| A slanted edge on the forearm's door opened its thin wall along the whole corner | that one edge is cut only 1.8 mm deep |
| A wall behind the exhausts on the side skirt: on the robot a clumsy ribbed block on the skirt | left out; a narrow dark slot stays between door and exhausts |

**Limits that remain**

- Kick needs a hand or a prop. It can balance on one foot only when it leans 22° over it, and then it tips at 2°.
- Lunge tips at 6.7°, Kneel at 6.6°: they stand on a flat table, not on a wobbly one. Kneel is a half kneel, its rear knee stays off the floor.
- Two corners graze their neighbour by about .2 mm3 (less than a click bump): the cab under the windshield's corner as the chest starts to turn, and the bumper halves past the back plate with the arms at 72°.
- With both legs straight and close together the claws meet if a foot is turned fully in (30°). One click of leg swing (11°) clears it.
- With 3.5 kg on each leg and a 1 kg sideways shove together the hip's neck reaches 25.8 MPa and the waist 25, right at the limit; with the press alone 9 and 10 MPa.
- The two small arms of the back skirt that the torso rests on reach 26 MPa with 1 kg on one of them, also right at the limit.
- About 3.2 % of the surface is thinner than 0.5 mm, mostly sharp edges.
- Three joints have no click, only friction and hard stops: the outer claws (their two places are 0.8 mm apart), the foot's roll, and the side skirts' flare, which moves with the thigh.
- On the robot each headlight block hangs on an arm of 2 x 4 mm and a lip of 1 mm beside the grille: 1 kg on its outer end is too much for them (28 to 163 MPa, depending on the calculation's grid, because the lip is as thin as its cells). It was so before the redesigns too; there is no room for a thicker arm. The block lands on the waist after about half a millimetre. Don't lift the robot by them.
- The side mirrors, the forearm plates and the tip of the centre plate are fixed now.
- The finger of the waist lock bends once, at assembly: about 29 MPa for a moment, calculated by hand, not in the stress test.
- The chest doors hang on 1.5 mm pins. 1 kg on a door's far edge makes up to 21 MPa; pushed inwards it makes 42 at the upper hinge, if the door is held: normally it gives way and swings shut. Open them by hand, don't lift the robot by them.
- The plate above each chest door is thin (1.4 mm): 1 kg on its edge makes 22 MPa. Fold it with a fingertip.
- The short and long exhausts and the core come off: they are meant to. Keep them in a box when a small child is around.
- Seams can not vanish: where parts move against each other a hairline of about 0.3 mm stays; on the hood also the outlines of the two small links.
- The hood's links are small (pins 1.6 mm): 1 kg on the grille with one link alone makes 22 MPa. They have about 9° of play before their click bites; in the truck the hood's front half rests on the tongue of the rear half.
- On the robot joints still show where it has to bend: elbows, waist, hips and knees, and the small hinges of the chest cover behind the chest's upper edge.
- Nothing has been test printed. Print the shoulder link, the hip and one calf plate first.

---

## 1. Overview and status

The toy prints as **one closed truck** (256 × 102 mm; 92 mm high to the roof, 107 mm to the exhaust tops). Every joint is printed in place: no assembly, no screws, no balls. **Nothing comes off**: every part stays connected from truck to robot, the stacks included. The only bought parts are 6 disc magnets that hold the two leg halves together in truck mode.

| Area | Status | Notes |
|---|---|---|
| Truck | done | The front follows the new truck sheet from few large pieces (section 1.3, `renders/truck_front.jpg`). The rear is a long, low, dark green bed with a flat mechanical deck between two long rails, angular green mudguards over both rear axles, yellow corner caps and two red twin tail lamps (`renders/truck_rear.jpg`, `renders/truck_proportions.jpg`) |
| Legs (step 2) | done | After the two new sheets: slim, flat-faced light grey thighs with one long recessed panel; a dark ribbed knee between two orange bars, with the arms of a wide light grey V on either side; under it a square panel, an amber lamp, silver ribs and a square plate; shins that taper at the knee and the ankle, with angled green facets; the wheels stand free on the outer side and show from the front; dark grey feet with light grey toe blocks and a short orange stripe under a stepped ankle. 13 transformation strokes, then 6 posable click joints per leg, with locks on the hip and knee. The wheel pod with its two wheels turns 180°, so the wheels are at the back of the leg, and the truck's mudguard folds in as the shin's green outer side (`renders/legs.jpg`, `renders/feet.jpg`, `renders/leg_steps.jpg`, `locks_section.png`) |
| Skirt | done | The structural core of the robot, between the torso and the legs (section 1.2): the torso stands and locks on it, it carries both hips, and the front, side and back skirts hang on it. After the new robot sheet: green front flaps whose upper half is a light grey facet, meeting a light grey centre plate with an amber lamp and a green tip with two orange bars; one long green slab on each side, with a dark raised panel, that hangs at an angle and hides the side of the hip (`renders/waist.jpg`; how it folds: `renders/skirt.jpg`, `renders/leg_steps.jpg`) |
| Shoulders | done | After the new robot sheet: a large solid orange plate (the hood's side piece) with a light grey diagonal band and two round bolts that falls towards the chest, a vent housing with black louvres in an orange frame on top, an orange body that tapers to the arm (the mudguard's front with its top slid in), the wheel behind and below. The bumper half lies flat behind the shoulder and closes its back (`renders/shoulders.jpg`) |
| Arms | done | Each whole side of the front of the truck is one arm. In plain words: a light grey upper arm that narrows to a round dark elbow, and a forearm of closed armour plates with louvres. The panel behind the front wheel with the first silver tank's back is the orange elbow guard with its two points; the rear tank runs on to the wrist beside it. The lower half of the cab door turns under the elbow and is the inner half of the forearm; the front tank's silver face folds back and is the light grey louvred plate outside. Elbows bent 15° (`renders/arms.jpg`, `renders/arm_steps.jpg`) |
| Fists | done | One solid fist a side, closed and empty: four fingers in a row and the thumb across. It lies in the lower door and slides 18.6 mm out (`renders/arms.jpg`) |
| Exhausts | done | One plain polished pipe a side with a slanted top in an upright perforated heat shield of two sections; the lower one slides up over the upper one first. On the robot they stand upright either side of the head, and the pipes sink 18 mm into their shields (`renders/stacks.jpg`). The new sheet has no chimneys; **they stay up all the same, that is decided** (section 1.4) |
| Chest | done | After the new robot sheet: two large dark windows, each in its own thick orange frame, a light grey brow with two bolts above, the whole grille below as the abs, two amber headlights a side close beside it, a dark stepped waist (`renders/chest.jpg`, `renders/chest_steps.jpg`; section 1.1) |
| Back | done | After the new robot sheet: a louvred rack behind the cab, between the stacks: two orange-framed panels with light grey bezels and dark louvres, a light grey spine plate in an orange frame between them. Under it, on the lower cab, dark stepped plates with light grey vertebra plates down the middle. The open roof hatch lies flat behind the head (`renders/back.jpg`) |
| Head and roof | done | After the new robot sheet: a tall narrow helmet with a raised crest and an amber lamp, a V-shaped brow, pale blue eyes, a light grey face plate, round orange ear discs, and two long fins that slide 9 mm up and back out of the helmet's sides. The head lies face down inside the cab. The middle of the cab roof opens back like a hatch, the head swings up on a collar, is pulled 4 mm up on its post, and turns left and right (`renders/head.jpg`) |
| Back skirt | done | Two green flaps in a V behind the hips, each with a slanted amber lamp, and a light grey plate between them. Their brackets carry the back of the torso |

Robot: 175.8 mm wide, 100.6 mm deep, 289.4 mm tall to the tips of the head's fins; the exhausts end lower. It stands with its legs 11° out and its toes straight ahead, as on the sheet. Width against height (to the fins) is 0.61; on the robot sheet 0.64 (the head and its fins grew 11 mm).

| Head, mm | Ours | Robot sheet, at our size |
|---|---|---|
| Height of the helmet | 25 (was 22) | about 30 |
| Width over the ears | 26 | about 31 |
| Fins above the crest | 7 | about 8 |

The head is about 17 % smaller than the sheet's: it has to fit the well in the cab.

| Arm heights from the ground, in % of the height to the fins | First version of stage 3 | Now | Robot sheet |
|---|---|---|---|
| Points of the elbow guard | 69.0 | 69.0 | 68.6 |
| Elbow's axis | 62.6 | 62.6 | 66.3 |
| Wrist | 46.0 | 49.1 | 51.1 |
| Lower end of the elbow guard | 43.8 | 45.1 | 48.9 |
| Lower end of the fist | 40.3 | 43.5 | 42.9 |

| Front view, mm | Now | Robot sheet, at our size |
|---|---|---|
| Width over the shoulders | 176 | about 185 |
| Forearm with its armour | 35 | about 40 |
| Fist, across the knuckles | 21 | about 25 |

### 1.1 The chest, after the new robot sheet

The front of the truck is the chest and the abs, so both follow the two new sheets together, from **few large pieces** (`renders/chest.jpg`: sheet, before, now):

| On the sheets | On the model |
|---|---|
| Two large dark windows, each in its own thick orange frame with bevelled corners | the two halves of the windshield (`pec_`): each one solid block, a dark pane set 1.1 mm deep in a thick frame, all corners cut |
| Grey brow plate with two bolts across the top of each window | a light grey plate along the top edge. In the truck it lies flat under the black roof bar |
| Wipers | one per pane, fused to the glass |
| Narrow dark gap in the middle | the 0.8 mm gap between the halves; the nose's swing arm stands behind it |
| Abs: one grille in a heavy frame, wide at the top, narrow at the bottom, directly under the windows | the truck's grille in one piece (`grille`): bevelled frame, seven broad slats, vent scoop in the cap; 36.6 mm wide at the top, 30.0 at the bottom, 39 mm tall. The windows' lower edge follows its bevelled corners |
| Two amber headlights a side, one above the other, close beside the grille | the headlight blocks (`lamp_`), each one solid with a tall and a narrow lamp in black; they slide 13 mm in behind the grille's frame |
| Dark waist with stepped plates | dark stepped blocks on the front of the skirt, a dark chin under each window, a dark keel under the cab |

There are no loose slats, no flank plates, no lamps under the windows and no grab handles any more. No emblem.

| Front view, mm | Before | Now | New sheet, at our size |
|---|---|---|---|
| Chest, wide | 77.6 | 77.6 | about 85 |
| Window blocks with their lower edge, tall | 33.9 | 38.2 | about 38 |
| Abs, top / bottom width | 35.8 / 26.8 (the plates) | 36.6 / 30.0 (the frame) | about 41 / 33 |
| Abs, tall | 38 | 39.4 | about 38 |

**Why the chest isn't wider:** the shoulders stand beside it and the arms swing past it. The upper cab behind the windows stays 65 mm wide, because the doors lie beside it in the truck.

**How it folds:** as before. The nose folds up, turns with the cab, lets the grille hang and swings down; the window halves tilt 38° forward on three lugs at the foot of the glass. New: the headlights no longer fold round the belly. They slide in on slanting rails behind the grille right at the start (stroke 4), so the nose folds up as one narrow block.

**Exhausts:** they stay on the back of the upper cab and always upright. On the outer shoulders they would tip forward with the arms.

### 1.2 The skirt: what it carries

The skirt is the part between the torso and the legs, and every load goes through it:

1. **Torso:** the back of the lower cab stands on a wide web (28 mm). At its foot are a rib and two feet, which stand in sockets in the skirt's waist block.
2. **Back of the torso:** the torso's balance point lies behind the waist block, so its back needs a support of its own. The two arms of the back skirt reach 14 mm out behind the block and carry the cab's floor. Each arm is a shelf bracket: a pin on the block's rear edge holds it, and its lower edge leans on the block.
3. **Holding down:** the grille's foot stands in the front of the skirt, with a tab on each side. At the back the waist latch hooks over a bar under the cab's floor.
4. **Hips:** the block passes the load through lugs on both sides of each hip into the hip pins, over the middle of the thighs, and the hip lock's dogs.
5. **Legs:** thigh, knee lock, shin, ankle, sole.

| Job of the skirt | Part that does it |
|---|---|
| Turning | the post (r 3.6) in its bore; the torso is lifted 29 mm, turns, and drops 5 mm back |
| Resting | rib and two feet in sockets, two arms behind |
| Stop | the sockets: the seated torso can't turn. The seated torso also keeps the arms from swinging back up |
| Lock, robot | the waist latch: the light grey plate with the amber tongue on the skirt's back. Its hook is an arc round its own pin, so pulling on the torso can't open it |
| Lock, truck | the side skirts' two flat guide bars: pushed in, their ends stand over the torso's feet, so the cab can't lift off |
| Hip mounts | pins 4.8 mm thick (were 4.0), outer lugs 5.6 mm thick (were 4.0) and r 5.6 (was 4.5), a fifth socket for the hip lock |
| Cover | the green flaps with amber lamps hang behind the hips and lift when a thigh swings back; the hips' round joint covers close the waist's sides |

**Estimates** (`waist_check_h.py`, results in `renders/waist_report.txt`). Hand formulas on the modelled shapes, not tests. Assumptions: PLA printed solid (1.24 g/cm³; a real print with 20 to 25 % infill is lighter), strength about 50 MPa along the layers and 25 MPa across them, no allowance for notches. Handling loads: 10 N sideways, forward or back at shoulder height (55 mm above the waist) while the legs are held, and 20 N pressed down on the torso.

| | Before (commit 8121702) | Now |
|---|---|---|
| What the torso stands on | one key, 4.0 mm wide and 5.2 mm deep | 28.0 mm wide, 37.1 mm front to back |
| Torso's balance point | 16 mm **behind** the key; only the post in its bore stopped it tipping | inside the support, 4.6 mm from its rear edge |
| How far the torso can lean before it tips, if nothing held it | 7° sideways, none backwards | 27° sideways, 10° back, 50° forward. It was 21° back before the new arms: they hang further back and the head is taller. The latch holds the torso down in any case |
| Neck between the torso's foot and the cab | 7.2 × 12.1 mm, 61 mm² | 28.0 × 4.5 mm, 76 mm² (the folded hood needs 1 mm of the web's front) |
| Stress in it: own weight (5 N) | 0.1 MPa | 0.1 MPa |
| 10 N sideways | 12 MPa | 2 MPa |
| 10 N forward or back, if the neck took it alone | 5 MPa | 20 MPa; it does not: pushed back, the two arms take it (29 N, 3 MPa); pushed forward, the latch does (22 N, 18 MPa in its hook) |
| Hip pin, standing on one leg | 6 MPa; 19 MPa with 20 N pressed down | 3 MPa; 11 MPa |
| Picked up by the torso | the post's flange | the latch: 4 MPa in its hook |
| Play at the waist, each way | turning 7.8°, sideways 1.3°, back 0.8°, forward 2.0° | turning 1.3°, sideways 1.5°, back 1.0°, forward 1.3° |
| Whole robot on its feet, before it tips | 17° forward, 11° back, 20° sideways | 17° forward, 11° back, 23° sideways: the feet and the stance decide this, not the skirt. It was 14° back and 29° sideways before the legs grew longer and stood closer (section 1.4) |

### 1.3 The truck's front and proportions

**The front from few large pieces.** The old front looked broken: 253 separate coloured patches in the front view, 177 of them tiny. The rule now: a line on the front is either a line the truck sheet draws, or it is not there. Counted with rays over the front 84 mm:

| | Before (e570a5c) | Now |
|---|---|---|
| Front view: moving parts, patches (tiny ones), seams between parts | 22, 253 (177), 766 mm | 17, 108 (55), 614 mm |
| Three-quarter view | 21, 276 (170), 911 mm | 20, 139 (67), 883 mm |
| From above | 26, 206 (131), 923 mm | 22, 105 (67), 790 mm |

| Piece | What it is now |
|---|---|
| Grille (`grille`) | one solid: grey frame with bevelled corners, seven slats, vent scoop in the cap, slightly proud, narrower at the bottom |
| Headlights (`lamp_`) | one solid block a side: grey cap, tall amber lamp and a narrow second one in black, slanting outer end; the fender's corner closes flush round it |
| Bumper (`bump_`) | two halves with large bevelled corners, dark fog-lamp fields, dark number field, two tow hooks, a thin amber line. The only seam is in the middle of the number field |
| Hood middle (`hood`, `spine`) | rises smoothly to the windshield, with a black vent field. The fold lies along the front edge of that field |
| Hood sides (`wing_`) | one piece a side with a long crease and a small black intake; it runs into the mudguard |
| Mudguard (`fender_`, `crown_`) | one angular arch with an even edge, close round the tyre; its two seams lie in the two bends of the arch |
| Windshield (`pec_`) | two clean panes in orange frames, a narrow upright bar between them, one wiper each |
| Roof (`chest`, `roof`) | black bar with four amber lamps; orange fairing with a dark middle |
| Exhausts (`stack_`, `pipe_`) | one plain polished pipe a side with a slanted top, in an upright perforated heat shield |

| | New truck sheet | Before | Now |
|---|---|---|---|
| Exhaust tops / height of the roof fairing | 1.17 | 0.99 | **1.17** (107.0 against 91.4 mm) |
| Front axle behind the bumper, share of the length | 15 % | 24 % | **21.1 %** |
| Wheel diameter, share of the length | 12.5 % | 17 % | 16.2 % |
| Width, share of the length | 40 % | 42 % | **40 %** |
| Top of the deck's rails, in wheel diameters | 1.39 | 1.58 | **1.37** (57.0 against 41.4 mm) |

The truck is 256 × 102 × 107 mm with the pipes, 92 mm to the roof.

**Why the axle isn't further forward:** it moved 8 mm forward, and the nose is 4 mm longer. At the sheet's 15 % the tyre would stand inside the back of the bumper. The axle is also the shoulder joint: the shoulder plate's post and the vent housing need the room in front of it.

**What stops a lower cab:** the head and its collar lie in the cab, directly on the round boss that the upper cab turns on, with 0.4 to 0.8 mm between them. A higher hood line isn't possible either: the hood folds in two at 58.4 mm, and a thicker hood pushes the grille out in front of the chest.

**The rear, after the new truck sheet** (`renders/truck_rear.jpg`: sheet, before, now):

| Piece | What it is now |
|---|---|
| Deck (top of `rbody_`) | flat and dark, 57.0 mm high (was 65.4): a long green rail along each side; between the rails, on each half, a grey louvred plate, a dark ribbed channel and a grey square plate. It is the back of the robot's legs |
| Mudguards (`guard_`) | new part: one angular green mudguard a side over both rear axles, with a cut-off front corner and a yellow cap at the rear corner. On the robot it folds in and is the shin's green outer side |
| Bed (`rbody_`) | dark green, 8 mm longer (rear axles at 178 and 221 mm, rear face at 250 mm) |
| Rear face (`tail_`, `toe_`, `cheek_`) | two red twin tail lamps, a small grey plate in the middle, black lower half, grey mud flaps |

**Why the deck isn't lower:** the thigh and the knee lie inside the bed. The round knee joint needs the hollow up to 51.8 mm; above it lie 1.8 mm of skin and 3.4 mm of rails and plates.

### 1.4 What still differs from the two new sheets

**Arms and head: only the nearest shape, and why:**

- **Forearm in several plates:** guard, tanks, door and louvred plate lie side by side with seams between them; the sheet's forearm is one shell round the arm. Each plate is a piece of the truck's side.
- **Elbow's axis** 3.7 % of the height lower than on the sheet: it has to clear the front wheel, which stands behind the shoulder.
- **Arms hang straight down**; the sheet's are held about 15° out from the body. The shoulder has no joint for that.
- **The points of the elbow guard** run out thinner than 0.6 mm at their very ends.
- **Head** about 17 % smaller than on the sheet, for the well in the cab.
- **Fist** 21 mm wide instead of about 25: it is one solid piece that has to fit into the door.
- **Truck side:** the rear tank ends 20 mm in front of the rear wheels, the lower door is a little narrower than the window above it (a dark strip shows behind it), and the vent on the lower cab side is gone.
- **Red lamps** lie under the soles on the robot. The step in the heel is dressed, not gone.

**Front, chest and shoulders: only the nearest shape, and why:**

- **Front axle** at 21.1 % of the length instead of 15 %: see section 1.3.
- **Foot of the windshield:** a small dark triangle stays beside each rear corner of the grille's cap, and the hood ends as a bevel under the window corners. The folded grille cap and the front half of the hood pass through there.
- **Fold across the hood:** an orange barrel at the front edge of the vent field. It can't be sunk deeper, because the two halves fold flat on each other.
- **Bumper:** the lowest 2.6 mm of the seam in the middle stay open; a longer tongue would touch an exhaust when the arms swing down.
- **Light through the seams:** none in the three-quarter views; 24 mm² in the exact side view (was 72), 20 mm² from exactly above.
- **Seen from the front, 614 mm of seams** are left (aim: 520): the outlines of the grille, the headlights and the bumper, which the sheet draws too.
- **Beside the chest:** dark plates and a round hub cover the shoulder shaft. A small open space between chest and shoulder stays, for the arm's swing.
- **Behind the exhausts** the robot shows two dark rail posts, 2 mm higher than the pipes.
- **Mirrors:** left out. They would need a stroke of their own to clear the arms.

**Rear of the truck: only the nearest shape, and why:**

- **Mudguards:** straight, with a cut-off front corner that comes down in front of the first wheel, lower part dark. The sheet's arches run further down there; that would stand out as a fin beside the ankle on the robot.
- **Deck plates:** lighter grey than on the sheet, because they are the light plates on the back of the robot's legs.
- **Side tanks:** two silver tanks a side as on the sheet, but shorter and closer together: they are the elbow guard and the outer forearm.

**The legs in numbers**, in % of the height to the fins (heights from the ground):

| | Robot sheet | Before | Now |
|---|---|---|---|
| Top of the front skirt | 61 to 62 | 66.2 | 67.3 |
| Crotch (tip of the centre plate) | 48.3 | 49.1 | 50.9 |
| Tip of the side skirt | 45.8 | 47.7 | 49.7 |
| Knee joint | 40.5 | 44.2 | 46.0 |
| Ankle joint | 9.7 | 6.7 | 6.5 |
| Wheels, middle of the lower and the upper one, in mm | | 56.3 and 97.8 | 57.0 and 99.3 |
| Shin without the wheels: widest, at the knee, at the ankle | 14.8 widest, 10.5 to 11.6 at the ankle | 17.6 from top to bottom | 13.9 widest, 12.1 at the knee, 12.1 at the ankle |
| Foot: length, width, height | 29.5, 15.7, 6.5 to 9 | 27.3, 13.5, 7.5 | 26.9, 12.1, 7.2 |
| Legs out to the side | about 11° | 15° | **11°** |

Where the lower body is only the nearest shape, and why:

- **Knee height:** the shin holds two wheels one behind the other and is as long as the truck's bed. The bed grew 8 mm, so the shin did too, and the knee sits 15 mm higher than on the sheet. The thigh kept its length (54 mm from the hip joint to the knee joint).
- **Wheels only a little higher:** 1 mm. The whole leg grew by 10 mm, but most of that is above the wheels.
- **Ankle:** a round dark disc covers the neck between shin and foot, and a wedge stands behind it; a gap stays between the foot and its heel block.
- **Thighs:** no flared lower side plates. They have to pass through the hollow in the shin.
- **Side skirts:** they hang 10° out, not about 25°: the forearms hang 2 mm beside them. They are up to 11 mm thick; in the truck they lie beside the hips under the doors, and there is no room for more.
- **Wheel pod:** its dark plate shows behind the wheels, with the four hinge arms of the mudguard and a round pivot, and it ends in a dark arch under the lower wheel.
- **Balance:** the robot tips at 17° forward, 11° back and 23° sideways. The new arms hang behind the middle; hollows in the arms and a longer heel (13 mm, with a lip) brought it back to that.
- **Knee key:** the small yellow tab of the knee lock stays visible at the knee's outer side: you push it to unlock the knee.

Where the arms and the back are only the nearest shape, and why:

- **Back panels:** 24.8 mm wide and 26 mm high (sheet: 28 × 30). The exhausts stand beside them in the truck, and the rack has to turn past the doors with the cab.

**Decided difference: the chimneys stay up.** The sheet has none, but ours keep standing upright beside the head (the user's decision, 2026-12-25). Their pipes sink 18 mm into the heat shields on the robot. This is not an open item.

---

## 2. What you need (parts list)

| Item | Qty | Spec | Where |
|---|---|---|---|
| Filament | about 460 g plus supports (solid volume 751 cm³) | PLA or PLA+ (PETG works with clearance tuning, see 3) | the truck, in one print |
| Disc magnets | **6** | 6 mm Ø × 2 mm, neodymium N35 or stronger | 3 per leg, inner faces of the rear body (2 shin, 1 foot) |
| Glue (optional) | a drop each | thin CA, only if a magnet is loose in its pocket | magnet pockets |

Magnet pockets (side A; side B is the mirror), in truck coordinates (Y back from the front bumper, Z up), on the leg's inner face at x = 0.3:

| Pocket | Y, Z (mm) | Part |
|---|---|---|
| shin upper | 204.6, 46.6 | rear body (shin) |
| shin lower | 199.0, 26.4 | rear body (shin) |
| foot | 238.6, 31.0 | foot |

Pockets are 6.2 mm Ø, 2.2 mm deep: the magnet sits 0.2 mm below the face.

**Polarity matters:** on side A (the robot's left leg) fit every magnet **north out**; on side B (the robot's right) fit every magnet **south out**. Each facing pair then attracts. Test with a loose magnet before pressing them in.

Nothing else needs buying: no pins, springs, screws or ball joints. The hip and knee locks are printed in place too.

---

## 3. Printing

The model was checked in software only; no physical test print yet. Treat the settings below as the starting point and record your results in section 11.

| Setting | Value | Why |
|---|---|---|
| Nozzle | 0.4 mm | the clearances are sized for 0.4 |
| Layer height | 0.12 to 0.16 mm | the pawl teeth (0.3 mm), detent bumps (0.4 mm proud) and 0.3 mm gaps need fine layers |
| Walls | 3 (1.2 mm) | the pawl fingers are 1.4 mm thick and must be solid |
| Infill | 20 to 25 % gyroid | stiff enough; keeps the legs light for the hip clicks |
| Seam | rear / hidden | |
| First layer | calibrated, no elephant foot (enable compensation) | elephant foot fuses the bottom joints |
| Supports | tree supports, **blocked inside every joint gap** | supports in a 0.3 mm gap fuse the joint |
| Orientation | truck upright on its wheels | the hip, knee and axle pins all lie horizontally (along X); the ankle Z pin, the exhaust arms, their rails and the pipes are vertical |

**The head prints lying face down inside the closed cab.** It needs supports under its face, and the roof hatch needs them under its inside. You can reach them once the hatch is open, so keep them out of the two hinges, the seam round the hatch and the neck. Water-soluble support is the easiest here if your printer has it.

**Clearances used (design):**

| Gap | Value | Joints |
|---|---|---|
| Pin in bore | 0.35 to 0.4 mm radial | hip pin 0.4, knee pin 0.35, twist post 0.35, abduction pin 0.35, ankle pins 0.35, hinge of the boot's side 0.35, axles 0.4 |
| Sliding faces | 0.3 mm | shin on the thigh, knee piece, ankle, toe, heel, side skirt bars and lower plates, tip of the centre plate, all hinge faces |
| Ratchet knuckle to its housing | 0.4 mm | hip knuckle in the skirt |
| Torso post in its bore | 0.3 mm | skirt |
| Torso feet, back skirt arms, waist latch | 0.25 to 0.3 mm (0.12 and 0.14 at the click bumps) | skirt |
| Shoulder shaft, link eye, door hinge, shoulder plate's post, bumper hinge | 0.2 to 0.3 mm | arms |
| Vent housing's rail, mudguard top's tongues, tank face's hinge, forearm plate, fist | 0.2 to 0.3 mm | arms |
| Chest turntable, hood hinges, grille hinge, headlight rails, windshield hinges | 0.3 to 0.35 mm | chest |
| Rear mudguard: hinge pins and knuckles | 0.3 mm (0.6 to the shin beside it in the truck) | wheel pod |
| Roof hatch, collar and head: hinge pins, neck post, helmet fins, seams | 0.3 mm (0.2 at the click bumps) | roof, head |
| Upper cab to lower cab | 0.4 mm | the seam at the hood line, round the whole cab |
| Exhaust rails and arms, the shield's lower section, pipe in its shield | 0.25 to 0.3 mm (0.1 to 0.2 at the click bumps) | exhausts |
| Fender seam | 0.17 to 0.25 mm | fender against the cab, hood, bumper and door, and the shoulder plate in its bed: the tightest seams in the print, with the two click bumps in the skirt above |
| Lock key in its channel and slot | 0.3 mm | knee lock key (bar, tooth, slots) |
| Stance dogs in their sockets | 0.32 mm | hip lock |

If your printer fuses 0.3 mm gaps, the scale-up fix is not to enlarge the whole model: increase the gap constants in `model_h.py` (`PIN_C`, the `+ 0.3` grows in the slide cutters) and rebuild.

---

## 4. After printing

1. **Remove supports** outside the joints. Check that no support is inside a gap.
2. **Free each joint in order, from the body outwards:**
   1. wheels: spin each one;
   2. hips: rock gently a few degrees each way until the pawl clicks freely;
   3. twist, abduction, knee, ankle tilt and roll: work each a few clicks;
   4. slides: shin on the thigh, ankle, toe, heel and knee piece, a little at a time; then fold the boot's side up on its hinge;
   5. exhausts: slide the lower section of each heat shield up over the upper one and back, then the whole shield up and down its rail, then push the pipe down into it and pull it up again. Swing the arms only once the sides are out;
   6. arms: slide each side all the way out (both stages, 39.2 mm) before trying to swing it, then work the elbow, the door and the bumper half. Then the shoulder: push the vent housing up, slide the mudguard's top in and out, and work the shoulder plate (lift, turn, press in). Fold the tank's silver face back a few degrees at a time, then turn the lower door, slide the forearm plate and at last the fist;
   7. skirt: slide the side skirts out **before** you lift the torso: their bars hold it down. Work the back skirt's two plates up out of the deck, then their flaps, then the waist latch with a fingertip in its two slots. Last the side skirts' lower plates and the green tip of the centre plate;
   8. chest: with both sides pulled out, lift the nose on its hinge at the foot of the windshield, a little at a time, then work the second hinge across the hood. Turn the upper cab a little each way, then all the way round. Free the grille's hinge. Slide the two headlight blocks in and out behind the grille while the nose is still down. Last the two windshield halves: push each one's upper edge forward, a few degrees at a time;
   9. roof and head: lift the hatch with a fingernail in the slot behind the black roof bar, a little at a time, until it lies flat back. Take out the supports round the head, then swing the head up by its collar, pull it 4 mm up on its post, turn it a few clicks each way, and slide the two fins out of the helmet with a fingernail;
   10. wheel pods: pull each one 3 mm out before you turn it, a little each way first, then all the way round. Then fold its mudguard in and out on its two small hinges, a few degrees at a time;
   11. knee lock keys: push each in and out a few times (inner end to unlock, outer stud to lock) until it clicks cleanly at both ends.
3. If a joint is stiff, **work it back and forth**; don't force it to the end in one go. A slide that is fused can be freed with a thin blade along the seam (0.3 mm).
4. **Fit the magnets** (see 2 for polarity): press each into its pocket flush or slightly below; add a drop of CA only if it is loose.
5. Close the truck and check the two leg halves pull together along the centre line.

---

## 5. Transformation: truck → robot

Start in truck mode on a table. Do both sides (A and B) at each step. Each stroke ends in a click, a detent or a stop. The legs and the skirt come before the chest, so the robot stands on its feet while you fold its chest. The stance is strokes 47 and 48, the head comes last: 49 to 52. Pictures: `renders/stacks.jpg` (1, 2 and 5), `renders/skirt.jpg` (7 to 20, older parts), `renders/chest_steps.jpg` (4 and 14 to 23), `renders/leg_steps.jpg` (6, 10, 24 to 32, 44 to 48), `renders/shoulders.jpg` (34 to 39), `renders/arm_steps.jpg` (33 to 43 and 47).

| # | Stroke | What moves | How | Ends with |
|---|---|---|---|---|
| 1 | Lower shields up | the lower section of each heat shield | slide it 20 mm up over the upper one | click; the arms' tops are free |
| 2 | Exhausts up | each heat shield with its pipe | slide the shield 27 mm up on its rail; the pipe sinks 18 mm into it | clicks; clear of the sides |
| 3 | Sides out | each whole side of the front: fender with the hood's side piece, bumper half, wheel, orange panel with the two silver tanks, lower cab door | pull it 39.2 mm straight out, in two stages: 27.2 on the shoulder shaft, then 12 along the shoulder pin | both stages at their end stops |
| 4 | Headlights in | each headlight block | push it 13 mm in and up on its slanting rail | click; the two lamps stand close beside the grille, one above the other |
| 5 | Exhausts in | each one on its arm | swing it 90° in behind the cab | click; it stays upright |
| 6 | Thighs | shin slides down the thigh and knee block | pull each shin 52 mm down (legs still level) | detent at the end |
| 7 | Side skirts out | hanger with its skirt | slide it 8.8 mm out on its two flat bars | captive bar ends; they leave the torso's feet: **torso unlocked** |
| 8 | Torso up | the whole torso | lift it 29 mm off the skirt on its post | the post's flange stops it |
| 9 | Stance | whole leg | slide 4.4 mm outwards along the hip pin | clear of the other leg, not locked yet |
| 10 | Hips | each leg | swing down 90° on its hip pin in the skirt | the hip pawl clicks every 15° |
| 11 | Hip lock | whole leg | push the last 1.6 mm out | the dogs drop into the skirt's sockets: **hip locked** |
| 12 | Back skirt | the two plates in the deck, each with its flap | swing each one 270° up, back and down behind its hip | click; its light grey arm reaches out behind, ready for the torso |
| 13 | Latch open | the light grey plate on the skirt's back | pull its lower end 28° out | its hook is out of the way |
| 14 | Nose up | hood, grille and headlights together | lift the front and fold it 90° up in front of the windshield | click |
| 15 | Chest turn | the upper cab with the nose on it | turn it 180° | click; the nose faces the robot's front |
| 16 | Shoulders up | each side, on the hidden shoulder link | swing the link 148° up and back; keep the side level | beside the cab; the link has left its channel, so the 12 mm stage can't slide back |
| 17 | Shoulder lock | shoulder link | push the side 2.5 mm back in | the wing on the shaft drops into its socket: **shoulder locked** |
| 18 | Waist turn | the whole torso | turn it 180° on the skirt | it is over the legs, above its seat |
| 19 | Torso down | the same | let it drop 5 mm | its feet sink into the sockets and its back lands on the back skirt's arms: **it can't turn** |
| 20 | Latch shut | the light grey plate on the skirt's back | press it back in | click; its hook holds the torso down: **it can't lift** |
| 21 | Grille | grille with the headlights | fold it 90° on its hinge at the front of the hood | click; it hangs in front of the raised hood |
| 22 | Nose down | the rear half of the hood swings down, the hood folds shut across its middle | lower the grille below the windshield | its foot slides into the skirt's front, with a tab in a groove each side: **the chest can't turn** |
| 23 | Windshield | its two halves | tilt each one 38° forward by its upper edge, on its hinge at the foot of the glass | click, against a stop; the windows stand upright, their lower edge fits round the grille's cap: the chest |
| 24 | Ankles | foot on its tongue | pull the foot 15 mm out of the shin | detent at the end |
| 25 | Wheel pods out | the plate with the two wheels and their mudguard | pull it 3 mm out on its pivot | click; its pegs have left the shin |
| 26 | Wheel pods round | the same | turn it 180° | the wheels are at the back of the leg |
| 27 | Pod lock | the same | press it 3 mm back in | click; two pegs drop into the shin: **pod locked** |
| 28 | Rear mudguards | the green mudguard on each wheel pod | fold it 118° on its two hinges, in against the shin | click; it is the shin's green outer side, and the wheels stand free beside it |
| 29 | Toes | the toe, stored inside the foot (the lower rear panel) | slide it 10.4 mm forward | detent; two light grey blocks with black between them |
| 30 | Heels | the end of the deck | slide it 13 mm back | detent |
| 31 | Boot sides | the truck's outer tail corner with its red lamp and the mud flap | fold it 90° up on its hinge | click; it stands beside the ankle as the boot's outer side |
| 32 | Knees | knee piece, behind the point of the V | slide it 22 mm up between the V's arms | click |
| 33 | Arms down | the whole arm | swing down 90° about the front wheel's axle line | click |
| 34 | Bumper halves | each half of the front bumper | fold it 180° up and round | click; flat behind the shoulder, it closes the shoulder's back |
| 35 | Vent housings up | an orange housing with black louvres, stored in the empty engine bay | slide it 14 mm up out of the shoulder | click, against its end stop |
| 36 | Mudguard tops in | the top of the arch over the wheel | slide it 17 mm in on its two tongues | click; the wheel is bare, and the piece closes the lower end of the orange shoulder |
| 37 | Shoulder plates up | the hood's side piece | lift it 2 mm forward out of its bed, on its post | click; free to turn |
| 38 | Shoulder plates round | the same | turn it 112° outwards | click; it covers the whole front of the shoulder, and its light grey band, hidden in the truck, falls towards the chest |
| 39 | Plate lock | the same | press it 2 mm back in | click; the key under it sits in the second slot: **plate locked** |
| 40 | Elbow guards | the silver face of each front tank | fold it 180° back on its upright hinge onto the rear tank | click; the orange elbow guard under it is bare, and the face's hidden side is the light grey louvred plate on the outside of the forearm |
| 41 | Forearms | the lower half of each cab door | turn it 180° on the hinge at its lower edge | click; it lies beside the tank, under the elbow: the inner half of the forearm. The window stays on the chest |
| 42 | Forearm plates | the orange plate on the front of the forearm | slide it 8.6 mm up towards the elbow | click; it covers the hollow under the elbow |
| 43 | Fists out | the fist, one solid piece | slide it 18.6 mm out of the door's end | click, against its flange |
| 44 | Side skirts flare | green side skirts | swing them 10° out | click |
| 45 | Side skirts' lower plates | the plate inside each side skirt | slide it 17 mm down out of the skirt | captive; friction |
| 46 | Centre plate | its green tip | slide it 11 mm down | click, against its shoulders |
| 47 | Arms' pose | both elbows | bend each one 15° | click; the arms are clear of the legs |
| 48 | Stance | both legs, one click each | swing each leg 11° out and roll the foot 11° in, so the sole is flat | clicks; the robot stands with its feet apart |
| 49 | Roof open | the middle strip of the cab roof and fairing | lift its front edge, behind the black roof bar, and open it 180° back | click; it lies flat behind the head |
| 50 | Head up | the head with its collar | swing it 90° up out of the cab | click; a tab on each side of the collar stops it level across the opening |
| 51 | Head out | the head on its neck post | pull it 4 mm up | click; the chin stands clear of the roof bar |
| 52 | Helmet's fins | the two long fins | slide each one 9 mm up and back out of the helmet's side | click |

Robot mode. The legs stand 11° out with the toes straight ahead, the arms hang down with their elbows bent 15°, all other joints are at zero; hips and knees are locked (knee keys stay flush through the whole transformation). Now pose (section 8).

## 6. Transformation: robot → truck

1. **Reset all poses to zero first:**
   - hip at the 90° click;
   - head facing forward; arms and elbows, twist, abduction, knee, ankle tilt and ankle roll at 0 (that takes the stance back too: legs straight down, toes forward); front skirts down;
   - **knee keys pushed flush** (locked at 0). A key left sticking out hits the shin when it slides back up.

   The truck only closes from zero; a leg that is twisted or bent will hit the torso.
2. Then reverse the strokes, last one first (52 to 1; the arms' pose and the stance, 47 and 48, are already back). The ones that must not be skipped:
   1. head: turn it to face forward, **slide the two fins down into the helmet and push the head 4 mm down on its post**, swing it down into the cab, then shut the roof hatch. The hatch only shuts over the lowered head;
   2. fists: slide each one all the way in. Forearm plates back, then the lower doors turned back up under the windows, then the silver tank faces folded forward again, the side skirts' lower plates and the centre plate's tip in, all before the arms swing up;
   3. shoulders: pull each plate 2 mm out to unlock it, turn it back 112° until it is in line with the hood, then press it down into its bed; it only goes in at its two ends. Slide the mudguard tops back out over the wheels, push the vent housings down into the engine bay, and fold the bumper halves back down;
   4. legs: knee pieces down, boot sides folded flat, heels and toes in; **rear mudguards folded back out over the wheels**; wheel pods 3 mm out, round 180° and pressed back in, so the wheels are at the front of the shin again; feet in;
   5. chest, in this order: windshield halves tilted back until they lie against the cab; lift the grille with the nose, so the hood unfolds and stands up in front of the windshield again; fold the grille up to the hood's line. The headlights stay behind the grille for now. The nose has to be up before the torso can lift or turn: its foot stands in the skirt;
   6. **pull the waist latch open** before you lift the torso, then lift it 5 mm and turn it back 180°. Without the latch open it won't lift;
   7. shoulder link: pull each side 2.5 mm out to unlock, then swing it down and leave it out;
   8. upper cab round 180°, then fold the nose down over the hood;
   9. waist latch in, then **the back skirt up into the deck**: the torso can't come down on it otherwise;
   10. legs: each one 1.6 mm in to unlock, up 90°, and 4.4 mm in;
   11. lower the torso onto the skirt, **then** push the side skirts in: their bars lock the torso down. Slide the shins up 52 mm;
   12. swing the exhausts out over the boxes, slide the headlight blocks back out, push the sides in, both stages, until the seams close, then slide the heat shields down (the pipes rise out of them) and last their lower sections. The shoulder only slides in along its pin when the link is down and lined up with its channel.

---

## 7. Joint catalogue

Strength figures are estimates for PLA (E ≈ 3.5 GPa) from the modelled sizes; confirm with a test print.

### 7.1 Click mechanisms used

| Mechanism | Geometry | Feel / strength (estimate) | Used on |
|---|---|---|---|
| **Pawl ratchet** | knuckle r 6 with 24 axial grooves (r 0.65, 15° apart); a cantilever spring finger 5.2 × 1.4 mm, about 11 to 12 mm long, with a 0.3 mm tooth; 0.3 mm seated clearance, 0.2 mm ride-over | finger force about 1.6 N at 0.2 mm (strain 0.3 %, well under PLA's limit); holding torque about 0.01 N·m. A firm, audible click | hip, knee |
| **Face detent** | 0.55 mm-radius bump standing 0.4 mm proud of one face, 0.95 mm-radius dimples in the other; 0.3 mm gap, so 0.1 mm interference | light click; holds a position against light knocks, not against load | twist, abduction, ankle tilt and roll, every slide, hip (truck lock), stance |
| **Arc groove** | a bump on the knuckle end runs in a groove cut in the outer lug | positive stop at the end of the stance slide | stance |
| **Hard stops** | stop peg in an arc groove; fan slot ends | define the range so a joint cannot be over-driven | twist (±30), abduction (0..33 slot) |
| **Magnets** | 6 × 2 mm discs, 3 pairs | hold the leg halves together in truck mode only | rear body centre line |
| **Sliding key lock** | yellow bar 2.4 × 2.2 mm through the knee block along the knee pin, with a 3.6 × 3.4 mm ribbed button flush in the knee's outer face and a 1.1 × 1.35 mm tooth 6.6 mm long; 4 slots 1.7 wide, 0.85 deep in the thigh's knee knuckle, 30° apart; 7 mm travel; detent bump at both ends. Parallel-sided tooth, so load can't push it out | holds about 0.33 N·m (tooth bending at 35 MPa), 2× the worst knee load; 3° free play | knee (0, 30, 60, 90°) |
| **Stance dog clutch** | 3 dog teeth (r 4.9 to 6.1, 20° wide, 1.5 mm proud) on the hip knuckle's outer end; 5 sockets in the skirt's outer lug face (the one at 135° bears the load). The last 1.6 mm of the stance slide engages them | about 0.15 N·m with one tooth bearing (two or three bear at 0°), 2× the current hip load; about 5° free play | hip (−45, 0, +45°) |
| **Shaft wing** | a 3 mm wide, 2.8 mm deep wing on the shaft's inner end. It runs in a keyway, turns in a chamber and drops into a socket when the side is pushed in 2.5 mm | blocks an 8° forced turn at both ends; strength not yet estimated | shoulder link |
| **Two slots** | a key under the shoulder plate drops into one of two slots in the shoulder, 112° apart: one for the truck, one for the robot | an 8° forced turn is blocked at both ends; it can only turn when it is lifted 2 mm. Bumps click at every stop, and a round head inside the shoulder keeps the post captive | shoulder plate |
| **Rail with an end stop** | the vent housing runs on a T rail in the shoulder, the mudguard's top on two tongues, the headlight block on a slanting rail behind the grille, the pipe in its shield, the shield's lower section on ribs, the fist with a flange behind the door's mouth, the helmet's fins on a T rib; bumps click at both ends | pushed 1.5 mm past their ends: blocked. Only the click holds them in between | vent housing, mudguard top, headlight, exhaust pipe, lower heat shield, fist, helmet fins |
| **Flip with two clicks** | a hinge along one edge, print-in-place, with a bump and dimples at 0 and 180° | light click only, no lock: the part lies flat against what is under it at both ends. Strength not yet estimated | front tank's face, lower door |
| **Torso seat** | a rib and two feet at the bottom of the torso's web stand 5 mm deep in sockets in the skirt's waist block, 0.25 mm clearance | blocks a 5° forced turn of the torso; numbers in section 1.2 | waist |
| **Waist latch** | the light grey plate on the skirt's back turns on a pin; its hook is an arc round that pin and reaches over a bar under the cab's floor. Two finger slots, a click when shut | a torso pulled 1.5 mm up is blocked with the latch shut and free with it open. About 5 MPa in the hook with the whole skirt and legs hanging from it | waist, robot mode |
| **Side-skirt bars** | with the side skirts in, the ends of their two flat guide bars stand over the torso's feet | the torso can't lift in the truck; free once they are out | waist, truck mode |
| **Back skirt arm** | a shelf bracket: a pin at the waist block's rear edge, its lower edge leaning on the block. The seated torso stands on it, so it can't swing back up | a 5° forced turn is blocked both ways. About 0.5 MPa under the torso's own weight | back skirt |
| **Grille foot** | the foot of the grille stands in a socket in the skirt's front, a tab on each side in a groove | blocks a 5° forced turn of the upper cab on the robot, and an 8° forced swing of the nose outwards | chest, nose |
| **Link and channel** | the shoulder's inner half has a channel that the link lies in while the side is in. Once the link has swung, it is out of line with the channel | pushing the side 4 mm back in along the pin is blocked with the arm up and down; strength not yet estimated | shoulder, 12 mm stage |
| **Stop tab** | a 1.4 mm wide tab on each edge of the collar runs in a recess in the cab and meets its ceiling when the collar is level; a 0.55 mm proud bump on each edge rides over a ridge just before both ends | pushing the raised head 8° further is blocked; folding it back only has the click against it. Strength not yet estimated | head lift |
| **Pod pegs** | two pegs on the inside of the wheel pod sit in two holes in the shin; the holes are placed so the pegs fit both ways round | the pod can only turn when it is pulled 3 mm out. Strength not yet estimated | wheel pod |
| **Hatch clicks** | the same bumps, two on each side of the roof hatch: near its hinge (shut and open) and near its front (shut) | light click; open, the hatch also lies on the cab's rear edge | roof hatch |
| **Window stop** | a nib on the middle lug of each windshield half (r 4.3) runs in a slot in the cab and meets its end when the window stands upright; the other way the block lies on the cab. A bump (r 0.65) in a dimple holds both ends | tilted 2° too far it touches, pushed 6° too far it is blocked, but by a small nib: don't pull the robot by its windows. Strength not yet estimated | windshield halves |
| **Rail and stop** | each heat shield runs on a rail on its arm, with a stop at both ends and a click | pushed 1.5 mm past its stops: blocked | exhausts |

### 7.2 Joint by joint (per leg)

| Joint | Part (parent) | Type | Axis / travel | Pin and clearance | Click | Range | Truck-mode lock |
|---|---|---|---|---|---|---|---|
| **Torso lift and turn** | `chassis` torso (skirt) | cylindrical, keyed by its feet | 29 mm up, 180° about Z at y 114, 5 mm down | post r 3.6 in a 3.9 bore; flange r 4.6 captive in the skirt; web 28 mm wide with a rib and two feet, 0.25 | none: gravity and the locks | two positions | down, under the side skirts' pins |
| Front skirt | `fskirt_` (skirt) | hinge | X through (y 101.6, z 38.0), hidden behind the plate | pin r 0.9, 0.3 | a small bump in a dimple where it hangs; the thigh pushes it up | 0 to 80 | hangs under the cab floor |
| **Centre plate's tip** | `ctip` (skirt) | prismatic | 11 mm down | a guide in the plate, 0.3 (0.24 at the click); shoulders stop it | bump and dimples at both ends | two positions | in |
| **Back skirt bracket** | `bshelf_` (skirt) | hinge | X through (y 138.2, z 54.0), 270° | 0.3 | bumps and dimples at both ends | two positions | down in the deck, under the torso |
| **Back skirt flap** | `bskirt_` (bracket) | hinge | X through (y 132.6, z 54.4) | 0.3 | light click flat in the deck; friction when it hangs 26° out | 0 to 60 more, pushed by the thigh | flat in the deck |
| **Waist latch** | `latch` (skirt) | hinge | X through (y 137.4, z 47.8), 28° | 0.25 | bump and dimple, shut | open or shut | shut |
| Side skirt | `shang_`, `sskirt_`, `sblade_` (skirt) | slide, hinge, slide | 8.8 mm out; Y hinge at (x 30.4, z 50.0), near its top; 17 mm down | two captive flat bars; hinge pin r 0.9; captive lower plate in a pocket, all 0.3 | a bump on a fin behind the hanger, dimples at 0, 10, 15 and 20° | flare 10, up to 10 more | in, behind the arm |
| **Nose swing** | `spine` rear half of the hood (upper cab) | hinge | X through (y 57.0, z 63.9), 90° up, then 180° down | knuckles r 2.3, 0.3 | bumps and dimples | up, level or down | level, as the hood |
| **Hood fold** | `hood` front half (rear half) | hinge | X through (y 29.2, z 58.4), 180° | barrel r 1.9, 0.3 | bump and dimples at both ends | two positions | flat, as the hood |
| **Chest turn** | `chest` upper cab (lower cab) | revolute, captive | Z through (x 0, y 85.5), 180° | boss r 6.5 with a coned flange, 0.35 | bump and dimples at 0 and 180 | two positions | the cab sides hold it |
| **Roof hatch** | `roof` (upper cab) | hinge | X through (y 105, z 89.5), 180° | pins r 1.5, 0.3 | bumps and dimples at both ends | two positions | shut, click |
| **Head lift** | `neck` collar (upper cab) | hinge | X through (y 99.5, z 89), 90° | pins r 1.6, 0.3 | bumps and dimples at both ends, stop tabs | two positions | down, under the shut hatch |
| **Head turn** | `head` (collar) | revolute, captive | Y through (x 0, z 79) in the truck; vertical once the head is up. It also slides 4 mm along the post, out on the robot | post r 2.6 with a coned flange r 4.4, 0.3 | two bumps in twelve dimples, every 30° | ±60; no hard stop | facing forward, in its well |
| **Helmet fin** | `fin_` (head) | prismatic | 9 mm up and back, 30° off the head's upright | T rib in a closed groove, 0.3 (0.22 at the click) | bump and dimples at both ends, stops at both ends | two positions | down beside the helmet |
| **Grille** | `grille` (front half of the hood) | hinge | X through (y 9.2, z 57.6), 90° | pin r 0.8, 0.3 | bumps and dimples at both ends | two positions | hangs down, click |
| **Headlight slide** | `lamp_` (grille) | prismatic | 12.8 mm, slanting: 11.4 in, 5.9 up | a rail on the back of the grille, 0.23 to 0.3 | bumps and dimples at both ends, stops at both ends | two positions | out, against the fender |
| **Windshield half** | `pec_` (upper cab) | hinge | X through (y 55.5, z 62.6), 38° | three lugs r 1.6 on a pin r 1.05, 0.3 (0.13 at the click) | bump and dimples at both ends, stops at both ends | two positions | leaning back on the cab, as the windshield |
| **Shoulder link** | `slink_` (cab) and `fender_` (link) | slide and swing on the shaft; the arm turns on the link's eye, which keeps the side level | X through (y 63.7, z 42.8) and (y 48, z 21) | shaft r 5.2, pin r 3.0 held at both ends, 0.3 | locks by pushing back in 2.5 mm | up and locked, or down | wing in its keyway |
| Arm swing and **shoulder slide** | `fender_` (link) | revolute, and a 12 mm slide along the same pin | X through the wheel's axle line (y 48, z 21) | pin r 3.0 held at both ends, 0.3 | a bump on the link in dimples in the shoulder every 15°; two small bumps on the pin hold the slide in | 0 to 90 forward; in or out | level, slid in |
| **Shoulder plate** | `wing_` (fender) | slide and turn on one post | Z through (x 27, y 27); 2 mm, 112° outwards | captive post r 2.6 with a head inside the shoulder, 0.3 | bumps, dimples at all four stops | pressed in, in line or turned | key in one of two slots |
| **Vent housing** | `vent_` (fender) | prismatic | 14 mm, forwards in the truck = up on the robot | T rail, 0.24 to 0.3 | bump and dimples at both ends, end stop | two positions | down, in the engine bay |
| **Mudguard top** | `crown_` (fender) | prismatic | 17 mm inwards along X | two tongues in grooves, 0.3 | bump and dimples at both ends, stops at both ends | two positions | out, over the wheel |
| Bumper half | `bump_` (fender) | hinge | X through (y 8.4, z 14.8), 180° | 0.3 | bump on the knuckle, dimples at 0 and 180° | two positions | hangs in front, as the bumper |
| Elbow | `farm_` (fender) | revolute | X through (y 88, z 22.5) | pin r 3.2 in the round dark drum, 0.3 | face detent every 15° | 0 to 90 | 0° |
| **Lower door** | `door_` (elbow guard) | hinge | X through (y 99.3, z 32.6), 180° | pin r 2.0 in a closed housing on the guard, 0.3 | face detent at both ends | two positions | shut, as the lower half of the cab side |
| **Front tank's face** | `shell_` (elbow guard) | hinge | Z (upright) through (x 47.2, y 108.8), 180° | pin r 0.9, 0.3 (0.16 at the click) | bump and dimples at both ends | two positions | shut, as the silver face of the front tank |
| **Forearm plate** | `fplate_` (door) | prismatic | 8.6 mm | two tongues in grooves, 0.24 to 0.3 | bump and dimples at both ends | two positions | in its bed under the door |
| Fist | `fist_` (door) | prismatic, held in by a flange behind the door's mouth | 18.6 mm | 0.3 | bump and dimples at both ends | two positions | in, click |
| **Exhaust arm** | `sarm_` (upper cab) | hinge | Z through (x 31.6, y 130), 90° | 0.25 | bump and dimples at both ends | two positions | out, behind the cab side |
| **Heat shield** | `stack_` (arm) | prismatic | 27 mm along the rail | 0.3 | bump and dimples at both ends | up or down | down |
| **Lower heat shield** | `sleeve_` (heat shield) | prismatic | 20.3 mm up over the upper section | ribs in grooves, 0.3 | bump and dimples at both ends, stops at both ends | two positions | down |
| **Exhaust pipe** | `pipe_` (shield) | prismatic | 18.4 mm along the shield | 0.25 to 0.3 | bump and dimples at both ends | out or sunk | out |
| Hip | `hipj_` (skirt) | revolute ratchet | X through (y 135, z 35.5), over the middle of the thigh | silver pin r 2.4 in the knuckle bore, 0.4; knuckle r 6 in a 6.4 housing; outer lug 5.6 mm thick, with a round cover 3 mm further out that closes the waist's side | pawl `hpawl_` every 15° | 0 (truck) to 90 (robot), then ±45 posing | 0° click, plus the magnets |
| Thigh twist | `tcap_` (hip yoke) | revolute, captive post | Y (robot vertical) through (x 15, z 35.5) | post r 3.0 in a 3.35 bore; head r 5.5 in a 5.9 cavity (captive) | face detent at r 10, every 15° | ±30, hard stop peg | 0° detent; the thigh is inside the shin |
| Leg out (abduction) | `thigh_` (carrier) | revolute hinge | Z (robot front-back) through (y 165.3, z 35.5) | pin r 2.0 on the thigh in the carrier tongue bore r 2.35 | face detent at r 9: 0, 11, 22, 33 | 0 to 33, fan slot stops | 0° detent |
| Thigh slide | `rbody_` on the thigh / knee block | prismatic | 52.4 mm | 0.3 sleeve | detents at both ends | two positions | in |
| Stance | hip knuckle along the hip pin | prismatic on the pin | 4.4 mm, then 1.6 mm to lock | 0.4 | arc groove | in, out, locked | in |
| **Hip lock** | dogs on `hipj_` into sockets in the skirt | dog clutch, engaged by the end of the stance slide | 1.6 mm | 0.32 | stance detent | locks at −45, 0, +45 | not used (truck held by the pawl and magnets) |
| Knee | `kneeb_` (thigh) | revolute ratchet | X through (y 187, z 45.5) | pin r 2.0 in the thigh knuckle bore r 2.35 | pawl `kpawl_` every 15° | 0 to 90 | 0° click |
| **Knee lock** | `klock_` key (knee block) | sliding key, push-push | 7 mm along X | 0.3 | detents at both ends | locks at 0, 30, 60, 90 | locked at 0, key flush |
| **Knee piece** | `knee_` (shin) | prismatic | 22 mm up behind the V | a flange either side, 0.3 | bump and dimples at both ends | two positions | down, behind the point of the V |
| **Wheel pod** | `pod_` (shin) | slide and turn on one pivot, captive | 3 mm out; X through (y 195, z 42.2), 180° | captive head, 0.3; the seam is 0.3 | bumps on the head, home and pulled out | two positions | pressed in, two pegs in the shin |
| **Rear mudguard** | `guard_` (wheel pod) | hinge | Y through (x 33.0, z 51.0), 118°; two hinges at y 171 and 221 | knuckles r 2.3 on pins r 1.0, 0.3 | bump and dimples at both ends | two positions | out over the wheels, click |
| Ankle slide | `ankle_` (shin) | prismatic | 15 mm | 0.3 | detents | two positions | in |
| Ankle tilt | `anklb_` (ankle tongue) | revolute | X through (y 231.8, z 28) | pin r 1.5 on the tongue prongs in a 1.85 bore | face detents at r 8.5: −15, 0, 15 | ±15 | 0° |
| Ankle roll | `tail_` foot (ankle block) | revolute | Z through (x 15, y 237.2) | pin r 1.5 fused to the foot in the block hub bore r 1.85 | face detents at r 10.5: −11, 0, 11 | ±11 | 0° |
| Toe | `toe_` (foot) | prismatic | 10.4 mm | 0.3 | detents | two positions | inside the foot |
| Heel | `heel_` (foot) | prismatic | 13 mm | 0.3 | detents | two positions | in |
| **Boot side** | `cheek_` (foot) | hinge | Z through (x 31.4, y 247.4), 90° | pin r 1.0, 18 mm long, in a bore r 1.35 | bump and dimples at both ends | two positions | flat, as the outer corner of the tail |
| Wheels (6) | `rwh1_`, `rwh2_`, front wheels | revolute, free | X | axle r 2.0 with retaining collar, 0.4 | none | free | free |

**What holds the weight.** The path from the torso to the feet, and the estimates for the waist and the hip pins, are in section 1.2. The robot weighs about 460 g printed with 20 to 25 % infill (4.5 N; section 1.2 uses a solid print, 9.1 N, to be on the safe side). The pawls give the 15° clicks but hold only about 0.01 N·m, so the hip and knee carry the weight on their **locks**:

| Pose | Load | Held by |
|---|---|---|
| Straight / wide stance | knee 0.006 to 0.03 N·m, pushing the knee into its straight hard stop | the hard stop (self-locking), plus the knee lock at 0 |
| Bent knee (lunge, kneel, crouch) | up to 0.16 N·m on each bent knee | knee lock (capacity about 0.33 N·m) |
| Hip, any standing pose | small: the robot's centre of mass is 7 mm from the hip pins, front to back | hip lock (about 0.15 N·m on one tooth) |
| Lifted leg (kick) | about 0.05 N·m on the hip | hip lock at +45 |

Off the lock positions (hip ±15/±30, knee 15/45/75) only the pawl holds: fine for a leg that carries no weight, not for a standing pose.

---

## 8. Posing

Values are in degrees, per leg. **The robot stands with twist 0, abd 11, ank_z 11, arm 0 and elbow 15**; a preset that does not name a joint leaves it there. In the viewer, open robot mode and use **Pose the robot**: the sliders snap to the clicks; choose Both sides / Robot left / Robot right and the presets. 🔒 next to a value means that joint is locked there; off a lock position the viewer shows the joint unlocked (leg slid in, knee key out). "Show the hip and knee unlocked" shows the unlocked state at any angle.

**How to pose with the locks** (`renders/locks_viewer.jpg`, `renders/locks_section.png`):
- **Knee:**
  1. push the yellow key's inner end (inside of the knee, a fingernail or a pen tip) until it clicks out, 7 mm, on the outer side;
  2. bend the knee: it clicks every 15°;
  3. at 0, 30, 60 or 90° push the stud back flush: locked.
- **Hip:**
  1. set the twist to 0 (or the legs out 11° or more);
  2. slide the leg 1.6 mm in along the hip pin: unlocked;
  3. swing it: it clicks every 15°;
  4. at −45, 0 or +45° slide it back out: the dogs drop into their sockets, locked. It won't slide out between lock positions.

| Joint | Positive direction | Range | Clicks |
|---|---|---|---|
| hip | leg forward | −45 .. +45 | every 15; **locks at −45, 0, +45** |
| twist | toe out | −30 .. +30 | every 15 |
| abd | leg out to the side | 0 .. 33 | every 11 |
| knee | shin back (bend) | 0 .. 90 | every 15; **locks at 0, 30, 60, 90** |
| ank_x | toe up | −15 .. +15 | every 15 |
| ank_z | roll (+ keeps the sole flat with the leg out 11°) | −11 .. +11 | every 11 |
| fskirt | front skirt up | 0 .. 80 | none; follows the thigh by itself |
| bskirt | back skirt up | 0 .. 60 | none; follows the thigh by itself when the leg goes back |
| sskirt | side skirt out, beyond its 10° flare | 0 .. 10 | at 0, 5 and 10; follows the thigh by itself |
| arm | arm forward | 0 .. 90 | every 15 |
| elbow | bend | 0 .. 90 | every 15 |
| head | turned to the robot's left | −60 .. +60 | every 30; nothing stops it there, but past 60° the ears come close to the open roof and may rub |

**Presets:**

All presets are collision-checked and the legs sit on lock positions, so the toy holds them.

| Preset | Values (robot left / right) |
|---|---|
| Wide stance | abd 22/22, twist 15/15, ank_z 11/11, arm 45/45, elbow 30/30. The ankles roll only 11°, so the soles stand 11° off flat |
| Legs straight | all 0: legs together, toes forward, arms hanging. Also the pose to fold back from |
| Lunge | legs straight, then hip 45/0, knee 90/0, ank_x 0/−15, arm 60/45, elbow 0/30 |
| Kneel | legs straight, then hip 45/0, knee 90/0, ank_x 15/0, arm 60/30, elbow 0/60 |
| Deep crouch | legs straight, then hip 45/45, knee 90/90, ank_x 15/15, arm 75/75 |
| Kick | legs straight, then hip 45/0, knee 0/0, ank_x −15/0, arm 60/45, elbow 0/30 |
| Arms forward | arm 90/90 |
| Guard | arm 30/60, elbow 60/30, head 30 |

**Posing limits (measured):**
1. **Arms first.** The fists hang beside the thighs. With the arms hanging straight down the legs can stand 0 to 22° out, the hips swing over their whole range and the knees bend to 75°, but the legs can't twist. Swing the arms 30° or more forward before you twist a leg or bend a knee right up.
2. **Toes straight before the legs come together:** with both legs at 0 and the toes turned in, the feet meet.
3. **Twist needs the legs apart:**
   - legs straight down: one leg twists −20..+30; both together only −10..+10;
   - legs out 11°: one leg the full ±30, both together −25..+30;
   - legs out 22° or more: the full ±30, one or both legs.
4. **Twist with a hip forward** (legs out 11°): toe-in only with the hip at 0 or back; with the hip forward the thigh hits the skirt's middle. Toe-out goes everywhere. From the robot's stance (toes straight) every leg joint moves freely over its whole range.
5. **Ankle:** every tilt goes with every roll; all nine clicks are clear.
6. **Balance:** the centre of mass (y 141.8) is over the feet (y 94 to 171), so the robot stands on its own. It tips at 17° forward, 11° back and 23° sideways.
7. **Every leg joint at its extreme at once** clashes (the legs cross, or the feet hit the shins).
8. **Return to zero, knee keys flush, before folding back to truck** (section 6).

---

## 9. Moving parts (per leg, side A; side B mirrors)

```
waist        skirt: waist block, both hip pins, post bore, sockets for the torso's feet, centre plate
├── fskirt_      front skirt (hinge)
├── ctip         green tip of the centre plate (slide)
├── bshelf_      back skirt bracket: its arm carries the torso's back (hinge, 270°)
│   └── bskirt_      back skirt flap (hinge)
├── latch        waist latch (hinge, 28°)
├── shang_       side skirt hanger (slide); its bars lock the torso down in the truck
│   └── sskirt_      side skirt (hinge)
│       └── sblade_      its lower plate (slide)
├── chassis      torso frame: the web, rib and two feet, with the lift-and-turn post
│   └── cab          lower cab: floor, door bases, lower back, bar for the waist latch (fixed to the torso frame)
│       ├── chest        upper cab with the louvred rack = the robot's back; roof edges with the black lamp bar (turns 180°)
│       │   ├── roof         roof hatch: middle of the roof and fairing (hinge)
│       │   ├── neck         collar with the neck post (hinge)
│       │   │   └── head         head (turns on the post, slides 4 mm up on it)
│       │   │       └── fin_         long fin of the helmet (slides 9 mm up and back)
│       │   ├── pec_         windshield half = one side of the chest: window, frame, brow and chin in one block (hinge, 38°)
│       │   ├── sarm_        arm of one exhaust (hinge, 90°)
│       │   │   └── stack_       heat shield, upper section (slides 27 mm on the arm's rail)
│       │   │       ├── sleeve_      heat shield, lower section (slides 20 mm up over it)
│       │   │       └── pipe_        exhaust pipe (slides 18 mm in its shield)
│       │   └── spine        rear half of the hood, the swing arm (hinge at the foot of the windshield)
│       │       └── hood         front half of the hood (hinge, folds shut behind the grille)
│       │           └── grille       grille = the abs (hinge, 90°)
│       │               └── lamp_        headlight block with two lamps (slides 13 mm behind the grille)
│       └── slink_       shoulder link (slide, swing, lock)
│           └── fender_      shoulder and upper arm: mudguard, orange shoulder body, grey upper arm, round dark elbow drum (12 mm slide, arm swing)
│               ├── fwh_         front wheel
│               ├── wing_        shoulder plate: the hood's side piece (lifts, turns 112°, presses in to lock)
│               ├── crown_       top of the mudguard (slides 17 mm in)
│               ├── vent_        vent housing with black louvres (slides 14 mm)
│               ├── bump_        half of the front bumper (hinge)
│               └── farm_        elbow guard with its two points, both silver tanks' bodies, the elbow's pin (elbow)
│                   ├── shell_       silver face of the front tank = louvred plate outside the forearm (hinge, 180°)
│                   └── door_        lower half of the cab door = inner half of the forearm (hinge, 180°)
│                       ├── fplate_      forearm plate (slides 8.6 mm)
│                       └── fist_        fist, one piece, closed and empty (slides 18.6 mm)
├── hpawl_       hip pawl (spring finger)
└── hipj_        hip yoke: toothed knuckle, plate, twist post
    └── tcap_    twist carrier (turns under the plate)
        └── thigh_   thigh on its dome (leg-out hinge), knee knuckle
            └── kneeb_   knee block (knee hinge)
                ├── kpawl_   knee pawl
                ├── klock_   yellow knee lock key (slides along the knee pin)
                └── rbody_   shin: green rear-body half (thigh slide)
                    ├── pod_     wheel pod: plate with the rear wheels (turns 180°, presses in to lock)
                    │   ├── rwh1_, rwh2_  rear wheels
                    │   └── guard_   rear mudguard = the shin's green outer side (hinge, 118°)
                    ├── knee_    knee piece (slides 22 mm up)
                    └── ankle_   ankle tongue (slide)
                        └── anklb_   ankle block (tilt)
                            └── tail_   foot (roll)
                                ├── toe_    toe, stored in the foot (slide)
                                ├── heel_   heel (slide)
                                └── cheek_  outer side of the boot (hinge, 90°)
```

Each part is one connected solid (checked).

---

## 10. Checks

Run `python pose_check_h.py` (about 1.5 min with `NP=4` on 4 cores; `--quick` leaves out the neighbour sweeps and limits). It writes `renders/pose_report.txt`. Results for the current version:

| Check | Result |
|---|---|
| Transformation sweep (52 strokes, 12 samples each, 0.3 mm³ tolerance) | all clear; only the hip pawls ride over their teeth as intended (0.33 mm³, stroke 10) |
| Static overlaps in every stroke pose | none |
| Joint gaps, truck | torso to skirt 0.21 at the feet; skirt hinges 0.30; centre plate's tip 0.24 at its click; knee piece 0.30; back skirt bracket 0.14 at its click, flap 0.17 at its click, 0.30 elsewhere; waist latch 0.12 at its click, 0.25 to the bar; windshield halves 0.13 at their click (0.12 on the robot), 0.3 elsewhere; hood hinges 0.30 (the folded hood halves lie 0.20 apart on the robot); grille hinge 0.25, its foot in the skirt 0.24; headlight rails 0.22 at their click; exhaust arm 0.25, heat shield 0.19 and pipe 0.18 at their clicks; shoulder link 0.30; shoulder plate, bumper half, mudguard top and vent housing 0.19 each at their clicks; front tank's face 0.16 at its click, 0.25 elsewhere; back rack to the cab side 0.25; elbow 0.29; lower door 0.29; forearm plate 0.24; fist 0.20 round its click bump; helmet fins 0.22 and lower heat shield 0.19 at their clicks; fender to cab 0.24; forearm plate 0.24 at its click bump; roof hatch and collar 0.21 at their click bumps; head on its post 0.29; chest turntable 0.30; hip 0.40; rear mudguard 0.30 at its hinges, 0.60 to the shin in the truck and 0.33 on the robot; all others 0.20 to 0.40 |
| Seams | the tightest gaps between moving neighbours in truck mode are four click bumps: waist latch 0.12 mm, windshield halves 0.13, back skirt bracket 0.14, front tank's face 0.16. In the rear body nothing is closer than 0.18 (the click of the wheel pod). Then come 0.18 to 0.22 mm between the new front pieces: bumper to headlight, shoulder plate in its bed, plate to hood middle. They don't touch, but look there first if a print fuses |
| Connectivity | all 52 checked parts (one of each left and right pair, 100 in all) are single solids |
| Ground clearance, truck | 4.3 mm under the rear body, the feet and the toes |
| Wall thickness, rear body and legs (rays, 1 mm limit) | a few thin spots are left: knee block 0.7 mm beside its pawl, mudguard 0.75 to 0.95 over its hinge knuckles, front skirt's hinge 0.8, side skirt 0.6 to 0.85 round its hinge and at its lower plate's pocket, edge of the toe's drawer 0.97, wheel hub flange 0.98. All others are at least 1 mm |
| Wall thickness, everything changed in stage 3 (rays, 0.6 mm limit) | thinner in places, all edges or skins beside a sound wall: ends of the elbow guard's points (138 mm², running out to nothing), back of the front tank's face behind its lines (0.5 to 0.6, 163 mm²), lower door round the forearm plate's groove (49 mm², 0.2 to 0.4), shoulder's hidden corners (139 mm²), heat shield's edge (65 mm², 0.3 to 0.5), foot behind the ankle (0.5, 183 mm²), back skirt bracket (0.5, 138 mm²), roof hatch over the head (min 0.29, 16 mm²), a sliver on the mudguard's yellow corner (24 mm², 0.07). Fist, forearm plate, lower heat shield, helmet fins, heel and lower side skirt plate: nothing under 0.6 |
| Each joint swept over its range (one side) | hip, leg out, knee, ankle, front, side and back skirts, arm, elbow and head clear; twist: see limit 3. From the stance as well: all clear |
| Gap to the parent at every click | 0.25 to 0.32 mm; a lifted front skirt passes its small stop bump with 0.06 mm; the elbow keeps 0.28 mm at every click from 0 to 90° |
| Each joint swept with its neighbours at their ends | clear, except the limits listed in section 8 |
| Knee lock | locked at 0/30/60/90: 0.30 mm gap, 3° free play, an 8° forced turn is blocked; unlocked, the knee sweeps 0..90 freely |
| Shoulder lock | an 8° forced turn is blocked in truck and robot mode |
| Shoulder slide | pushed 4 mm back in along the pin: free while the link lies in its channel, blocked once it has swung, with the arm up and down |
| Shoulder plate | pressed in, an 8° forced turn is blocked both ways, in truck and in robot mode; lifted, it turns freely, and its captive head stops it. Only its click keeps it pressed in |
| Vent housing, mudguard top, headlight, exhaust pipe | pushed 1.5 mm past their ends: blocked. Between the ends only their clicks hold them |
| Front tank's face, lower door | held by their clicks only, at both ends |
| Fist, lower heat shield, helmet fins | pushed 1.5 mm past their ends: blocked, in the truck and on the robot |
| Torso on the skirt | seated, a 5° forced turn is blocked both ways, in the truck and on the robot. On the robot, pulled 1.5 mm up: blocked with the latch shut, free with it open. In the truck, lifted 16 mm: blocked with the side skirts in, free with them out |
| Back skirt | its arm under the torso, forced 5° up or down: blocked |
| Chest | an upper cab forced 5° round is blocked both ways in the truck and on the robot |
| Nose | down on the robot, an 8° forced swing outwards is blocked by the skirt; inwards it rests against the cab. Only its clicks and the grille's own weight keep it from being lifted out |
| Windshield halves | leaning back they lie on the cab: a 6° push further in is blocked. Upright, a 6° push further forward meets the stop nib and the cab's floor (19 mm³ of contact); a click holds them against falling back |
| Stacks | pushed 1.5 mm past either stop on the rail: blocked. A click holds the arm in and out |
| Estimates for the waist and hips | section 1.2, `renders/waist_report.txt` |
| Head | raised, pushed 8° further up: blocked; pulled 1.5 mm off its post: held by the flange. Only the click holds it against folding back down |
| Roof hatch | open, pushed 8° further back: blocked; shut, pushed 4° in: blocked. Clicks hold it open and shut |
| Hip lock | locked at −45/0/+45: 0.32 mm gap, just under 5° free play (2° forward at +45), an 8° forced turn is blocked; unlocked (leg slid in), the hip sweeps ±45 freely |
| Presets | all eight clear |
| Balance (robot) | centre of mass y 141.8, 155 mm up, over the feet (y 93.7 to 171.1); it tips at 17° forward, 11° back, 23° sideways. The torso, held by nothing else, leans 10° back before it tips (4° in the first version of the new arms, 21° with the older ones) |
| Truck exterior | 256 × 102 mm, 92 mm high to the roof, 107 mm to the exhaust tops. Marks of the transformation at the front: the seam down the middle of the windshield and the bumper; the fold across the hood in front of its vent field; the outlines of the grille and the headlights; the hood's two long creases; two seams across each mudguard, in the bends of the arch. On the deck: two ribbed plates with a two-fingered grey bar between them. On the sides: the seam between window and lower door, the upright hinge between the two silver tanks, the seam between the two sections of the heat shield. At the back: the seam between the two leg halves, the outer tail corners with the outer lamps and the mud flaps (the boots' sides), the black lower half (the toes), and the round pivot of the wheel pod between the rear wheels |

Renders:
- `renders/legs.jpg`, `renders/feet.jpg`, `renders/waist.jpg`: the legs, the feet and the waist beside the new robot sheet, before and now;
- `renders/leg_steps.jpg`: the legs and the skirt folding, step by step;
- `renders/legs_steps.jpg`: the strokes of the older legs;
- `renders/legs_joints.jpg`: joint close-ups;
- `renders/legs_poses.jpg`: the presets;
- `renders/truck_front.jpg`: the truck's front beside the new truck sheet, before and now;
- `renders/truck_proportions.jpg`: the whole truck beside the new sheet, before and now; `renders/truck_seams.jpg`: the version before that;
- `renders/skirt.jpg`: the skirt beside the robot sheet, before and now, and step by step;
- `renders/shoulders.jpg`, `renders/arms.jpg`, `renders/back.jpg`: the shoulders, the arms and the back beside the new robot sheet, before and now; `renders/arm_steps.jpg`: the arm folding, step by step;
- `renders/joints_hidden.jpg`: how the shoulder and elbow joints of the previous arms were covered;
- `renders/fists.jpg`: the older fists that folded in two (now one piece, see `renders/arms.jpg`);
- `renders/chest.jpg`: the chest beside the new robot sheet, before and now, at the same scale and angles, and from the other side, above and below; `renders/chest_steps.jpg`: the chest folding, step by step;
- `renders/stacks.jpg`: the stacks from truck to robot;
- `renders/head.jpg`: the head beside the new robot sheet, before and now;
- `renders/truck_rear.jpg`: the truck's rear beside the new truck sheet, before and now;
- `renders/robot_step18.jpg`: the robot beside the new robot sheet, before (older than both new sheets) and now;
- `renders/robot_step17.jpg`: the robot before the new arms and head;
- `renders/robot_step16.jpg`: the robot before the new legs, skirt and feet;
- `renders/robot_step15.jpg`: the robot before the new truck front and shoulders, beside the sheet of that time;
- `renders/robot_step14.jpg`: the robot with the new arms and the older legs;
- `renders/robot_step13.jpg`: the robot with the new chest and the older arms;
- `renders/robot_step12.jpg`: the robot with the V collar and orange lapels, beside the older sheet;
- `renders/robot_step11.jpg`: the robot with the chest that looked like a face;
- `renders/robot_step10.jpg`: the robot with the small split windshield and the headlights in a V;
- `renders/robot_step9.jpg`: the robot before the split windshield, the working skirt and the shoulder stacks;
- `renders/covers.jpg`: the cover plates, before, half-way and after (the chest side plates, belly plate and plug covers in it are gone now);
- `renders/legs_way_round.jpg`: the lower legs, before and after, and the wheel pod turning;
- `renders/robot_step8.jpg`: the robot before the wider wings, the turned legs and the covers;
- `renders/robot_step7.jpg`: the robot before the layered shoulders;
- `renders/robot_step6.jpg`: the robot before the locking shoulder wings;
- `renders/robot_step5.jpg`: the robot before the grille chest;
- `renders/robot_step4.jpg`: the robot before the head step;
- `renders/robot_step3.jpg`: the robot before the chest step;
- `renders/locks_section.png`: cross-sections of both locks, step by step;
- `renders/locks_viewer.jpg`: the locks in the viewer.

`legs_steps.jpg`, `legs_poses.jpg`, `legs_joints.jpg`, `legs_snaps.jpg`, `legs_expanded.jpg`, `legs_way_round.jpg`, `knee_visible.jpg`, `locks_section.png` and `locks_viewer.jpg` show older legs. The hip, knee, twist, leg-out and ankle joints and both locks in them are still built the same way; thighs, knee caps and feet look different now. `fists.jpg` and `joints_hidden.jpg` show older arms. `skirt.jpg` shows older parts throughout; the way the skirt folds is still the same. In the pictures beside the sheets, "Before" is the model as it was before the two new sheets.

---

## 11. Change log and tracking

| Date | Change | Checked |
|---|---|---|
| 2027-01-02 | **Longer arms, new hips and skirt, gunmetal mechanics** (user: hips and skirt like the pictures, refine the rest, arms and folding may change) | New: `arms3_i.py`, `hips2_i.py`, `trim2_i.py`. One new part a side (`tank_`) and one new step (43): 95 parts, 63 steps. Hip boxes, belt, long centre plate, side plates, packs, lower back; clean flanks beside the grille; stronger shoulder link; second silver tone darker | All tests on the finished model: 46 + 48 + 1 separate bodies; nothing meets through the whole fold but the known grazes (up to 0.33 mm³) and the claws with a foot turned fully in; every part held; the new slide clicks at both ends; 25.9 MPa at most but for the headlight blocks (see limits), shoulder link 18 (21.6 before); balance as before. Nothing test printed |
| 2027-01-02 | **Slim arms, V-shaped chest, waist and back, mechanical legs, side window at the windshield** (user's request with four pictures) | New: `arms2_i.py`, `torso2_i.py`, `legs2_i.py`. Forearm narrower and tapered, with fins and ribs; the upper arm shows; band, lamps and flanks below the windows; windows with rounded corners; shoulder blades, drum and spine at the back; plates, pistons and springs on thighs and shins; the cab's side window 20 mm further forward. Same 62 steps, same joints | All tests on the finished model: 44 + 48 + 1 separate bodies, nothing meets through the whole fold but the known grazes (up to 0.33 mm³) and the claws with a foot turned fully in, every part held, clicks as before, 25.9 MPa at most but for the headlight blocks (see limits), balance as before. Nothing test printed |
| 2027-01-02 | **One bonnet, one cab side, one forearm** (user's request: they looked like attached pieces) | New `smooth_i.py`: bonnet as one folded surface, plain door, cab side in one plane, one front plate across the forearm, the tank ends at the wrist. Same 62 steps, same 93 moving parts. All tests run again on the final model. 3D Builds project updated, all files matching. Nothing test printed |
| 2027-01-01 | **The gauntlets' side panels stay flat, the cab is closed round its windows** (user's request) | The panel is one piece with the forearm; its swing, the front plate and both hinges are gone: 62 steps (64 before), 93 moving parts (97). Round the windows: lid over the trench between roof and side wall, filler beside the lamp bar, solid pillar behind the windshield down to the door, side glass nearly flush, rear corners cut as one arc with a wall behind. New `free_i.clear`: every new panel against every part in the steps of the final check. All tests run again on the final model. 3D Builds project updated, all files matching. Nothing test printed |
| 2027-01-01 | **Rectangular glass, wipers on the green plates, the truck closed into one body** (user's request) | New: `body_i.py`. Every opening measured with rays and points; each is closed by a panel on the part next to it: bed sides and front wall on the mudguard, deck up to the cab, deck seams, cab sides with rectangular windows, rear corners and roof, arch behind the front wheel. Same 64 steps, same 97 moving parts, same print sizes. First wipers (two silver arms each) turned down, back to one slim black arm. Found and mended on the way: see the table of problems (side wall on the shin 39 MPa, panels that met their neighbours between the sampled positions, the build's memory). All tests run again on the final model. 3D Builds project updated, 395 files, all matching. Nothing test printed |
| 2027-01-01 | **Folding gauntlets, covered back, new skirt, cleaner truck** (user's list of eleven points, then five more with three pictures, then the chest back as before) | 64 steps (53 before), 97 moving parts. New: `hands_i.py` (folding side panel and front plate, hands with a 5 mm hole), `exhaust_i.py` (all four exhausts plugged by hand, the back plate over the shoulder shafts), `skirt_i.py`, `mech_i.py`, `core_i.py` (the core parks under the truck), `truck_i.py`, `free_i.py`. Chest: no wipers, no peak on the truck's roof, plates and decks close the gaps. Turned down on the way: exhausts crossed on the back, a thick gauntlet block, a tilted chest. All tests run again: 48 and 48 separate bodies, nothing comes off but exhausts and core, every step and pose clear but two grazes of .2 mm3 and the known claw contact; `print/` holds the files of this model (the export works part by part now, it ran out of memory before). 3D Builds project: 97 parts within .006 mm, 399 files, all matching. Nothing test printed |
| 2027-01-01 | **Angular chest, compact shoulders, shorter cab** (user's request with four pictures) | `doors_i.py`: doors to 16° (9° before), a V-shaped brow over them, facets, straight-cut window corners, four lamps with a raised block between them. `cube_i.py`: the shoulder is a 41 mm block, the upper arm free. `compact_i.py`: the front stands 9 mm further back, narrower door, thinner torso. New click places for the mudguard and the backpack |
| 2027-01-01 | **Chest doors, cover, removable core, soles, exhausts** (user's request with five pictures, then two more for the core's place) | `doors_i.py`: the windshield halves are doors (closed without a gap in the truck, 9° V on the robot, 95° open), thicker upper and lower borders with a notch for the abs, the light bar with the front of the roof as the cover of the head's gap, a core of our own design right behind the doors. `heels_i.py`: the flat panel behind each foot is the sole now, the back of the foot is sculpted. `shoulders_i.py`: the shoulder exhausts' curve points back, the rear pipes sink 9 mm. **The user found a collision I had missed** (headlight against windshield, in the nose's step): the old check looked every 4° only. New fine check, `fine_i.py`: every 0.6 to 1.2 mm of the fastest point, all pairs, left against right too, and all posable joints every 2 to 3°. It found and I removed: folded hood against the arm, hood edge against the arm, grille against the waist, cover against the chin, shin against the new heel strips |
| 2027-01-01 | **New shoulders after the user's pictures** (`shoulders_i.py`, see above). 46 steps (44 before): the shoulder plates no longer fold, and three short steps move a **second exhaust** a side from the side tank to the shoulder. 91 moving parts as before (two fewer panels, two more exhausts). The hood lost its side hinges and their pockets. | all tests run again: every step, joint and preset pose clear, nothing comes off but the two exhausts that are meant to, 41 and 50 separate bodies, new exhaust 21 MPa, shoulder 17 MPa, cap and mudguard 5 MPa; 3D Builds project: 91 parts, within 0.006 mm. Nothing test printed |
| 2026-12-31 | **Cheeks as solid blocks; neck and collar after the sheet.** The cheek was one slanted plane: now a front face, a corner and a side with a beam. The mask folds back along the jaw. New neck and collar (see above). | all tests run again: every step and pose clear, nothing comes off, 41 and 50 separate bodies, head 11 MPa, neck 4 MPa; 3D Builds project: 91 parts, within 0.006 mm. Nothing test printed |
| 2026-12-31 | **Head after the user's own sheet**, 4 % larger. New from crest to nape (see above); orange rings on the neck. The windshield is now hollowed round the head too. | all tests run again: every step and pose clear, nothing comes off, 41 and 50 separate bodies, head 11 MPa; 3D Builds project: 91 parts, within 0.006 mm. Nothing test printed |
| 2026-12-31 | A revision of the head was tried and undone at the user's request (commit 582917e: middle horns part of the front crown, side horns one piece with ear and cheek, level mask edge). | restored byte for byte |
| 2026-12-31 | **New head after a picture, white and silver, longer exhausts.** Folding and joints unchanged.<br>• helmet from scratch: brow band, two pegs, ribbed crest that widens between the eyes, box ears with spikes, one-piece cheek guards, plain mask with a V-shaped upper edge;<br>• yellow and gold became white, the thighs white, dark and black structure silver; black only on tyres, glass and in hollows;<br>• exhaust pipes 14 mm longer. | all tests run again: every step and pose clear, nothing comes off, 41 and 50 separate bodies, balance as before (Lunge tips at 8.4°, Kneel 6.9°), head 13 MPa; 3D Builds project: 91 parts, 375 own files, states within 0.006 mm. Nothing test printed |
| 2026-12-31 | **Two crown antennas, less white, more colour.** Folding and joints unchanged.<br>• two swept antennas rise from the crown beside the crest;<br>• light silver on the robot down from about a quarter of what one sees to about a tenth, and a darker silver: orange thighs and ankle plates, green shoulder bands, skirts and gauntlets, gold knees and belt (`paint_i.py`). | all tests run again: every step and pose clear, nothing comes off, 41 and 50 separate bodies, stress as before (head 2 MPa); 3D Builds project: 91 parts, 391 own files, the states checked are within 0.006 mm. The antennas' first tips came within 0.02 mm of the windshield and would have fused to it; pulled back, now 0.17 mm. Nothing test printed |
| 2026-12-31 | **Joints hidden further, helmet a hybrid of the old one and a new reference.** Same robot, same 44 steps, 91 moving parts (89 before: two hood links more).<br>• the hood's middle folds on two links that lie flush in its surface: no scoops, no eyes;<br>• the side panels' eyes all under the hood's middle, their opening filled by an inlay; lips and tongues under the seams;<br>• wider flush roof hatch, one dark centre post, bumper and headlights part at the corner's edge;<br>• deck hinges: flat rails instead of round barrels;<br>• helmet: tall crest with level slats, two block ridges, pointed ear blades, hard brow. | every step and pose clear; nothing comes off (the test found the side panels' pins cut away by mistake; put back); 41 and 50 separate bodies; no part above its former stress; the new links 22 MPa. The 3D Builds project shows it too: 91 parts, 399 own files, eight states within 0.006 mm. Nothing test printed |
| 2026-12-30 | **New truck front (`front_i.py`), same robot, same 44 steps.** Lower cab with a raked windshield, front as wide as the rear, flat hood without visible hinges, wrap-round headlights, new bumper, clean exhaust shields. Clicks moved to the new hinges. The 3D Builds project shows it too: 89 parts, 299 bodies, checked in seven states (all within 0.008 mm). | every step and pose clear; nothing comes off; 39 and 50 separate bodies; stress as before except the two spots in the table above, both fixed. Nothing test printed |
| 2026-12-30 | **Study for a new truck front** (`front_study.py`, `renders/front_study.jpg`): lower (roof 83 mm instead of 92), wider (122 instead of 116), windshield leaning 52° from upright (38 before) with 23 % more glass, hood of a few large flush planes, tall proud grille, headlights that wrap round the corners. Reasons: the front of model I shows eleven parts, three rows of hinge knuckles, a slot over the grille and gaps at the foot of the windshield. | outer shapes only, does not fold yet; room for the lower head checked by numbers (the lower cab is hollow down to z = 34) |
| 2026-12-30 | 3D Builds project with its **Fold it** (44 steps), **Pose it** and **Color swap** tabs rebuilt for the two-print model: 89 parts, 293 bodies. New parts `pec` (one-piece windshield), `lbar` (light bar) and `bumpb` (right half of the bumper, with files of its own); 19 fused parts are gone. The head turns with one joint, `head_turn`. | the project's own kernel places all 89 parts within 0.008 mm of the model in six positions, only click bumps overlap; 481 of 512 files, all matching |
| 2026-12-30 | **Model I: two prints, new head and neck.** 44 steps, 89 moving parts (51 and 108 before).<br>• **the rule** at the top of the Model I section: fuse what need not move, print every joint in place, as few pieces as possible, click at every rest;<br>• 19 parts fused into their neighbours (`merge_i.py`), clicks at the rests (`snap_i.py`), two print-in-place halves joined by one snap at the waist, four magnets (`print_i.py`, `print/`);<br>• both windows in one piece, a smaller grille with slats in one piece;<br>• the roof's light bar folds away behind the windshield, so the face shows;<br>• new head in flat planes, 26 mm deep (17 before), its face one folded surface from the nose to the jaw, on a real neck; head, neck and collar swing out as one; the turntable is upside down to make room (`head_i.py`);<br>• exhausts in one piece on one slide, with a stronger hinge. | all steps, joints and poses clear but for click bumps and the claws (as before); nothing comes off; nothing touches in either print; seven of eight poses stand; `renders/model_i_tests.txt`. Not printed |
| 2026-12-30 | **Model I: larger windows, smaller grille, and pins and stops that were missing.** Folding unchanged, 51 steps.<br>• the grille's top 5 mm lower, the windows full rectangles with 40 % more glass; the hood's rear edge is cut back for them;<br>• the test of what holds each part corrected; two hinge pins, eight stop pegs and the backpack's tongues added (`stops_i.py`). | all steps, joints and poses clear but for click bumps and the claws; no part comes off by the corrected test; stress and balance as before; `renders/model_i_tests.txt`; not test printed |
| 2026-12-30 | 3D Builds project and its **Fold it** tab (51 steps), **Pose it** and **Color swap** tabs brought up to the new chest and back. New parts `pack` (backpack) and `visor` (roof's front edge); the two window panels are no longer mirror images, so `pec_B` has its own file. | the project's own kernel rebuilds seven states within 0.006 mm of the model, no overlaps; 510 of 512 files |
| 2026-12-30 | **Model I: new chest, abs, waist sides and back.** 51 steps.<br>• rectangular windows in thin panels (3.4 mm) that open 32° in a V, with a fixed, closed chest behind them (`chest_i.py`);<br>• the grille's straight slats in four slightly raised groups: a grille with a hint of abs;<br>• the headlight blocks swing back and close the sides of the waist; metal plates, two rams and a green belt on the lower back and hips;<br>• the vents, their middle block and the exhausts are one part that slides 9.8 mm in; the roof hatch's front edge folds back onto it: the back is flat | all 51 steps, every joint and pose clear but for click bumps and the claws (see limits); no part comes off; stands in all poses but Kick; stress at most 25 MPa but for the hip pin's root (27) and the back skirt's small arms (26); `renders/model_i_tests.txt`; not test printed |
| 2026-12-30 | **Model I: legs, hips, shoulders and arms new; tested throughout.** 46 steps.<br>• folding sculpted legs with calves and heels, hips and skirt that cover the joints (`legs_i.py`, `hips_i.py`);<br>• shoulders that fold over themselves, riveted band, silver upper arm, flared gauntlet (`arms_i.py`);<br>• stronger shoulder, hip and knee, real pins in the calf hinges, poses that stand | `renders/model_i_tests.txt`: folding, holding, balance, stress, walls. Not printed |
| 2026-12-26 | 3D Builds project and its **Fold it** tab rebuilt for the 52 strokes, with the new legs, arms, head and side skirts. New parts `sleeve_` (lower half of the exhaust's heat shield) and `fin_` (helmet fin), each with its own slide; `fing_` is gone, the fist is one plain closed part. The head has a second movement there (4 mm up on its post), the tank's face turns on its upright hinge (joint `tank_face`). Side B of the front bumper keeps its two own files. The "Try it" idea is out of the page's menu, because it was cancelled | project: 303 bodies, all 100 parts placed as in the model in 30 poses and 30 moments of the tab (worst 0.0004 mm), no overlaps found in the quick look as truck and as robot; joints of the tab against the model: worst 0.0003 mm or degrees over all 52 strokes; live files the same as the local ones (407). The project's own exact check over every joint's whole range was not run there; the sweep of the model covers the folding |
| 2026-12-26 | **Texts, pictures and page for stage 3.** This guide (sections 1, 1.4, 5 to 10), the README, the words on the page and `Truck_to_Rover.html` brought up to the new arms and head: 52 strokes, 100 parts. New or redone pictures: `robot_step18.jpg`, `arms.jpg`, `arm_steps.jpg`, `head.jpg`, `legs.jpg`, `feet.jpg`, `waist.jpg`, `leg_steps.jpg`, `chest.jpg`, `chest_steps.jpg`, `shoulders.jpg`, `back.jpg`, `stacks.jpg`, `truck_front.jpg`, `truck_rear.jpg`, `truck_proportions.jpg` | page: no errors on desktop and phone sizes, 52 strokes, no clashing pairs, all presets there; full pose and waist checks clear; left and right side mirror each other except `bump_`, whose tongue is on side A only |
| 2026-12-26 | **Two new sheets, second look at arms, shins, skirt and balance.** Same 52 strokes. In plain words: closed armour plates on arms and legs, empty fists.<br>• **upper arm** (`fender_`): light grey, eight-sided, narrower towards the elbow, a sunk grey panel in front and behind, a cuff with bolts; under it a dark round elbow drum, 16.4 mm across;<br>• **mudguard's rear end** runs out to a blunt point that hangs under the wheel as the shoulder's lower edge; the piece that stood out above the elbow is now a sunk black flap (in the truck it is the dark mud flap behind the front wheel, as on the sheet);<br>• **elbow guard** (`farm_`): two orange points with a dark notch between them, the outline runs in to the wrist;<br>• **shorter arms:** the lower door is 8.4 mm shorter and turns about an axis 4.7 mm further forward, the fist slides 18.6 mm (was 19), the rear tank is 4 mm shorter. In % of the height to the fins (289.4 mm): wrist 49.1 (was 46.0, sheet 51.1), end of the guard 45.1 (was 43.8, sheet 48.9), fist's lower end 43.5 (was 40.3, sheet 42.9). The elbow's axis stays at 62.6 (sheet 66.3): it lies under the wheel;<br>• **shin** (`pod_`): the corner in front of the first rear wheel is cut off at an angle, its lowest part is a dark flap, so the shin's outer edge runs in to the ankle instead of ending in a green fin;<br>• **side skirts** (`sskirt_`, `sblade_`): lower half up to 11 mm thick (was 9) with a keel down the front, the lower plate 70 % fuller (1148 mm³, was 670) and tapering to its end; they still flare 10°, there are 2 mm to the forearm;<br>• **torso's rest:** the back skirt's two arms (`bshelf_`) reach 2.8 mm further back under the torso;<br>• the door's belt over the fist's garage was a skin of 0.1 mm: now 0.9 mm; two such skins in the shoulder removed;<br>• rear mudguard: 0.27 mm to the tail's outer corner and 0.28 to the wheel pod's pivot (were 0.05 and 0.10, too tight to print) | 52 strokes clear (12 samples each); every part one solid; presets and locks as before; torso by itself leans 10° back before it tips (was 4), 50 forward, 27 sideways; robot 17° forward, 11 back, 22.5 sideways. The wedge ends of the elbow guard's points run out thinner than 0.6 mm (138 mm²) |
| 2026-12-25 | **Two new sheets, stage 3 part C: a new head after the robot sheet.** In plain words: a helmeted face with two long fins like ears, nothing else on it.<br>• helmet 25 mm tall (was 22) at the same width of 26 mm over the ears, so it looks narrower; a raised crest with an amber lamp from the point of the brow over the crown; a brow in a wide V; pale blue eyes; a light grey face plate with a keel and a small vent; dark cheek guards; round orange ear discs; a light grey bar down the back;<br>• `fin_` (new part, one each side): the long fins don't fit in the cab upright, so they lie low beside the helmet in the truck and slide 9 mm up and back on a rib in a closed groove (new last stroke); they stand 7 mm over the crest;<br>• the head is pulled 4 mm up on its neck post (new stroke), so the chin clears the light bar;<br>• the roof hatch got two small pockets for the tips of the fins and a round bay behind the head, so the ears clear it when the head turns;<br>• 52 strokes (was 50), 100 parts (was 98) | all 52 strokes swept: clear. Head turns 60° either way: clear; it can't be pulled off its post or the fins out of their grooves in the model. Gaps: fins 0.22 mm, head on its post 0.22 mm, head under the closed roof 0.23 mm. Balance unchanged (17.2 / 10.6 / 22.5) |
| 2026-12-25 | **Two new sheets, stage 3 part B: arms folded and shaped anew after the robot sheet.** In plain words: a robot arm of closed armour plates, empty fist, nothing that opens or points forward.<br>• the elbow (`farm_`) now sits high, under the wheel: a dark round joint with an orange guard beside it that splits into two points; it carries the rear silver tank, whose top is an orange plate that narrows to the wrist;<br>• only the **lower** cab door (`door_`) becomes the forearm: it turns 180° under the elbow. The window, roof edge and air tank now stay on the chest; the silver stack boxes are gone;<br>• `shell_`: the face of the front silver tank folds 180° back on an upright hinge onto the rear tank; its hidden side is the light grey louvred plate on the outside of the forearm;<br>• `fplate_`: orange plate in the door's underside, slides 13 mm up over the hollow at the elbow; `fist_` is one piece (was two halves, `fing_` is gone), slides 19 mm out;<br>• `sleeve_` (new): the lower section of each exhaust's heat shield, slides 20 mm up over the upper one before the fold;<br>• truck: two large silver tanks between cab and rear wheels and a long perforated heat shield, as on the sheet; a light grey lip across the end of the bed;<br>• stance: upper arm upright, elbow bent 15° (was 30° forward);<br>• the arms hang further back, so the weight did too: closed hollows inside chest, cab and rear tanks, and heels that slide 13 mm (was 12) with a 2 mm lip bring the balance back;<br>• 50 strokes (was 51), 98 parts | all 50 strokes swept: clear. Elbow and arm 0 to 90° clear, all eight poses clear. Hanging arms: hip clear over its whole range, knee to 75° (was 90°; swing the arms forward for more), leg out to 11°. Every part one solid; closest new gaps 0.16 mm (hinge of the tank face), 0.19 mm (heat shield). Balance, solid model: 17.2° forward, 10.6° back, 22.5° sideways (part A with the same script: 16.3 / 10.4 / 22.5). Thin: the tips of the two elbow points run out to nothing over their last 3 mm. Side skirts stay at 10°: their lower end is 2 mm from the forearm |
| 2026-12-25 | **Two new sheets, stage 3 part A: leg sides and truck rear.** Shapes only, folding unchanged.<br>• **back of the shin = truck bed** (`rbody_`): a light grey spine on each leg, wide at the knee, stepped narrower beside black louvres, wide again at a square plate, between angled green flanks; the ankle end is cut off at an angle;<br>• **rear mudguards** (`guard_`): sunk panels inside a raised rim; their underside, the side of the shin on the robot, is a stepped green panel with an angled lower corner; the corner ahead of the first wheel comes down at an angle and is fixed to the wheel pod;<br>• **wheel pod** (`pod_`): plate and hinges black;<br>• **tail** (`tail_`): sunk dark middle with a hitch plate, raised green frame, the red lamps moved fully onto the body, so on the robot they lie under the sole;<br>• **heel** (`heel_`): a wedge stands up behind the ankle, a louvred plate on top, and the neck is ribbed like a bellows. The step at the heel is dressed, not gone: the 12 mm slide keeps the balance;<br>• **ankle** (`ankle_`) and **boot side** (`cheek_`): round joint covers | all 51 strokes clear; balance 16° forward, 11° back, 23° sideways (unchanged); thinnest walls as before (0.5 mm web between the slots of heel and toe) |
| 2026-12-25 | **Two new sheets, stage 2: truck rear, legs, skirt, feet.**<br>• truck: 256 mm long (was 248); the top of the bed at 57.0 mm (was 65.4) = 1.37 wheel diameters (sheet 1.39); flat dark mechanical deck between two long rails; angular mudguards over both rear axles; yellow corner caps; two red twin tail lamps;<br>• new part `guard_`: the mudguard hangs on two hinges on the wheel pod, folds 118° in and is the shin's green outer side on the robot; stop and click at both ends; new stroke 27, so there are 51;<br>• wheels at Y 178 and 221 (were 172 and 215). On the robot they stand free outside the shin and show from the front;<br>• shins narrower, tapered at knee and ankle, with angled facets; wide V with square panel, amber lamp, silver ribs, square plate; no thin orange lines or stickers any more;<br>• knee piece: dark ribs between two orange bars; thighs flat-faced with one long recessed panel;<br>• skirt: front flaps with a light grey upper facet, plain centre plate, tip with two orange bars; side skirts as one long slab with the hinge near the top and clicks (0, 10, 15, 20°);<br>• feet narrower (34 mm), grey and black, light grey toe blocks, short orange stripe, stepped ankle; the heel slides 12 mm (was 6);<br>• stance 11° out, toes straight (was 15° and 15°): leg-out clicks at 0, 11, 22, 33, ankle roll ±11;<br>• six magnets instead of eight;<br>• robot 278 mm tall to the fins (was 269), 286 to the exhausts. It tips a little sooner: 11° back (was 14), 23° sideways (was 29). | all checks of section 10; pictures beside the sheets |
| 2026-12-25 | 3D Builds project and its **Fold it** tab rebuilt for the 51 strokes, with the lower truck rear and the new legs, skirt and feet. New part `guard_` (rear mudguard) with its own hinge, slider step and row; the side skirts' sliding part is now called "lower plate" there. Side B of the front bumper keeps its two colour files of its own. 65 files of colours that no longer occur are gone | project: 328 bodies, all 98 parts placed as in the model in 30 poses and 23 moments of the fold (within 0.0004 mm), no overlaps found as truck or robot (a quick look at the meshes, not while the joints move); the tab's formulas give the model's joint values in every stroke; live files the same as the local ones (432 of at most 512); the tab was not watched in the page |
| 2026-12-25 | **Two new sheets, stage 1: truck front, chest, shoulders, exhausts.**<br>The points to fix: the truck's front looked broken because of its many small parts; seamless joints; headlights, hood, grille, windshield and mudguard; longer exhaust pipes; the chest and shoulders closer to the sheet, with fewer visible joints. Kept, because it was right: the way it transforms and the overall proportions.<br>• **front from few large pieces** (section 1.3): 253 coloured patches in the front view became 108, the seams 766 mm became 614;<br>• **grille** in one bevelled frame = the abs; **headlights** one solid block a side, sliding 13 mm in behind the grille instead of folding round the belly; **bumper** in two halves; **hood** in one middle and two side pieces; **mudguard** one arch; **windows** each in one thick orange frame with a grey brow; black roof bar with four lamps;<br>• **shoulders:** the hood's side piece turns 112° and covers the whole front of the shoulder, its grey band is hidden in the truck; new vent housing; the mudguard's top slides in instead of flipping; the bumper half closes the back;<br>• **exhausts:** one plain pipe a side in a perforated shield, tops at 1.17 times the fairing's height; new part `pipe_`, sinks 18 mm into the shield on the robot;<br>• front axle 8 mm further forward (21.8 % of the length, was 24);<br>• pale blue eyes; elbows bent 30° in the stance;<br>• 50 strokes (one more: the arms' pose is a stroke of its own), 96 parts | 50 strokes clear with 12 and with 24 samples, all eight presets clear, every part one solid, all locks blocked; no gap under 0.18 mm except three click bumps that were there before; torso leans 21° back before it tips (was 19); stands (centre of mass y 142.9, feet from 101.2 to 178.5) |
| 2026-12-25 | 3D Builds project and its **Fold it** tab rebuilt for the 50 strokes, with the new front, chest, shoulders and exhausts and the leg fixes of stage 4, which it did not have yet. New part `pipe_` (the exhaust pipe that slides into its heat shield); the pale blue eyes are a body of their own. Side B of the front bumper has two colour files of its own (`bump_black_b`, `bump_silver_b`), because the seam's tongue exists on side A only. 50 files of colours that no longer occur are gone | project: 356 bodies, all 96 parts placed as in the model in 30 poses and 23 moments of the fold (within 0.0004 mm), no overlaps found as truck or robot; the tab's formulas give the model's joint values in every stroke; live files the same as the local ones (460 of at most 512); the tab was not watched in the page |
| 2026-12-25 | **Stage 4, leg fixes:**<br>• **ground clearance** of the truck 4.2 mm for everything but the wheels (was 2.2): the undersides of the V frame, toe, foot and mud flap are pressed flatter; the toe slides 10.4 mm out (was 12), so the foot is 3 mm shorter;<br>• **shin, inner side:** facetted green plates over dark seams, one grey piece, thin orange lines, dark insets; the amber lamp has its grey frame; the magnets' faces are green;<br>• **wheel arches:** the black strip ends short of the tail and of the outer knee;<br>• **hip:** the cap under the hip plate is domed and runs into the thigh;<br>• **ankle:** a grey facetted cuff either side of the dark column and a plate on its front; the slot beside the tongue is closed, the ankle still tilts and rolls 15°;<br>• **side skirts** 1 mm nearer the waist (8.8 mm out, was 9.8) | 49 strokes clear; ankle 3 × 3 table clear; ankle cuff 0.30 to the shin; stands (centre of mass y 141.7, feet from 101.2 to 178.5) |
| 2026-12-25 | 3D Builds project and its **Fold it** tab rebuilt for the 49 strokes and the new parts (`cheek_`, `ctip`; `tarm_` and `tfront_` are gone). The project may hold 512 files, so tiny plates of a part (under 60 mm³) now join its nearest shade there, and both greens of a part are one body; the lamps stay apart. Side B of the front bumper needs one file of its own now (`bump_black_b`) | project: 381 bodies, all 94 parts placed as in the model in 30 poses and 20 moments of the fold (within 0.0002 mm), no overlaps found as truck or robot; the tab's formulas give the model's joint values in every stroke; live files the same as the local ones (487); the tab was not watched in the page |
| 2026-12-25 | **After stage 3:** the green tip behind the waist is narrower, and the ankle tongue has more room under the instep: with the legs 30° out the toes turn the full ±30° again, and the ankle's gap at toe up is 0.30 mm (was 0.21).<br>`Truck_to_Rover.html` starts posing from the new stance; new preset **Legs straight**. Texts here, in the README and on the page; new pictures `legs.jpg`, `feet.jpg`, `waist.jpg`, `leg_steps.jpg`, `robot_step15.jpg`; `truck_proportions.jpg`, `chest.jpg`, `chest_steps.jpg` and `stacks.jpg` redone | full pose and waist checks: 49 strokes, all eight presets and all nine ankle positions clear, every part one solid; page: no errors on desktop and phone sizes |
| 2026-12-25 | **New robot sheet, stage 3, waist, skirt and stance:**<br>• **front skirts** (`fskirt_`): sharp green plates that hang in a V, each with an amber lamp in a light grey frame; the hinge is hidden behind the plate (it was a green tube with grey blocks);<br>• **centre plate** (`waist`): light grey, tapering, with a large amber lamp at its top; its green point is a new part, `ctip`, that slides 11 mm down;<br>• **side skirts** (`shang_`, `sskirt_`, `sblade_`): the broad face looks half forward, half out, with an amber line; the blade is the same wedge, is now captive (its pocket was open) and slides 17 mm (was 12); the hanger runs on two flat ribbed bars instead of two bare pins;<br>• **sides of the waist:** the hip's outer joint covers are 3 mm wider and close them; waist block and hip plate dark;<br>• **back:** V-shaped flaps with a slanted lamp, light grey plate with a green point below the latch;<br>• **stance** (new last stroke): legs 15 degrees out, toes turned 15 degrees out, soles flat, arms 15 degrees forward so that the fists clear the knees;<br>• **truck:** hinge rail on the side tanks plain instead of ribbed, light grey plates on the hood's edges flush with a thinner outline;<br>• 49 strokes, 94 parts | every stroke, every joint on its own and all presets clear; 12 tight spots found and widened. Limits: one leg turns its toes in to -20 (was -25), both to -5 (was -10), because the boots are bigger; with toes out the hip goes 30 degrees forward, for 45 turn the leg straight first |
| 2026-12-25 | **New robot sheet, stage 3, thighs:**<br>• slim, light grey, rounded in facets: 26 mm wide at the hip, 18 at the knee (on the sheet 27 and 19); a panel line that steps round a small dark notch in front, lines on the sides and behind;<br>• the knee joint is dark and round, with a cover either side, and shows from the side and from behind;<br>• the vents are gone, and so are the sliding side and front plates (`tarm_`, `tfront_`): 47 strokes instead of 49, 93 parts instead of 97 | legs swept: every stroke clear; one overlap found and cleared: the round joint covers against the shin in the truck |
| 2026-12-25 | **New robot sheet, stage 3, shins and knees:**<br>• **outline:** the bed's sides run in towards the cab, so the leg is wide at the knee and narrow at the ankle; their front edge leans and the round ankle joint shows; the inner side is swept in at the ankle too;<br>• **front:** light grey V-frame with orange lines and an amber lamp at its point, ribbed dark middle, light grey lower plate with a square panel and two points, green armour in facets, a large amber lamp in a grey frame on the inner side;<br>• **knee piece** (`knee_`): slides 22 mm up from behind the V instead of folding over it; dark green with orange cheeks, held by a flange either side and a click at both ends;<br>• **back:** a light grey raised plate per leg with two louvred fields. In the truck these are two louvred boxes in the bed, in place of the open tray, the rails and the yellow corner caps;<br>• the shins slide 52.4 mm (was 59), so the thigh is nearer the sheet's length; robot 281 mm (was 287). 49 strokes | legs swept: every stroke clear; knee click passes as designed; all nine ankle positions clear (one corner clashed before); rebuild: 97 parts, all single solids, truck 102.9 × 244.1 × 91.3 mm |
| 2026-12-25 | **New robot sheet, stage 3, feet:** wedge boots instead of flat plates.<br>• **body** (`tail_`): sloping instep with light grey plates, dark lower half, green flanks; round ankle discs, a grey tongue over the instep (on the ankle block);<br>• **toe** (`toe_`): a wedge drawer with an orange stripe between light grey plates and a dark sole; it slides 12 mm (was 8) and carries on the slope of the instep;<br>• **heel** (`heel_`): a block of its own, dark with lighter corner blocks and a light grey cap;<br>• **new part `cheek_`:** the tail's outer corner with the lamp's amber half, the bumper's end and the mud flap folds 90° up on an 18 mm hinge and is the boot's outer side;<br>• ankles slide 15 mm (was 11); the rear body's front corners are swept back, for the room the boot needs. 49 strokes | legs swept: every stroke clear; rebuild: 97 parts, all single solids, truck size unchanged; ankle clicks: only toe down with the outer edge up still clashes (was two corners) |
| 2026-12-25 | `Truck_to_Rover.html`, the 3D Builds project and its **Fold it** tab rebuilt for the 48 strokes and the new parts (`crown_`, `vent_`, `shell_`; `acov_` is gone); texts here and in the README | page: no errors on desktop and phone sizes, 48 strokes, no clashing pairs; project: 387 bodies, all 95 parts placed as in the model in 27 poses and 16 moments of the fold (within 0.0002 mm); no overlaps found in the truck, on the robot and in four poses between (the other poses were checked for clashes on the model, not in the project); side B compared with the mirrored side A: only `bump_B` differs, and it keeps its own files; the tab's formulas match the model at every step, but the tab was not watched in the page |
| 2026-12-25 | **New robot sheet, stage 2, back** (`back.jpg`; no new moving part, folding unchanged):<br>• a louvred rack stands fixed on the upper cab, between the stacks: two orange frames with light grey bezels and dark louvres, turned 16° each, and a raised light grey spine plate. It hides the open cab;<br>• the lower cab's front wall, under the hood in the truck, now has an amber lamp under each panel, four stepped light grey vertebra plates and flank plates;<br>• the roof hatch's front end is green, the collar over the spine plate;<br>• the elbow drum has a flat side, so the doors slide out past the rack | 48 strokes clear; rack to doors 0.25; torso leans 15° back before it would tip (was 20), 33° sideways; robot stands (centre of mass y 139.8). One clash found and cleared: the rack's floor against the lower cab while the cab turns |
| 2026-12-25 | **New robot sheet, stage 2, arms** (`arms.jpg`, `arm_steps.jpg`):<br>• slim light grey upper arm with a black elbow and round covers; the step box is off it;<br>• the panel behind the wheel and the step box are now fixed on the forearm: the pointed elbow guard, which moves with the elbow;<br>• **forearm shell** (`shell_`, new): the outer face of the side tank flips 180° over the silver boxes and shows an orange shell with cuff and light grey plates; more plates under it. Plain closed armour, nothing held;<br>• light grey raised lids on the stack boxes, dark green inner side, dark fingers with light grey backs, orange cuffs;<br>• the joint cover (`acov_`) is gone: the fender's crown does its job | elbow 0 to 60° and arm 0 to 90° clear, all seven presets clear; shell gap 0.25, elbow guard to fender 0.30. Overlaps found and cleared: shell against forearm, elbow guard against the upper arm |
| 2026-12-25 | **New robot sheet, stage 2, shoulders** (`shoulders.jpg`, `arm_steps.jpg`):<br>• **blade** (`wing_`): only the hood's outer strip now, with a light grey rivet band and an amber lamp; it turns 106° outwards (was 130° inwards) and its tip stands high beyond the wheel;<br>• **fender crown** (`crown_`, new): flips 180° in, bares the wheel and becomes the front of the upper arm;<br>• **shoulder top** (`vent_`, new): a dark cap with a closed louvred intake slides 16.4 mm up out of the engine bay;<br>• the robot is 177 mm wide (was 196), 0.64 of its height, as on the sheet;<br>• 48 strokes instead of 46 | strokes clear; blade and shoulder link locked in truck and robot mode; shoulder top stopped at its end; truck still 102.9 × 244.1 × 91.3 mm |
| 2026-12-25 | `Truck_to_Rover.html` and the 3D Builds project rebuilt for the new chest (two plain windows, plate grille as abs, roof pods). The **Fold it** tab is unchanged, because the folding is | page: no errors on desktop and phone sizes, 46 strokes, no clashing pairs; project: 350 bodies, all 91 parts placed as in the model in 27 poses and 12 moments of the fold (within 0.0002 mm), no overlaps found in the truck or on the robot (the other poses were checked for clashes on the model, not in the project); side B compared with the mirrored side A: only `bump_B` differs, and it keeps its own files; the tab was not watched in the page |
| 2026-12-25 | **New robot sheet, stage 1:** chest, windshield, abs, chest top and truck front rebuilt to match it (sections 1.1, 1.3 and 1.4; `chest.jpg`, `chest_steps.jpg`, `robot_step13.jpg`, `truck_proportions.jpg`, `stacks.jpg`). Folding unchanged:<br>• **windows** (`pec_`): two broad plain panes, 77.6 mm over both (was 71), with visor band, handle, bezel, crossed wipers, lower frame, orange frame and side, and an amber lamp in a dark housing under each. V collar, keystone, ribs and lapels gone;<br>• **grille:** four broad silver plates and a short one instead of rim, bars, crest and struts; light grey flank plates with amber slashes beside it, a second pair on the skirt's waist block;<br>• **roof:** two dark pods with amber lamps on an orange edge instead of the light bar; green plate gone, throat plate dark grey;<br>• **made to fit:** hinge lugs of the windows thinner and closer to the middle (r 1.6, x 8.8 to 22.0; same pin and clicks), the inner front corner of the shoulder wings cut off, the hood's cowl ramp wider, the ridge beside the cab lower and further out, the inner wall of each cab side cut back 1.3 mm in front of the new flank plates;<br>• the chimneys stay up although the sheet has none: decided | 46 strokes clear (12 samples each); 91 parts, all single solids; presets clear, locks hold; the four tightest gaps are the same click bumps as before (0.12 to 0.17); grille foot to skirt 0.27 (was 0.35), hood to lower cab 0.34 (was 1.01); truck 102.9 × 244.1 × 91.3 mm and robot sizes unchanged; robot stands (centre of mass y 138.8). The full check found one clash the quick one skips, doors against the new flank plates while the sides slide out; cleared |
| 2026-12-25 | `Truck_to_Rover.html` and the 3D Builds project rebuilt for the refined chest; the **Fold it** tab is unchanged, because the folding is. Two sealed voids of 7.4 mm³ in the grille's cap filled. In the project the green collar plate and the glass of the windows are bodies of their own (near-identical shades of one part are merged there otherwise) | page: no errors on desktop and phone sizes, 46 strokes; project: all 349 bodies placed as in the model in 27 poses and at 12 moments of the fold (within 0.0002 mm), no overlaps found in the truck or on the robot; side B compared with the mirrored side A: only `bump_B` differs, and it keeps its own files; the tab was not watched in the page |
| 2026-12-25 | Chest refined after the Rover Mk II sheet, folding unchanged (section 1.1; `chest.jpg`, `chest_steps.jpg`, `robot_step12.jpg`, `truck_proportions.jpg`, `stacks.jpg`):<br>• **no more face:** light grey V collar with a keystone and a small amber stone instead of the orange middle; wipers gone; hinge knuckle dark, with two grey stripes in line with the bars;<br>• **shape:** the outer ends of the halves step 4.75 mm back, their lower outer corners are cut in (the ramp on the hood's outer strips follows the cut), collar, recess, glass and lapel lie in layers;<br>• **grille:** slimmer tapered rim, black shell and crest, struts with amber tabs and fanning ribs on both sides;<br>• **sides:** an orange quarter panel with a black window on each half, dark walls behind it;<br>• **light bar:** green collar plate in the middle, two lamps on each side;<br>• **hinge lugs** of the halves moved (x 11.3 to 26.3), same pin and clicks | 46 strokes clear; 91 parts, all single solids; presets clear, locks hold; no gap tighter than before (cab to waist 0.60, was 0.43); sizes the same to 0.02 mm; robot stands (centre of mass y 139.0). Still open: the V beside the light bar seen from the side, 106 mm² (was 120), and two new slits of 3 to 4 mm² beside the lapels |
| 2026-12-24 | 3D Builds project: the two halves of the front bumper's middle overlapped by 0.44 mm. The project draws side B as the mirror image of side A, but the seam's tongue exists only on side A (`bump_A`). Side B now has its own files without the tongue (`bump_b.asm`, `bump_black_b`, `bump_dark_grey_b`) | the project's overlap warning is gone; the model and `Truck_to_Rover.html` were right all along (0.30 mm gap). All other pairs are true mirror images. **Rule:** after a rebuild of the project, compare every `_A` part with the mirrored `_B` part, and give a pair that differs its own files |
| 2026-12-24 | `Truck_to_Rover.html`, the 3D Builds project and its **Fold it** tab rebuilt for the refined chest and cab | page: no errors on desktop and phone sizes, 46 strokes; project: all 91 parts placed as in the model in 9 poses; tab: all 346 bodies placed right at 12 moments; live files the same as the local ones; the tab was not watched in the page |
| 2026-12-24 | Chest and truck front refined (sections 1.1 and 1.3; same five pictures):<br>• **cowl:** the lips of the two windows are now the rear end of the hood, flush with it along one fine seam. They stood out like shelves, with gaps below;<br>• **windows:** 33 mm tall blocks (were 29) with larger, near-black, slanted panes that make a V, four amber lamps in each lapel and a grey brow that dips in the middle, after the Rover Mk II sheet; slimmer visor, three black vents per lip;<br>• **closed sides:** fixed cheeks with a vent window beside each block, side skins, round covers over the hinge ends, a dark apron under the lower cab, two steps with ribs in the joint between upper and lower cab;<br>• **nose hinge:** a narrow knuckle, flush between the windows (it was 9 mm wide in a notch), and a taller louvred crest over the seam;<br>• **lower cab:** roof, fairing, light bar, head well and stacks 3 mm lower. Section 1.3 says what stops more;<br>• visors tucked under the light bar; ridge on the fenders; tongue in the bumper's seam; edges of the folded hood black beside the grille;<br>• 46 strokes and 91 parts as before | full `pose_check_h.py` run on the final model: all 46 strokes clear, every part one solid, all 7 presets clear, every lock blocked as meant; `waist_check_h.py` run again; rays through the chest from the front: no light |
| 2026-12-24 | Window chest after videos 1 and 3, narrow waist, truck proportions (sections 1.1 and 1.3; `chest.jpg`, `chest_steps.jpg`, `robot_step11.jpg`, `stacks.jpg`, `truck_proportions.jpg`):<br>• **windshield halves** (`pec_`): each is one thick block with a dark window, orange frame, grey visor and deep lower lip. They tilt 38° forward on three lugs at the foot of the glass (they swung 28° on the A-pillars), with a stop and a click at both ends. The chest is 71 mm wide and 29 mm tall (was 62 × 19) and hangs over the grille;<br>• **grille:** six chrome bars and a louvred crest, 3 mm behind the lip of the chest (it stood in front). It is taller than wide on the truck now. The bumper's middle no longer goes with it: its halves stay with the bumper ends;<br>• **headlights:** fold 70° back on upright hinges beside the grille (they tilted 15° up): the belly is 52 mm wide (was 95);<br>• **hood:** a raised middle with twin scoops over its fold;<br>• **lower cab:** dark recesses with grey struts beside the belly;<br>• **wings:** an amber lamp at the inner edge of each blade;<br>• **stacks:** 6 mm shorter. They stay on the back of the cab: section 1.1 says why not on the outer shoulders;<br>• **bed:** a tray sunk between the green sides, 5 mm lower;<br>• **thighs:** faceted fronts with sunken panels and dark slots;<br>• the web above the torso's feet is 1 mm thinner, to make room for the folded hood;<br>• 46 strokes, 91 parts, truck 244 × 103 × 94 mm as before | full `pose_check_h.py` run: all 46 strokes clear, every part one solid, all 7 presets clear, every lock blocked as meant; `waist_check_h.py` run again (table in 1.2) |
| 2026-12-24 | `Truck_to_Rover.html`, the 3D Builds project and its **Fold it** tab rebuilt for the 46 strokes and the new parts; every table in this guide brought up to date; new pictures (`robot_step10.jpg`, `chest.jpg`, `chest_steps.jpg`, `skirt.jpg`, `stacks.jpg`, `truck_seams.jpg`, `arms.jpg`, `joints_hidden.jpg`) | page: no errors on desktop and phone sizes, 46 strokes; project: all 91 parts within 0.006 mm of the model in 27 poses, no overlaps found in the truck; tab: all 343 bodies placed right at 12 moments; live files the same as the local ones; the tab was not watched in the page |
| 2026-12-24 | The skirt carries the robot (stage 2 of 2, section 1.2):<br>• **wide seat:** the torso stands on a rib and two feet (28 mm wide) in sockets in the skirt, below a wide web across the back of the cab. It stood on a 4 mm key;<br>• **back skirt** (`bshelf_`, `bskirt_`, new): two plates of the deck behind the cab swing 270° up, back and down. The arm on each one carries the torso's back; the green flap hangs over the hip and lifts with the thigh;<br>• **waist latch** (`latch`, new): the grey plate with the yellow tongue on the skirt's back hooks the torso down;<br>• **truck lock:** the side skirts' guide pins stand over the torso's feet until the side skirts slide out. That stroke now comes before the lift;<br>• **hip mounts:** pins 4.8 mm (were 4.0), thicker lugs, one more lock socket;<br>• the front skirts hang on a bar further forward, clear of the torso's feet;<br>• `waist_check_h.py` (new) works out the estimates; `pose_check_h.py` also checks the latch, the truck lock and the back skirt's arms;<br>• on the truck: the deck behind the cab is now the two stowed plates with fine seams round them; the round hatch gave way to the latch's two-fingered bar;<br>• 46 strokes (was 43), 91 parts (was 86), sizes unchanged | full `pose_check_h.py` run: all 46 strokes clear, every part one solid, all 7 presets clear, hips free over their whole range, latch and locks blocked as meant |
| 2026-12-24 | Slim chest and shoulder stacks (stage 1 of 2; the tables in sections 5 to 9 follow with stage 2):<br>• the windshield splits in half on hinges along the A-pillars; each half turns 28° and is one side of the chest, with a ribbed strip between them;<br>• the hood is cut across its middle: its rear half (`spine`) is a swing arm on a hinge in the windshield's foot, its front half (`hood`) carries the grille. Nose up, chest round, then the arm swings down and the hood closes flat on itself behind the grille. The 21 mm drop, the T it locked on, the belly plate and the chest's side plates are gone;<br>• the headlight units turn 15° up on pivots beside the grille, into a V under the windows (they swept back 24° before);<br>• the silver posts of the bumper centre stay with the bumper ends; the black bay goes with the grille and drops into a socket in the skirt's front;<br>• **the stacks stay attached:** each pair slides 27 mm up on a rail, and its arm swings 90° in behind the cab. No plugs, no plug covers (`scap_` gone);<br>• the torso lifts 29.2 mm, turns, and drops 5.2 mm back so that its foot sinks into a socket in the skirt;<br>• chest 20 mm less deep (table in 1.1), 43 strokes (was 45), 86 parts (was 87), truck size unchanged;<br>• on the truck: a fine seam round each windshield half and across the hood, a black hinge bar across the hood's black panel, and the arms of the stacks behind the cab | full `pose_check_h.py` run: all 43 strokes clear, every part one solid, smallest gap between moving neighbours in the truck 0.17 mm |
| 2026-12-24 | `Truck_to_Rover.html`, the 3D Builds project and its **Fold it** tab rebuilt for the 45 strokes and the new parts (`acov_`, `lflap_`, `belly`, `fplate_`, `scap_`, `pod_`), with two new poses, `wheels_round` and `forearms_closed` | page: no errors on desktop and phone sizes, 45 strokes; project: all 87 parts within 0.006 mm of the model in 25 poses; tab: all 334 bodies placed right at 10 moments; live files the same as the local ones; the tab was not watched in the page |
| 2026-12-24 | Head sculpted in depth (`renders/head.jpg`): the old face was nearly flat. Now the face is a prow (its middle 4 to 5 mm ahead of its cheeks), the eyes sit deep under a brow ridge, the mouth plate has a keel, the cheek guards run back to the ears, the crest leans back 24° with a ridged gem, the helmet is a faceted dome with a raised spine and a neck guard, and the fins are broad and swept back. Same outer size (24 × 17 × 26 mm), so it still lies in its well in the cab | full `pose_check_h.py` run on the final model |
| 2026-12-24 | Seamless arms and chest (`renders/covers.jpg`, `chest.jpg`, `arms.jpg`):<br>• **chest side plates** (`lflap_`, new): light grey struts that lie folded up behind the headlights in the truck and swing 180° down, leaning in towards the waist like the sheet's;<br>• **belly plate** (`belly`, new): dark ribbed plate that slides 11 mm down out of the bumper centre over the gap above the waist;<br>• **forearm plates** (`fplate_`, new): orange armour that slides 13 mm up the front of the forearm and covers the hollow behind the door;<br>• **plug covers** (`scap_`, new): the caps on the stack boxes slide 5.5 mm sideways over the plug holes;<br>• what has to stay open is sculpted: ribbed drum and rungs on the shoulder link, ladder ribs in the shoulder hub, louvres on the back of the shoulder;<br>• the first sweep found the shoulder block scraping the folded side plate when the sides pull out (33 mm³). A relief slot across the front of the block clears it; it can't be seen from outside;<br>• 45 strokes (was 41), 87 parts (was 80). Truck and robot sizes unchanged | all 45 strokes clear in the sweep; the rest of the checks ran on the final model, see the head row |
| 2026-12-24 | Lower legs the right way round:<br>• in the old robot the two wheels of each leg stuck out at the front of the shin. On the robot sheet they are at the outer back, with the armour in front;<br>• **new part, the wheel pod** (`pod_`, one on each leg): the outer part of the shin with both rear wheels, their arches and the green side armour. It hangs on a captive pivot on the inner half. Three new strokes: pull it 3 mm out, turn it 180°, press it back in. Two pegs then lock it, in the truck and on the robot;<br>• **new shin front** to the sheet: light grey V-frame, faceted green plates, yellow bar, dark ribs, grey ankle plate, ribbed instep; new knee cap with a dark ribbed centre between two yellow strips;<br>• the rear wheels are 12.6 mm wide so the pod's plate fits behind them; the ankle slides out 11 mm (was 10). Robot 195.7 × 110.6 × 278.7 mm, truck unchanged. 41 strokes, 80 parts. Picture: `renders/legs_way_round.jpg` | leg strokes 3, 5–8, 18–28 and 38–41 clear; hip, knee, leg out, ankle, skirt, arm and elbow clear at every click; thigh twist has the same limits as before; all 7 presets clear; every part one solid; it stands (balance point y 138, feet 94.5–166.5) |
| 2026-12-24 | Shoulder wings pushed outwards, four fixes:<br>• **width:** each wing plate now takes the whole crown of the fender with it. It turns 130° (was 135°, on a pivot further back), so its end stands out beyond the shoulder: robot 195.7 mm wide (was 176.3);<br>• **bare tyre:** the strip of fender over and in front of the wheel, and the top of the wheel arch, leave with the plate, so the tyre shows on the shoulder;<br>• **amber light:** it moved from the headlight corner to the wing's outer lower edge, on a bevel that lies under an overhang of the hood in the truck;<br>• **arm joint:** a new grey cover plate (`acov_`) in the front of each upper arm flips 180° up over the empty channel of the shoulder link (new stroke 34); the bed it leaves is a dark ribbed panel;<br>• the wing lifts 4.2 mm (was 5.2); its thin inner fin lies in a slot in the cab's side in the truck;<br>• 38 strokes (was 37), 78 parts (was 76); truck size unchanged. | all 38 strokes, 7 presets, locks, gaps, balance, one solid per part (`pose_check_h.py` jobs), renders |
| 2026-12-24 | Shoulders refined to the robot sheet:<br>• the wing turns 135° the other way: its wide end drops to a V point over the arm joint, its narrow end is now cut to a point and rises to the top outer corner. Its lower edge has a black layer and an amber light strip, hidden in the truck;<br>• the shoulder block is layered: overhanging cap with four black slots, ribbed black gap, a rim and a light grey band that follow one bent line, a raised centre plate, and a stepped black gap round the wing;<br>• the light grey upper arm reaches up under the V; the pin's recess is black;<br>• the wing's key points one way only and its slots are 135° apart. A two-ended key left only 1 mm of slot wall to hold it; the lift is 5.2 mm (was 4.4);<br>• on the truck: the small rear corners of the hood stay with the nose, the seam on each fender top runs the other way, and the tab under each headlight corner is gone. Same size;<br>• robot 176 mm wide (was 191), same height and depth;<br>• the hood and headlight corners are trimmed where the moves came too close. | full `pose_check_h.py` run on the final shape, renders; the Fold it tab against the model in every stroke, and all 290 bodies at 8 moments; the project's own overlap look at 23 poses |
| 2026-12-24 | Shoulder wings reshaped into angular armour:<br>• they were flat strips turned 28° that stood up like slats, and only a click held them. Now each one is cut across the whole width of the fender's front corner, turns 74° and lies across the front of the shoulder block as a wide wedge with a raised outer tip, like the robot sheet;<br>• **new lock:** the plate lifts 4.4 mm, turns, and presses back in; a key under it drops into the second of two crossed slots, so it can't turn in robot mode either;<br>• the click is two opposed bumps (was one, which the post's play could let slip);<br>• the shoulder block is stepped in two 45° facets: light grey band and amber line above, four black slots below;<br>• on the truck: a thin light grey trim line between hood and fender and an amber marker lamp on each brow, which are the stripe and the tip light of the robot's shoulders; the brow's pointed front corner now follows the headlight. The truck's size is unchanged;<br>• 37 strokes (was 36); robot 191 mm wide (was 185), same height and depth;<br>• the Fold it tab has the new step;<br>• `pose_check_h.py` also checks that the lifted wing turns freely and can't be pulled off. | full `pose_check_h.py` run, renders; the tab against the model in every stroke, and all 290 bodies at 8 moments |
| 2026-12-24 | **Fold it** tab in the 3D Builds project: one slider runs the same 36 strokes on the project's own joints, with a label on the part that moves and a row for each group (pipes, legs, torso and skirt, chest, arms, head). If a stroke changes here, the tab has to be written again. | joint values against `model_h.py` in every stroke (no difference); all 290 bodies placed right at 8 moments; not watched in the page |
| 2026-12-24 | Grille chest, angular shoulders, hidden arm joints:<br>• the nose is the chest: grille in the middle, headlights swept back 24° either side, bumper centre as the belly plate. It hangs on a hidden tongue (`spine`), folds up before the windshield, turns with the upper cab, drops 21 mm and locks over a T on the torso base;<br>• the upper cab with the windshield is the backpack; the chest carriage, its 23 mm slide, the deck cleats and the old lower chest are gone;<br>• shoulders: armour block with a 45° face, four slots and a chevron; new wing plates (`wing_`) from the hood's outer strips and the fenders' front corners; the bumper ends (`bump_`) fold behind the shoulders; the 45° headlight fold is gone;<br>• arm joints covered: dark recess behind the wing for the shoulder pin, the air tanks behind the cab moved onto the cab sides as elbow drums, door hinge in a closed housing;<br>• stacks plug into two silver boxes low on the back;<br>• the legs now unfold before the chest; 36 strokes (was 38);<br>• robot 185 mm wide (was 176), 111 mm deep (was 118), same height; truck size unchanged;<br>• preset Aim renamed Arms forward;<br>• the first full check found touching seams at the headlights, wings and link, a loose speck in the cab and a nose that could still fold back: all fixed. | full `pose_check_h.py` run, renders, viewer test |
| 2026-12-24 | Head and roof:<br>• new parts `roof`, `neck` and `head`. The head follows the robot sheet's helmet: green helmet with two fins, grey crest, slanted lit eyes, light grey mouth plate, round ears with an orange ring;<br>• it lies face down in a well inside the upper cab, on a collar with two arms;<br>• the middle of the cab roof and fairing is now a hatch that opens 180° back and covers the middle of the gap behind the chest; its inside is sculpted, because it faces up on the robot;<br>• the roof pods moved 4 mm outwards, clear of the hatch's seams, and the fairing's rear edge is rounded; the truck's size is unchanged;<br>• new posing joint: the head turns 60° each way, clicks every 30°; the Guard preset turns it;<br>• 38 strokes (was 36), 72 parts (was 69);<br>• `pose_check_h.py` also checks the head's and the roof's stops, clicks and flange. | full `pose_check_h.py` run, renders |
| 2026-12-24 | Bigger fists, to the robot sheet's proportions:<br>• 23 mm across the knuckles (was 14.6), 20 mm below the forearm (was 14), 18 mm from knuckles to palm: thumb, four stepped fingers with light grey knuckle plates, dark palm and wrist, an amber line at the wrist;<br>• each fist is now in two halves that lie folded on top of each other inside the door: the outer half (`fing_`, ring and little finger) swings 180° round beside the inner half on a printed hinge;<br>• pushing the fist 4.2 mm back in locks the fold with a peg in the door's end;<br>• the fist slides on a wider neck, with a spring click at each position and an ear that keeps it in the door;<br>• the wall between the fist's space and the wheel arch is thicker (0.8 mm, was 0.7);<br>• 36 strokes (was 34);<br>• new posing limit: with the arms hanging straight down the legs can't spread (it was up to 15°); one click of the arms forward gives that back;<br>• `pose_check_h.py` also checks the fist lock. | full `pose_check_h.py` run, renders |
| 2026-12-23 | Wide shoulders and bulky arms:<br>• each side now pulls out in two stages, 39.2 mm in all (was 27.2): the second stage is 12 mm along the shoulder pin, and it locks itself once the link has swung;<br>• new inner shoulder half, in the empty engine bay in truck mode: a wedge-shaped pad with four black slots and an amber marker beside the chest, sculpted back with a louvre panel;<br>• the shoulder pin is held at both ends (it had one head);<br>• side panel, tank, stack boxes and stacks 4 mm further out, cab side 3 mm deeper: thicker forearms; the fist is 14.6 mm wide (was 11.4) with four fingers;<br>• wheel arches 2 mm wider; the truck is 103 mm wide (was 99), the robot 176 mm (was 148);<br>• side skirt cleared from the thigh plate (they overlapped by about 0.2 mm with the hip at 45°);<br>• elbow: at least 0.2 mm clear from 0 to 60° (it rubbed from 50°);<br>• `pose_check_h.py` also checks that the shoulder can't slide back in along its pin;<br>• `shape_h.py`: a few small pieces could skip their rounding by chance, so two builds differed slightly; every build is now the same. | full `pose_check_h.py` run, renders |
| 2026-12-23 | Chest, folding nose and new cab proportions:<br>• the cab above the hood line is 6 mm taller and 8 % wider;<br>• the cab splits at the hood line: the upper part turns 180° on a carriage and slides 23 mm forward, so the windshield, in one piece, is the chest; two cleats on the deck lock it;<br>• lower chest (slanted amber lamps, silver grille, ribs) sculpted on the end of the deck;<br>• the hood folds 90° up behind the chest and drops 3.2 mm to lock; its rear end is rounded, so no gap shows between hood and cab; the grille and bumper centre are one part that folds down over it, so the back shows the grille between the two pairs of stacks;<br>• the hood's underside is sculpted, with plug boxes for the stacks; the four round ports in the hood's top are gone;<br>• shoulders raised level with the roof (link swing 148°, was 170°), shoulder and upper arm thicker on the inside;<br>• the robot is 25 mm less deep, because the nose no longer sticks out behind;<br>• 34 strokes (was 27);<br>• Wide stance preset: arms at 45° (were 30°);<br>• `pose_check_h.py` also checks the chest and hood locks. | full `pose_check_h.py` run, renders |
| 2026-12-23 | Bulkier arms:<br>• each whole side of the front of the truck is now one arm;<br>• the headlight, bumper end and brow fold over a 45° pin onto the fender and become the front of the shoulder;<br>• the cab side with its door, window and roof edge unfolds 180° at the elbow as orange forearm armour, with the fist inside it;<br>• new shoulder link on a 10 mm shaft, with a wing lock;<br>• the stacks are removable plugs that move to the robot's back (the only loose parts); the forearm stacks and their slider are gone;<br>• 27 strokes (was 22);<br>• `pose_check_h.py` also checks the shoulder and headlight locks. | full `pose_check_h.py` run, renders |
| 2026-12-23 | Skirt and arms:<br>• chest studies rolled back; no chest moves in the model;<br>• the skirt is a part of its own between torso and legs (`waist`), made of no truck body pieces: hip pins over the middle of the thighs, lift-and-turn post, centre plate, hinged front skirts, side skirts with blades;<br>• the 55 mm waist slide is gone: the torso lifts 24 mm and turns 180°, which puts it over the legs;<br>• arms: hidden locking shoulder link, arm swing, elbow, fist, stacks on the forearms;<br>• front and side skirts follow the thigh when posing;<br>• loose truck pieces tied in;<br>• `pose_check_h.py` now runs its jobs in parallel and also checks seams, arms and balance. | full `pose_check_h.py` run, renders |
| 2026-12-22 | Waist:<br>• new part `waist` (pelvis): the lower half of the frame behind the cab, carrying both hips' lugs, pins, pawls, stance grooves and lock sockets; the legs and hip pawls now hang from it;<br>• new stroke 3: the pelvis slides 55 mm forward on a T-rail (tongue on its top, slot in the underside of the deck and cab) along the hollow under the cab; closed slot ends are the stops, detents at both ends; strokes 3 to 9 renumbered 4 to 10;<br>• hip relief pocket in the underside of the deck and cab floor (and hidden notches in the side panel's inner block and the stack box) for the leg tops when posing;<br>• step boxes' and side panels' inner faces moved out to x 34.6, notch in the green side panel's inner corner, for the spread hip yokes.<br>Hips now at y 86; the robot's centre of mass is over its feet. | full `pose_check_h.py` run (all strokes and presets clear; limit 7 added), balance, renders |
| 2026-12-21 | Hip and knee locks:<br>• knee: push-push yellow key through the knee block, tooth in 4 slots in the thigh's knee knuckle (0/30/60/90°);<br>• hip: dog teeth on the knuckle's outer end engage sockets in the waist's outer lug when the leg slides out (−45/0/+45°);<br>• presets moved onto lock positions (Walk replaced by Lunge);<br>• viewer shows lock state (🔒) and the unlocked positions;<br>• GUIDE corrected on what the pawls can hold. | full `pose_check_h.py` run (lock section), cross-sections, renders |
| 2026-12-21 | Thigh longer again:<br>• knee pin a further 9 mm lower (y 187), so the thigh is 15 mm longer than this morning;<br>• the shin slides 59 mm; the knee block's tail and the shin's deep hollow run back to y 219 (2.7 mm short of the foot), above the ankle pocket;<br>• the knee knuckle and lugs now sit in the hollow's deep back half; the lug struts end at y 192;<br>• knee key turned to −70° round the pin (keeps it clear of the thigh's end face and inside the full-width hollow); button 3.6 × 3.4 mm;<br>• shin-slide detent at y 214.<br>Robot 256 mm tall. | full `pose_check_h.py` run (no new clashes), renders, lock diagram |
| 2026-12-21 | Longer thigh and a visible knee:<br>• knee pin 6 mm lower (y 172 → 178), so the thigh is 6 mm longer;<br>• the shin slides 50 mm (was 38), so the knee block now stands 13 mm proud between thigh and shin instead of hiding in the shin; the shin still rides on the block's 19 mm back tail;<br>• sculpted knee block: ring groove round the pin on both sides, three ribs across the back;<br>• bigger knee key: bar 2.4 × 2.2 mm (was 1.6 × 1.2), a 4 × 4 mm ribbed yellow button flush in the knee's outer face, key turned to −60° round the pin; the tooth and slots are unchanged, so it still holds about 0.33 N·m;<br>• shin-slide detent moved to the block's tail (y 205).<br>Robot 12 mm taller (247 mm). | full `pose_check_h.py` run (no new clashes), renders, lock diagram |
| 2026-12-20 | Posable legs:<br>• hip ratchet with pawl (replaces the plain detent hip);<br>• thigh twist carrier on a captive post;<br>• leg-out hinge on a thigh dome;<br>• knee hinge with pawl in a new knee block (the shin slides on it, 38 mm; 50 mm from 2026-12-21);<br>• ankle gimbal (tilt + roll) on a 10 mm ankle slide;<br>• pose presets and sliders in the viewer;<br>• roll-clearance chamfer on the foot;<br>• inner-corner chamfer on the thigh front plate. | full `pose_check_h.py` run, renders |
| 2026-12-20 | Snaps: detents on the hips, stance and knee caps; 8 leg magnets; faceted shins with lights; heel slider | stroke sweep, gaps |
| earlier | Legs step: hips, thighs, thigh armour and front, stance, ankles, toes, knee caps | stroke sweep |
| earlier | Truck from scratch (step 1) | renders vs sheet |

**Open items**
- [ ] Physical test print of one leg (hip to foot) to confirm the clearances and click feel; record the results here.
- [x] Knee and hip locks (2026-12-21).
- [ ] Test print: check the knee key's feel (2.4 × 2.2 mm bar, 3.6 × 3.4 mm button) and the hip dogs' free play; widen the key if it is too fiddly.
- [x] Waist: legs under the torso (2026-12-22).
- [x] Chest and nose (2026-12-23). Earlier chest studies were rolled back the same day (their files are in git history, commits 994c36b to 36ae199).
- [x] Bigger fists (2026-12-24).
- [ ] Test print: one door with its fist. Check that the fold's small hinge frees cleanly, how firmly the peg holds, and the click of the spring leaf.
- [x] Head and roof (2026-12-24).
- [x] Grille chest, angular shoulders and hidden arm joints (2026-12-24).
- [x] Shoulder wings reshaped into locking armour (2026-12-24).
- [x] Shoulders refined to the robot sheet: layered block, V point, raised tip (2026-12-24).
- [ ] Test print: the upper cab with the roof hatch, collar and head. Check that the supports come out through the open hatch, that both hinges free cleanly and that the head's clicks hold it up.
- [ ] Test print: the nose with its three hinges (foot of the windshield, across the hood, grille), the headlight rails and the windshield halves on their 2.1 mm pins. Check that they free cleanly, that the clicks hold the windows upright, and that the small stop nibs survive handling.
- [ ] Test print: the skirt with the torso's feet, the back skirt and the waist latch. Check the 0.12 and 0.14 mm click bumps, that the feet drop into both sets of sockets, and how much the torso wobbles against the estimates in section 1.2.
- [ ] Test print: one shoulder with its plate, mudguard top, vent housing and bumper half. Check that the plate's key drops into both slots without force (0.3 mm clearance), that its click keeps it pressed in, that the two slides free cleanly, and that the vent housing stays up by its click.
- [x] Loose pieces in the truck body: the step boxes, side panels, stacks and small deck and cab details are now joined to their parts (2026-12-23).
- [x] Arms (2026-12-23).
- [x] Arms against the robot sheet: bulkier, with orange forearms and headlight shoulders (2026-12-23).
- [x] Shoulders and arms to the robot sheet's width (2026-12-23).
- [x] Side skirt and thigh plate overlapped by about 0.2 mm with the hip at 45° (cleared 2026-12-23).
- [ ] Test print: the two-stage pull of the sides, and whether the two grip bumps on the shoulder pin hold the truck's sides in.
- [ ] Test print: one exhaust with its rail, arm and pipe (do they stay up and in by their clicks?) and the seams of the new front, 0.18 to 0.22 mm.
- [x] Lower legs the right way round (2026-12-24).
- [x] Forearm plates (2026-12-24). The belly plate, chest side plates and plug covers of the same day went again with the new chest and stacks.
- [x] Head sculpted in depth (2026-12-24).
- [ ] Test print: one shin with its wheel pod. Check that the pivot frees cleanly, that the two pegs find their holes both ways round, and how firmly the click holds the pod in.
- [ ] Test print: the forearm with its plate and shell. They are 2 to 3 mm thick and slide or swing with 0.25 to 0.3 mm clearance.
- [ ] Truck deck, seen from straight above: the mudguards add a seam along each side of the bed.
- [x] Back skirt, working skirt, split-windshield chest and shoulder stacks (2026-12-24).
- [x] Window chest and narrow waist after videos 1 and 3, truck proportions (2026-12-24).
- [x] Chest in layers after the Rover Mk II sheet, V grille with struts (2026-12-25).
- [x] New robot sheet, stage 1: chest, windshield, abs, chest top, truck front (2026-12-25).
- [x] New robot sheet, stage 2: shoulders, arms, back (2026-12-25).
- [x] New robot sheet, stage 3: feet, shins and knees, thighs, waist and skirt, stance (2026-12-25).
- [x] Two new sheets, stage 1: truck front, chest, shoulders, exhausts (2026-12-25).
- [x] Two new sheets, stage 2: lower rear body, slimmer legs, skirt, feet (2026-12-25).
- [ ] Test print: one wheel pod with its mudguard. Its hinge pins are 2 mm thick and its knuckles 0.8 to 0.95 mm thick: check that both hinges free without breaking and that the click holds the mudguard over the wheels.
- [ ] Test print: the side skirt with its hanger. Check the click at 10° and the thin wall round its hinge (0.6 mm).
- [x] Balance looked at again with the arms and the head of stage 3: 17° forward, 11° back, 23° sideways (2026-12-26).
- [x] Two new sheets, stage 3: leg sides, arms and head (2026-12-26). What still differs: section 1.4.
- [ ] Test print: one boot with its toe, heel and side, and one knee piece. Check that the 18 mm hinge frees cleanly, that the clicks hold the side up, and that the toe slides out of the closed foot.
- [ ] Test print: the stance. Check that the leg-out click holds the legs at 11° under the robot's weight; it is a light click, not a lock.
- [ ] Test print: the thin parts of the new chest: the wipers and the lugs of the window hinges (r 1.6).
- [ ] Close the open spots: the shoulder shaft beside the chest, the 0.4 mm slit between the upper and lower cab, and the see-through hairline in the middle of the front bumper.
- Each joint added gets a row in sections 5, 7 and 9, and a check in section 10.
