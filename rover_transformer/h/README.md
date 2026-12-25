# Model H: Rover Mk II, rebuilt from scratch

Model H starts again from nothing.

1. Build the truck from the Rover Mk II truck sheet.
2. Break pieces off it one joint at a time until it is the Rover Mk II robot from the robot sheet.

Every joint gets its modelled link, collision check and attachment check when it is added.

`Truck_to_Rover.html` is the interactive viewer. `renders/truck_vs_sheet.jpg` shows the truck sheet above model H in the same views; `renders/truck_details.jpg` shows close-ups of the truck's latest pass. `renders/legs_steps.jpg` shows the legs step, `renders/legs_joints.jpg` and `renders/legs_poses.jpg` the posable joints. **`GUIDE.md` is the full build, transformation, joint and posing guide (kept up to date).**

## Step 1: the truck (done)

The truck was built in four passes:
1. the main shapes;
2. a detail pass from the sheet's close-ups (front grille and lights, headlight, roof light bar, exhaust stacks, rear lights and bumper, wheel and fender, side panels);
3. a surfacing pass, so nothing reads as a flat panel:
   - every convex block has real filleted edges (`shape_h.rnd`: eroded through its own face planes, then spheres hulled on the corners, so its size is kept);
   - curved surfaces: the hood is a crowned surface that rolls down to the grille, the fenders have a rolled top edge, the roof cap is crowned and the windshield wraps round;
   - panel lines are grooves cut into the panels (`shape_h.slot`) and vents, handles and door insets are real pockets;
   - the tyres are revolved carcasses wrapped in separate rounded tread blocks; the rims, hubs, stack sleeves and hatch are revolved profiles;
   - finer detail: door hinges, grab handles, rubber window surrounds, fairing louvres, perforated heat shields, an air tank, more bolts;
   - the viewer shades smoothly with hard edges kept crisp, and bakes ambient occlusion per vertex (needs `embreex`; without it the model is just unshaded by AO).
4. a refinement pass:
   - denser tessellation everywhere: fillets use 12 to 28 sphere segments by radius, and every cylinder, rod and revolved part gets enough segments for edges of about 0.45 mm (`shape_h.segs`);
   - new wheels to the sheet's close-up (see below);
   - arch flares are mitred where their facets meet, so the creases are crisp with no knuckles;
   - lit lamps have white-hot cores that glow in the viewer (headlights, fog lamps, rear light bar, tail lamps);
   - more detail: an orange peak visor with amber corner markers over the windshield, a wider black hood band, vent slots on the hood shoulders, belt trim, kick panels and rain gutters on the cab, raised panels on the cab back, thicker ribbed stacks, a big octagon-framed deck hatch with a grab bar, amber side markers, a louvred vent and a rack rail on the rear body, chamfered rear blocks and clevis D-ring shackles;
   - bigger wheels (radius 19.5 to 21 mm) in deeper arches, with mudguards and mud flaps (see below);
   - the viewer stores its meshes gzip-compressed (32-bit indices where a part needs them), so the denser model still loads quickly.

**Scale:**
- The sheet's side view measures to L = 240 mm. At that size the robot comes out about 235 mm tall, like the robot sheet.
- Truck size: 244 L × 103 W × 91 H mm; the stacks end 1 mm below the roof (the cab grew 6 mm in height and 8 % in width above the hood line in step 4, and the wheel arches 2 mm a side for the bigger arms).
- Wheels: radius 21 mm, 14 mm wide, all six equal; arches radius 23.4 mm.
- Axles at Y 56 (front), 172 and 215 (rear tandem).

**Wheels and arches:**
- Off-road tyres like the sheet's close-up: a tall bulged sidewall with a bead ring, and 24 big lug blocks in two staggered rows; each lug runs over the shoulder and down the sidewall, with a sipe cut across it.
- Rims about half the tyre radius: a bright rolled silver lip, a deep gunmetal dish with ten spokes over a dark well, a stepped silver hub with eight lug nuts and a dark centre cap.
- Arch bands like the sheet (`model_h.band`): thick angular strips, mitred where their straight runs meet, bolted, standing out from the body. In front, an orange band rises from the bumper over the wheel and drops straight down behind it to a rubber foot, as the mudguard; at the rear, a green band over each tandem wheel. Black liners in every arch, over the full tyre width.
- Mudguards: behind each front wheel an orange mudguard fills the band's rear leg; behind the last rear wheels, ribbed mud flaps hang on bolted silver hangers.
- Clearances (print-in-place): every wheel clears its neighbours by at least 0.66 mm; the cab sides, the low side panels, the rear bumper and the rear face are notched round the wheels.

**Front:**
- Bumper centre: bolted silver posts either side of the grille foot, a black bay with a silver tow frame, split down the middle.
- Bumper ends: chunky silver corners with an amber fog lamp over two vent slats in a deep black recess, a square opening on the side, bolts.
- Chrome grille: four broad silver plates with turned-back ends and amber rivets, a short one over them, dark gaps, a black cap; a light grey flank plate with an amber slash on each side.
- Black headlight housings:
  - upper lamp: a wedge strip rising outwards in a dark bezel, with a pale running lamp under it;
  - lower lamp in an orange fascia;
  - both wrap round the corner, and both have glowing white-hot cores.
- Hood: a raised middle with twin dark scoops between orange shoulders over the headlights; three vent slots on each shoulder, creases and side vents.
- Orange front fenders with a rolled top edge, a brow over the lamps, a chamfered corner face with a bolted inset under the amber marker, a black liner, a rear vent and bolts.

**Cab:**
- Orange body with a raked, split windshield in two thick halves: two plain dark panes with crossed wipers, a light grey visor band with grab handles, a light grey lower frame, an orange frame, and a dark cowl with two amber marker lamps. A narrow slot window in the panel beside it.
- Black belt trim along the door shoulders, black kick panels with grey ribs, rain gutters under the roof edge.
- Raised grooved panels and slats on the cab back.
- Black side windows with sills; door lines, a door handle and a vertical door vent.
- Orange B-pillar trims at the cab back.
- Mirrors; silver side trim plates with bolts.
- Two dark roof pods with amber lamps in orange frames, on an orange edge over the windshield, with a black ribbed middle between them.
- Black roof fairing with an orange top panel. Its middle is the roof hatch.

**Behind the cab:**
- Twin thick chrome stacks each side: ribbed base sleeve, clamp ring with a bolt, perforated heat shield with bolted straps, a two-tier collar at roof height, smooth bent tops with dark bores.
- Silver stack boxes, each with a recessed panel holding a raised L bracket, bolted.
- Orange step boxes with black recesses and bolts.
- Low side panels: an angled silver block with a raised face, then a dark-green panel with a lower step, yellow slashes and bolts.
- Dark deck with ribs and tie-down pads. Two ribbed plates (the back skirt) and a grey bar with two finger slots (the waist latch) lie in it, in place of the sheet's round service hatch.

**Rear:**
- Green armoured rear body in two halves, each with:
  - layered armour: three plates on the upright band and three on the upper slope, bolted;
  - a black vent on the front plate and a lower front plate;
  - a dark bracket between the tandem wheels;
  - a yellow Z stripe and a yellow front tab;
  - light grey plates;
  - an amber side marker in a bezel and a louvred vent on the rear plate;
  - a load bed sunk between the green sides, with ribs, rack boxes and a silver rail on posts;
  - yellow corner caps with a small amber lamp.
- Rear face:
  - black centre recess with a three-bar yellow light and a slatted vent above it;
  - chamfered green blocks either side, standing proud, with a grooved inset;
  - upper lamp blocks (amber lamp over a second lens) in yellow C-brackets;
  - red tail lamps with bright cores, standing out in black bezels;
  - glowing cores in the three yellow bars;
  - black bumper with two D-ring shackles (clevis ears, a pin and a smooth D-ring) and a centre hitch plate.

Every part was rigid in step 1.

## Step 2: the legs (done)

The green rear body splits down the middle into two legs. Each leg then opens up into thigh, knee, shin, ankle, foot and toe, using only pieces the truck already has: the extra joints come from subdividing existing parts, not from new panels. `renders/legs_steps.jpg` shows the strokes and close-ups; `renders/legs_snaps.jpg` shows the snap joints, the shins and the heel.

The full list of 48 strokes (stacks, arms, legs, skirt, chest and head, in order) is in GUIDE.md section 5. The leg strokes: the shin slides 59 mm down the thigh; the leg slides 4.4 mm out, swings 90° down on its hip pin and locks with a last 1.6 mm push; the thigh armour and front pop 5 mm; the ankle slides 11 mm; the outer part of the shin with its two wheels pulls 3 mm out, turns 180° and presses back in, so the wheels are at the back of the leg (`renders/legs_way_round.jpg`); the toe slides 8 mm, the heel 6 mm; the knee cap flips up.

**Posable joints (robot mode), all print-in-place, no balls:**

| joint | range | click |
|---|---|---|
| hip (forward/back) | ±45° | pawl ratchet, 15°; **locked** at −45/0/+45 by dog teeth that engage when the leg slides out |
| thigh twist | ±30° | face detents, 15°, stop peg |
| leg out | 0 to 30° | face detents, 15° |
| knee | 0 to 90° | pawl ratchet, 15°; **locked** at 0/30/60/90 by a push-push yellow key |
| ankle tilt | ±15° | face detents, 15° |
| ankle roll | ±15° | face detents, 15° |

**Locks** (`renders/locks_section.png`, `renders/locks_viewer.jpg`): the pawls only index the clicks (about 0.01 N·m), so the joints that carry the weight lock:
- **knee:** a yellow key runs through the knee block along the pin. Its tooth sits in one of four slots in the thigh's knee knuckle. The bar is 2.4 × 2.2 mm with a 3.6 × 3.4 mm yellow button flush in the knee's outer side. Push its inner end to unlock (the button pops 7 mm out); push the button flush to lock. Holds about 0.33 N·m, 2× the worst knee load.
- **hip:** dog teeth on the knuckle's outer end drop into sockets in the skirt's outer lug when the leg is pushed the last 1.6 mm out. Slide the leg in to unlock, swing it, slide it out to lock.

Limits: spread the legs before twisting them; with the toe down keep the roll at 0. To re-pose a hip, set its twist to 0 first. The viewer's **Pose the robot** panel has sliders on the clicks and presets (wide stance, lunge, kneel, deep crouch, kick; all on lock positions). `pose_check_h.py` checks every stroke, every joint over its range, the joints with their neighbours at their ends and the presets; see GUIDE.md section 10.

How the leg is divided:
- **Thigh**: a solid grey thigh hangs from the hip knuckle. In truck mode it hides in a hollow inside the shin: the hollow runs up through the frame into the green body (37 mm deep, leaving a 1.7 mm skin under the body's front edge and the rack on top), so the thigh is nearly as deep as the shin. The shin slides 59 mm down it on a knee block that hangs from the thigh's knee knuckle; the top 13 mm of the block shows as the knee, with a ring round the pin and ribs across the back. The thigh houses two blocks that slide out and land flush (0.3 mm off its faces) so they read as bolted-on armour, not fins: a side block (5 mm outwards, with an amber lamp) and a front block (5 mm forward). Its back carries a vent recess with four slats; grooves ring it at the knee line. To widen it, the first rear axle's inner stub was shortened by 1.6 mm (it now starts at x 28.6 in the shin's outer wall).
- **Knee**: the shin's dark core between the thigh shell and the shin, with the knee cap flipped up over it.
- **Shin**: the green rear-body half. Its front was the truck's underside: a light grey V frame over dark ribs, faceted green plates, a yellow bar and a grey ankle plate, like the robot sheet. The knee cap has a dark ribbed centre between two yellow strips.
- **Wheel pod**: the outer part of each shin, with both rear wheels, their arches and the green side armour. It sits on one captive pivot, pulls 3 mm out, turns 180° and presses back in, where two pegs lock it. So the wheels are at the outer back of the leg and the side armour is in front of them. The truck's deck ends up on the back of the leg.
- **Foot**: the bottom 12 mm of the shin's inner block, between the wheels (below y 222), is split off and rides down with the rear face. That makes the foot a block instead of a 5 mm plate. The cut leaves a panel line in truck mode.
- **Heel**: the top of the rear face slides 6 mm back, so the sole is longer behind the leg, like the robot sheet's heel.
- **Toe**: the bumper half slides forward so the toe sticks out past the shin, with the amber toe lights on its front and the D-ring shackle under it.
- All six wheels turn on captive axles: silver axle r 2.0 with a retaining collar, 0.4 mm bore clearance. The front axles hang from dark hangers inside the fenders.

### Snaps and magnets

Every stroke now ends in a click, so the pose holds without friction tuning:
- **Slides** (thigh 59 mm, thigh armour, thigh front, ankle 11 mm, toe, heel): a 0.55 mm bump on each tongue drops into 0.95 mm dimples at both ends of its travel.
- **Hip**: a spring pawl finger in the skirt clicks into the toothed hip knuckle every 15° (truck at 0°, robot at 90°, then ±45° for posing).
- **Stance**: the same kind of bump on the knuckle's outer end clicks into a dimple in the outer lug once the leg has slid out.
- **Knee cap**: a 0.4 mm bump on the end of its knuckle clicks into dimples in the outer knee lug, cap down (truck) and cap up (robot).
- **Magnets** hold the two leg halves together in truck mode, so the rear body doesn't gap along its centre line: four pockets per leg on the inner face (6.2 mm across, 2.2 mm deep, for 6 × 2 mm disc magnets pressed in after printing), two on the shin and two on the foot. Fit them with opposite poles facing out on the two legs (north out on side A, south out on side B), so each pair attracts.

Checks (every pose, 12 samples per stroke, 0.3 mm tolerance):
- no clashes in any stroke;
- joint gaps in every pose: hip 0.4 mm, thigh 0.3, ankle 0.3, toe 0.3, knee pin 0.35, axles 0.4;
- each moving leg part is one connected solid (no loose bits). Two tie-down loops that floated above the rear deck were lowered onto it;
- the low side panel behind the step box now ends at the hip line (y 141), where the rear body starts, so the thick thigh clears it when the legs spread;
- closest wheel gaps: 1.1 mm (last wheel to the foot) and 1.3 mm (front wheel to the cab).

## Step 3: the skirt and the arms (done)

**Skirt** (`renders/skirt.jpg`): a part of its own between the torso and the legs, and the joint for both. No truck body piece is used for it. In truck mode it is hidden under the cab floor and inside the deck.
- **Legs:** it carries both hip pins, over the middle of the thighs, with the hip clicks and locks.
- **Torso:** a post under the cab runs in the skirt. The torso lifts 29 mm, turns 180° and drops 5 mm onto the skirt, where a rib and two feet stand in sockets, so it can't turn. This puts the torso straight over the legs, so the old 55 mm waist slide is gone.
- **Back:** two green flaps lie in the truck's deck and swing 270° round behind the hips. The arms on their brackets reach back under the torso and carry its rear.
- **Latch:** the grey plate with the yellow tongue on the skirt's back is a lever. Its hook closes over a bar under the torso, so the torso can't lift off.
- **In the truck** the pins of the side skirts lock the torso down.
- Load path, stress, balance and play before and after: GUIDE.md section 1.2 (estimates from `waist_check_h.py`).
- **Looks:** grey and green centre plate with a yellow tongue, two green front skirts with yellow bars that lift with the thighs, and side skirts that slide out, flare and drop a blade.

**Arms** (`renders/arms.jpg`): each whole side of the front of the truck is one arm.
- **Shoulder** (`renders/shoulders.jpg`): the front fender with its wheel, on an armour block that is folded into the empty engine bay in truck mode. On top, a dark cap with a closed louvred air intake in an orange frame slides 16.4 mm up. The fender's crown flips 180° in, so the wheel is bare.
- **Shoulder blade:** the hood's outer strip, on a hidden post. It lifts 4.2 mm out of its bed, turns 106° outwards and presses back in, where a key locks it: a swept orange blade with its tip high beyond the wheel, a light grey band with two rivets, and an amber lamp at its low end beside the chest. The bumper end folds 180° and lies flat behind the shoulder.
- **Upper arm:** slim and light grey, tapering to a black elbow with round covers. Its front is the inside of the fender's crown.
- **Forearm:** the panel behind the front wheel and the step box are its pointed orange elbow guard. The cab side (door, window, B-pillar and roof edge) unfolds 180° at the elbow and lies along the low side panel and the stack boxes. The ribbed air tank behind the cab is part of the cab side: when it unfolds, the tank turns up behind the elbow. The outer face of the green side tank then flips 180° over the silver boxes: its hidden side is an orange shell with a cuff and three closed light grey plates. An orange and dark green plate slides 13 mm up over the hollow in the forearm.
- **Fist:** 23 mm wide, to the robot sheet's size, which is wider than the door can hold in one piece. So it is stored folded in two: the inner half (thumb, index and middle finger) with the outer half (ring and little finger) on top. It slides 24.2 mm out of the door's end, the outer half swings 180° round beside the inner half, and a 4.2 mm push back in drops a peg into the door's end, which locks the fold (`renders/fists.jpg`).
- **Shoulder link:** hidden behind the front wheel. The side pulls out in two stages (27.2 mm on the shaft, 12 mm along the shoulder pin), swings up beside the chest and locks. Once the link has swung, the second stage can't slide back in.
- **Size:** the robot is 177 mm across the shoulder blades, 0.64 of its height, as on the robot sheet.

**Stacks** (`renders/stacks.jpg`): upright exhaust pipes, attached all the time. They stand on the silver boxes in truck mode. Each pair slides 27 mm up on a rail, and the arm that holds the rail swings 90° in behind the cab. On the robot they rise over the back rack, either side of the head, with their bends turned outwards.

## Step 4: the chest and the backpack (done)

`renders/chest.jpg` shows the chest beside the new robot sheet, `renders/chest_steps.jpg` how it folds, `renders/robot_step14.jpg` the robot beside the new robot sheet. GUIDE.md section 1.1 has the measurements, section 1.4 what still differs from the sheet.

**Proportions:** above the hood line the cab is 6 mm taller and 8 % wider. That makes room for the head and gives the arms thicker forearm armour. The sides of the truck are 2 mm wider each, for thicker forearms. The stacks, the bed, the grille and the windshield were then corrected after photos of a real truck (GUIDE.md section 1.3, `renders/truck_proportions.jpg`).

**Chest:** the two halves of the truck's windshield, side by side: two broad plain windows with a thin orange seam, as on the new robot sheet. The grille hangs below them as the abs.
- The cab splits at the hood line. The upper cab turns 180° on a round boss, so the windshield faces the robot's front.
- Each half of the windshield is one thick block: a light grey visor band with a grab handle, a black pane in a dark bevel with crossed wipers, a light grey lower frame with amber rivets, an orange frame and side, and an amber lamp in a dark housing under it. The housing is the cowl in the truck, flush with the hood. It tilts 38° forward on three lugs at the foot of the glass, so the raked window stands upright and its lamp hangs over the grille. A stop and a click hold it at both ends.
- The nose (middle of the hood, grille and headlights) hangs on a hinge at the foot of the windshield. It folds up in front of the windshield while the cab turns, then swings down below it. The hood folds shut across its middle and hides behind the grille.
- The grille hangs upright below the windows. Its foot stands in a socket in the front of the skirt, so the chest can't turn back.
- The headlights fold 70° back on upright hinges beside the grille and lie along the sides of the belly, so the waist is narrow. The abs are four broad silver plates that narrow to the waist. Light grey flank plates with amber slashes stand beside them, a second pair on the front of the skirt; the lower cab behind them is a dark recess.

**Back** (`renders/back.jpg`): a louvred rack stands on the back of the upper cab, between the stacks: two orange frames with light grey bezels and dark louvres, and a raised light grey spine plate. Below it the front wall of the lower cab, hidden under the hood in the truck, carries an amber lamp under each panel, light grey vertebra plates and flank plates.

## Step 5: the head and the roof (done)

`renders/head.jpg` shows the head beside the sheet's helmet, `renders/robot_step14.jpg` the robot beside the new robot sheet.

**Head:** modelled after the robot sheet's helmet, at the sheet's size: 21 mm from chin to helmet, 24 mm over the ears, fins 5 mm higher. It is sculpted in depth: a prow-shaped face, eyes deep under the brow, a crest leaning back over a faceted helmet, cheek guards that run back to the ears.
- In truck mode it lies face down in a well inside the cab, under the roof.
- It hangs on a collar with two arms on pins in the fairing. The collar swings 90° up, stops level across the opening and becomes the robot's collar, with raised lapels and a dark throat plate.
- It turns 60° to each side on a captive neck post, with a click every 30°.

**Roof:** the middle of the cab roof and black fairing is a hatch.
- Its front edge lies behind the dark middle between the roof lamps and its sides read as panel lines on the fairing.
- It opens 180° back on pins at the fairing's rear edge and lies flat behind the head.
- Its inside faces up on the robot, so it is sculpted too: ribs, two amber lights and a slotted orange lip.

**Size:** the robot is 276 mm tall to the tips of the fins, 283 mm to the tops of the stacks, 177 mm wide and 100 mm deep.

## Planned breakdown

These parts are already separate. Which truck part becomes which robot part, following the robot sheet:

| truck (step 1) | robot |
|---|---|
| windshield | its two halves are the two sides of the chest (done) |
| grille | abs, with its foot in the skirt (done) |
| middle of the hood | folded in two behind the grille (done) |
| headlights | folded back along the sides of the belly (done) |
| rest of the upper cab, with the louvred rack behind it | back (done) |
| lower cab's front wall, under the hood | lower back (done) |
| hood's outer strips | shoulder blades (done) |
| crowns of the front fenders | fronts of the upper arms (done) |
| bumper ends | flat behind the shoulders (done) |
| air tanks behind the cab | ribbed drums round the elbows (done) |
| front fenders with the front wheels | shoulders (done) |
| step boxes, panels behind the front wheels | elbow guards (done) |
| outer faces of the green side tanks | forearm shells (done) |
| low side panels, stack boxes, cab sides with doors and roof edges | forearms (done) |
| stacks | upright over the back, either side of the head (done) |
| cab roof, fairing | middle: a hatch that lies open behind the head; sides: the collar bones beside it (done) |
| inside the cab, under the roof | head and its collar (done) |
| deck behind the cab | back skirt, waist block and waist latch (done) |
| the two green rear-body halves | legs (green shins with a grey V frame) |
| rear tandem wheels | wheel pods at the outer back of the shins, two wheels per leg |
| rear face halves | feet (the lamps become the toe lights) |

## Files

| file | what it is |
|---|---|
| `model_h.py` | the truck parts (truck frame: X lateral, +X = side A; Y = 0 at the bumper, +Y rearward; Z up from the road) and, step by step, the joints |
| `viewer_h.py` | builds `Truck_to_Rover.html` from `viewer_h_template.html`: smooth normals and baked ambient occlusion |
| `h_text.py` | viewer words |
| `pose_check_h.py` | every stroke, joint, lock and pose: writes `renders/pose_report.txt` |
| `waist_check_h.py` | load, stress and balance estimates for the waist and hips: writes `renders/waist_report.txt` |
| `shape_h.py` | sculpting tools: fillets, grooves, revolved parts, the off-road wheel |
| `viewer_h_template.html` | model H's viewer page: smooth shading with crease-split normals, baked ambient occlusion |

Model H shares these files with the earlier models:
- `geom.py` (shapes and the wheel) and `shots.js` (stills) in `../f`;
- `kin.py` and `sculpt.py` in `../d`.

To rebuild:

```bash
python viewer_h.py
```
