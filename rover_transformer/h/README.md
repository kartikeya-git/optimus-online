# Model H: Rover Mk II, rebuilt from scratch

Model H starts again from nothing.

1. Build the truck from the Rover Mk II truck sheet.
2. Break pieces off it one joint at a time until it is the Rover Mk II robot from the robot sheet.

Every joint gets its modelled link, collision check and attachment check when it is added.

`Truck_to_Rover.html` is the interactive viewer. `renders/truck_vs_sheet.jpg` shows the truck sheet above model H in the same views; `renders/truck_details.jpg` shows close-ups of the truck's latest pass. `renders/robot_step17.jpg` shows the robot beside the newest robot sheet, `renders/truck_proportions.jpg` and `renders/truck_rear.jpg` the truck beside the newest truck sheet, `renders/leg_steps.jpg` how the legs fold. **`GUIDE.md` is the full build, transformation, joint and posing guide (kept up to date).**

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
   - more detail: an orange peak visor with amber corner markers over the windshield, a wider black hood band, vent slots on the hood shoulders, belt trim, kick panels and rain gutters on the cab, raised panels on the cab back, thicker ribbed stacks, amber side markers and a louvred vent on the rear body;
   - bigger wheels (radius 19.5 to 21 mm) in deeper arches, with mudguards and mud flaps (see below);
   - the viewer stores its meshes gzip-compressed (32-bit indices where a part needs them), so the denser model still loads quickly.

**Scale:**
- The sheet's side view measures to L = 240 mm. At that size the robot comes out about 235 mm tall, like the robot sheet.
- Truck size: 256 L × 102 W mm, 92 mm high to the roof and 107 mm to the exhaust tops (the cab grew 6 mm in height and 8 % in width above the hood line in step 4, and the wheel arches 2 mm a side for the bigger arms).
- Wheels: radius 21 mm, 14 mm wide, all six equal; arches radius 23.4 mm.
- Axles at Y 48 (front), 178 and 221 (rear tandem); the bumper's face is at Y −6.

**Wheels and arches:**
- Off-road tyres like the sheet's close-up: a tall bulged sidewall with a bead ring, and 24 big lug blocks in two staggered rows; each lug runs over the shoulder and down the sidewall, with a sipe cut across it.
- Rims about half the tyre radius: a bright rolled silver lip, a deep gunmetal dish with ten spokes over a dark well, a stepped silver hub with eight lug nuts and a dark centre cap.
- Arch bands like the sheet (`model_h.band`): thick angular strips, mitred where their straight runs meet, bolted, standing out from the body. In front, the mudguard is one angular orange arch close round the tyre; at the rear, one angular green mudguard a side over both wheels, which folds in on the robot. Black liners in every arch, over the full tyre width.
- Behind the last rear wheels hang grey mud flaps, the outer sides of the robot's boots.
- Clearances (print-in-place): every wheel clears its neighbours by at least 0.66 mm; the cab sides, the low side panels, the rear bumper and the rear face are notched round the wheels.

**Front** (after the newest truck sheet; `renders/truck_front.jpg`; GUIDE.md section 1.3): few large pieces, and every line on it is one the sheet draws.
- Grille in one piece: heavy light grey frame with bevelled corners, seven broad slats, a small vent scoop in the cap, narrower at the bottom.
- Headlights: one solid block a side with a grey cap, a tall and a narrow amber lamp in black, and a slanting outer end; the fender's corner closes flush round it.
- Bumper: two halves with large bevelled corners, dark fog-lamp fields, a dark number field, two tow hooks and a thin amber line.
- Hood: a middle that rises smoothly to the windshield with a black vent field, and one side piece a side with a long crease and a small intake, which runs into the mudguard.

**Cab:**
- Orange body with a raked, split windshield in two thick halves: two large dark panes, each in one thick orange frame with bevelled corners and with a wiper; a narrow upright bar between them.
- Black belt trim along the door shoulders, black kick panels with grey ribs, rain gutters under the roof edge.
- Raised grooved panels and slats on the cab back.
- Black side windows with sills; door lines, a door handle and a vertical door vent.
- Orange B-pillar trims at the cab back.
- Silver side trim plates with bolts.
- A black bar with four amber lamps over the windshield.
- Black roof fairing with an orange top panel. Its middle is the roof hatch.

**Behind the cab:**
- One plain polished exhaust pipe a side with a slanted top, in an upright perforated heat shield. Its top is 1.17 times as high as the roof fairing, as on the sheet.
- Silver stack boxes, each with a recessed panel holding a raised L bracket, bolted.
- Orange step boxes with black recesses and bolts.
- Low side panels: an angled silver block with a raised face, then a dark-green panel with a lower step, yellow slashes and bolts.
- Dark deck with ribs and tie-down pads. Two ribbed plates (the back skirt) and a grey bar with two finger slots (the waist latch) lie in it, in place of the sheet's round service hatch.

**Rear** (after the newest truck sheet; `renders/truck_rear.jpg`; GUIDE.md section 1.3):
- A long, low, dark green bed in two halves. Its deck is flat, 57 mm high (1.37 wheel diameters, 1.39 on the sheet), with a long rail along each side; between the rails a grey louvred plate, a dark ribbed channel and a grey square plate on each half: the backs of the robot's legs.
- One angular green mudguard a side over both rear axles, with a yellow cap at the rear corner.
- Rear face: two red twin tail lamps in dark frames, a small grey plate in the middle, a black lower half (the soles of the robot's boots) and grey mud flaps at the corners.

Every part was rigid in step 1.

## Step 2: the legs (done)

The green rear body splits down the middle into two legs. Each leg then opens up into thigh, knee, shin, ankle, foot and toe, using only pieces the truck already has. The legs follow the newest robot sheet: `renders/legs.jpg` and `renders/feet.jpg` show them beside it, `renders/leg_steps.jpg` shows the strokes.

The full list of 51 strokes (exhausts, arms, legs, skirt, chest and head, in order) is in GUIDE.md section 5. The leg strokes: the shin slides 52 mm down the thigh; the leg slides 4.4 mm out, swings 90° down on its hip pin and locks with a last 1.6 mm push; the ankle slides 15 mm; the plate with the two wheels pulls 3 mm out of the shin, turns 180° and presses back in, so the wheels are at the back of the leg; the mudguard on it folds 118° in and becomes the shin's green side; the toe slides 10.4 mm, the heel 12 mm; the outer side of the boot folds 90° up; the knee piece slides 22 mm up. At the end each leg swings 11° to the side with its sole flat: the robot's stance.

**Posable joints (robot mode), all print-in-place, no balls:**

| joint | range | click |
|---|---|---|
| hip (forward/back) | ±45° | pawl ratchet, 15°; **locked** at −45/0/+45 by dog teeth that engage when the leg slides out |
| thigh twist | ±30° | face detents, 15°, stop peg |
| leg out | 0 to 33° | face detents, 11° |
| knee | 0 to 90° | pawl ratchet, 15°; **locked** at 0/30/60/90 by a push-push yellow key |
| ankle tilt | ±15° | face detents, 15° |
| ankle roll | ±11° | face detents, 11° |

**Locks** (`renders/locks_section.png`, `renders/locks_viewer.jpg`): the pawls only index the clicks (about 0.01 N·m), so the joints that carry the weight lock:
- **knee:** a yellow key runs through the knee block along the pin. Its tooth sits in one of four slots in the thigh's knee knuckle. The bar is 2.4 × 2.2 mm with a 3.6 × 3.4 mm yellow button flush in the knee's outer side. Push its inner end to unlock (the button pops 7 mm out); push the button flush to lock. Holds about 0.33 N·m, 2× the worst knee load.
- **hip:** dog teeth on the knuckle's outer end drop into sockets in the skirt's outer lug when the leg is pushed the last 1.6 mm out. Slide the leg in to unlock, swing it, slide it out to lock.

Limits: turn the toes straight before the legs come together, and don't turn them in with a leg swung forward. To re-pose a hip, set its twist to 0 first. The viewer's **Pose the robot** panel has sliders on the clicks and presets (wide stance, lunge, kneel, deep crouch, kick, legs straight, arms forward, guard; all on lock positions). `pose_check_h.py` checks every stroke, every joint over its range, the joints with their neighbours at their ends and the presets; see GUIDE.md section 10.

How the leg is divided:
- **Thigh**: slim, light grey, flat faces with cut-off edges, 23 mm wide at the hip and 19 at the knee, with one long recessed panel. In truck mode it hides in a hollow inside the shin; the shin slides 52 mm down it on a knee block that hangs from the thigh's knee knuckle.
- **Knee**: a dark round joint with a cover on each side. In front of it stands the knee piece, dark ribs between two orange bars: in the truck it lies in a slot behind the V, and it slides 22 mm up between the V's arms.
- **Shin**: the green rear-body half, tapered at the knee and the ankle. Its front was the truck's underside: a wide light grey V with a small square panel, an amber lamp, silver ribs, a square light grey plate, green facets on both sides and a light grey plate with an amber lamp on the inner side. Its back is the truck's deck.
- **Wheel pod**: a dark plate with both rear wheels. It sits on one captive pivot, pulls 3 mm out, turns 180° and presses back in, where two pegs lock it. So the wheels stand at the outer back of the leg, free beside the shin, and show from the front.
- **Rear mudguard**: hangs on the wheel pod on two hinges. It lies over the wheels in the truck and folds 118° in on the robot, where it is the shin's green outer side.
- **Foot**: dark grey and black. Its body is the rear face: a sloping instep with light grey blocks and a short orange stripe, under a stepped light grey ankle.
- **Heel**: the end of the deck; it slides 12 mm back.
- **Toe**: two light grey blocks with black between them on a black sole. It is stored inside the foot and slides 10.4 mm forward.
- **Boot side**: the truck's outer tail corner with its red lamp and the mud flap folds 90° up on an 18 mm hinge and stands beside the ankle.
- All six wheels turn on captive axles: silver axle r 2.0 with a retaining collar, 0.4 mm bore clearance. The front axles hang from dark hangers inside the fenders.

### Snaps and magnets

Every stroke now ends in a click, so the pose holds without friction tuning:
- **Slides** (thigh 52 mm, ankle 15 mm, toe 10.4 mm, heel 12 mm, knee piece 22 mm): a 0.5 to 0.55 mm bump on each tongue drops into 0.95 mm dimples at both ends of its travel.
- **Hip**: a spring pawl finger in the skirt clicks into the toothed hip knuckle every 15° (truck at 0°, robot at 90°, then ±45° for posing).
- **Stance**: the same kind of bump on the knuckle's outer end clicks into a dimple in the outer lug once the leg has slid out.
- **Boot side** and **rear mudguard**: a bump on the hinge clicks at both ends.
- **Magnets** hold the two leg halves together in truck mode, so the rear body doesn't gap along its centre line: three pockets per leg on the inner face (6.2 mm across, 2.2 mm deep, for 6 × 2 mm disc magnets pressed in after printing), two on the shin, one on the foot. Fit them with opposite poles facing out on the two legs (north out on side A, south out on side B), so each pair attracts.

Checks (every pose, 12 samples per stroke, 0.3 mm tolerance):
- no clashes in any stroke;
- joint gaps in every pose: hip 0.4 mm, thigh 0.3, ankle 0.3, toe 0.3, knee pin 0.35, axles 0.4;
- each moving leg part is one connected solid (no loose bits).;
- the low side panel behind the step box now ends at the hip line (y 141), where the rear body starts, so the thick thigh clears it when the legs spread;
- closest wheel gaps: 1.1 mm (last wheel to the foot) and 1.3 mm (front wheel to the cab).

## Step 3: the skirt and the arms (done)

**Skirt** (`renders/skirt.jpg`): a part of its own between the torso and the legs, and the joint for both. No truck body piece is used for it. In truck mode it is hidden under the cab floor and inside the deck.
- **Legs:** it carries both hip pins, over the middle of the thighs, with the hip clicks and locks.
- **Torso:** a post under the cab runs in the skirt. The torso lifts 29 mm, turns 180° and drops 5 mm onto the skirt, where a rib and two feet stand in sockets, so it can't turn. This puts the torso straight over the legs, so the old 55 mm waist slide is gone.
- **Back:** two green flaps with amber lamps lie in the truck's deck and swing 270° round behind the hips. The arms on their brackets reach back under the torso and carry its rear.
- **Latch:** the light grey plate with the amber tongue on the skirt's back is a lever. Its hook closes over a bar under the torso, so the torso can't lift off.
- **In the truck** the guide bars of the side skirts lock the torso down.
- Load path, stress, balance and play before and after: GUIDE.md section 1.2 (estimates from `waist_check_h.py`).
- **Looks** (`renders/waist.jpg`): two green front flaps whose upper half is a light grey facet, which lift with the thighs; a light grey centre plate with an amber lamp and a green tip with two orange bars that slides 11 mm down; one long green side skirt each side with a dark raised panel, which slides out, flares 10° with a click and lets its lower plate down 17 mm.

**Arms** (`renders/arms.jpg`): each whole side of the front of the truck is one arm.
- **Shoulder** (`renders/shoulders.jpg`): the mudguard with its wheel, on an orange body that is folded into the empty engine bay in truck mode. On top, a vent housing with closed black louvres slides 14 mm up. The mudguard's top slides 17 mm in, so the wheel is bare. The bumper half folds 180° and closes the shoulder's back.
- **Shoulder plate:** the hood's side piece, on a hidden post. It lifts 2 mm out of its bed, turns 112° outwards and presses back in, where a key locks it. It covers the whole front of the shoulder; its light grey band with two round bolts falls towards the chest and is hidden in the truck.
- **Upper arm:** slim and light grey under the orange shoulder, tapering to a black elbow with round covers.
- **Forearm:** the panel behind the front wheel and the step box are its pointed orange elbow guard. The cab side (door, window, B-pillar and roof edge) unfolds 180° at the elbow and lies along the low side panel and the stack boxes. The ribbed air tank behind the cab is part of the cab side: when it unfolds, the tank turns up behind the elbow. The outer face of the green side tank then flips 180° over the silver boxes: its hidden side is an orange shell with a cuff and three closed light grey plates. An orange and dark green plate slides 13 mm up over the hollow in the forearm.
- **Fist:** 23 mm wide, to the robot sheet's size, which is wider than the door can hold in one piece. So it is stored folded in two: the inner half (thumb, index and middle finger) with the outer half (ring and little finger) on top. It slides 24.2 mm out of the door's end, the outer half swings 180° round beside the inner half, and a 4.2 mm push back in drops a peg into the door's end, which locks the fold (`renders/fists.jpg`).
- **Shoulder link:** hidden behind the front wheel. The side pulls out in two stages (27.2 mm on the shaft, 12 mm along the shoulder pin), swings up beside the chest and locks. Once the link has swung, the second stage can't slide back in.
- **Size:** the robot is 177 mm across the shoulders, 0.64 of its height to the fins, as on the robot sheet.

**Exhausts** (`renders/stacks.jpg`): upright, attached all the time. They stand on the silver boxes in truck mode. Each heat shield slides 27 mm up on a rail while its pipe sinks 18 mm into it, and the arm that holds the rail swings 90° in behind the cab. On the robot they stand over the back rack, either side of the head.

## Step 4: the chest and the backpack (done)

`renders/chest.jpg` shows the chest beside the new robot sheet, `renders/chest_steps.jpg` how it folds, `renders/robot_step17.jpg` the robot beside the new robot sheet. GUIDE.md section 1.1 has the measurements, section 1.4 what still differs from the sheet.

**Proportions:** above the hood line the cab is 6 mm taller and 8 % wider. That makes room for the head and gives the arms thicker forearm armour. The sides of the truck are 2 mm wider each, for thicker forearms. The front now follows the newest truck sheet (GUIDE.md section 1.3, `renders/truck_proportions.jpg`).

**Chest:** the two halves of the truck's windshield, side by side: two large windows, each in its own thick orange frame, as on the newest robot sheet. The grille hangs below them as the abs.
- The cab splits at the hood line. The upper cab turns 180° on a round boss, so the windshield faces the robot's front.
- Each half of the windshield is one thick block: a large dark pane with a wiper, an orange frame with bevelled corners, a light grey brow with two bolts on top (flat under the roof bar in the truck) and a dark chin. It tilts 38° forward on three lugs at the foot of the glass, so the raked window stands upright and its lower edge fits round the grille's cap. A stop and a click hold it at both ends.
- The nose (middle of the hood, grille and headlights) hangs on a hinge at the foot of the windshield. It folds up in front of the windshield while the cab turns, then swings down below it. The hood folds shut across its middle and hides behind the grille.
- The grille hangs upright below the windows. Its foot stands in a socket in the front of the skirt, so the chest can't turn back.
- The headlight blocks slide 13 mm in on slanting rails behind the grille, before the nose folds up, so their two lamps stand close beside the abs. Dark stepped blocks on the front of the skirt fill the waist beside them.

**Back** (`renders/back.jpg`): a louvred rack stands on the back of the upper cab, between the exhausts: two orange frames with light grey bezels and dark louvres, and a light grey spine plate in an orange frame. Below it the front wall of the lower cab, hidden under the hood in the truck, carries dark stepped plates with light grey vertebra plates down the middle.

## Step 5: the head and the roof (done)

`renders/head.jpg` shows the head beside the sheet's helmet, `renders/robot_step17.jpg` the robot beside the new robot sheet.

**Head:** modelled after the robot sheet's helmet, at the sheet's size: 21 mm from chin to helmet, 24 mm over the ears, fins 5 mm higher. It is sculpted in depth: a prow-shaped face, eyes deep under the brow, a crest leaning back over a faceted helmet, cheek guards that run back to the ears.
- In truck mode it lies face down in a well inside the cab, under the roof.
- It hangs on a collar with two arms on pins in the fairing. The collar swings 90° up, stops level across the opening and becomes the robot's collar, with raised lapels and a dark throat plate.
- It turns 60° to each side on a captive neck post, with a click every 30°.

**Roof:** the middle of the cab roof and black fairing is a hatch.
- Its front edge lies behind the black roof bar and its sides read as panel lines on the fairing.
- It opens 180° back on pins at the fairing's rear edge and lies flat behind the head.
- Its inside faces up on the robot, so it is sculpted too: ribs, two amber lights and a slotted orange lip.

**Size:** the robot is 278 mm tall to the tips of the fins, 286 mm to the exhaust tops, 177 mm wide and 113 mm deep.

## Planned breakdown

These parts are already separate. Which truck part becomes which robot part, following the robot sheet:

| truck (step 1) | robot |
|---|---|
| windshield | its two halves are the two sides of the chest (done) |
| grille | abs, with its foot in the skirt (done) |
| middle of the hood | folded in two behind the grille (done) |
| headlights | slid in beside the abs (done) |
| rest of the upper cab, with the louvred rack behind it | back (done) |
| lower cab's front wall, under the hood | lower back (done) |
| hood's side pieces | shoulder plates (done) |
| tops of the mudguards | lower ends of the shoulders (done) |
| bumper halves | flat behind the shoulders (done) |
| air tanks behind the cab | ribbed drums round the elbows (done) |
| front fenders with the front wheels | shoulders (done) |
| step boxes, panels behind the front wheels | elbow guards (done) |
| outer faces of the green side tanks | forearm shells (done) |
| low side panels, stack boxes, cab sides with doors and roof edges | forearms (done) |
| exhausts | upright over the back, either side of the head (done) |
| cab roof, fairing | middle: a hatch that lies open behind the head; sides: the collar bones beside it (done) |
| inside the cab, under the roof | head and its collar (done) |
| deck behind the cab | back skirt, waist block and waist latch (done) |
| the two green rear-body halves | legs (green shins with a grey V frame) |
| rear tandem wheels | wheel pods at the outer back of the shins, two wheels per leg (done) |
| mudguards over the rear wheels | the shins' green outer sides (done) |
| flat deck between the rails | backs of the shins (done) |
| rear face halves | boots: body and, folded up, the outer sides (done) |
| end of the deck | heels (done) |
| black lower half of the rear face | toes (done) |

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
