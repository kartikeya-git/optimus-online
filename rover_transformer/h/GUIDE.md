# Model H build and transformation guide

This is the living reference for model H, the print-in-place Rover Mk II truck that transforms into the robot. Update it every time a joint, part or step changes; section 11 is the change log.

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

Files: `model_h.py` (geometry and joints), `pose_check_h.py` (all checks, writes `renders/pose_report.txt`), `viewer_h.py` (builds `Truck_to_Rover.html`), `shots_h.js` (still renders), `lock_diagram_h.py` (lock cross-sections), `README.md` (design notes).

---

## 1. Overview and status

The toy prints as **one closed truck** (244 × 103 × 94 mm, 99 mm to the stack tops) plus **two pairs of stacks** that plug in. Every joint is printed in place: no assembly, no screws, no balls. The stacks are the only loose parts; everything else stays connected. The only bought parts are 8 disc magnets that hold the two leg halves together in truck mode.

| Area | Status | Notes |
|---|---|---|
| Truck (step 1) | done | Matches the Rover Mk II truck sheet (`renders/truck_seams.jpg`). The cab above the hood line is 6 mm taller and 8 % wider than in the first version, for the chest and the arms |
| Legs (step 2) | done | 10 transformation strokes, then 6 posable click joints per leg, with locks on the hip and knee (`renders/legs_steps.jpg`, `legs_joints.jpg`, `legs_poses.jpg`, `locks_section.png`, `locks_viewer.jpg`) |
| Skirt | done | A part of its own between the torso and the legs, and the joint for both: it carries the hip pins, the torso's lift-and-turn post, and the front and side skirts (`renders/skirt.jpg`) |
| Arms | done | Broad shoulders and bulky forearms, to the robot sheet's proportions. Each side pulls out in two stages, so a shoulder half that is folded into the empty engine bay in truck mode fills the space beside the chest. Each whole side of the front of the truck is one arm: headlight folded onto the front fender = shoulder, step box = upper arm, side panel + stack boxes + cab side with its door = forearm (`renders/arms.jpg`) |
| Fists | done | To the robot sheet's size. Each fist is folded in two inside the door: it slides out, its outer half swings round beside the inner half, and a push back in locks it (`renders/fists.jpg`) |
| Stacks | done | Removable plugs: on the silver boxes in truck mode, either side of the grille on the robot's back in robot mode |
| Chest | done | The upper cab turns 180° and slides forward: the windshield, in one piece, is the chest, over a lower chest (slanted lamps, grille) that was hidden behind the deck (`renders/chest.jpg`) |
| Nose | done | The hood folds up behind the chest and locks, the grille folds down over it: the robot's back, with the stacks in two channels either side of the grille |
| Head and roof | done | The robot's own head, after the robot sheet's helmet. It lies face down inside the cab. The middle of the cab roof opens back like a hatch, the head swings up on a collar, and it turns left and right (`renders/head.jpg`) |
| Belly panel, back skirt | to do | From the video study: a slatted panel over the waist post and a green skirt behind the hips |

Robot so far: 176 mm wide, 118 mm deep and 278 mm tall to the tips of the head's fins. The top of the helmet is at 273 mm, the shoulder pads at 269 mm. Shoulder width against the full height is 0.63; on the robot sheet it is about 0.71, because our legs are longer.

| Head, mm | Ours | Robot sheet, at our size |
|---|---|---|
| Chin to the top of the helmet | 21 | about 21 |
| Width over the ears | 24 | about 24 |
| Top of the helmet above the shoulder pads | 4 | about 4.5 |
| Fins above the helmet | 5 | 5 to 7 |

| Front view, mm | Before | Now | Robot sheet, at our size |
|---|---|---|---|
| Width over the arms | 148 | 176 | about 179 |
| Shoulder armour | 39 | 51 | 52 to 54 |
| Forearm with its armour | 26 | 33 | about 38 |
| Fist, across the knuckles | 11 | 23 | about 24 |
| Fist, height below the forearm | 14 | 20 | about 20 |

---

## 2. What you need (parts list)

| Item | Qty | Spec | Where |
|---|---|---|---|
| Filament | about 550 g plus supports (solid volume 920 cm³) | PLA or PLA+ (PETG works with clearance tuning, see 3) | the truck in one print, the two pairs of stacks beside it |
| Disc magnets | **8** | 6 mm Ø × 2 mm, neodymium N35 or stronger | 4 per leg, inner faces of the rear body (2 shin, 2 foot) |
| Glue (optional) | a drop each | thin CA, only if a magnet is loose in its pocket | magnet pockets |

Magnet pockets (side A; side B is the mirror), in truck coordinates (Y back from the front bumper, Z up), on the leg's inner face at x = 0.3:

| Pocket | Y, Z (mm) | Part |
|---|---|---|
| shin upper | 205, 45 | rear body (shin) |
| shin lower | 205, 24 | rear body (shin) |
| foot upper | 228, 54 | foot |
| foot lower | 228, 45 | foot |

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
| Orientation | truck upright on its wheels; stacks standing on their foot plates' plugs, with supports | the hip, knee and axle pins all lie horizontally (along X); the ankle Z pin is vertical |

**The head prints lying face down inside the closed cab.** It needs supports under its face, and the roof hatch needs them under its inside. You can reach them once the hatch is open, so keep them out of the two hinges, the seam round the hatch and the neck. Water-soluble support is the easiest here if your printer has it.

**Clearances used (design):**

| Gap | Value | Joints |
|---|---|---|
| Pin in bore | 0.35 to 0.4 mm radial | hip pin 0.4, knee pin 0.35, twist post 0.35, abduction pin 0.35, ankle pins 0.35, knee cap 0.35, axles 0.4 |
| Sliding faces | 0.3 mm | thigh, armour, front plate, ankle, toe, heel, all hinge faces |
| Ratchet knuckle to its housing | 0.4 mm | hip knuckle in the skirt |
| Torso post in its bore | 0.3 mm | skirt |
| Shoulder shaft, link eye, door hinge, headlight pin | 0.2 to 0.3 mm | arms |
| Chest carriage, chest turntable, hood and grille hinges | 0.3 to 0.35 mm | chest, nose |
| Roof hatch, collar and head: hinge pins, neck post, seams | 0.3 mm (0.2 at the click bumps) | roof, head |
| Upper cab to lower cab | 0.4 mm | the seam at the hood line, round the whole cab |
| Stack plugs in their sockets | 0.15 mm radial | friction fit; sand the plugs if tight, add a wrap of tape if loose |
| Fender seam | 0.17 to 0.25 mm | fender against the cab, hood, bumper and door: the tightest seams in the print |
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
   4. slides: thigh, armour, front plate, ankle, toe and heel, a little at a time;
   5. arms: slide each side all the way out (both stages, 39.2 mm) before trying to swing it, then work the elbow, door and headlight. Slide the fist right out before you open its outer half: inside the door it can't turn;
   6. chest and nose: with both sides pulled out, turn the upper cab a little each way before sliding it; then lift the hood and work the grille hinge;
   7. roof and head: lift the hatch with a fingernail in the slot behind the light bar, a little at a time, until it lies flat back. Take out the supports round the head, then swing the head up by its collar and turn it a few clicks each way;
   8. knee lock keys: push each in and out a few times (inner end to unlock, outer stud to lock) until it clicks cleanly at both ends.
3. If a joint is stiff, **work it back and forth**; don't force it to the end in one go. A slide that is fused can be freed with a thin blade along the seam (0.3 mm).
4. **Fit the magnets** (see 2 for polarity): press each into its pocket flush or slightly below; add a drop of CA only if it is loose.
5. Close the truck and check the two leg halves pull together along the centre line.
6. Push the stacks into the silver boxes.

---

## 5. Transformation: truck → robot

Start in truck mode on a table. Do both legs (A and B) at each step. Each stroke ends in a click or detent. The head comes last: strokes 37 and 38.

| # | Stroke | What moves | How | Ends with |
|---|---|---|---|---|
| 1 | Stacks off | each pair of stacks | pull it 62 mm straight up out of its boxes | loose in your hand |
| 2 | Sides out | each whole side of the front: headlight, fender, wheel, step box, cab side, side panel | pull it 39.2 mm straight out, in two stages: 27.2 mm on the shoulder shaft and 12 mm along the shoulder pin | both stops: the shaft's wing, and the link's eye against the hub on the pin's inner end |
| 3 | Chest turn | the upper cab: windshield, roof, light bar | turn it 180° | click; the windshield faces the robot's front |
| 4 | Chest forward | the same, on its carriage | slide it 23 mm over the deck, away from the hood | click; it runs onto two cleats on the deck: **can't turn back** |
| 5 | Shoulders up | each side, on the hidden shoulder link | swing the link 148° up and back; keep the side level | beside the chest; the link has left its channel, so the 12 mm stage **can't slide back in** |
| 6 | Headlights out | headlight, bumper end and brow as one unit | pull it 10 mm out along its 45° pin | free to turn |
| 7 | Headlights over | the same | turn it 180° on the pin, inwards | lamps face forward |
| 8 | Headlights in | the same | push it back in | its stepped back locks in the shoulder |
| 9 | Shoulder lock | shoulder link | push the side 2.5 mm back in | the wing drops into its socket: **shoulder locked** |
| 10 | Hood up | hood with the grille on its front edge | fold it 90° up behind the chest | click |
| 11 | Hood lock | the same | let it drop 3.2 mm on its hinge | the flat pin slides into its slot: **hood locked** |
| 12 | Grille down | grille and bumper centre | fold them 90° down flat against the hood | click; they are the robot's back |
| 13 | Stacks across | each pair of stacks | carry it behind the hood, bends pointing back | above its channel |
| 14 | Stacks lower | the same | lower it behind the hood | plugs just above the boxes |
| 15 | Stacks in | the same | move it in against the back | in its channel |
| 16 | Stacks on the back | the same | push it 7.4 mm down into the plug box | friction fit |
| 17 | Thighs | shin slides down the thigh and knee block | pull each shin 59 mm down (legs still level) | detent at the end |
| 18 | Waist up | the whole torso | lift the cab 24 mm off the skirt on its post | the post's flange stops it; the key leaves its slot |
| 19 | Side skirts out | hanger with its skirt | slide 9.8 mm out | captive pin heads |
| 20 | Stance | whole leg | slide 4.4 mm outwards along the hip pin | clear of the other leg, not locked yet |
| 21 | Hips | each leg | swing down 90° on its hip pin in the skirt | the hip pawl clicks every 15° |
| 22 | Hip lock | whole leg | push the last 1.6 mm out | the dogs drop into the skirt's sockets: **hip locked** |
| 23 | Waist turn | the whole torso | turn it 180° on the skirt | the key clicks into a dimple and rests on the skirt, so the torso can't drop |
| 24 | Thigh armour | grey side plate | slide 5 mm outwards | lands flush, detent |
| 25 | Thigh front | grey front plate | slide 5 mm forward | lands flush, detent |
| 26 | Ankles | foot on its tongue | pull the foot 10 mm out of the shin | detent at the end |
| 27 | Toes | bumper half (toe lights, shackle) | slide 8 mm forward | detent |
| 28 | Heels | top of the rear face | slide 6 mm back | detent |
| 29 | Knees | knee cap | flip 180° up over the knee | clicks up, amber knee lights face forward |
| 30 | Arms down | the whole arm | swing down 90° about the front wheel's axle line | click |
| 31 | Forearms | cab side with door, window and roof edge | unfold 180° at the elbow | lies along the forearm, click |
| 32 | Fists out | fist, folded in two | slide 24.2 mm out of the door's end, as far as it goes | click |
| 33 | Fists open | outer half: ring and little finger | swing 180° round beside the inner half | lies flush, four fingers in a row |
| 34 | Fist lock | whole fist | push 4.2 mm back in | click; its peg sits in the door's end, so it can't fold |
| 35 | Side skirts flare | green side plates | swing 12° out | friction |
| 36 | Side skirt blades | lower blade | slide 12 mm down out of the plate | friction |
| 37 | Roof open | the middle strip of the cab roof and fairing | lift its front edge, just behind the light bar, and open it 180° back | click; it lies flat over the middle of the gap between the chest and the folded hood |
| 38 | Head up | the head with its collar | swing it 90° up out of the cab | click; a tab on each side of the collar stops it level across the opening |

Robot mode. All joints are at zero; hips and knees are locked (knee keys stay flush through the whole transformation). Now pose (section 8).

## 6. Transformation: robot → truck

1. **Reset all poses to zero first:**
   - hip at the 90° click;
   - head facing forward; arms and elbows, twist, abduction, knee, ankle tilt and ankle roll at 0; front skirts down;
   - **knee keys pushed flush** (locked at 0). A key left sticking out hits the shin when it slides back up.

   The truck only closes from zero; a leg that is twisted or bent will hit the torso.
2. Then reverse the strokes, last one first (38 to 1). The ones that must not be skipped:
   1. head: turn it to face forward, swing it down into the cab, then shut the roof hatch. The hatch only shuts over the lowered head. Shut it before you move the hood: its front lip lies over the folded hood's edge;
   2. fists: pull each one 4.2 mm out to unlock it, fold the outer half back on top, then slide it all the way in. Doors folded shut and blades in, all before the arms swing up;
   3. turn the torso back 180° **before** lowering it: the key only drops into its slot facing forward;
   4. legs: 1.6 mm in to unlock, up 90°, then 4.4 mm in;
   5. lower the torso onto the skirt, then slide the shins up 59 mm;
   6. stacks: push them up out of the plug boxes and off the back;
   7. nose: fold the grille up first, then lift the hood 3.2 mm to unlock it and fold it down. The grille hits the hinge arms if the hood goes down first with the grille folded;
   8. shoulders: pull each side 2.5 mm out to unlock; headlights out, over and in; then swing the side down and leave it out;
   9. chest: slide it back 23 mm off its cleats, then turn it 180°;
   10. push the sides in, both stages, until the seams close. The shoulder only slides in along its pin when the link is down and lined up with its channel. Then push the stacks into the silver boxes.

---

## 7. Joint catalogue

Strength figures are estimates for PLA (E ≈ 3.5 GPa) from the modelled sizes; confirm with a test print.

### 7.1 Click mechanisms used

| Mechanism | Geometry | Feel / strength (estimate) | Used on |
|---|---|---|---|
| **Pawl ratchet** | knuckle r 6 with 24 axial grooves (r 0.65, 15° apart); a cantilever spring finger 5.2 × 1.4 mm, about 11 to 12 mm long, with a 0.3 mm tooth; 0.3 mm seated clearance, 0.2 mm ride-over | finger force about 1.6 N at 0.2 mm (strain 0.3 %, well under PLA's limit); holding torque about 0.01 N·m. A firm, audible click | hip, knee |
| **Face detent** | 0.55 mm-radius bump standing 0.4 mm proud of one face, 0.95 mm-radius dimples in the other; 0.3 mm gap, so 0.1 mm interference | light click; holds a position against light knocks, not against load | twist, abduction, ankle tilt and roll, every slide, hip (truck lock), stance |
| **Arc groove** | a bump on the knuckle end runs in a groove cut in the outer lug | positive stop at the end of the stance slide | stance |
| **Hard stops** | stop peg in an arc groove; fan slot ends | define the range so a joint cannot be over-driven | twist (±30), abduction (−3..33 slot) |
| **Magnets** | 6 × 2 mm discs, 4 pairs | hold the leg halves together in truck mode only | rear body centre line |
| **Sliding key lock** | yellow bar 2.4 × 2.2 mm through the knee block along the knee pin, with a 3.6 × 3.4 mm ribbed button flush in the knee's outer face and a 1.1 × 1.35 mm tooth 6.6 mm long; 4 slots 1.7 wide, 0.85 deep in the thigh's knee knuckle, 30° apart; 7 mm travel; detent bump at both ends. Parallel-sided tooth, so load can't push it out | holds about 0.33 N·m (tooth bending at 35 MPa), 2× the worst knee load; 3° free play | knee (0, 30, 60, 90°) |
| **Stance dog clutch** | 3 dog teeth (r 4.9 to 6.1, 20° wide, 1.5 mm proud) on the hip knuckle's outer end; 4 sockets in the skirt's outer lug face (the one at 135° bears the load). The last 1.6 mm of the stance slide engages them | about 0.15 N·m with one tooth bearing (two or three bear at 0°), 2× the current hip load; about 5° free play | hip (−45, 0, +45°) |
| **Shoulder wing** | a 3 mm wide, 2.8 mm deep wing on the shaft's inner end. It runs in a keyway, turns in a chamber and drops into a socket when the side is pushed in 2.5 mm | blocks an 8° forced turn at both ends; strength not yet estimated | shoulder link |
| **Stepped back** | the back of the headlight unit is stepped and sits in a matching step in the shoulder | can't turn unless pulled 10 mm out | headlight |
| **Deck cleats** | two 4.8 mm wide cleats, 2 mm proud, at the front corners of the deck; the chest's front edge slides over them into two notches, 0.3 mm clearance | blocks a 4° forced turn; strength not yet estimated | chest |
| **Flat pin and slot** | the ends of the hood's hinge pin are flat bars, 1.6 × 5.4 mm. They turn in round chambers (r 3.12) and drop into 2.2 mm slots when the folded hood drops 3.2 mm | blocks an 8° forced turn; strength not yet estimated. The hood's own weight keeps it down | hood |
| **Link and channel** | the shoulder's inner half has a channel that the link lies in while the side is in. Once the link has swung, it is out of line with the channel | pushing the side 4 mm back in along the pin is blocked with the arm up and down; strength not yet estimated | shoulder, 12 mm stage |
| **Stop tab** | a 1.4 mm wide tab on each edge of the collar runs in a recess in the cab and meets its ceiling when the collar is level; a 0.55 mm proud bump on each edge rides over a ridge just before both ends | pushing the raised head 8° further is blocked; folding it back only has the click against it. Strength not yet estimated | head lift |
| **Hatch clicks** | the same bumps, two on each side of the roof hatch: near its hinge (shut and open) and near its front (shut) | light click; open, the hatch also lies on the cab's rear edge | roof hatch |
| **Friction plug** | r 2.5 plugs, 7 mm deep, 0.15 mm clearance | holds by friction only; not tested | stacks |

### 7.2 Joint by joint (per leg)

| Joint | Part (parent) | Type | Axis / travel | Pin and clearance | Click | Range | Truck-mode lock |
|---|---|---|---|---|---|---|---|
| **Torso lift and turn** | `chassis` torso (skirt) | cylindrical, keyed | 24 mm up, then 180° about Z at y 114 | post r 3.6 in a 3.9 bore; flange r 4.6 captive in the skirt; key 4 × 8.5 mm | dimple at 180° | two positions | down, key in its slot |
| Front skirt | `fskirt_` (skirt) | hinge | X through (y 99.4, z 39) | pin r 0.9, 0.3 | none: the thigh pushes it up | 0 to 80 | hangs under the cab floor |
| Side skirt | `shang_`, `sskirt_`, `sblade_` (skirt) | slide, hinge, slide | 9.8 mm out; Y hinge at (x 27, z 36.6); 12 mm down | captive pins r 1.8; hinge pin r 0.9; blade in a slot, all 0.3 | none | flare 12, up to 40 more | in, behind the arm |
| **Chest slide** | `turn` carriage (lower cab) | prismatic | 23 mm along Y | two T feet (6 mm wide heads) in T slots, 0.3 to 0.35 | bump and dimples at both ends | two positions | back, blocked by the door frames |
| **Chest turn** | `chest` upper cab (carriage) | revolute, captive | Z through (x 0, y 83.4) in the truck, 180° | boss r 6.5 with a coned flange r 9.0, 0.35 | bump and dimples at 0 and 180 | two positions | the cab sides hold it |
| **Roof hatch** | `roof` (upper cab) | hinge | X through (y 105, z 89.5), 180° | pins r 1.5, 0.3 | bumps and dimples at both ends | two positions | shut, click |
| **Head lift** | `neck` collar (upper cab) | hinge | X through (y 99.5, z 89), 90° | pins r 1.6, 0.3 | bumps and dimples at both ends, stop tabs | two positions | down, under the shut hatch |
| **Head turn** | `head` (collar) | revolute, captive | Y through (x 0, z 79) in the truck; vertical once the head is up | post r 2.6 with a coned flange r 4.4, 0.3 | two bumps in twelve dimples, every 30° | ±60; no hard stop | facing forward, in its well |
| **Hood** | `hood` (lower cab) | revolute, then a 3.2 mm drop | X through (y 46.2, z 51.5), 90° | round pin r 1.8 in a 2.15 bore between two arms; flat bars outside them | bumps and dimples: flat, up, dropped | flat, or up and locked | flat, click |
| **Grille** | `grille` with the bumper centre (hood) | hinge | X through (y 9, z 48), 90° | pin r 1.2, 0.3 | bumps and dimples at both ends | two positions | hangs down, click |
| **Shoulder link** | `slink_` (cab) and `fender_` (link) | slide and swing on the shaft; the arm turns on the link's eye, which keeps the side level | X through (y 63.7, z 42.8) and (y 56, z 21) | shaft r 5.2, pin r 3.0 held at both ends, 0.3 | locks by pushing back in 2.5 mm | up and locked, or down | wing in its keyway |
| Arm swing and **shoulder slide** | `fender_` (link) | revolute, and a 12 mm slide along the same pin | X through the wheel's axle line (y 56, z 21) | pin r 3.0 held at both ends, 0.3 | a bump on the link in dimples in the shoulder every 15°; two small bumps on the pin hold the slide in | 0 to 90 forward; in or out | level, slid in |
| Headlight | `lamp_` (fender) | slide and turn | 45° line through (x 33, y + z = 67.5); 10 mm, 180° | boss r 4.8, head r 6.0, 0.3 | face detent at 0 and 180 | two positions | stepped back |
| Elbow | `farm_` (fender) | revolute | X through (y 108.2, z 29.6) | pin r 1.7, 0.3 | face detent at 0, 30, 60 | 0 to 60 | 0° |
| Door | `door_` (forearm) | hinge | X through (y 111, z 44), 180° | pin r 2.0, 0.3 | face detent at both ends | two positions | shut, as the cab side |
| Fist | `fist_` (door) | prismatic, held in by an ear behind a 3 mm lip | 24.2 mm | 0.3 | a bump on a spring leaf (1.1 thick, 9.5 long, 0.3 mm ride) in dimples in the door | in, locked open (20 mm), all the way out | in, click |
| **Fist fold** | `fing_` (fist) | hinge | along the forearm through (x 29.1, z 61.3), 180° | pin r 1.25, 0.3; barrel r 2.4 | none; a peg (2.7 × 3.8 × 3 mm) drops into the door's end when the fist is pushed back in | two positions | folded on top of the inner half |
| Stacks | `stack_` (removable) | plug | straight in and out | plugs r 2.5, 0.15 | friction | silver boxes, or the plug boxes at the foot of the folded hood | on the silver boxes |
| Hip | `hipj_` (skirt) | revolute ratchet | X through (y 135, z 35.5), over the middle of the thigh | silver pin r 2.0 in the knuckle bore, 0.4; knuckle r 6 in a 6.4 housing | pawl `hpawl_` every 15° | 0 (truck) to 90 (robot), then ±45 posing | 0° click, plus the magnets |
| Thigh twist | `tcap_` (hip yoke) | revolute, captive post | Y (robot vertical) through (x 15, z 35.5) | post r 3.0 in a 3.35 bore; head r 5.5 in a 5.9 cavity (captive) | face detent at r 10, every 15° | ±30, hard stop peg | 0° detent; the thigh is inside the shin |
| Leg out (abduction) | `thigh_` (carrier) | revolute hinge | Z (robot front-back) through (y 165.3, z 35.5) | pin r 2.0 on the thigh in the carrier tongue bore r 2.35 | face detent at r 9: 0, 15, 30 | 0 to 30, fan slot stops | 0° detent |
| Thigh slide | `rbody_` on the thigh / knee block | prismatic | 59 mm | 0.3 sleeve | detents at both ends | two positions | in |
| Thigh armour | `tarm_` (thigh) | prismatic | 5 mm out | 0.3 | detents | two positions | in |
| Thigh front | `tfront_` (thigh) | prismatic | 5 mm forward | 0.3 | detents | two positions | in |
| Stance | hip knuckle along the hip pin | prismatic on the pin | 4.4 mm, then 1.6 mm to lock | 0.4 | arc groove | in, out, locked | in |
| **Hip lock** | dogs on `hipj_` into sockets in the skirt | dog clutch, engaged by the end of the stance slide | 1.6 mm | 0.32 | stance detent | locks at −45, 0, +45 | not used (truck held by the pawl and magnets) |
| Knee | `kneeb_` (thigh) | revolute ratchet | X through (y 187, z 48) | pin r 2.0 (25.6 long) in the thigh knuckle bore r 2.35 | pawl `kpawl_` every 15° | 0 to 90 | 0° click |
| **Knee lock** | `klock_` key (knee block) | sliding key, push-push | 7 mm along X | 0.3 | detents at both ends | locks at 0, 30, 60, 90 | locked at 0, key flush |
| Knee cap | `knee_` (shin) | revolute flip | X | pin r 1.0, 0.35 | bump r 0.4 | 0 / 180 | down |
| Ankle slide | `ankle_` (shin) | prismatic | 10 mm | 0.3 | detents | two positions | in |
| Ankle tilt | `anklb_` (ankle tongue) | revolute | X through (y 223.8, z 28) | pin r 1.5 on the tongue prongs in a 1.85 bore | face detents at r 8.5: −15, 0, 15 | ±15 | 0° |
| Ankle roll | `tail_` foot (ankle block) | revolute | Z through (x 15, y 229.2) | pin r 1.5 fused to the foot in the block hub bore r 1.85 | face detents at r 10.5: −15, 0, 15 | ±15 | 0° |
| Toe | `toe_` (foot) | prismatic | 8 mm | 0.3 | detents | two positions | in |
| Heel | `heel_` (foot) | prismatic | 6 mm | 0.3 | detents | two positions | in |
| Wheels (6) | `rwh1_`, `rwh2_`, front wheels | revolute, free | X | axle r 2.0 with retaining collar, 0.4 | none | free | free |

**What holds the weight.** The robot weighs about 545 g (5.3 N; the loads below were estimated at 490 g, so add 11 %). The pawls give the 15° clicks but hold only about 0.01 N·m, so the hip and knee carry the weight on their **locks**:

| Pose | Load | Held by |
|---|---|---|
| Straight / wide stance | knee 0.006 to 0.03 N·m, pushing the knee into its straight hard stop | the hard stop (self-locking), plus the knee lock at 0 |
| Bent knee (lunge, kneel, crouch) | up to 0.16 N·m on each bent knee | knee lock (capacity about 0.33 N·m) |
| Hip, any standing pose | small: the robot's centre of mass is 4 mm from the hip pins, front to back | hip lock (about 0.15 N·m on one tooth) |
| Lifted leg (kick) | about 0.05 N·m on the hip | hip lock at +45 |

Off the lock positions (hip ±15/±30, knee 15/45/75) only the pawl holds: fine for a leg that carries no weight, not for a standing pose.

---

## 8. Posing

Values are in degrees, per leg. In the viewer, open robot mode and use **Pose the robot**: the sliders snap to the clicks; choose Both sides / Robot left / Robot right and the presets. 🔒 next to a value means that joint is locked there; off a lock position the viewer shows the joint unlocked (leg slid in, knee key out). "Show the hip and knee unlocked" shows the unlocked state at any angle.

**How to pose with the locks** (`renders/locks_viewer.jpg`, `renders/locks_section.png`):
- **Knee:**
  1. push the yellow key's inner end (inside of the knee, a fingernail or a pen tip) until it clicks out, 7 mm, on the outer side;
  2. bend the knee: it clicks every 15°;
  3. at 0, 30, 60 or 90° push the stud back flush: locked.
- **Hip:**
  1. set the twist to 0 (or the legs out 15° or more);
  2. slide the leg 1.6 mm in along the hip pin: unlocked;
  3. swing it: it clicks every 15°;
  4. at −45, 0 or +45° slide it back out: the dogs drop into their sockets, locked. It won't slide out between lock positions.

| Joint | Positive direction | Range | Clicks |
|---|---|---|---|
| hip | leg forward | −45 .. +45 | every 15; **locks at −45, 0, +45** |
| twist | toe out | −30 .. +30 | every 15 |
| abd | leg out to the side | 0 .. 30 | every 15 |
| knee | shin back (bend) | 0 .. 90 | every 15; **locks at 0, 30, 60, 90** |
| ank_x | toe up | −15 .. +15 | every 15 |
| ank_z | roll (+ keeps the sole flat with the leg out) | −15 .. +15 | every 15 |
| fskirt | front skirt up | 0 .. 80 | none; follows the thigh by itself |
| sskirt | side skirt out | 0 .. 40 | none; follows the thigh by itself |
| arm | arm forward | 0 .. 90 | every 15 |
| elbow | bend | 0 .. 60 | every 30 |
| head | turned to the robot's left | −60 .. +60 | every 30; nothing stops it there, but past 60° the ears come close to the open roof (0.16 mm at 90°) and may rub |

**Presets:**

All presets are collision-checked and the legs sit on lock positions, so the toy holds them.

| Preset | Values (robot left / right) |
|---|---|
| Wide stance | abd 30/30, twist 15/15, ank_z 15/15, arm 45/45, elbow 30/30 |
| Lunge | hip 45/0, knee 90/0, ank_x 0/−15, arm 60/45, elbow 0/30 |
| Kneel | hip 45/0, knee 90/0, ank_x 15/0, arm 60/30, elbow 0/60 |
| Deep crouch | hip 45/45, knee 90/90, ank_x 15/15, arm 75/75 |
| Kick | hip 45/0, knee 0/0, ank_x −15/0, arm 60/45, elbow 0/30 |
| Aim | arm 90/90 |
| Guard | arm 30/60, elbow 60/30, head 30 |

**Posing limits (measured):**
1. **Raise the arms before moving the legs.** Hanging arms are beside the thighs. With the arms straight down the knees and hips move freely, but the bigger fists are in the way of the shins when the legs spread: swing the arms one click (15°) forward to spread the legs to 15°, and 30° or more forward before twisting them or spreading them to 30°.
2. **Twist needs the legs apart:**
   - legs straight down: one leg twists −20..+25; both together only −10..+10 (the feet and shins meet);
   - legs out 15° or more: the full ±30, one or both legs.
3. **Twist with a hip forward** (legs out 15°):
   - toe-in: only with the hip at 0 or back; from 15° forward the thigh hits the skirt's middle;
   - toe-out: fine up to 30° forward; at the 45° lock keep the twist at 0.
4. **Toe-down and roll don't combine:** at toe-down −15 keep the roll at 0, or the top of the foot hits the shin's outer wall. Toe level or up combines with any roll.

   | Tilt \ roll | −15 | 0 | +15 |
   |---|---|---|---|
   | **−15 (toe down)** | ✗ | ✓ | ✗ |
   | **0** | ✓ | ✓ | ✓ |
   | **+15 (toe up)** | ✓ | ✓ | ✓ |

5. **Balance:** the centre of mass (y 139) is over the feet (y 95 to 166), so the robot stands on its own.
6. **Every leg joint at its extreme at once** clashes (the legs cross, or the feet hit the shins).
7. **Return to zero, knee keys flush, before folding back to truck** (section 6).

---

## 9. Moving parts (per leg, side A; side B mirrors)

```
waist        skirt: waist block, both hip pins, post bore, centre plate
├── fskirt_      front skirt (hinge)
├── shang_       side skirt hanger (slide)
│   └── sskirt_      side skirt (hinge)
│       └── sblade_      lower blade (slide)
├── chassis      torso base: the deck, with the lift-and-turn post
│   └── cab          lower cab: floor, door bases, the hood's hinge arms (fixed to the torso base)
│       ├── turn         chest carriage (slide)
│       │   └── chest        upper cab = chest: windshield, roof edges, light bar, mirrors (turns 180°)
│       │       ├── roof         roof hatch: middle of the roof and fairing (hinge)
│       │       └── neck         collar with the neck post (hinge)
│       │           └── head         head (turns on the post)
│       ├── hood         hood = back (hinge, drop to lock)
│       │   └── grille       grille and bumper centre (hinge)
│       ├── stack_       pair of stacks (removable plugs)
│       └── slink_       shoulder link (slide, swing, lock)
│           └── fender_      shoulder and upper arm: fender, core, inner shoulder half, grey arm block, step box (12 mm slide, arm swing)
│               ├── fwh_         front wheel
│               ├── lamp_        headlight, bumper end and brow (45° pin)
│               └── farm_        forearm core: side panel, tank, stack boxes (elbow)
│                   └── door_        cab side with door, window and roof edge (hinge)
│                       └── fist_        fist, inner half: thumb, index and middle finger (slide)
│                           └── fing_        fist, outer half: ring and little finger (hinge)
├── hpawl_       hip pawl (spring finger)
└── hipj_        hip yoke: toothed knuckle, plate, twist post
    └── tcap_    twist carrier (turns under the plate)
        └── thigh_   thigh on its dome (leg-out hinge), knee knuckle
            ├── tarm_    thigh armour plate (slide)
            ├── tfront_  thigh front plate (slide)
            └── kneeb_   knee block (knee hinge)
                ├── kpawl_   knee pawl
                ├── klock_   yellow knee lock key (slides along the knee pin)
                └── rbody_   shin: green rear-body half (thigh slide)
                    ├── rwh1_, rwh2_  rear wheels
                    ├── knee_    knee cap (flip)
                    └── ankle_   ankle tongue (slide)
                        └── anklb_   ankle block (tilt)
                            └── tail_   foot (roll)
                                ├── toe_   toe (slide)
                                └── heel_  heel (slide)
```

Each part is one connected solid (checked).

---

## 10. Checks

Run `python pose_check_h.py` (15 to 20 min in 3 processes; `--quick` leaves out the neighbour sweeps and limits). It writes `renders/pose_report.txt`. Results for the current version:

| Check | Result |
|---|---|
| Transformation sweep (38 strokes, 12 samples each, 0.3 mm³ tolerance) | all clear; click ride-overs only (expected): hip pawl 0.33 mm³, fist 0.22, roof hatch 0.20, head's collar 0.25 |
| Static overlaps in every stroke pose | none |
| Joint gaps, truck | skirt to torso 0.29; skirt hinges 0.30; shoulder link 0.30 on its shaft and 0.25 to the shoulder; headlight 0.27; elbow 0.30; door 0.20; fist 0.30 (0.20 round its click bump), its fold 0.30; fender to cab 0.17; roof hatch and collar 0.21 at their click bumps, 0.30 elsewhere; head on its post 0.29; chest carriage 0.35; upper cab to lower cab 0.40; hood 0.30; grille 0.30; hip 0.40; all others 0.25 to 0.40 |
| Seams | tightest seam between moving neighbours in truck mode is fender to cab, 0.17 mm (not touching, but the first place to look if a print fuses). The stacks sit on their boxes, so print them separately |
| Connectivity | all 38 checked parts are single solids |
| Each joint swept over its range (one side) | hip, abd, knee, ankle, skirts, arm, elbow and head clear; twist: see limit 2 |
| Gap to the parent at every click | 0.25 to 0.32 mm; the elbow keeps at least 0.2 mm all the way from 0 to 60° |
| Folded nose | the hood's rounded rear end clears the lower cab by 0.30 mm all the way up and in the locked position |
| Each joint swept with its neighbours at their ends | clear, except the limits listed in section 8 |
| Knee lock | locked at 0/30/60/90: 0.30 mm gap, 3° free play, an 8° forced turn is blocked; unlocked, the knee sweeps 0..90 freely |
| Shoulder lock | an 8° forced turn is blocked in truck and robot mode |
| Shoulder slide | pushed 4 mm back in along the pin: free while the link lies in its channel, blocked once it has swung, with the arm up and down |
| Side skirt and thigh plate | no overlap in any preset; the closest is 0.34 mm with the hip at 45° |
| Headlight | an 8° forced turn is blocked in truck and robot mode |
| Fist lock | pushed back in, an 8° forced turn of the outer half is blocked both ways; before that it is free to fold back |
| Chest | a 4° forced turn is blocked in truck and robot mode |
| Hood | folded and dropped, an 8° forced turn is blocked both ways; before the drop it is free to fold back |
| Head | raised, pushed 8° further up: blocked; pulled 1.5 mm off its post: held by the flange. Only the click holds it against folding back down |
| Roof hatch | open, pushed 8° further back: blocked; shut, pushed 4° in: blocked. Clicks hold it open and shut |
| Hip lock | locked at −45/0/+45: 0.32 mm gap, about 5° free play, an 8° forced turn is blocked; unlocked (leg slid in), the hip sweeps ±45 freely |
| Presets | all seven clear |
| Balance (robot) | centre of mass y 139, over the feet (y 95 to 166) |
| Truck exterior | cab 6 mm taller and 8 % wider above the hood line, a black frame with two air tanks on its back; new seams: round the cab at the hood line, and where the grille meets the hood (`renders/truck_seams.jpg`); two straight seams along the fairing beside the roof hatch (`renders/head.jpg`) |

Renders:
- `renders/legs_steps.jpg`: the strokes;
- `renders/legs_joints.jpg`: joint close-ups;
- `renders/legs_poses.jpg`: the presets;
- `renders/truck_seams.jpg`: truck mode;
- `renders/skirt.jpg`, `renders/arms.jpg`: the skirt and the arms, step by step;
- `renders/fists.jpg`: the fists, step by step and close up;
- `renders/chest.jpg`: the chest and nose, step by step;
- `renders/head.jpg`: the roof and head, step by step and close up;
- `renders/robot_step5.jpg`: the robot so far, beside the robot sheet;
- `renders/robot_step4.jpg`: the robot before the head step;
- `renders/robot_step3.jpg`: the robot before the chest step;
- `renders/locks_section.png`: cross-sections of both locks, step by step;
- `renders/locks_viewer.jpg`: the locks in the viewer.

`legs_joints.jpg`, `legs_snaps.jpg`, `legs_expanded.jpg`, `knee_visible.jpg` and `locks_viewer.jpg` are from before the skirt: the leg joints in them are current, the waist above them is not. `truck_seams.jpg`, `arms.jpg`, `chest.jpg` and `fists.jpg` are from before the head: the roof in them has no hatch yet.

---

## 11. Change log and tracking

| Date | Change | Checked |
|---|---|---|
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
- [x] Head and roof (2026-12-24). The open hatch covers the middle 26 mm of the gap between the chest and the folded hood; either side of it the gap (about 15 to 20 mm) still shows from above and from the side.
- [ ] Test print: the upper cab with the roof hatch, collar and head. Check that the supports come out through the open hatch, that both hinges free cleanly and that the head's clicks hold it up.
- [ ] Test print: check the grip of the deck cleats and the hood's flat-pin lock.
- [x] Loose pieces in the truck body: the step boxes, side panels, stacks and small deck and cab details are now joined to their parts (2026-12-23).
- [x] Arms (2026-12-23).
- [x] Arms against the robot sheet: bulkier, with orange forearms and headlight shoulders (2026-12-23).
- [x] Shoulders and arms to the robot sheet's width (2026-12-23).
- [x] Side skirt and thigh plate overlapped by about 0.2 mm with the hip at 45° (cleared 2026-12-23).
- [ ] Test print: the two-stage pull of the sides, and whether the two grip bumps on the shoulder pin hold the truck's sides in.
- [ ] Test print: check the grip of the stack plugs (0.15 mm clearance) and the 0.17 mm fender seam.
- [ ] Belly panel over the waist post, and a back skirt. Each joint added gets a row in sections 5, 7 and 9, and a check in section 10.
