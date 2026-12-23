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

The toy prints as **one closed truck** (244 × 99 × 88 mm, 99 mm to the stack tops) plus **two pairs of stacks** that plug in. Every joint is printed in place: no assembly, no screws, no balls. The stacks are the only loose parts; everything else stays connected. The only bought parts are 8 disc magnets that hold the two leg halves together in truck mode.

| Area | Status | Notes |
|---|---|---|
| Truck (step 1) | done | Matches the Rover Mk II truck sheet; truck exterior unchanged by the leg work (`renders/truck_seams.jpg`) |
| Legs (step 2) | done | 10 transformation strokes, then 6 posable click joints per leg, with locks on the hip and knee (`renders/legs_steps.jpg`, `legs_joints.jpg`, `legs_poses.jpg`, `locks_section.png`, `locks_viewer.jpg`) |
| Skirt | done | A part of its own between the torso and the legs, and the joint for both: it carries the hip pins, the torso's lift-and-turn post, and the front and side skirts (`renders/skirt.jpg`) |
| Arms | done | Each whole side of the front of the truck is one arm: headlight folded onto the front fender = shoulder, step box = upper arm, side panel + stack boxes + cab side with its door = forearm, fist inside the door (`renders/arms.jpg`) |
| Stacks | done | Removable plugs: on the silver boxes in truck mode, on the robot's back in robot mode |
| Torso / chest | to do | The cab nose sticks out behind the robot until this step; no chest moves are in the model |
| Head | to do | Inside the cab, under the roof light bar |
| Backpack | to do | Roof and fairing; the stacks already stand on the back |

Robot so far: 148 mm wide, 143 mm deep (the nose still sticks out behind) and 269 mm tall to the stack tops; the shoulders reach 268 mm.

---

## 2. What you need (parts list)

| Item | Qty | Spec | Where |
|---|---|---|---|
| Filament | about 400 to 500 g (solid volume 838 cm³) | PLA or PLA+ (PETG works with clearance tuning, see 3) | the truck in one print, the two pairs of stacks beside it |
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

**Clearances used (design):**

| Gap | Value | Joints |
|---|---|---|
| Pin in bore | 0.35 to 0.4 mm radial | hip pin 0.4, knee pin 0.35, twist post 0.35, abduction pin 0.35, ankle pins 0.35, knee cap 0.35, axles 0.4 |
| Sliding faces | 0.3 mm | thigh, armour, front plate, ankle, toe, heel, all hinge faces |
| Ratchet knuckle to its housing | 0.4 mm | hip knuckle in the skirt |
| Torso post in its bore | 0.3 mm | skirt |
| Shoulder shaft, link eye, door hinge, headlight pin | 0.2 to 0.3 mm | arms |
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
   5. arms: slide each side out before trying to swing it, then work the elbow, door, headlight and fist;
   6. knee lock keys: push each in and out a few times (inner end to unlock, outer stud to lock) until it clicks cleanly at both ends.
3. If a joint is stiff, **work it back and forth**; don't force it to the end in one go. A slide that is fused can be freed with a thin blade along the seam (0.3 mm).
4. **Fit the magnets** (see 2 for polarity): press each into its pocket flush or slightly below; add a drop of CA only if it is loose.
5. Close the truck and check the two leg halves pull together along the centre line.
6. Push the stacks into the silver boxes.

---

## 5. Transformation: truck → robot

Start in truck mode on a table. Do both legs (A and B) at each step. Each stroke ends in a click or detent.

| # | Stroke | What moves | How | Ends with |
|---|---|---|---|---|
| 1 | Stacks off | each pair of stacks | pull it 44 mm straight up out of its boxes | loose in your hand |
| 2 | Stacks across | the same | carry it over to the two round ports on its side of the hood | above the ports |
| 3 | Stacks on the back | the same | push it in | friction fit |
| 4 | Sides out | each whole side of the front: headlight, fender, wheel, step box, cab side, side panel | pull it 27.2 mm straight out | the shoulder shaft's wing stops it |
| 5 | Shoulders up | the same, on the hidden shoulder link | swing the link 170° up over the back; keep the side level | beside the cab |
| 6 | Shoulder lock | shoulder link | push the side 2.5 mm back in | the wing drops into its socket: **shoulder locked** |
| 7 | Thighs | shin slides down the thigh and knee block | pull each shin 59 mm down (legs still level) | detent at the end |
| 8 | Waist up | the whole torso | lift the cab 24 mm off the skirt on its post | the post's flange stops it; the key leaves its slot |
| 9 | Side skirts out | hanger with its skirt | slide 9.8 mm out | captive pin heads |
| 10 | Stance | whole leg | slide 4.4 mm outwards along the hip pin | clear of the other leg, not locked yet |
| 11 | Hips | each leg | swing down 90° on its hip pin in the skirt | the hip pawl clicks every 15° |
| 12 | Hip lock | whole leg | push the last 1.6 mm out | the dogs drop into the skirt's sockets: **hip locked** |
| 13 | Waist turn | the whole torso | turn it 180° on the skirt | the key clicks into a dimple and rests on the skirt, so the torso can't drop |
| 14 | Thigh armour | grey side plate | slide 5 mm outwards | lands flush, detent |
| 15 | Thigh front | grey front plate | slide 5 mm forward | lands flush, detent |
| 16 | Ankles | foot on its tongue | pull the foot 10 mm out of the shin | detent at the end |
| 17 | Toes | bumper half (toe lights, shackle) | slide 8 mm forward | detent |
| 18 | Heels | top of the rear face | slide 6 mm back | detent |
| 19 | Knees | knee cap | flip 180° up over the knee | clicks up, amber knee lights face forward |
| 20 | Arms down | the whole arm | swing down 90° about the front wheel's axle line | click |
| 21 | Headlights out | headlight, bumper end and brow as one unit | pull it 10 mm out along its 45° pin | free to turn |
| 22 | Headlights over | the same | turn it 180° on the pin, inwards | lamps face forward |
| 23 | Headlights in | the same | push it back in | its stepped back locks in the shoulder |
| 24 | Forearms | cab side with door, window and roof edge | unfold 180° at the elbow | lies along the forearm, click |
| 25 | Fists | fist | slide 14 mm out of the door's end | detent |
| 26 | Side skirts flare | green side plates | swing 12° out | friction |
| 27 | Side skirt blades | lower blade | slide 12 mm down out of the plate | friction |

Robot mode. All joints are at zero; hips and knees are locked (knee keys stay flush through the whole transformation). Now pose (section 8).

## 6. Transformation: robot → truck

1. **Reset all poses to zero first:**
   - hip at the 90° click;
   - arms and elbows, twist, abduction, knee, ankle tilt and ankle roll at 0; front skirts down;
   - **knee keys pushed flush** (locked at 0). A key left sticking out hits the shin when it slides back up.

   The truck only closes from zero; a leg that is twisted or bent will hit the torso.
2. Then reverse the strokes, last one first (27 to 1). The ones that must not be skipped:
   1. fists in, doors folded shut, headlights pulled, turned and pushed home, and blades in, all before the arms swing up;
   2. turn the torso back 180° **before** lowering it: the key only drops into its slot facing forward;
   3. legs: 1.6 mm in to unlock, up 90°, then 4.4 mm in;
   4. lower the torso onto the skirt, then slide the shins up 59 mm;
   5. shoulders: pull each side 2.5 mm out to unlock, swing it down over the back, push it in until the seams close;
   6. stacks: pull them out of the hood and push them into the silver boxes.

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
| **Friction plug** | r 2.5 plugs, 7 mm deep, 0.15 mm clearance | holds by friction only; not tested | stacks |

### 7.2 Joint by joint (per leg)

| Joint | Part (parent) | Type | Axis / travel | Pin and clearance | Click | Range | Truck-mode lock |
|---|---|---|---|---|---|---|---|
| **Torso lift and turn** | `chassis` torso (skirt) | cylindrical, keyed | 24 mm up, then 180° about Z at y 114 | post r 3.6 in a 3.9 bore; flange r 4.6 captive in the skirt; key 4 × 8.5 mm | dimple at 180° | two positions | down, key in its slot |
| Front skirt | `fskirt_` (skirt) | hinge | X through (y 99.4, z 39) | pin r 0.9, 0.3 | none: the thigh pushes it up | 0 to 80 | hangs under the cab floor |
| Side skirt | `shang_`, `sskirt_`, `sblade_` (skirt) | slide, hinge, slide | 9.8 mm out; Y hinge at (x 27, z 36.6); 12 mm down | captive pins r 1.8; hinge pin r 0.9; blade in a slot, all 0.3 | none | flare 12, up to 40 more | in, behind the arm |
| **Shoulder link** | `slink_` (cab) and `fender_` (link) | slide and swing on the shaft; the arm turns on the link's eye, which keeps the side level | X through (y 63.7, z 42.8) and (y 56, z 21) | shaft r 5.2, pin r 3.0 with a captive head, 0.3 | locks by pushing back in 2.5 mm | up and locked, or down | wing in its keyway |
| Arm swing | `fender_` (link) | revolute | X through the wheel's axle line (y 56, z 21) | pin r 3.0, head r 4.6, 0.3 | face detent every 15° | 0 to 90 forward | level |
| Headlight | `lamp_` (fender) | slide and turn | 45° line through (x 33, y + z = 67.5); 10 mm, 180° | boss r 4.8, head r 6.0, 0.3 | face detent at 0 and 180 | two positions | stepped back |
| Elbow | `farm_` (fender) | revolute | X through (y 108.2, z 29.6) | pin r 1.7, 0.3 | face detent at 0, 30, 60 | 0 to 60 | 0° |
| Door | `door_` (forearm) | hinge | X through (y 111, z 44), 180° | pin r 2.0, 0.3 | face detent at both ends | two positions | shut, as the cab side |
| Fist | `fist_` (door) | prismatic | 14 mm | 0.3 | detent | two positions | in |
| Stacks | `stack_` (removable) | plug | straight in and out | plugs r 2.5, 0.15 | friction | boxes or back | on the silver boxes |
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

**What holds the weight.** The robot weighs about 490 g (4.8 N). The pawls give the 15° clicks but hold only about 0.01 N·m, so the hip and knee carry the weight on their **locks**:

| Pose | Load | Held by |
|---|---|---|
| Straight / wide stance | knee 0.006 to 0.03 N·m, pushing the knee into its straight hard stop | the hard stop (self-locking), plus the knee lock at 0 |
| Bent knee (lunge, kneel, crouch) | up to 0.16 N·m on each bent knee | knee lock (capacity about 0.33 N·m) |
| Hip, any standing pose | small: the robot's centre of mass is 7 mm from the hip pins, front to back | hip lock (about 0.15 N·m on one tooth) |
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

**Presets:**

All presets are collision-checked and the legs sit on lock positions, so the toy holds them.

| Preset | Values (robot left / right) |
|---|---|
| Wide stance | abd 30/30, twist 15/15, ank_z 15/15, arm 30/30, elbow 30/30 |
| Lunge | hip 45/0, knee 90/0, ank_x 0/−15, arm 60/45, elbow 0/30 |
| Kneel | hip 45/0, knee 90/0, ank_x 15/0, arm 60/30, elbow 0/60 |
| Deep crouch | hip 45/45, knee 90/90, ank_x 15/15, arm 75/75 |
| Kick | hip 45/0, knee 0/0, ank_x −15/0, arm 60/45, elbow 0/30 |
| Aim | arm 90/90 |
| Guard | arm 30/60, elbow 60/30 |

**Posing limits (measured):**
1. **Raise the arms before moving the legs.** Hanging arms are beside the thighs. With the arms straight down the knees and hips move freely and the legs spread up to 15°. Swing the arms 30° or more forward before twisting the legs or spreading them to 30°.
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

5. **Balance:** the centre of mass (y 142) is over the feet (y 95 to 166), so the robot stands on its own, even with the nose sticking out behind.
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
│   └── cab          cab, with the hood, grille, bumper and lamps fixed to it
│       ├── stack_       pair of stacks (removable plugs)
│       └── slink_       shoulder link (slide, swing, lock)
│           └── fender_      shoulder and upper arm: fender, core, grey arm block, step box (arm swing)
│               ├── fwh_         front wheel
│               ├── lamp_        headlight, bumper end and brow (45° pin)
│               └── farm_        forearm core: side panel, tank, stack boxes (elbow)
│                   └── door_        cab side with door, window and roof edge (hinge)
│                       └── fist_        fist (slide)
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

Run `python pose_check_h.py` (about 3 min in 3 processes; `--quick` leaves out the neighbour sweeps and limits). It writes `renders/pose_report.txt`. Results for the current version:

| Check | Result |
|---|---|
| Transformation sweep (27 strokes, 12 samples each, 0.3 mm³ tolerance) | all clear; hip pawl ride-over 0.33 mm³ (expected) |
| Static overlaps in every stroke pose | none |
| Joint gaps, truck | skirt to torso 0.29; skirt hinges 0.30; shoulder link 0.30; headlight 0.27; elbow 0.30; door 0.20; fist 0.30; fender to cab 0.17; hip 0.40; all others 0.25 to 0.40 |
| Seams | tightest seam between moving neighbours in truck mode is fender to cab, 0.17 mm (not touching, but the first place to look if a print fuses). The stacks sit on their boxes, so print them separately |
| Connectivity | all 30 checked parts are single solids |
| Each joint swept over its range (one side) | hip, abd, knee, ankle, skirts, arm and elbow clear; twist: see limit 2 |
| Gap to the parent at every click | 0.25 to 0.32 mm; the elbow touches its stop at 60° |
| Each joint swept with its neighbours at their ends | clear, except the limits listed in section 8 |
| Knee lock | locked at 0/30/60/90: 0.30 mm gap, 3° free play, an 8° forced turn is blocked; unlocked, the knee sweeps 0..90 freely |
| Shoulder lock | an 8° forced turn is blocked in truck and robot mode |
| Headlight | an 8° forced turn is blocked in truck and robot mode |
| Hip lock | locked at −45/0/+45: 0.32 mm gap, about 5° free play, an 8° forced turn is blocked; unlocked (leg slid in), the hip sweeps ±45 freely |
| Presets | all seven clear |
| Balance (robot) | centre of mass y 142, over the feet (y 95 to 166) |
| Truck exterior | same shape and size; new seams round the headlights and cab sides, four small round ports in the hood, roof fairing slightly narrower at the top (`renders/truck_seams.jpg`) |

Renders:
- `renders/legs_steps.jpg`: the strokes;
- `renders/legs_joints.jpg`: joint close-ups;
- `renders/legs_poses.jpg`: the presets;
- `renders/truck_seams.jpg`: truck mode;
- `renders/skirt.jpg`, `renders/arms.jpg`: the skirt and the arms, step by step;
- `renders/robot_step3.jpg`: the robot so far;
- `renders/locks_section.png`: cross-sections of both locks, step by step;
- `renders/locks_viewer.jpg`: the locks in the viewer.

`legs_joints.jpg`, `legs_snaps.jpg`, `legs_expanded.jpg`, `knee_visible.jpg` and `locks_viewer.jpg` are from before the skirt: the leg joints in them are current, the waist above them is not.

---

## 11. Change log and tracking

| Date | Change | Checked |
|---|---|---|
| 2026-12-23 | Bulkier arms:<br>• each whole side of the front of the truck is now one arm;<br>• the headlight, bumper end and brow fold over a 45° pin onto the fender and become the front of the shoulder;<br>• the cab side with its door, window and roof edge unfolds 180° at the elbow as orange forearm armour, with the fist inside it;<br>• new shoulder link on a 10 mm shaft, with a wing lock;<br>• the stacks are removable plugs that move to the robot's back (the only loose parts); the forearm guns and their slider are gone;<br>• 27 strokes (was 22);<br>• `pose_check_h.py` also checks the shoulder and headlight locks. | full `pose_check_h.py` run, renders |
| 2026-12-23 | Skirt and arms:<br>• chest studies rolled back; no chest moves in the model;<br>• the skirt is a part of its own between torso and legs (`waist`), made of no truck body pieces: hip pins over the middle of the thighs, lift-and-turn post, centre plate, hinged front skirts, side skirts with blades;<br>• the 55 mm waist slide is gone: the torso lifts 24 mm and turns 180°, which puts it over the legs;<br>• arms: hidden locking shoulder link, arm swing, elbow, fist, stacks as forearm guns;<br>• front and side skirts follow the thigh when posing;<br>• loose truck pieces tied in;<br>• `pose_check_h.py` now runs its jobs in parallel and also checks seams, arms and balance. | full `pose_check_h.py` run, renders |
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
- [ ] Torso / chest, after the arms. Earlier chest studies were rolled back on 2026-12-23 (their files are in git history, commits 994c36b to 36ae199).
- [x] Loose pieces in the truck body: the step boxes, side panels, stacks and small deck and cab details are now joined to their parts (2026-12-23).
- [x] Arms (2026-12-23).
- [x] Arms against the robot sheet: bulkier, with orange forearms and headlight shoulders (2026-12-23).
- [ ] Test print: check the grip of the stack plugs (0.15 mm clearance) and the 0.17 mm fender seam.
- [ ] Head, backpack. Each joint added gets a row in sections 5, 7 and 9, and a check in section 10.
