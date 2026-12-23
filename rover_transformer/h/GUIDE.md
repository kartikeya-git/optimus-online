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

The toy prints as **one closed truck** (244 × 99 × 88 mm, 99 mm to the stack tops). Every joint is printed in place: no assembly, no screws, no balls. The **only** extra parts are 8 disc magnets that hold the two leg halves together in truck mode.

| Area | Status | Notes |
|---|---|---|
| Truck (step 1) | done | Matches the Rover Mk II truck sheet; truck exterior unchanged by the leg work (`renders/truck_seams.jpg`) |
| Legs (step 2) | done | 9 transformation strokes, then 6 posable click joints per leg, with locks on the hip and knee (`renders/legs_steps.jpg`, `legs_joints.jpg`, `legs_poses.jpg`, `locks_section.png`, `locks_viewer.jpg`) |
| Waist | done | The pelvis (holding both hips) slides 55 mm forward on a T-rail under the cab, so the legs stand under the torso and the robot balances (`renders/waist.jpg`) |
| Torso / chest | to do | Cab front becomes the chest |
| Arms | to do | Step boxes and side panels become arms; fenders become pauldrons |
| Head | to do | Inside the cab, under the roof light bar |
| Backpack | to do | Roof, fairing and stacks |

Robot so far: 110 mm wide, 256 mm from the soles to the stack tops.

---

## 2. What you need (parts list)

| Item | Qty | Spec | Where |
|---|---|---|---|
| Filament | about 400 to 500 g (solid volume 875 cm³) | PLA or PLA+ (PETG works with clearance tuning, see 3) | the whole truck in one print |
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

Nothing else is needed: no pins, springs, screws or ball joints. The hip and knee locks are printed in place too.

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
| Orientation | upright on its wheels | the hip, knee and axle pins all lie horizontally (along X); the ankle Z pin is vertical |

**Clearances used (design):**

| Gap | Value | Joints |
|---|---|---|
| Pin in bore | 0.35 to 0.4 mm radial | hip pin 0.4, knee pin 0.35, twist post 0.35, abduction pin 0.35, ankle pins 0.35, knee cap 0.35, axles 0.4 |
| Sliding faces | 0.3 mm | thigh, armour, front plate, ankle, toe, heel, all hinge faces |
| Ratchet knuckle to its housing | 0.4 mm | hip knuckle in the pelvis |
| Rail tongue in its T-slot | 0.3 mm | pelvis rail under the deck and cab |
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
   5. knee lock keys: push each in and out a few times (inner end to unlock, outer stud to lock) until it clicks cleanly at both ends.
3. If a joint is stiff, **work it back and forth**; don't force it to the end in one go. A slide that is fused can be freed with a thin blade along the seam (0.3 mm).
4. **Fit the magnets** (see 2 for polarity): press each into its pocket flush or slightly below; add a drop of CA only if it is loose.
5. Close the truck and check the two leg halves pull together along the centre line.

---

## 5. Transformation: truck → robot

Start in truck mode on a table. Do both legs (A and B) at each step. Each stroke ends in a click or detent.

| # | Stroke | What moves | How | Ends with |
|---|---|---|---|---|
| 1 | Hips | each green rear-body half (shin, both wheels, rear face) | pull the two halves apart (magnets release), swing each down 90° on its hip | the hip pawl clicks every 15°; stop at the 90° click |
| 2 | Thighs | shin slides down the thigh and knee block | pull the shin 59 mm down | detent at the end |
| 3 | Waist | the pelvis (the dark-green block behind the cab that holds both hips), with both legs | push the legs forward: the pelvis slides 55 mm along its T-rail into the hollow under the cab | it stops against the end of the rail; detent |
| 4 | Thigh armour | grey side plate | slide 5 mm outwards | lands flush, detent |
| 5 | Thigh front | grey front plate | slide 5 mm forward | lands flush, detent |
| 6 | Stance | whole leg | slide 6 mm outwards along the hip pin (the hip must be on its 90° click) | the knuckle's bump clicks into the outer lug's arc groove and its dogs drop into the sockets: **the hip is now locked** |
| 7 | Ankles | foot on its tongue | pull the foot 10 mm out of the shin | detent at the end |
| 8 | Toes | bumper half (toe lights, shackle) | slide 8 mm forward | detent |
| 9 | Heels | top of the rear face | slide 6 mm back | detent |
| 10 | Knees | knee cap | flip 180° up over the knee | clicks up, amber knee lights face forward |

Robot mode. All joints are at zero; hips and knees are locked (knee keys stay flush through the whole transformation). Now pose (section 8).

## 6. Transformation: robot → truck

1. **Reset all poses to zero first:**
   - hip at the 90° click;
   - twist, abduction, knee, ankle tilt and ankle roll at 0;
   - **knee keys pushed flush** (locked at 0). A key left sticking out hits the shin when it slides back up.

   The truck only closes from zero; a leg that is twisted or bent will hit the torso.
2. Then reverse the strokes:
   1. knee caps down (180°, click);
   2. heels forward 6 mm;
   3. toes back 8 mm;
   4. ankles in 10 mm;
   5. stance in 6 mm (this also unlocks the hip);
   6. thigh front back 5 mm;
   7. thigh armour in 5 mm;
   8. pelvis back 55 mm along its rail (pull the legs back until it stops);
   9. shins up 59 mm;
   10. hips up 90° until the two halves meet and the magnets pull them together.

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
| **Stance dog clutch** | 3 dog teeth (r 4.9 to 6.1, 20° wide, 1.5 mm proud) on the hip knuckle's outer end; 3 sockets in the waist's outer lug face (the one at 135° bears the load). The stance slide (6 mm) engages them | about 0.15 N·m with one tooth bearing (two or three bear at 0°), 2× the current hip load; about 5° free play | hip (−45, 0, +45°) |

### 7.2 Joint by joint (per leg)

| Joint | Part (parent) | Type | Axis / travel | Pin and clearance | Click | Range | Truck-mode lock |
|---|---|---|---|---|---|---|---|
| **Waist slide** | `waist` pelvis (deck and cab) | prismatic, T-rail | 55 mm forward (−Y) | tongue 7.4 wide (head 15.4 × 2.4) in a T-slot, 0.3; the slot's closed ends are the stops | detents at both ends | two positions | back (truck) |
| Hip | `hipj_` (pelvis) | revolute ratchet | X through (y 141, z 14) in truck; y 86 with the pelvis forward | silver pin r 2.0 in the knuckle bore, 0.4; knuckle r 6 in a 6.4 housing | pawl `hpawl_` every 15° | 0 (truck) to 90 (robot), then ±45 posing | 0° click, plus the magnets |
| Thigh twist | `tcap_` (hip yoke) | revolute, captive post | Y (robot vertical) through (x 15, z 35.5) | post r 3.0 in a 3.35 bore; head r 5.5 in a 5.9 cavity (captive) | face detent at r 10, every 15° | ±30, hard stop peg | 0° detent; the thigh is inside the shin |
| Leg out (abduction) | `thigh_` (carrier) | revolute hinge | Z (robot front-back) through (y 165.3, z 35.5) | pin r 2.0 on the thigh in the carrier tongue bore r 2.35 | face detent at r 9: 0, 15, 30 | 0 to 30, fan slot stops | 0° detent |
| Thigh slide | `rbody_` on the thigh / knee block | prismatic | 59 mm | 0.3 sleeve | detents at both ends | two positions | in |
| Thigh armour | `tarm_` (thigh) | prismatic | 5 mm out | 0.3 | detents | two positions | in |
| Thigh front | `tfront_` (thigh) | prismatic | 5 mm forward | 0.3 | detents | two positions | in |
| Stance | hip knuckle along the hip pin | prismatic on the pin | 6 mm | 0.4 | arc groove | two positions | in |
| **Hip lock** | dogs on `hipj_` into sockets in the pelvis | dog clutch, engaged by the stance slide | 6 mm | 0.32 | stance detent | locks at −45, 0, +45 | not used (truck held by the pawl and magnets) |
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
| Hip, any standing pose | about 0.02 N·m: with the pelvis forward the torso's centre of mass is only 14 mm ahead of the hips (it was 62) | hip lock (about 0.15 N·m on one tooth) |
| Lifted leg (kick) | about 0.05 N·m on the hip | hip lock at +45 |

Off the lock positions (hip ±15/±30, knee 15/45/75) only the pawl holds: fine for a leg that carries no weight, not for a standing pose.

---|---|---|
| Straight / wide stance | 0.006 to 0.03 N·m, pushing the knee **into** its straight hard stop (the knee block meets the thigh at 0°; it cannot bend backwards) | **yes**: self-locking |
| Walk | 0.09 (front leg) and 0.16 N·m (back leg, knee 30°) | **no**: the knee folds |
| Kneel / deep crouch | 0.16 N·m on each bent knee | **no**: 15× the pawl |
| Lifted leg (kick) | about 0.05 N·m on the hip | **no**: drops a click |

So the pawls index the joints (you feel each 15° step) but only the straight-legged poses stand unaided. Bent-knee and lifted-leg poses need a lock (section 11, open items).

---

## 8. Posing

Values are in degrees, per leg. In the viewer, open robot mode and use **Pose the robot**: the sliders snap to the clicks; choose Both / Left (A) / Right (B) and the presets. 🔒 next to a value means that joint is locked there; off a lock position the viewer shows the joint unlocked (leg slid in, knee key out). "Show the hip and knee unlocked" shows the unlocked state at any angle.

**How to pose with the locks** (`renders/locks_viewer.jpg`, `renders/locks_section.png`):
- **Knee:**
  1. push the yellow key's inner end (inside of the knee, a fingernail or a pen tip) until it clicks out, 7 mm, on the outer side;
  2. bend the knee: it clicks every 15°;
  3. at 0, 30, 60 or 90° push the stud back flush: locked.
- **Hip:**
  1. set the twist to 0 (or the legs out 15° or more);
  2. slide the leg 6 mm in along the hip pin: unlocked;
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

**Presets:**

All presets are collision-checked clear and sit on lock positions, so the toy holds them.

| Preset | Values (A / B) |
|---|---|
| Wide stance | abd 30/30, twist 15/15, ank_z 15/15 |
| Lunge | hip 45/0, knee 90/0, ank_x 0/−15 (both soles flat, at the same height) |
| Kneel | hip 45/0, knee 90/0, ank_x 15/0 |
| Deep crouch | hip 45/45, knee 90/90, ank_x 15/15 |
| Kick | hip 45/0, knee 0/0, ank_x −15/0 |

**Posing limits (measured):**
1. **Twist needs the legs apart:**
   - legs straight down: one leg twists −25..+25; both together only −10..+10 (the feet and shins meet);
   - legs out 15° or more: the full ±30, one or both legs.

   So spread the legs first, then twist.
2. **Toe-down and roll don't combine:** at toe-down −15 keep the roll at 0, or the top of the foot hits the shin's outer wall. Toe level or up combines with any roll.

   | Tilt \ roll | −15 | 0 | +15 |
   |---|---|---|---|
   | **−15 (toe down)** | ✗ | ✓ | ✗ |
   | **0** | ✓ | ✓ | ✓ |
   | **+15 (toe up)** | ✓ | ✓ | ✓ |

3. **Re-posing the hip:** the leg slides in to unlock, next to the other leg, so set the twist to 0 first (or spread the legs). With twist ±30 and the legs together the feet clash (same cause as limit 1).
4. **Balance:** with the pelvis forward the whole robot's centre of mass (y 92) is over the feet (toe tips y 67, heels y 139), so it stands on its own.
7. **Hip back to −45 with the legs locked out** (and twist ±30 at hip −45) hits the low green side panels and step boxes beside the leg tops. Those become the arms in the next step and will move away then; until that, the −45 lock works only with the twist at 0 and the leg swung while unlocked, and the presets (all forward or straight) are clear. The tops of the legs swing up into a relief pocket in the deck and cab floor (hidden in truck mode).
5. **Everything at its extreme at once** clashes:
   - "all max" crosses the legs through each other;
   - "all min" drives the feet into the shins.

   These combinations are not reachable on a real toy without forcing it.
6. **Return to zero, knee keys flush, before folding back to truck** (section 6).

---

## 9. Moving parts (per leg, side A; side B mirrors)

```
chassis      deck behind the cab (rigid with the cab)
└── waist        pelvis: both hips' lugs and pins, rail tongue (waist slide)
    ├── hpawl_   hip pawl (spring finger)
    └── hipj_    hip yoke: toothed knuckle, plate, twist post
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

Run `python pose_check_h.py` (the full run takes about 15 min; `--quick` is about 3 min). It writes `renders/pose_report.txt`. Results for the current version:

| Check | Result |
|---|---|
| Transformation sweep (10 strokes, 12 samples each, 0.3 mm³ tolerance) | all clear; hip pawl ride-over 0.33 mm³ (expected) |
| Static overlaps in every stroke pose | none |
| Joint gaps, truck / robot | pelvis on its rail 0.30 (deck), 0.30 to 1.04 (cab); knee key 0.30 (channel and slot); hip 0.40/0.32 (dogs); pawls 0.30; carrier 0.30; thigh dome 0.25; knee block 0.30; shin 0.30; armour and front 0.30; knee cap 0.35; ankle 0.30; ankle block 0.30; foot 0.30; toe, heel 0.30; wheels 0.40 |
| Connectivity | the pelvis and all 16 moving leg parts are single solids |
| Each joint swept over its range (one leg) | hip, abd, knee, ankle tilt and roll clear; twist: see limit 1 |
| Gap to the parent at every click | 0.25 to 0.39 mm |
| Each joint swept with its neighbours at their ends | clear, except the limits listed in section 8 (including limit 7: hip at −45 locked, beside the side panels) |
| Knee lock | locked at 0/30/60/90: 0.30 mm gap, 3° free play, an 8° forced turn is blocked; unlocked, the knee sweeps 0..90 freely |
| Hip lock | locked at −45/0/+45: 0.32 mm gap, about 5° free play, an 8° forced turn is blocked; unlocked (leg slid in), the hip sweeps ±45 freely |
| Presets | all five clear, all on lock positions |
| Balance (robot) | centre of mass y 92, over the feet (y 67 to 139) |
| Truck exterior | unchanged; seams closed (`renders/truck_seams.jpg`) |

Renders:
- `renders/legs_steps.jpg`: the strokes;
- `renders/legs_joints.jpg`: joint close-ups;
- `renders/legs_poses.jpg`: the presets;
- `renders/truck_seams.jpg`: truck mode;
- `renders/waist.jpg`: the waist slide (start, halfway, end, from below) and the robot with the legs under the torso;
- `renders/locks_section.png`: cross-sections of both locks, step by step;
- `renders/locks_viewer.jpg`: the locks in the viewer.

---

## 11. Change log and tracking

| Date | Change | Checked |
|---|---|---|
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
- [ ] Torso / chest: the cab nose still sticks out in front. Three layouts studied as rigid re-posings (`renders/chest_options.jpg`): A hood flips 180° back onto the roof and the grille unit slides back under the windshield; B the upper body turns 180° at the waist; C the grille unit flips 180° over the cab, then the upper body turns 180°. Rejected: those studies moved parts with no link between them.
  - Second round, B and C combined, every moving part on a modelled link (`chest_study_h.py`, `renders/chest_linked_options.jpg`): **1** the grille rides on two parallel arms on a beam fixed to the pelvis, and the body lifts, turns 180° behind it and drops back; **2** the grille goes over the cab on long side arms, rolls 180°, then the body turns (still collides with the fenders, hood, stacks and deck); **3** the body turns 180° and a second grille stands up from the deck. Waiting for the choice.
  - The user chose **2**, refined towards the robot sheet, with a skirt-type waist (`chest_refined_study_h.py`, `renders/chest_refined_study.jpg`; study only, waiting for the go-ahead):
    - pelvis = the deck plus the side panels as hip skirts; the hip pins move from the pelvis's rear bottom edge (y 141, z 14) to over the middle of the thigh (y 135, z 35.5); shins slide down before the hips swing;
    - the body turns 180° about a post at y 114, which also carries it over the legs, so the 55 mm waist slide goes away (cab and chest middle y 135, thighs y 135, COM y 137, feet y 94-167);
    - chest: black glass on the cab back, the grille and lamps swing over the cab, roll 180° and slide in under the glass; the bumper swings under the cab as the lower back; the hood folds onto the windshield;
    - skirt waist: two front skirts on a hinge along X, so they lift with the thigh; a wider centre plate; each step box folds 180° back over the green side panel as the second layer of the side skirt, a green blade slides 13 mm down out of it, and the side skirt flares 12° on a top hinge;
    - checks: every part touches its parent; 26 strokes, 21 clear, 5 with small rubs (largest 49 mm³, hood against the fenders); hip clear 30° forward (front skirt lifted 75°) and 30° back, clashes from 45° forward;
    - still open: the small rubs, and small overlaps in the truck pose (skirt waist against the cab floor 277 mm³); hiding the shoulder and grille arms on the truck's doors; new hip click and lock parts for the moved hip pin (the study leaves the old ones out); hip 45° forward; leg out 20° or more against the side skirt; robot 267 mm tall (sheet 235); arms and hands are placeholders.
- [ ] Loose pieces found in the truck body (0.2-0.4 mm from everything, so they would print separately): step boxes, the outer block and trim strip of each side panel, the stacks with their boxes; also a few tiny deck and cab details. Tie them in with the chest work.
- [ ] Arms from the step boxes and side panels: frees the hip's −45 lock (limit 7).
- [ ] Arms, head, backpack (steps 3 onwards). Each joint added gets a row in sections 5, 7 and 9, and a check in section 10.
