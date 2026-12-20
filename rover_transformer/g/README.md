# Model G: Rover Mk II, restyled to the robot and truck sheets

**Superseded:** the rebuild from scratch (truck first, then pieces broken off one joint at a time) is in `../h`. `Truck_to_Rover.html` was built just before the roof cap was made black.

Model G keeps model F's transformation exactly: the same 20 steps, joints, links and travels. What changes is how the robot and the truck look. Both are restyled to the Rover Mk II sheets:

- the robot artwork and the "robot mode, all views" sheet;
- the "truck mode, all views" sheet.

Open `Truck_to_Rover.html` for the interactive viewer, with a slider over the 20 steps.

`renders/robot_vs_sheet.jpg` and `renders/truck_vs_sheet.jpg` show the robot sheet and the truck sheet above model G in the same views.

## Files

| file | what it is |
|---|---|
| `model_g.py` | every part in truck pose, the 20 strokes (model F's) and the swept-pocket carves, with the new paint and parts |
| `viewer_g.py` | builds `Truck_to_Rover.html` (uses `../f/viewer_f_template.html`) and runs the collision checks |
| `g_text.py` | viewer words: part mapping, what changed, joints, notes |
| `attach.py` | attachment check: every part touches the rest of the body at every sample of every step |
| `renders/` | robot and truck against the sheets |

Model G shares these files with model F: `geom.py`, `rover_parts.py` and `shots.js` in `../f`, and `kin.py` in `../d`.

To rebuild:

```bash
python viewer_g.py
```

To run the attachment check:

```bash
python attach.py
```

## Paint (Rover Mk II sheets)

| colour | used for |
|---|---|
| orange | cab, hood, fenders, pauldrons, forearm armour |
| dark green | rear body (thigh and calf armour), shins, waist, helmet |
| light grey | thigh guards, side panels behind the cab, abdomen |
| black | glass: windshield, door windows, robot chest |
| black | roof, valances, light bezels |
| chrome | grille, stacks, bumper |
| yellow | chevrons, rear light bars |
| amber | headlights, fog lamps, roof lamps, chest and toe lights |
| red | tail lamps |

The kit parts (helmet, shoulders, fists, pelvis, thighs, greaves, boots, wheels) use the kit's own orange and green again. Model F had mapped them to red and blue.

## What changed from model F

Every new piece is rigid on a part that already moved, so no motion changed.

### Robot (robot sheet)

- **Chest:** black glass flanks either side of the grille, each with a slanted amber light bar at its lower outer corner, and a black chest block. In truck mode these are the underside of the cab and the black step under the door.
- **Grille:** the two knobs are gone, so the chest no longer reads as a face.
- **Pauldrons:** a slanted amber light bar in a black bezel on each pauldron front. It is laid on the kit surface, traced by ray casting. Once the arm swings down, the pauldron front is the robot front.
- **Forearms:** orange gauntlet armour, a dark cuff, a dark front plate with vents, and the chrome stacks on a silver box down the outer side. These are the forearm pipes on the robot sheet.
- **Thigh guards (hip skirts):** light grey, with a raised armour panel, vents and a yellow tab on the robot front.
- **Feet:** two amber toe lights in a black bezel on each kit boot.
- **Back:** the black cab roof.

### Truck (truck sheet)

- **Grille:** tall and chrome, wider at the top, with seven bars and a centre post.
- **Bumper:** silver and full width:
  - the grille's centre bumper has two amber fog lamps, a black valance and two silver shackles;
  - a silver bumper end with an amber fog lamp sits on the front of each upper arm, under the wing, and hides the bicep and elbow fork;
  - the bumper ends are cut to hug the kit part with a 0.5 mm print gap.
- **Headlights:** the amber bars on the pauldron fronts, beside the grille.
- **Hood:** orange with a black centre stripe. The emblem is gone.
- **Cab:**
  - black windshield and door windows;
  - black roof cap and fairing with four amber roof lamps; the beacon and gold box are gone;
  - black lower door band; the badges are gone.
- **Stacks:** chrome on silver boxes.
- **Behind the cab:** light grey side panels with yellow slashes. These are the hip skirts.
- **Rear body:** dark green, with yellow chevrons.
- **Rear end:** each boot heel is a black panel with a yellow light bar and a red tail lamp.

## Not matched yet

These need changes to the transformation, which model G was told to keep:

- **Wheels:**
  - the front wheels are the kit shoulder wheels (19.2 mm radius), smaller than the rear (24 mm);
  - the truck sheet has six equal wheels;
  - in model F a bigger front wheel hits the pauldron.
- **Nose and cab:** the nose is longer and the cab more upright than on the truck sheet.
- **Rear end:**
  - it is two light units on the boot heels, with a gap between the legs;
  - the truck sheet has one closed rear face with a centre light bar, red lamps and a black bumper.
- **Robot back:** the black cab roof. The robot sheet shows four chrome stacks on the back.
- **Robot chest:** the black windshield panels are the flanks either side of the grille. On the robot sheet one windshield spans the chest above the grille, which here sits right under the chin.

## Checks

- Swept collision check, 8 samples per stroke, 2 mm³ tolerance: clear.
- Truck mode contacts: none.
- Robot mode contacts: none.
- Attachment check (`attach.py`): not run to completion (model G was superseded by the from-scratch rebuild in `../h`).
- Truck: 373 L × 183 W × 121 H mm, 131 mm to the stack tops.
- Robot: 208 W × 125 D × 321 H mm.

The joint recipes are design only: nothing has been printed or tested yet.
