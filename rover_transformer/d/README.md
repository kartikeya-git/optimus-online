# Truck-first rebuild (model E)

The Rover Mk II (all 21 printed parts, x1.6, unscaled, its own paint) lies down head first and becomes a
long-nose truck. This replaces the block-out concepts in `../blockout/` (A, B, C), which put new flat
plates over the Rover and changed how it looked.

Open `Truck_Viewer.html` (one file, WebGL 2, no network). Stills are in `renders_e/`.

## Method
1. Truck first. The reference proportions (front axle at 0.235 L, tandem at 0.68 L and 0.83 L) land almost exactly on the Rover's own wheel positions when it lies down.
2. Real STL parts are placed where the truck needs them. Nothing is scaled, rebuilt or recoloured.
3. Strokes were derived backwards from the truck, as in the videos, and every stroke is checked with real-mesh boolean overlaps (`chk.py model_e`: 6 samples per stroke, tolerance 2 mm3).

## Where the parts go
| Rover part | Truck |
|---|---|
| chest radiator | flips 90 at the torso top edge, slides to the nose: grille |
| torso back | hood |
| helmet | sinks 50 mm into a pocket in the torso |
| shoulder pods | stay: front fender housings |
| shoulder wheels | out 22, swivel 14 (level), drop 36: front wheels |
| arms | trail back under the cab: side tanks and pipes; fists retract |
| pelvis, thighs, greaves | frame; legs close 15.9 to 7.9 deg so the tandem axles are level |
| shin wheels | out 12, drop 35 / 43: tandem |
| boots | pull 24, turn 90 about the shin: rear steps |

New parts (only these): the cab (`cab.py`: sculpted, with tiered doors, raked glass, grille, visor lamps,
louvres, tail lamps, mirrors, drop-out side skirts) and two removable stacks. The cab is a backpack in robot
mode and slides 90 mm down the back; the stacks stand on the backpack and plug in behind the cab.

## Check results (current)
Robot mode: only the Rover's own contacts (3 and 2 mm3). Truck mode: 4 mm3 (torso/chest). Strokes: head sink
8 mm3, chest slide 4 mm3, boot turn 7 mm3 per side; everything else clear.
Truck 294 W x 413 L x 202 H mm (with stacks); robot 269 W x 151 D x 376 H mm (189 D with the backpack, 468 H with the stacks up).

## Print-in-place joints
See the table in the viewer and `e_text.py`. They are recipes against your joint sheet, not yet modelled in CAD:
the hip needs a second axis (cross-yoke) to close the legs, the shoulder wheels need a slide + swivel, the
cab needs two rails on the back, the chest a knuckle hinge. None of these change the outside of the Rover parts.

## Known weak points
- The boot soles, turned to the rear, are the plainest surfaces of the truck.
- The front is wider than the cab (the Rover's shoulders set the width).
- No fifth wheel yet; hood is the Rover's torso, so it is short next to the references.

## Files
`model_e.py` (kinematics) · `cab.py` · `kin.py`, `rsolid.py`, `rv.py`, `ovl.py` (kit, meshes, paint) ·
`chk.py` (collisions) · `viewer_e.py` + `viewer_e_template.html` (builds the viewer) · `shots.js` (stills from the viewer).
