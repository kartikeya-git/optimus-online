# Model H: Rover Mk II, rebuilt from scratch

Model H starts again from nothing.

1. Build the truck from the Rover Mk II truck sheet.
2. Break pieces off it one joint at a time until it is the Rover Mk II robot from the robot sheet.

Every joint gets its modelled link, collision check and attachment check when it is added.

`Truck_to_Rover.html` is the interactive viewer. `renders/truck_vs_sheet.jpg` shows the truck sheet above model H in the same views.

## Step 1: the truck (done)

**Scale:**
- The sheet's side view measures to L = 240 mm. At that size the robot comes out about 235 mm tall, like the robot sheet.
- Truck size: 246 L × 96 W × 89 H mm, 99 mm to the stack tops.
- Wheels: radius 19.5 mm, 14 mm wide, all six equal.
- Axles at Y 56 (front), 172 and 215 (rear tandem).

**Front:**
- Silver bumper:
  - centre bar with a black valance and two shackles;
  - chunky ends wrapping the corners, each with an amber fog lamp.
- Tall chrome grille, wider at the top, with six bars and a centre post.
- Black headlight housings, each with two slanted amber strips wrapping round the corner.
- Orange hood with a black centre stripe, creases and side vents.
- Orange front fenders with a chamfered top edge, a flared arch, a black liner and a rear vent.

**Cab:**
- Orange body with a raked black windshield and black side windows.
- Door lines, handles and mirrors.
- Silver side trim plates.
- Roof light bar with five amber lamps.
- Black roof fairing with an orange top panel.

**Behind the cab:**
- Twin chrome stacks each side, with bent tops, on silver boxes.
- Orange step boxes with black recesses.
- Low side panels: an angled silver block, then a dark-green panel with yellow slashes.
- Dark deck with a round hatch.

**Rear:**
- Green armoured rear body in two halves, each with:
  - wheel arches;
  - a yellow Z stripe;
  - light grey plates;
  - a raised black top rack;
  - yellow corner caps.
- Rear face:
  - black centre recess with a yellow light bar;
  - yellow corner lamp housings;
  - red tail lamps;
  - black bumper with two shackles.

Every part is rigid in step 1. The viewer has a placeholder step.

## Planned breakdown

These parts are already separate. Which truck part becomes which robot part, following the robot sheet:

| truck (step 1) | robot |
|---|---|
| cab front: grille, lamp housings, bumper, hood, windshield | chest: windshield above the grille, amber lights at its lower corners |
| front fenders with the front wheels | pauldrons, with the wheels behind them |
| step boxes and low side panels | arms, forearms and fists |
| cab roof, fairing, stacks on their boxes | backpack with the stacks on the back |
| inside the cab, under the roof light bar | head |
| chassis behind the cab | waist |
| the two green rear-body halves | legs (green shins with yellow chevrons) |
| rear tandem wheels | shin wheels, two per leg |
| rear face halves | feet (the lamps become the toe lights) |

## Files

| file | what it is |
|---|---|
| `model_h.py` | the truck parts (truck frame: X lateral, +X = side A; Y = 0 at the bumper, +Y rearward; Z up from the road) and, step by step, the joints |
| `viewer_h.py` | builds `Truck_to_Rover.html` (uses `../f/viewer_f_template.html`) |
| `h_text.py` | viewer words |

Model H shares these files with the earlier models:
- `geom.py` (shapes and the wheel) and `shots.js` (stills) in `../f`;
- `kin.py` and `sculpt.py` in `../d`.

To rebuild:

```bash
python viewer_h.py
```
