# Model H: Rover Mk II, rebuilt from scratch

Model H starts again from nothing.

1. Build the truck from the Rover Mk II truck sheet.
2. Break pieces off it one joint at a time until it is the Rover Mk II robot from the robot sheet.

Every joint gets its modelled link, collision check and attachment check when it is added.

`Truck_to_Rover.html` is the interactive viewer. `renders/truck_vs_sheet.jpg` shows the truck sheet above model H in the same views; `renders/truck_details.jpg` shows close-ups of the detail pass.

## Step 1: the truck (done)

The truck was built in three passes:
1. the main shapes;
2. a detail pass from the sheet's close-ups (front grille and lights, headlight, roof light bar, exhaust stacks, rear lights and bumper, wheel and fender, side panels);
3. a surfacing pass, so nothing reads as a flat panel:
   - every convex block has real filleted edges (`shape_h.rnd`: eroded through its own face planes, then spheres hulled on the corners, so its size is kept);
   - curved surfaces: the hood is a crowned surface that rolls down to the grille, the fenders have a rolled top edge, the roof cap is crowned and the windshield wraps round;
   - panel lines are grooves cut into the panels (`shape_h.slot`) and vents, handles and door insets are real pockets;
   - the tyres are revolved carcasses wrapped in separate rounded tread blocks; the rims, hubs, stack sleeves and hatch are revolved profiles;
   - finer detail: door hinges, grab handles, rubber window surrounds, fairing louvres, perforated heat shields, an air tank, more bolts;
   - the viewer shades smoothly with hard edges kept crisp, and bakes ambient occlusion per vertex (needs `embreex`; without it the model is just unshaded by AO).

**Scale:**
- The sheet's side view measures to L = 240 mm. At that size the robot comes out about 235 mm tall, like the robot sheet.
- Truck size: 246 L × 96 W × 88 H mm, 99 mm to the stack tops.
- Wheels: radius 19.5 mm, 14 mm wide, all six equal.
- Axles at Y 56 (front), 172 and 215 (rear tandem).

**Wheels and arches:**
- Off-road tyres with big staggered tread blocks that run down onto both shoulders, and a centre groove.
- Gunmetal dished rims with eight spoke windows, a pale lip, a silver hub with a dark cap and six lug nuts.
- Thick faceted arch flares (five straight facets) over every wheel.

**Front:**
- Bumper centre: bolted silver posts either side of the grille foot, a black bay with a silver tow frame, a skid plate.
- Bumper ends: chunky silver corners with an amber fog lamp over two vent slats in a deep black recess, a square opening on the side, bolts.
- Chrome grille: thick frame with a bevelled inner edge and clipped top corners, five heavy bars, a badge.
- Black headlight housings:
  - upper lamp: a wedge strip rising outwards in a dark bezel, with a pale running lamp under it;
  - lower lamp in an orange fascia;
  - both wrap round the corner.
- Hood: a black power bulge with a scoop between raised orange shoulders over the headlights; creases and side vents.
- Orange front fenders with a chamfered top edge, a brow over the lamps, a black liner, a rear vent and bolts.

**Cab:**
- Orange body with a raked black windshield: black A-pillars, centre post, cowl strip and wipers.
- Black side windows with sills; door lines, a door handle and a vertical door vent.
- Orange B-pillar trims at the cab back.
- Mirrors; silver side trim plates with bolts.
- Roof light bar: four big amber lamps in separate black housings, small amber end markers.
- Black roof fairing with an orange top panel and two dark roof pods.

**Behind the cab:**
- Twin chrome stacks each side: base sleeve and clamp, ringed heat shield, a wide collar at roof height, bent tops.
- Silver stack boxes, each with a recessed panel holding a raised L bracket, bolted.
- Orange step boxes with black recesses and bolts.
- Low side panels: an angled silver block with a raised face, then a dark-green panel with a lower step, yellow slashes and bolts.
- Dark deck with ribs, a slatted centre box and a round hatch.

**Rear:**
- Green armoured rear body in two halves, each with:
  - layered armour: three plates on the upright band and three on the upper slope, bolted;
  - a black vent on the front plate and a lower front plate;
  - a dark bracket between the tandem wheels;
  - a yellow Z stripe and a yellow front tab;
  - light grey plates;
  - a raised black top rack with ribs and rack boxes;
  - yellow corner caps with a small amber lamp.
- Rear face:
  - black centre recess with a three-bar yellow light and a slatted vent above it;
  - green blocks either side;
  - upper lamp blocks (amber lamp over a second lens) in yellow C-brackets;
  - red tail lamps standing out in black bezels;
  - black bumper with two D-ring shackles and a centre hitch plate.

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
| `viewer_h.py` | builds `Truck_to_Rover.html` from `viewer_h_template.html`: smooth normals and baked ambient occlusion |
| `h_text.py` | viewer words |
| `shape_h.py` | sculpting tools: fillets, grooves, revolved parts, the off-road wheel |
| `viewer_h_template.html` | model H's viewer page: smooth shading with crease-split normals, baked ambient occlusion |

Model H shares these files with the earlier models:
- `geom.py` (shapes and the wheel) and `shots.js` (stills) in `../f`;
- `kin.py` and `sculpt.py` in `../d`.

To rebuild:

```bash
python viewer_h.py
```
