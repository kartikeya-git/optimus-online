# Relay Prime v17

[Five views and details](output/reference.html) · [Compare v16 and v17](output/compare.html) · [Transform the robot](output/inspect.html) · [Assemble the parts](output/assembly.html)

Open the HTML files locally after extraction. The two interactive model viewers use WebGL 2. The reference sheet links to each original Sculta PNG. Its first three elevations use a common scale. Print in landscape for a single sheet.

## Shape and motion

The [orange and forest green portrait](output/preview/concept.png) follows the supplied multi-view sheet. The [red and blue version](output/preview/robot.png) has the same geometry. Use the button above the elevations to switch between revisions. The [comparison viewer](output/compare.html) has nine matched pairs including the back, profile, arm and waist.

| Dimension or travel | V16 | V17 |
| --- | ---: | ---: |
| Shoulder tip span | 227.62 mm | 237.79 mm |
| Robot depth | 160.65 mm | 151.42 mm |
| Robot height | 376.97 mm | 376.97 mm |
| Cab mast extension when folded | 12 mm | 3 mm |
| Arm spindle travel on each side | 25.5 mm | 28 mm |
| Shoulder wheel travel on each side | 28 mm | 31 mm |
| Inner guard slide | 7 mm | 9 mm |
| Elbow extension | 12.5 mm | 7.5 mm |
| Arm pitch | 9° | 6° |
| Forearm turn to tank position | 70° | 64° |
| Outer shoulder tip fold | 134° | 146° |

### Follow the changed parts

1. The [folded cab](output/preview/pack.png) seats 9 mm closer to the torso. The rear bulkhead and door edges clear the tucked hood. The white spine splits lengthwise as the [roof panels](output/inspect.html#wings) turn 180° over the four louver banks. The mast extends 62 mm to the original 65 mm turning height. The cab still projects behind the shoulders in [profile](output/preview/profile.png).
2. The [arms](output/preview/gauntlet.png) have tapered upper shells, a shorter exposed elbow, a split forearm guard and a ribbed casing around twin stepped barrels. The barrels retract 29 mm, the hand slides 23 mm into the cuff, then the [arm pivots](output/inspect.html#stance) and the 24° elbow straightens. Each forearm starts at 26° and ends at 90° as a side tank.
3. The [shoulder cover](output/preview/arm.png) on the sliding crank carries a concentric bearing detail. The [guards](output/inspect.html#inset) retract before they turn underneath the chassis. A second sloped cover stays on each cab sill as the steps slide under it. The [vent crests](output/inspect.html#crests) fold 59° into the wheel arches. Both upper guides remain partly visible from behind.
4. The [waist](output/preview/belt.png) has recessed exhaust supports, a central pivot cover, a split apron and swept hip plates. The lock clears the bridge as the thighs slide 50 mm into the shins. Both knee panels still reverse to form the [fifth wheel](output/preview/rear.png). The trailer and hitch fit were outside this revision.

Download the orange and green [robot GLB](output/preview/robot-study.glb) or [truck GLB](output/preview/truck-study.glb). Rendering a study view also generates the corresponding GLB.

The viewer has 47 stops including the standing robot, the same 45 reversible movements and the final change of orientation onto the tires. Use the slider for intermediate positions. Reverse the [motion table](output/motion.csv) to unfold the truck.

## Sculta rendering

The default renderer is the native [Sculta 0.4.7 CLI](https://github.com/wrong-nebula/sculta/releases/tag/v0.4.7). This workspace has the macOS Apple Silicon build in `../../work/sculta-env/bin`. For a separate checkout, set `SCULTA_BIN` to the executable path or place `sculta` on PATH. The ZIP includes the scenes and runner. The executable is installed separately.

From the project directory, use Python 3 with its standard library to render selected shots, all 21 shots, or a draft.

```sh
python3 render.py concept truck
python3 render.py
python3 render.py --scale 0.4 front profile back
```

Full-size shots go to `output/preview` and drafts to `.cache/sculta/draft`. The [robot](output/sculta/robot/main.sculta) and [truck](output/sculta/truck/main.sculta) scenes load 20 and 19 batches respectively, preserving all 1,487,844 CAD triangles. Batching keeps each import below Sculta's 200,000-face limit and separates adjacent surfaces. Run the CLI from the scene directory to resolve local assets. The following command assumes Sculta is on PATH.

```sh
cd output/sculta/robot
sculta render --scene --strict --view quad --size 1536 --out ../robot-quad.png main.sculta
```

Both scenes pass strict import. Sculta warns about six micro-sliver faces per pose across batches 04 and 05. The smaller GLBs with a `-proof` suffix are simplified inspection copies. The renderer uses the full scenes.

## CAD and verification

| Assembly | Width × depth × height (mm) | Files |
| --- | --- | --- |
| Robot | 237.79 × 151.42 × 376.97 | [STEP](output/step/robot.step) · [GLB](output/preview/robot.glb) |
| Truck | 158.50 × 349.71 × 171.81 | [STEP](output/step/truck.step) · [GLB](output/preview/truck.glb) |

- [STEP reimport](output/checks/step.json) counts 2,390 solids in each pose. The 2,367 named CAD entries travel in 62 groups.
- [Joint checks](output/checks/joints.json) cover 1,081 sampled configurations. The [CAD mesh](output/checks/motion.json) and [reopened STL](output/checks/kit_motion.json) reports cover 45 movements and one wheel revolution. The 0.08 and 0.20 mm thresholds apply to relative motion. Static clearances vary, including a [mast stop gap](output/checks/kit_endpoints.json) of about 0.10 mm.
- The [assembly planner](output/checks/assembly.json) checks 4,005 pairs and identifies 89 straight insertions for 90 pieces in truck pose. The [plate list](output/prototype/parts.csv) covers four 240 mm square plates.
- The [layer review](output/prototype/print_review.csv) flags 32 pieces with unsupported starts, including 17 with islands narrower than the assumed 0.40 mm line width at a 0.20 mm layer height. Inspect supports and tolerances in a slicer. [Bore gauges](output/trial/bore_gauges.3mf) and [nominal diameters](output/trial/bores.csv) are included.
- The wider stance reduces the [nominal overlap](output/checks/joints.json) at the shoulder wheel guide from 6.8 to 3.8 mm and at the arm spindle from 8 to 5.5 mm. Prototype these joints before loading the arms. These are geometric tests. Retention, material strength, actuation force and wear still require physical testing. Sliding fits lack positive detents.

## Rebuild the CAD and reports

Use Python 3.11 and clang++. Generated outputs are replaced on rebuild. Keep the archived v16 images in `output/preview/v16`.

```sh
python -m pip install -r requirements.txt
for task in build views studio proof joints check verify step printkit fit layers calibrate inspect bench
do
  python -m relay."$task" || exit 1
done
python3 render.py
python3 -m relay.audit
```
