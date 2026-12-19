# Mechanism catalogue for the Rover → truck transformation

This is a catalogue of joints, folds and couplings: what each one does, whether it prints in place on an FDM printer, and where it fits the Rover → truck design. It comes from a web survey of Transformers toy engineering and FDM print-in-place guidance; the sources are listed at the end. The block-out in [`blockout/`](blockout/README.md) puts most of these to the test.

The current design uses only single hinges and slides. Mixing in the techniques below makes the figure richer and also shortens the sequence.

All sizes are in mm at the x1.6 scale (robot about 377 tall).

## 1. FDM ground rules

The figures below are starting values. Every source says to calibrate on your own printer and filament with a stepped test coupon, so the first print should be a coupon with the gaps used here.

| Feature | Gap per side | Notes |
|---|---|---|
| Pin hinge, free | 0.3 (0.25–0.4) | 0.6 on the diameter. A pin printed vertical stays round. |
| Pin hinge, holds a pose by friction | 0.2–0.3 | The UCL JointFit study found 0.3 mm friction joints hold a pose. |
| Ball joint, free / holds a pose | 0.4–0.5 / 0.2–0.3 | A tested gear ball joint jammed less at 0.4 and ran smoothest at 0.5. |
| Slide, dovetail or T-rail | 0.3–0.5 | Bigger contact areas need more. Print the slide axis vertical so the gap is an XY gap. |
| Gears and racks | 0.25–0.3 | MIT class tests went from 0.3 to 0.25 for smoother running. |
| Magnet pocket | diameter +0.2–0.3, depth +1 layer | A steel nozzle can pull the magnet out while printing over it. |
| Any print-in-place gap in Z | at least one layer, ideally 2 | Use a multiple of the layer height. Bridged roofs sag and weld. |

Further rules:

- **No supports inside a gap.** Support trapped between moving faces cannot be removed and locks the mechanism.
- **Overhangs at 45° or less.** Chamfer the first layer of any joint, because elephant's foot fuses the bottom of a gap.
- **Orientation.** XY is far more accurate than Z.
  - Pins printed vertical are round.
  - Pins printed flat are stronger across the layers but come out slightly oval, so they need the looser end of the range.
- **No living hinges in PLA.** They crack after a few dozen cycles. Use pin hinges, and keep flexures for PETG detent springs and pawls.
- **Large parts are printed as separate pieces and assembled.** Print-in-place suits small mechanisms inside one piece: a ratchet, a hinge pair, a captive slide. Relay already proves that verified bore and pin sizes work at this scale. Reuse its bore gauges.

## 2. Joint types

| Joint | Motion | Print in place? | Use in this design |
|---|---|---|---|
| Pin hinge | 1 rotation | Yes | Most folds: blades, deck wings, toe flaps |
| Swivel | Rotation about the part's own axis | Yes, as a peg in a socket with a captive lip | Waist (180°), thigh and forearm twists |
| Ball joint | 3 rotations; pops off rather than breaking | Yes as a captive ball, or snap-in | Robot posing only: neck, wrists, hips. Lock it in truck mode. |
| Ratchet | Clicks in steps and holds weight | Yes, with a flexure pawl (PETG) or a toothed ring | Load-bearing robot joints: hips, knees, shoulders |
| Friction hinge | Holds any angle | Yes, at a tight gap | Light panels, head tilt |
| Detent (bump and dimple) | Clicks at the ends of travel | Yes | End stops for every slide, so each stroke clicks home |
| Slide (dovetail, T-rail) | 1 translation | Yes, printed with a vertical axis | Cab slide, hood slide, hub slides, pod rails |
| Telescope (nested shells or tubes) | 1 translation, large travel in little space | Yes, printed collapsed with the axis vertical | Telescoping cab (A+), hood shells (B), optional thigh telescope |
| Pin in slot | Rotation plus translation from one pin | Yes | Knee shield flip that also moves it 25 down |

Combination joints stack two of the above on one part:

- **Swivel-hinge:** a swivel with a hinge on top, so a part can point anywhere.
- **Hinge-on-a-slide:** slide out, then flip. The chest uses one.
- **Double hinge:** two parallel pins, so a panel folds through 180° and lies flat rather than standing off on a single pin.
- **Hinge-swivel-hinge:** a universal joint.

The MP-44 Masterpiece has a "double ratchet" knee, where turning the upper ratchet uncovers a slot for the lower tab, and spring-loaded skirts. Reviewers also called its 457 parts over-engineered, so the aim here is a few combined joints, not that many.

## 3. Hollow parts that house other parts

Shell-type parts are the main way to add mechanism without adding bulk. The hollow volume holds one part in robot mode and a different one in truck mode.

| Hollow part | Robot mode houses | Truck mode houses |
|---|---|---|
| Backpack cab (A) | Torso back and hood plate, plus the two stacks lying flat | Pelvis front and the rear end of the torso |
| Telescoping cab (A+) | Lower shell inside the upper one (34 mm saved) | Pelvis and torso rear, as in A |
| Torso | — | Head, which drops 50 |
| Torso as cab (B) | Three hood shells, collapsed | Head, pelvis and the shoulder hubs |
| Forearms | Fists retract 22 into them | Fists, as in robot mode |
| Heels | — | Toes retract 41 into them; the heel becomes the rear bumper with tail lamps |
| Greaves (optional) | — | Thighs, telescoped as in Relay. Not needed in A: the Rover's legs already give the right wheelbase (see the block-out report). |

FDM notes for shells:

- Walls of 1.6–2.4, which is 4–6 perimeters with a 0.4 nozzle.
- Print each shell with its open side down, so its roof is a short bridge or a 45° chamfer.
- The rails inside a shell print in place with the shell when the slide axis is vertical.

## 4. Sheets that fold, flip or nest

Thin panels add surface and bulk in one mode and disappear in the other. Fan terms:

- *Shellformer:* a robot hidden inside a vehicle shell, usually meant as a criticism.
- *Kibble:* vehicle parts left hanging on the robot.
- *Faux kibble:* detail that looks like a vehicle part but isn't one.

The aim is the opposite of a shellformer. Each panel is either flush or doing a second job.

| Technique | How it works | Use in this design |
|---|---|---|
| **Telescoping shells** | Several U-shaped shells slide out of each other, like a camping cup. Lips stop them separating. | **A+ cab:** the roof shell pulls out 34. **B hood:** three shells telescope out behind the grille. |
| **Flip panel** | One panel with a different face on each side, on a hinge or swivel | **Knee shields:** white Y-frame in robot mode, half of the 5th wheel in truck mode. **Dogleg blades:** shoulder fins in robot mode, fender tops in truck mode. |
| **Fold-out wing** | A panel stored flat against a part swings out 90–180° | **Deck wings:** they lie on the shins in robot mode and open over the rear wheels to make the flat rear deck. |
| **Stacked double-hinge panels** | Panels on parallel double hinges fold into a flat stack | M1 candidates: side skirts between the axles and bumper end caps that slide out |
| **Panel cascade** | Moving one panel releases or pushes the next through tabs | Couple the hood plate to the cab slide (section 6) |

## 5. One part, several joints

These parts in the block-out each carry more than one joint:

| Part | Joints |
|---|---|
| Shoulder hub | A slide into the torso, the shoulder swing, and the rail that carries the pod |
| Chest | A hinge (visor flip), then a slide down the nose |
| Knee shield | A slide out and down, a swivel of 180°, and a slide back |
| Pod (B) | A parallelogram link swing, then a slide along the pivot pin |
| Arm (B) | Shoulder swing, elbow fold of 180°, and the hub slide |

Rule for M1: every multi-joint part needs a **lock in truck mode**, such as a tab, peg or detent. Without one the truck flops when you roll it.

## 6. Coupled motion: one input moves something else

| Mechanism | What it does | Print in place? | Use in this design |
|---|---|---|---|
| **Inclined slide** | One straight rail at an angle gives two motions | Yes, the easiest | **A pods:** a single 24 mm diagonal rail moves each pod 22 down and 9 in. **B chest:** one 80 mm rail moves it 72 forward and 36 down. |
| **Pin in slot, cam** | A rotating part drives a pin along a shaped slot, giving a translation | Yes | **Proposed:** the chest flip drives the head down, which merges two strokes. **Knee shield:** one hinge both flips it and moves it down. |
| **Parallelogram (4-bar)** | Two equal parallel links move a part along an arc without tilting it | Yes, as pins and links | **B pods:** they swing 102 diagonally from shoulder to front axle and stay upright |
| **Rack and pinion, gears** | A rotation drives a slide, or one slide drives another at a ratio | Yes, with module 1.0 or more and a 0.25–0.3 gap | **Proposed:** a rack couples the hood slide to the cab slide. The 1:2:3 travel of B's hood shells is a drawer-slide ratio. |
| **Toggle, over-centre** | A linkage that locks itself at the end of travel | Yes | Truck-mode locks for the cab and the nose |
| **Automorph-style gear train** | One limb movement drives several others (2007 movie line) | Possible | Use sparingly: fan wikis say Automorph gears strip under load, and a jam then stops several parts at once |

Recommended couplings for M1, each of which removes a stroke:

1. Chest flip and head drop on one cam.
2. Arm drop and hub slide on one inclined rail.
3. The three knee-shield strokes as one pin-in-slot path.
4. Hood slide racked to the cab slide.

Each coupling must stay low-force and stay reversible by hand.

## 7. Removable exhaust stacks

The stacks are a pair of chrome stacks, Ø14–17 × 100, with a heat-shield sleeve and a cap. They mount on a peg-and-socket with a detent ring, or on a 6 × 3 mm magnet in each socket. They are printed separately and vertically, so the peg is round.

| Concept | Robot mode | Truck mode |
|---|---|---|
| **A** | Stored flat inside the hollow cab, so they are invisible | Plugged into sockets behind the cab |
| **A+** | Plugged upright on the backpack corners, beside the head | Unplugged and moved to the truck sockets behind the cab |
| **B** | Plugged into the torso back | The same sockets: no change needed, because the torso stays upright |
| **Option** | Joined into a double-barrel rifle for the robot | — |

## 8. Truck specification from the three references

The three references are:

1. the red and blue three-quarter render;
2. the multi-view render sheet;
3. the toy photo sheet.

| Feature | From | Rover part that provides it |
|---|---|---|
| Long-nose 6×4 tractor with three axles and an equal-size tandem | All three | Shoulder wheels for the front axle; two shin wheels per leg for the tandem |
| Tall framed grille | 1 and 3 | Rover radiator chest, after the flip and slide |
| Square headlamp pods beside the grille | 1 and 2 | The chest's orange intake blocks with amber faces |
| Chrome bumper with fog lamps | All three | The chest's white bar. M1: bumper end caps that slide out. |
| Hood with a raised centre spine | 1 | Hood plate. A: torso back; B: the hood shells. |
| White fender flares over the front wheels | 1 | Dogleg blades, flipped onto the fenders |
| Cab with an amber roof light bar | 1 and 2 | Backpack cab roof (A) or torso top (B) |
| Chrome stacks behind the cab | All three | Removable stacks |
| Side fuel boxes with amber bars | 1 and 2 | Forearms. A: below the cab; B: folded behind the cab. |
| Flat blue rear deck with a 5th wheel | 2 and 3 | Shin fronts (A) or backs (B), with the deck wings and the knee-shield 5th wheel |
| Tail lamps and a rear bumper | 2 and 3 | Heels |

Proportions of block-out A compared with reference 2's side view, as fractions of truck length:

| | Block-out A | Reference 2 |
|---|---:|---:|
| Front axle | 0.18 | 0.22 |
| Tandem axles | 0.68 and 0.83 | 0.70 and 0.89 |
| Roof height | 0.37 | 0.38 |
| Stack height | 0.42 | 0.45 |

The block-out's rear overhang is too long. In M1 the heels should slide about 20 into the greaves.

The references use red, blue, silver and amber, so the block-out does too. The colour is only filament, so the Rover's orange and green can come back at any time.

## Sources

**Transformers engineering and terms**
- [TFWiki: Ball joint](https://tfwiki.net/wiki/Ball_joint), [Articulation](https://tfwiki.net/wiki/Articulation), [Design flaw](https://tfwiki.net/wiki/Design_flaw), [Transformers (2007 toyline)](https://tfwiki.net/wiki/Transformers_(2007_toyline)), [Shellformer](https://tfwiki.duckdns.org/index.php/Shellformer), [Transformation (toys)](https://tfwiki.duckdns.org/index.php/Transformation_(toys))
- [Transformers Wiki: Automorph Technology](https://transformers.fandom.com/wiki/Automorph_Technology)
- [TFormers: articulation breakdown, hinges](https://tformers.com/31186), [swivels](https://tformers.com/articulation-breakdown-week-day-2-swivels/31193/news.html), [ratcheting joints](https://tformers.com/articulation-breakdown-week-epilogue-ratcheting-joints/31213/news.html)
- [Figure Realm custom joint tutorial](https://www.figurerealm.com/customtutorial?action=view&id=5), [Newmiho action figure joint design guide](https://newmiho.com/action-figure-joint-design-guide/)
- [TFW2005: MP-44 designer team interview](https://news.tfw2005.com/2018/12/15/transformers-generations-book-2019-mp-44-optimus-prime-ver-3-0-designer-team-interview-translation-378910), [MP-44 gallery](https://news.tfw2005.com/2019/09/17/tfw2005s-mp-44-masterpiece-optimus-prime-gallery-live-396646), [Kool Kollectibles MP-44 review](https://www.koolkollectibles.com/2019/09/transformers-masterpiece-mp-44-optimus.html)
- [Interesting Engineering: the design process of Transformers toys](https://interestingengineering.com/culture/the-design-process-of-transformers-toys)
- [TV Tropes: Kibbles and Bits](https://tvtropes.org/pmwiki/pmwiki.php/Main/KibblesAndBits)
- [US 12,076,658 B2 (shell parts that couple between forms)](https://patentsgazette.uspto.gov/week36/OG/html/1526-1/US12076658-20240903.html)
- 3D-printed transforming and articulated figures: [Gambody Optimus Prime](https://www.gambody.com/premium/optimus-prime-autobot), [articulated G1 figure, no supports](https://www.myminifactory.com/object/3d-print-articulated-g1-transformers-optimus-prime-no-support-89968)

**FDM print-in-place and tolerances**
- [Qidi: interlocking parts and assemblies](https://qidi3d.com/blogs/news/how-to-3d-print-interlocking-parts-and-assemblies), [Sovol: print-in-place hinges, joints and moving parts](https://www.sovol3d.com/blogs/news/print-in-place-3d-printing-how-to-design-hinges-joints-and-moving-parts-that-actually-work), [Snapmaker: tolerances](https://blog.snapmaker.com/blog/3d-printing-tolerances/), [Snapmaker: hinges](https://blog.snapmaker.com/blog/3d-printed-hinges/)
- [JLC3DP: print-in-place hinge clearance](https://jlc3dp.com/blog/print-in-place-hinge), [UAVModel: print-in-place 2026 guide](https://blog.uavmodel.com/3d-printer-print-in-place-designs-clearance-tolerances-material-choice-and-articulation-tips-2026-guide/), [Kinetic Carving: print in place](https://mesh.kineticcarving.com/modeling/print-in-place/), [EMRLD Labs: hinges and joints without supports](https://emrldlabs.com/blog/print-in-place-3d-models-hinges-joints-no-supports/)
- [3D Print Bounty: tolerances](https://3dprintbounty.com/blog/3d-printing-tolerances-guide), [Lightning Studio: tolerances for functional parts](https://lightning-studio.org/blog/tolerances-for-functional-parts/), [Formlabs: interlocking joints](https://formlabs.com/blog/how-to-3d-print-interlocking-joints/), [Position Is Everything: dovetails for 3D printing](https://www.positioniseverything.net/how-to-adapt-dovetail-and-mortise-and-tenon-joints-for-3d-printing/)
- [Calì et al., JointFit: 3D-printing of non-assembly articulated models (UCL)](https://reality.cs.ucl.ac.uk/projects/jointfit/jointfit-lowres.pdf)
- Ball joints: [Flashforge: 3D printing action figures](https://www.flashforge.com/blogs/news/how-to-3d-print-action-figures), [MakerWorld gear ball joint](https://makerworld.com/en/models/80948-gear-ball-joint)
- Gears: [MIT How to Make, gear clearance tests](https://fab.cba.mit.edu/classes/863.25/people/KatherineYan/posts/3d-printing), [another stuck-gear test](https://fab.cba.mit.edu/classes/863.17/Architecture/people/samchin/week3.html), [print-in-place planetary gear](https://www.printables.com/model/508388-print-in-place-planetary-gear-fidget-toy)
- Ratchets: [print-in-place ratchet joint](https://cults3d.com/en/3d-model/gadget/ratchet-joint-print-in-place)
- Living hinges: [KapyCAD](https://kapycad.com/en/academy/joints/living-hinge-folding-box), [3D Print Book: snap fits and living hinges](https://3dprintbook.com/blog/designing-fdm-snap-fit-joints-living-hinges/), [arXiv 2611.07091](https://arxiv.org/pdf/2611.07091)
- Magnets: [MakerWorld magnet-pocket guide](https://makerworld.com/en/community/post/968465), [Bambu Lab forum: flush magnet fit](https://forum.bambulab.com/t/perfect-flush-magnet-fit/205491)
