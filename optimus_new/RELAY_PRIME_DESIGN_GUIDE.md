# Relay Prime v14 (Rover Mk II Edition) — Multi-Tier Rover Sculpt + Verified 41-Stroke 6×6 Prime Cab

> [!IMPORTANT]
> **100% Pure PLA / PLA+ + Metal M3/M4 Fasteners ONLY** (zero PETG, TPU, or ABS) · **Super Mode Compatible Proportions** (`346.8 mm` Truck — matches our `0.80×` Masterpiece Aerodynamic Super Mode Trailer!) · **Zero Partsforming** (all 41 reversible strokes verified with `0` alerts) · **v14 Rover Mk II Robot Sculpt Port** (`1,774` STEP solids, `84` watertight manifold parts, **`0.015 mm / 0.055 rad` high-poly tessellation + `38°` crease-preserving smooth normals**): ported **Rover Mk II**'s signature chamfered `rover_slab` multi-tier relief directly onto our verified Relay Prime transformation—**Rover helmet** (tall silver/amber V-fins, cyan visor slits, amber cheek vents, 5-layer concentric ear-pods), **swept collar marker pylons**, **6-segment glowing amber V-chest + 4-slat lower radiator**, **upswept dogleg shoulder blades with stainless rear vanes**, **swept forearm blades + 7-step twin-barrel cannons + white/silver hand guards**, **3-slat amber codpiece & exposed hip-skirt pivot medallions**, **3-slat thigh cuffs**, **paired vertical amber knee pistons**, **iconic White Y-frame shins with 4-slat piston packs & 4-bolt flaring ankle cuffs**, **5-rib dorsal wedge boots**, and **3-row staggered alternating chevron-lugged tires** with 8-hole deep-dish chrome rims!

````carousel
![Relay Prime v12 Hero & Ortho Views (Armored Semi & Classic Prime Robot)](./output/sheets/relay_prime_01_hero_and_orthos.png)
<!-- slide -->
![Relay Prime v12 Macro Details: Octagonal 5-Bar Grille, Glowing Amber Pods & Centered Armored Elbow](./output/sheets/relay_prime_03_chiseled_macro_details.png)
<!-- slide -->
![Relay Prime v12 White Wheel-Arch Flares, Chrome Deep-Dish Rims & Rear Engineering](./output/sheets/relay_prime_02_colorways_and_proof.png)
````

---

## 1. Verified Extents & Physical Specifications

| Mode | Width (X) | Depth / Length (Y) | Height (Z) | Ground Contacts | Support Margin | Overlaps |
| --- | ---: | ---: | ---: | --- | ---: | ---: |
| **Standing Robot** (`t = 0`) | **214.7 mm** | **159.4 mm** | **382.6 mm** | `footR`, `footL`, `toeR`, `toeL` | **36.32 mm** | `0.000 mm³` |
| **6×6 Prime Cab** (`t = 41`) | **158.4 mm** | **346.8 mm** | **171.9 mm** | All 6 `Ø49.2 mm` 3-row chevron tires | **64.66 mm** | `0.000 mm³` |

- **Solids & Groups:** `1,369` verified modular assemblies / **`1,774` OpenCASCADE STEP round-trip solids** grouped into `58` rigid kinematic bodies (`43` viewer poses), fused into **`84` watertight, oriented printable manifold parts** packed across **3 bed plates** (`240 × 240 mm` with `5 mm` border & `>= 6 mm` inter-part spacing: `31 + 23 + 30`).
- **Super Mode Trailer Compatibility:** Truck length (`346.8 mm`) matches our `0.80×` Masterpiece Prime Cab within `1.0%`, and the reversible knee coupling exposes a radial-grooved, 3-bolt silver-rimmed **Ø44.0 mm 5th-Wheel Saddle** with a standardized **Ø8.4 mm kingpin jaw** (`Y = 226 mm, Z = 82–87.7 mm`).

---

## 2. What Was Redesigned from Scratch in v12

| Region | Key Structural, Dimensional & Material Overhauls | Visual & Mechanical Impact |
| --- | --- | --- |
| **Heavy Armored Semi Tractor Front (`nose.py`)** | Rebuilt all 3 front modules from scratch to match the reference tractor: **(1) Center Octagonal Grille (`grille` + `podR/L`)** with a thick chamfered **Titanium-White (`W`) octagonal frame**, deep recessed charcoal cavity (`K`), **5 thick horizontal chrome grille bars (`S`)**, and glowing amber hood crest (`L`); **(2) Wide Protruding Horizontal Headlamp Pods (`pod` + `block`)** housing continuous **warm-amber glowing quad-lenses (`L`)** in dark bezels + level **horizontal glowing amber turn-signal brow bars** (`Z = 57.4..61.6`) on muscular stepped Crimson fenders; **(3) Full-Width Chamfered Titanium-White Front Bumper (`W`)** with recessed charcoal pockets & wide glowing warm-amber horizontal fog-lamp bars (`L`), paired with a stealth charcoal `bumper_bridge` keeping the robot waist clean and V-tapered. | Eliminates the blocky multi-part nose look; gives the truck an unmistakable heavy armored Optimus front face with glowing amber optics while keeping the giant tinted windshield V-chest in Robot Mode. |
| **Centered Biceps, Shrouded Armpits & Telescoping Armored Elbows (`arms.py`)** | Fixed all three visual/mechanical flaws in the robot arms: **(1)** re-centered the entire bicep (`step`) dead-on `X = 61.0 mm` (`bicep_front` peak `X = 60.8`, eliminating the `3.2 mm` off-center crook); **(2)** shrouded the bare horizontal `arm_trunnion` armpit rod inside a tapered `bicep_inner_shroud` (`X = 36.5..50.5`) with twin chrome pistons and replaced the protruding black stair-box with a sleek flush Crimson/White rocker step; **(3)** step-bored `step` (`R = 8.15 mm` lower socket) and added a beefy **`Ø15.5 mm` (`R = 7.75 mm`) grooved telescoping armored elbow drum (`elbow_drum_hi` + chrome `elbow_drum_ring`)** on `slider`, closing the bare skinny stem gap during `reach = 7.5 mm`. | Robot arms now read as cohesive, heavy-duty mechanical limbs straight from shoulder wheel to forearm gauntlet with zero exposed pipe stems or misaligned elbow crooks. |
| **Cab Details, White Wheel-Arch Flares, Chrome Rims & Full Prime Recolor (`cab.py`, `lower.py`, `wheels.py`, `views.py`, `blender_render.py`)** | Replaced the blue cylinder siren with a sleek **Crimson roof aero-scoop + glowing amber beacon**; added the **Royal Cobalt lower cab door beltline** (`B`), 4 glowing amber roof clearance bars, tall vertical glowing amber bars on the **90°-hinged mirror-chrome smokestacks** (`S`, still rising upright over the robot backpack beside the helmet V-fins), **Titanium-White side fuel tanks with glowing lower amber bars**, bold chamfered **Titanium-White angular wheel-arch flares** over BOTH front and rear tandem axles, and **gleaming all-chrome deep-dish rims** (zero yellow hubcap rings). Upgraded Cycles OptiX materials to automotive metallic clearcoat Crimson (`A`), Royal Cobalt (`B`), Satin Titanium-White (`W`), Mirror Chrome (`S`), Stealth Charcoal (`K`), and **real emissive warm amber (`L`) & cyan (`I`) LEDs** over a dark satin reflective floor. | Unifies truck and robot under one cohesive premium Optimus Prime palette and lighting aesthetic directly matching the reference artwork. |

---

## 3. Complete 41-Stroke Reversible Transformation Sequence

Every stroke is strictly reversible (`Robot → Truck` = `1 → 41`; `Truck → Robot` = `41 → 1`). Full illustrated manual: [relay_prime_transformation_manual.md](file://./output/sheets/relay_prime_transformation_manual.md).

| Stop | Sheet | Key | Travel | Action |
| ---: | ---: | --- | ---: | --- |
| 1–3 | 1 | `align` → `turn_half` → `turn` | `12°`, `90°`, `90°` | Straighten thighs `12°` (ankles counter-turn), rotate common hip yoke `180°` so tandem wheels stay outboard. |
| 4–5 | 1 | `wings` → `release` | `180°`, `53 mm` | Unfold streamlined Crimson roof fairings `180°`, extend telescoping cab mast `53 mm` behind the robot's back. |
| **6** | **1** | **`stacks`** | **`90°`** | **Swing twin mirror-chrome smoke chimneys (with vertical glowing amber bars) `90°` back from upright beside the helmet into their vertical cab-mounted truck alignment.** |
| 7–8 | 1–2 | `open` → `visor` | `90°`, `180°` | Swing cab pocket open `90°` and flip the concealed sunshade + 4 glowing amber roof clearance bars `180°` forward over the windshield. |
| **9** | **2** | **`blasters`** | **`24 mm`** | **Slide both twin-barrel forearm cannons `24 mm` back along their captive T-rails flush with the Titanium-White fuel tank.** |
| 10–14 | 2 | `grip` → `elbows` → `twist` → `reach` → `head` | `23 mm`, `22°`, `90°`, `7.5 mm`, `44 mm` | Retract raked fists on keyed anti-rotation wrist guides, straighten armored double-drum elbows, roll Titanium-White/amber tank panels outward `90°`, retract `Ø15.5 mm` armored elbow drums `7.5 mm` into centered biceps, drop helmet `44 mm` into torso. |
| 15–19 | 2–3 | `lip` → `nose_out` → `lamps` → `nose_fold` → `nose_up` | `45°`, `45°`, `180°`, `45°`, `45°` | Swing `50 mm` chest link out, reverse dual-face 3D V-chest pods `180°` (giant tinted windshields → **chamfered octagonal Titanium-White 5-bar grille** + inner amber headlamp halves), seat front grille upright. |
| **20–22** | **3** | **`batten` → `width` → `bonnet`** | **`22 mm`, `23 mm`, `2 mm`** | **Raise outer muscular Crimson fender/headlamp pods `22 mm` up side slots, spread chamfered Titanium-White bumper wings `23 mm` cleanly underneath, engage upper hood slots `2 mm`.** |
| 23–26 | 3–4 | `lights` → `drawstep` → `level` → `joint` | `42 mm`, `2 mm`, `9 mm`, `90°` | Extend sleek Crimson/Cobalt-striped hood & outer headlamp pods `42 mm` forward together (completing the continuous quad-amber headlamps & front nose), release upper arms, align front wheel centres, fold tapered lat cranks `90°`. |
| **27** | **4** | **`tips`** | **`90°`** | **Fold both upswept shoulder wing-pauldrons `90°` completely flush (`Z = 72.0 mm`) into the fender crown pockets.** |
| 28–34 | 4–5 | `arches` → `corners` → `bumper` → `lower` → `track` → `steps` → `forward` | `90°`, `8 mm`, `15.2 mm`, `30 mm`, `23 mm`, `20 mm`, `90°` | Turn front wheel arches + bold Titanium-White flares `90°`, seat white bumper corners & glowing amber fog bays, lower front axle `30 mm`, draw shoulders & Crimson/White steps + fuel tanks flush inward (`20 mm`), close cab `90°`. |
| 35–36 | 5 | `top` → `seat` | `180°`, `65 mm` | Rotate cab + Crimson roof aero-scoop + tall chrome stacks `180°` forward on mast, seat cab straight down `65 mm` onto chassis behind the hood cowl. |
| 37–41 | 5–6 | `toes` → `deck` → `unlock` → `shorten` → `lock` | `36 mm`, `180°`, `16 mm`, `50 mm`, `16 mm` | Retract rear boots `36 mm` flush under tail, flip V-collar kneecaps `180°` to expose Ø44 mm 5th-wheel, pull shin lock bolts, telescope thighs `50 mm` into Cobalt/White-flared shins, re-lock bolts, and set tractor on all 6 chrome-rimmed rolling wheels (`Step 42`). |

---

## 4. Pure PLA Print Kit & Metal M3/M4 Reinforcement Hardware BOM

### Step 0: Pre-Print Calibration & Bench Trials (100% Pure PLA / PLA+)
Print and test these 3 small plates first (`0.20 mm` layer height, `0.40 mm` nozzle, 3–4 walls, 20–25% gyroid infill; **100% infill** on pins/locks):
1. **Bore Calibration Gauges:** [bore_gauges.3mf](./output/trial/bore_gauges.3mf) + [bores.csv](./output/trial/bores.csv)
2. **6-Piece Right Arm + Centered Bicep, `Ø15.5 mm` Telescoping Elbow Drum & Keyed Wrist Trial:** [right_arm.3mf](./output/trial/right_arm.3mf) (`stepR`, `sliderR`, `armR`, `pivot_pin_R`, `handR`, `blasterR`)
3. **6-Piece Right Shin + Telescoping Lock + 5th-Wheel Trial:** [right_shin.3mf](./output/trial/right_shin.3mf) (`shinR`, `thighR`, `kneeR`, `deck_axis_R`, `slide_pin_R`, `lockR`)

### Full 3-Plate Kit (84 Watertight Parts)
- [plate_01.3mf](./output/prototype/plate_01.3mf) (`31` objects) · [plate_02.3mf](./output/prototype/plate_02.3mf) (`23` objects) · [plate_03.3mf](./output/prototype/plate_03.3mf) (`30` objects)
- Review [print_review.csv](./output/prototype/print_review.csv) & [parts.csv](./output/prototype/parts.csv) for exact layer support heights (keep supports out of bearing bores).

### Optional / Recommended M3 & M4 Metal Hardware Reinforcement BOM
All 84 parts assemble cleanly with the printed PLA pins (`visor_pin`, `roof_pin_R/L`, `stack_pin_R/L`, `lamp_pin_R/L`, etc.) for a dry-fit, and high-load joints include built-in bores for permanent steel reinforcement:

| Fastener | Qty | Where Installed | Purpose |
| --- | ---: | --- | --- |
| **M4×45 Socket Bolt + M4 Nyloc Nut** | 1 | `waist_journal` (`Ø4.30 mm` through-bore) | Zero-wobble `180°` waist turntable retention |
| **M4×22 Socket Bolts + M4×6 Brass Inserts** | 6 | All 6 `Ø49.2 mm` wheel hubs (`front`/`drive`/`tail`) | Positive free-rolling wheel retention (install inserts at `205 °C` in PLA) |
| **M3×50 Threaded/Smooth Steel Rod** | 1 | `mast` (`inner_lift`, `Ø3.20 mm` core bore) | Eliminates extended cab mast sag (`< 0.12 mm` deflection) |
| **Ø3.0–3.3 mm Stainless Dowel Pins** *(optional drop-in)* | 8 | `visor_pin`, `tip_pin_R/L`, `roof_pin_R/L`, `stack_pin_R/L`, `tilt_pin` | Replaces thin printed hinge pins for infinite transformation cycling |
| **Ø4.0–5.0 mm Steel Dowels / M4×45** *(optional)* | 6 | `slide_pin_R/L`, `hip_pin_R/L`, `ankle_pin_R/L` | Heavy-duty leg telescoping & hip/ankle reinforcement |

---

## 5. Complete Automated Verification Scorecard (`EXIT CODE 0`)

| Check | Engine / Tool | Scope Verified | Result |
| --- | --- | --- | --- |
| **Joint Axes & Guide Engagement** | [joints.py](./relay/joints.py) | `985` configs, **`29` hinges** (`< 1e-7 mm` error incl. `exhaust R/L`), **`20` slide guides** | **PASS** |
| **CAD Swept Collision Screen** | C++17 `clang++` [surface.cpp](./relay/surface.cpp) | `static 0` + all `41` strokes + `360°` `drive` at **`0.08 mm`** margin | **0 Alerts (PASS)** |
| **Exact Boolean & Static Balance** | `manifold3d 4.0.0` [verify.py](./relay/verify.py) | `0.000 mm³` overlaps; Robot **`36.32 mm`** COM margin (4 soles); Truck **`64.66 mm`** (6 wheels) | **PASS** |
| **84-Part Watertight Print Kit** | `lib3mf` + `manifold3d` [printkit.py](./relay/printkit.py) | All **`84` STLs** & `3` 3MF plates (`31+23+30`) reopened & verified closed, oriented, bed-safe | **PASS** |
| **Assembly Insertion Planner** | C++17 `insert_test` [fit.py](./relay/fit.py) | **`83` straight-line insertions** covering all **`3,486` part pairs** (`0.08 mm` margin) | **PASS** |
| **Reopened-STL Motion Sweep** | C++17 `clang++` [fit.py](./relay/fit.py) | All `41` strokes + `360°` `drive` on reopened print STLs at **`0.20 mm`** margin | **0 Alerts (PASS)** |
| **Bench Module Trials** | [trial.py](./relay/trial.py) + [arm_trial.py](./relay/arm_trial.py) | `right_shin.3mf` (6 pcs) & `right_arm.3mf` (6 pcs incl. centered bicep, `Ø15.5 mm` elbow drum & keyed wrist) assembly + `0.20 mm` motion | **0 Alerts (PASS)** |
| **STEP BRep Round-Trip** | OpenCASCADE [step.py](./relay/step.py) | `robot.step` & `truck.step` (**`1,774` solids** each, `< 0.001 mm` extent accuracy) | **PASS** |

---

## 6. Interactive Viewers & Deliverables
- **Interactive 43-Pose Transformation Viewer:** [inspect.html](./output/inspect.html)
- **Interactive 83-Step Assembly Viewer:** [assembly.html](./output/assembly.html)
- **Complete Portable Release ZIP:** [Relay-fit-prototype.zip](./output/Relay-fit-prototype.zip)
- **CAD Assemblies:** [robot.step](./output/step/robot.step) · [truck.step](./output/step/truck.step)
