# Hybrid transformation plan (from the two reference videos)

Key frames: `blockout/renders/video_keyframes.jpg`.

- **Video 1**: a large cab-over Optimus.
- **Video 2**: a small long-nose Optimus. Its truck is close to our reference images, so it is the main reference.

## What each video teaches

**Video 2 (main reference)**
- The robot lies face down in truck mode, head forward.
- The cab is the backpack.
- The hood and grille unit swings up onto the chest, and the grille becomes the chest.
- The front fenders, with the front wheels, rise to become the shoulders.
- The chassis is both legs: fronts face down, rear wheels on the shins, feet folded into the rear end.
- The forearms carry the exhaust stacks and stand behind the cab.

**Video 1 (ideas to borrow)**
- Nothing is added on top of the robot. Its own armour hinges open to free the limbs, then closes to become the truck's skin, and nothing inside shows.
- The roof lifts and the head rises from under it.
- The stacks are removable and plug into the shoulders.
- The legs lock side by side.

## The Rover already fits this layout

| Rover part | Truck part | Source |
|---|---|---|
| Chest (radiator) | Grille | Video 2 |
| Shoulder pads and their wheels | Front fenders and front wheels | Video 2 |
| Two wheels on each shin | Rear tandem | Videos 1 and 2 |
| Legs, face down, locked together | Chassis rails; calf backs form the deck | Videos 1 and 2 |
| Boots | Rear end: bumper, mudflaps, tail lamps | Videos 1 and 2 |
| Head | Hidden under the hood | Videos 1 and 2 |

## Changes to the Rover ("modified a little")

1. **Backpack cab.** A two-shell telescoping cab, kept from A+. The windscreen sits on the backpack's top face, behind the head, and faces forward once the torso is prone. Its roof lifts to clear the head (video 1).
2. **Chest piece becomes the hood.**
   - The grille hinges 90° at the collar so it faces forward.
   - A hood shell telescopes forward out of the chest to make the long nose (about 0.24 of the truck's length).
   - The hood side skirts fold down.
   - In robot mode it all collapses into the chest's upper plates.
3. **Shoulder pads.** They rotate down beside the hood with their outer armour facing out and the wheel in the arch beneath. The claws fold back, and the fender front corners fold (video 2, 0:33).
4. **Closing panels.** Thin hinged print-in-place plates on the backs of the shins and shoulders, so no flat back faces out (video 1).
5. **Leg locks.** Clips at the knees and ankles hold the legs together as one chassis. The feet fold up to form the rear end.
6. **Forearms.** They stand behind the cab corners as the stack mounts (video 2). The stacks unplug and move to the shoulders in robot mode (video 1).

## Why M0 and A+ v2 failed

- **Legs.** They faced up, the knee armour made the deck, and they did not lock together.
- **Front.** The shoulder pads sat on the ground and buried the front wheels.
- **Hood and cab.** The hood and cab were extra boxes and panels laid over robot parts instead of the robot's own armour closing up.

## Built: concept C (`blockout/concept_c.py`)

22 strokes, with no collisions in robot mode, truck mode or during any stroke (swept check, 8 samples per stroke). The viewer shows it next to A+ M0.

**Truck proportions, against reference 3**

| | C | Reference 3 |
|---|---:|---:|
| Length | 403 mm | |
| Front axle, from the front | 0.23 L | 0.22 L |
| Tandem axles | 0.75 L, 0.89 L | 0.73 L, 0.89 L |
| Hood top | 0.25 L | 0.24 L |
| Roof | 0.35 L | 0.38 L |
| Deck | 0.17 L | 0.18 L |
| Cab width / front width | 0.64 | 0.62 |

**Forearms.** The plan was stack towers behind the cab (video 2). With the robot lying down, the Rover's arm length puts the elbows under the cab, so the forearms became the fuel tanks instead. The stacks still unplug from the backpack and plug in behind the cab.

**Still to do (M1)**

- Fender fronts are narrow upright faces. They need to widen and sweep down into the wheel arch.
- The Rover shoulder claws flare out beside the fenders. They need a fold-back hinge, as in video 2.
- In robot mode the backpack cab and the collar make a large red box behind the head. Slim it, or style it as Optimus's cab-roof collar.
- The shoulder crowns must be printed hollow, because the fender noses telescope out of them.
- The deck wings show as blue panels on the calf backs in robot mode.
