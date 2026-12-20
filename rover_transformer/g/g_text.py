"""Words for model G's Truck_to_Rover.html (kept apart from the geometry)."""

BLURB = ('Model G: the Rover Mk II robot and truck sheets on model F\'s transformation. The 20 steps, every joint and '
         'every link are model F\'s, unchanged: the shoulders stand beside the grille as the nose wings over the front wheels, '
         'the fenders fold away onto the backs of the shoulders, the front wheels flip up onto the pauldrons, the shin wheels lift '
         'into their wells, the arms swing down off the cab corners, the toy is turned over, the grille swings onto the chest, the '
         'head pops up, it stands up, the shoulders swing down and drop, and the upper arms telescope up into the biceps. What '
         'changed is how it looks: the Rover Mk II paint (orange cab, pauldrons and forearm armour; dark green rear body, shins and '
         'helmet; light grey thigh guards and skirts; black glass; chrome; yellow chevrons; amber lamps) and the parts reshaped to '
         'the two sheets. The kit parts (helmet, shoulders, fists, pelvis, legs, wheels) are in their own kit colours.')

WHERE = [
    ['Nose wings beside the grille', 'The Rover Mk II shoulders (kit 04 Upper Arm, scale 1.15), upright with the pauldron front as the truck front. Each pauldron front carries a slanted amber light bar in a black bezel: the truck headlight (truck sheet) and the pauldron light (robot sheet). Below it a silver bumper end with an amber fog lamp sits on the front of the upper arm, so the bumper runs on past the grille.'],
    ['Front fenders and hood sides', 'Orange arch skirts, fender doors and hood plates on the backs of the shoulders; they fold onto the backs of the pauldrons for robot mode (model F steps 2, 3 and 5).'],
    ['Front wheels', 'The kit shoulder wheels, on swing arms that flip them up onto their seats on the pauldrons.'],
    ['Grille and bumper centre', 'A tall chrome grille, wider at the top, with seven bars and a centre post (truck sheet), over a silver bumper with amber fog lamps, a black valance and two silver shackles. It swings onto the chest on two links: the grille in the middle of the robot chest.'],
    ['Hood centre panel', 'Orange with a black centre stripe (truck sheet top view). Slides 45 mm into the cab.'],
    ['Cab', 'Black windshield and door windows, black roof cap and fairing with four amber roof lamps (truck sheet), black lower door band. Robot mode: the backpack; the black roof is the robot\'s back.'],
    ['Chest (truck underside)', 'Black glass chest block and flanks with slanted amber light bars at their lower outer corners, either side of the grille (robot sheet chest). In truck mode they are the black step under the cab door.'],
    ['Arm carriages', 'Slide out of the cab sides; the upper arms telescope up into the kit biceps (model F steps 6 and 20).'],
    ['Panels behind the cab with the stacks', 'The forearms: orange gauntlet armour with a dark front plate and cuff, the kit fist, and the chrome stacks on a silver box down the outer side (robot sheet forearm pipes; truck sheet stacks behind the cab).'],
    ['Grey side panels behind the cab', 'The hip skirts: light grey with yellow slashes (truck sheet). Robot mode: grey thigh guards with a raised armour panel, vents and a yellow tab.'],
    ['Rear body and deck', 'The Rover Mk II thighs and greaves in kit colours wearing dark green thigh and calf armour with yellow chevrons (truck sheet rear body).'],
    ['Rear tandem wheels', 'The Rover Mk II shin wheels on their swing arms.'],
    ['Rear end', 'The boot heels: black panels with a yellow light bar and a red tail lamp each (truck sheet rear). Robot mode: the heels; the boot toes carry two amber light bars each (robot sheet feet).'],
    ['Under the hood', 'The head, the kit helmet, lying face down; it pops up out of the chest in robot mode.'],
]

ADDED = [
    '<strong>Same transformation as model F</strong>: no joint, link, stroke or travel changed. Every new piece is rigid on a part that already moved, so the swept collision check and the attachment check still pass.',
    '<strong>Paint</strong>: the Rover Mk II sheets\' orange / dark green / light grey / black / chrome / yellow / amber. The kit parts use the kit\'s own orange and green again (model F mapped them to red and blue).',
    '<strong>Robot chest</strong>: black glass flanks with slanted amber light bars beside the grille, black chest block (robot sheet). The grille has no knobs now, so the chest no longer reads as a face.',
    '<strong>Pauldrons</strong>: an amber light bar in a black bezel on each pauldron front, laid on the kit surface (traced by ray casting). It is the headlight in truck mode.',
    '<strong>Forearms</strong>: orange gauntlet armour, dark cuff and front plate with vents, chrome stacks on a silver box (robot sheet forearm pipes).',
    '<strong>Feet</strong>: two amber toe lights in a black bezel on each kit boot (robot sheet).',
    '<strong>Thigh guards</strong>: light grey, with a raised panel, vents and a yellow tab on the robot front.',
    '<strong>Truck</strong>: chrome seven-bar grille, silver bumper across the whole front with amber fog lamps and shackles, black centre stripe on the hood, black windshield, black roof with four amber roof lamps, grey side panels with yellow slashes behind the cab, yellow light bars and red tail lamps at the rear.',
]

JOINTS = [
    ['Prismatic slider (dovetail / T-slot)', 'Shoulders: 17 mm out along their axles (a cylindrical joint: the same axle is the shoulder pivot), then 62 mm down the chest sides on a two-stage slider (37 + 25 mm) in a channel in the chest, with detents at the ends. Arm carriages out of the chest (22.5 mm out, 15 up), front-wheel arms 10 mm out and 15.5 mm back in along their pins (detents), hood panel into the cab (45 mm). Shin wheels: after the flip, the axle slides up to 4 mm in along its own line into the well. Hips: each thigh slides 7 mm along its hip axle (a cylindrical joint: the same axle is the hip pivot), out of the pelvis housing, with a detent at each end. 60° dovetail, 0.3 mm per side, rails printed flat, snap bumps as end stops.'],
    ['Telescoping lock slider (suitcase handle)', 'Upper arms: two Ø3.6 rails on the elbow carriage slide 44 mm up through bores in the arm carriage block (Ø4.2, 0.3 mm gap) and into the kit bicep (pocket cut from the swept path); a flex-finger latch clicks into notches at both ends and holds against 20 N; press it through a 3 mm window to release. Stacks: the upper tubes slide 35 mm into the bored lower tubes (0.3 mm gap) with a detent ring. Forearm plates (6 mm) and the neck use the same latch.'],
    ['Knuckle (clevis + pin)', 'Elbows (90°, clevis ears on the telescoping carriage, knuckle on the forearm), hood plates (90°, knuckle arm in cheeks on the back of the pauldron), fender doors (90°, vertical pin at the pauldron\'s back corner), arch skirts (180°, vertical pin on the door\'s front edge), front-wheel swing arms (180°), grille links at both ends (180° and 90°), shin-wheel swing arms (180° flip on a hinge 4.25° off square, which gives the 8.5° lean), knees for posing. 0.35 mm radial gap, 0.5 mm end float, 45° chamfered pin ends, printed pin-flat.'],
    ['Universal (cross and bearing)', 'Hips: walking pitch for posing. Shoulders (posing, not modelled yet): a cross block on the shoulder axle would add arm swing to the raise the axle gives. Cross block with two orthogonal pins, 0.35 mm gap, cone-ended pins printed upright.'],
    ['Captive slider (post in bore)', 'Neck: Ø11 post slides 6 mm up in a Ø12.6 bore; a Ø14 stop collar in a Ø15.6 pocket keeps it captive (0.8 mm gaps). A small rib detent holds it up.'],
    ['Rzeppa / CV ball in cage', 'Optional upgrade at the top of the neck post: head turn and nod for posing. Ø14 ball, 3-finger cage, 0.4 mm gap.'],
    ['Pin and axle', 'Shoulder axles (Ø6 on the kit\'s own shoulder axis, fixed in the slider, captive head in a pocket inside the pauldron), front wheels and the four Rover shin wheels: printed captive axles, 0.35 mm gap, mushroom heads.'],
    ['Not used', 'Tripod, screw and drop-down joints: no stroke needs them.'],
]

NOTES = [
    'Model G keeps model F\'s transformation exactly (the user asked to keep it) and restyles the robot and the truck to the Rover Mk II sheets.',
    'Not matched yet: the front wheels are the kit shoulder wheels (19.2 mm radius) and smaller than the rear ones (24 mm), where the truck sheet has six equal wheels; the nose is longer and the cab more upright than on the sheet; the rear is two light units on the boot heels with a gap between the legs, where the sheet has one closed rear face; the robot back is the black cab roof, where the robot sheet shows four chrome stacks on the back.',
    'Every joint recipe here is design, not yet printed or tested.',
]

def checks(f):
    out = []
    bad = {k: v for k, l, w in f['sweep'] for k, v in w.items()}
    out.append('Swept collision check (8 samples per stroke, tolerance 2 mm³): ' + ('clear' if not bad else 'contacts: ' + ', '.join(f'{a}/{b} {v:.0f} mm³' for (a, b), v in bad.items())))
    out.append('Truck mode contacts: ' + (', '.join(f'{a}/{b} {v:.0f} mm³' for (a, b), v in f['to'].items()) or 'none') + '.')
    out.append('Robot mode contacts: ' + (', '.join(f'{a}/{b} {v:.0f} mm³' for (a, b), v in f['ro'].items()) or 'none') + '.')
    t, tb, r = f['truck'], f['truck_body'], f['robot']
    out.append(f'Truck L × W × H: {t[1]:.0f} × {t[0]:.0f} × {tb[2]:.0f} mm ({t[2]:.0f} to the stack tops).  Robot W × D × H: {r[0]:.0f} × {r[1]:.0f} × {r[2]:.0f} mm.')
    return out
