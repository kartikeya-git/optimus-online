"""Words for Truck_to_Rover.html (kept apart from the geometry)."""

BLURB = ('Started clean from the reference truck sheet: the truck is modelled first, part by part, and transformed '
         'the way video 2 does it. The fenders become the shoulders, the arms come out of the cab sides, the rear '
         'chassis splits into the legs, the toy is turned over, the feet unfold, the grille swings onto the chest and '
         'the shoulder wings flip up, the head pops up and it stands up. A few hidden faces and the head are then styled after Rover Mk II.')

WHERE = [
    ['Nose halves (hood half, fender, front wheel, headlamp box, bumper half)', 'Slide out 28 mm and forward 6 mm, flip up 90°, close in 12 mm: the shoulders. Hood on top, headlamp and tow pins facing forward, wheel behind the shoulder like the Rover.'],
    ['Grille and bumper centre', 'Swing out under the nose on two links (180°) and turn 90° on the way: the chest plate. Its two top lamps are the chest lights.'],
    ['Hood centre panel', 'Slides 45 mm into the cab through a slot under the windshield: the panel behind the head.'],
    ['Cab', 'Stays on the torso: the backpack, roof and beacon facing back.'],
    ['Red steps under the doors', 'The upper arms. They slide 31 mm out of the cab sides into pockets inside the shoulders.'],
    ['Blocks behind the cab with the stacks', 'The gauntlets. Elbows straighten 90°, the stacks slide 30 mm down as the gauntlet barrels.'],
    ['Rear deck and chassis', 'The legs: deck = backs of the thighs and calves, underside = the robot front, gold side panels on the thighs. Hips open 6° each.'],
    ['Rear tandem wheels', 'Pivot 180° on short arms so they sit mid-depth on the knees and shins.'],
    ['Rear end (gold ribbed blocks, tail lamps)', 'The heels. Toe flaps fold out from under the shins.'],
    ['Under the hood', 'The head, lying face down. Once the grille is on the chest, it pops 13 mm up out of the chest on a captive neck post so the face clears the grille.'],
]

ADDED = [
    '<strong>Forearms</strong>: big blue gauntlet blocks like the toy (video 2) with a telescoping front plate: red armour face, yellow disc, amber light. It slides 9 mm out of a pocket on two printed rails and locks with detent bumps.',
    '<strong>Thighs and hips</strong>: grey rounded thigh columns with a hex plate, a blue hip skirt with gold stripes, and a grey knee cylinder across each shin, as on the toy.',
    '<strong>Shoulder wings</strong>: hinged red armour plates with silver chevrons. In truck mode they lie on the fender tops as the raised fender panels; in robot mode they flip up 80° into the swept Rover Mk II shoulder wings.',
    '<strong>Head</strong>: Rover Mk II helmet (blue, tall raked antennae, silver faceplate, cyan visor, amber ear lamps). Hidden in truck mode.',
    '<strong>Chest</strong>: angular red flank plates with a light-grey collar edge, amber light strips and vents, sweeping up and out beside the grille as on the Rover. In truck mode they sit under the cab behind the front wheels and pass as the red step under the door. The grille\'s two top knobs are amber.',
    '<strong>Gauntlets</strong>: red cuff and front armour with an amber light, silver clamps, the clear stacks as barrels.',
    '<strong>Legs</strong>: light-grey thigh plates and chevron V shin armour with amber stripes on the robot front (the truck underside), grey knee pads.',
    '<strong>Abdomen and crotch</strong>: blue plates and a light-grey crotch with amber stripes.',
    'Truck-visible changes from the reference: the blocks behind the cab now carry red gauntlet armour; everything else on the truck keeps the sheet\'s colours.',
]

JOINTS = [
    ['Prismatic slider (dovetail / T-slot)', 'Forearm front plates (9 mm), fender carriages (28 mm out, 12 mm back in, detents at both ends), arm carriages in the chest (31 mm), hood panel into the cab (45 mm), stacks on the gauntlets (30 mm). 60° dovetail, 0.3 mm per side, rails printed flat, snap bumps as end stops.'],
    ['Knuckle (clevis + pin)', 'Fender flip (90°), shoulder wings (80°), elbows (90°, clevis ears on the upper arm), grille links at both ends (180° and 90°), wheel pivot arms (180°), toe flaps (90°), knees and ankles for posing. 0.35 mm radial gap, 0.5 mm end float, 45° chamfered pin ends, printed pin-flat.'],
    ['Universal (cross and bearing)', 'Hips: 6° split plus the walking pitch. Shoulders: the 6° swing-out plus the raise. Cross block with two orthogonal pins, 0.35 mm gap, cone-ended pins printed upright.'],
    ['Telescoping lock slider (suitcase handle)', 'Forearm plates, stacks, arms, hood panel and neck all use the same rail-and-pocket slider: 2 printed rails, 0.3 mm per side, a flex-finger latch that clicks into 2 detent notches (retracted and extended) and holds against 20 N. To release, press the finger through a 3 mm window in the block.'],
    ['Captive slider (post in bore)', 'Neck: Ø11 post slides 13 mm up in a Ø12.6 bore; a Ø14 stop collar in a Ø15.6 pocket keeps it captive (0.8 mm gaps). A small rib detent holds it up.'],
    ['Rzeppa / CV ball in cage', 'Optional upgrade at the top of the neck post: head turn and nod for posing. Ø14 ball, 3-finger cage, 0.4 mm gap.'],
    ['Pin and axle', 'All six wheels: printed captive axles, 0.35 mm gap, mushroom heads.'],
    ['Not used', 'Tripod, screw and drop-down joints: no stroke needs them.'],
]

NOTES = [
    'Truck and transformation follow the reference sheet and video 2. The Rover look is applied to the head and to faces the truck hides (underside, insides of the fenders, gauntlet fronts).',
    'The shoulder pockets inside the fenders are cut automatically from the arms\' swept path, so they are exactly as big as the motion needs. In truck mode they are hidden behind the headlamp and bumper faces.',
    'Truck details matched to the reference photos: round bumper tubes with angular end blocks and sideways tow stubs, a deep chrome grille '
    'frame with two knobs over five bars, faceted fenders, chrome headlamp brows, a silver chevron where the hood meets the grille, finned gold '
    'radiators with tail-lamp bars and a round tow port, a panelled cab back, a chrome grid box behind the step, raked door windows with badges, '
    'stack heat shields with a lattice brace, and lugged tyre shoulders.',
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
