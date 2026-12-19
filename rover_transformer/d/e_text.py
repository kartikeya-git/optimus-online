"""Words for Truck_Viewer.html (kept apart from the geometry)."""

BLURB = ('The robot is the real Rover Mk II: all 21 printed parts at x1.6, unscaled, unrecoloured, in its own stance. '
         'The truck was designed first, then folded back into the robot the way the two videos do it: the robot lies down '
         'head first, the chest radiator becomes the grille, the shoulder pods become the front fender housings with their own wheels, '
         'the legs become the tandem chassis, and a sculpted cab rides down the back.')

WHERE = [
    ['Chest (01 Cab, front)', 'Flips 90° at the torso top edge and slides forward: the grille and bumper.'],
    ['Torso (01 Cab, back)', 'The hood. Its red back plate is the hood top.'],
    ['Helmet', 'Sinks 50 mm into a pocket in the torso: hidden under the hood.'],
    ['Shoulder pods', 'Stay where they are: the front fender housings, with the Rover\'s own wheel arches around the wheels.'],
    ['Shoulder wheels', 'Draw out 22 mm, swivel 14° level, drop 36 mm: the front wheels.'],
    ['Arms', 'Trail back along the frame: the red gauntlets are the side tanks and their barrels are side pipes. Fists retract.'],
    ['Pelvis, thighs', 'The frame under the cab. Legs close from 15.9° to 7.9° so the tandem axles come level.'],
    ['Greaves', 'The chassis rails.'],
    ['Shin wheels', 'Draw out 12 mm and drop 35 / 43 mm: the rear tandem.'],
    ['Boots', 'Pull out 24 mm, turn 90° about the shin: rear steps and mud flaps.'],
]

ADDED = [
    '<strong>Cab</strong> (new, sculpted in the Rover\'s language: tiered doors, raked glass, visor with amber lamps, louvres, tail lamps, mirrors). Backpack in robot mode; slides 90 mm down the back to the pelvis for the truck.',
    '<strong>Two exhaust stacks</strong> (new, chrome with clamp rings). They lie on the cab front in robot mode and unplug into sockets behind the cab for the truck.',
    'Nothing else is added. No flat plates, no rebuilt Rover parts.',
]

JOINTS = [
    ['Knuckle (clevis + pin)', 'Chest flip at the torso top edge; stack sockets. Interleaved knuckles on a printed pin: 0.35 mm radial gap, 0.5 mm end float, 45° chamfered pin ends so no supports, 0.2 mm detent bump at each end of the swing. Print with the pin axis flat on the bed.'],
    ['Universal / cross and bearing', 'Hip: the Rover hip only pitches. The truck also closes the leg 8° sideways, so the hip becomes a cross-yoke (two orthogonal pins in one cross block, 0.35 mm gap, cone-ended pins printed upright). Ankle: the Rover pitch pin plus a yaw collar so the boot turns 90° about the shin.'],
    ['Rzeppa / constant velocity (ball in cage)', 'Neck: the helmet slides down into the torso and keeps its yaw. Captive ball Ø14 in a 3-finger cage, 0.4 mm gap, printed with the ball equator horizontal so the cage needs no supports. Optional for the hips if you want a free ±20° instead of the cross-yoke.'],
    ['Tripod (plunging)', 'Shoulder wheel mount: it has to slide out 22 mm and swivel 14°, which is a plunging joint. A three-lobed block runs in a three-lobed slot (stops at 22 mm), with a captive disc ring for the swivel.'],
    ['Prismatic slider (T-slot / dovetail)', 'Cab on two rails down the back (90 mm), fists, head, shin wheels, boots. 60° dovetail, 0.3 mm per side, rails printed flat, end stops with a snap bump.'],
    ['Pin and axle', 'All six wheels. Printed captive axle: 0.35 mm gap, mushroom heads on both ends.'],
    ['C-clip / snap', 'Stacks: bayonet or C-clip plug, so they come off for the robot.'],
    ['Not needed', 'Butterfly/drop-down, ab-crunch torso, screw and linkage joints: the real Rover already has the waist, shoulder, elbow and knee pivots, and the truck does not use them.'],
]

NOTES = [
    'Robot mode is the Rover by construction: the real printed parts, nothing scaled. The only visible addition is the backpack.',
    'The cab, stacks and every joint recipe above are design, not yet printed or tested.',
    'Hip cross-yoke, wheel slides, cab rails and chest knuckle change the inside of the Rover parts, not their outside.',
]

def checks(f):
    out = []
    bad = {k: v for k, l, w in f['sweep'] for k, v in w.items()}
    out.append('Swept collision check (6 samples per stroke, tolerance 2 mm³): ' + ('clear' if not bad else 'contacts: ' + ', '.join(f'{a}/{b} {v:.0f} mm³' for (a, b), v in bad.items())))
    out.append('Robot mode contacts: ' + (', '.join(f'{a}/{b} {v:.0f} mm³' for (a, b), v in f['ro'].items()) or 'none') + ' (the Rover\'s own assembly).')
    out.append('Truck mode contacts: ' + (', '.join(f'{a}/{b} {v:.0f} mm³' for (a, b), v in f['to'].items()) or 'none') + '.')
    r, t = f['robot'], f['truck']
    out.append(f'Robot W × D × H: {r[0]:.0f} × {r[1]:.0f} × {r[2]:.0f} mm.  Truck W × L × H: {t[0]:.0f} × {t[1]:.0f} × {t[2]:.0f} mm.')
    return out
