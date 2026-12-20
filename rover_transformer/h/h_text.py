"""Words for model H's Truck_to_Rover.html (kept apart from the geometry)."""
import model_h

BLURB = ('Model H: Rover Mk II rebuilt from scratch. Step 1 is the truck alone, modelled from the Rover Mk II truck sheet '
         '(240 mm long, so the robot comes out about 235 mm tall like the robot sheet). Next, pieces are broken off it one '
         'joint at a time until it is the robot. Step 2 is the legs: the green rear body splits into two legs that swing down on hip pins, '
         'slide 30 mm down grey thighs hidden inside them and spread apart, then open up: the feet slide out of the shins, the toes slide forward and the knee caps flip up. '
         'The rest of the truck is still rigid.')

WHERE = [[k.replace('_', ' (each side)'), v] for k, v in model_h.GROUPS.items()]

ADDED = ['<strong>Truck sheet</strong>: orange cab and nose, tall chrome grille between black headlight housings with two slanted amber strips each, silver bumper with fog lamps and shackles, black windshield, roof light bar and black fairing, mirrors, twin chrome stacks with bent tops on silver boxes behind the cab, orange step boxes, green armoured rear body with yellow chevrons and corner caps, six equal wheels, rear face with a yellow light bar, red tail lamps and a black bumper.',
         '<strong>Detail pass</strong> (from the sheet\'s close-ups): off-road wheels with big staggered tread blocks running onto the shoulders, '
         'gunmetal eight-spoke rims, silver hubs and lug nuts; thick faceted arch flares; bevelled chrome grille with five heavy bars and a badge; '
         'wedge upper headlights in dark bezels with a running lamp, lower lamps in orange fascias; bolted silver bumper posts, tow frame, skid plate, '
         'fog lamps over vent slats; black power bulge and scoop between raised orange hood shoulders; black A-pillars, cowl and wipers; '
         'four-lamp light bar in separate housings with end markers; roof pods; door vents and B-pillar trims; ringed stacks with collars; '
         'L brackets on the stack boxes; layered rear armour plates with bolts, a vent and a bracket between the wheels; rack boxes; '
         'rear face with a three-bar light, upper vent, lamp blocks in yellow C-brackets, red tail lamps standing out in black bezels, '
         'D-ring shackles and a hitch plate.',
         '<strong>Surfacing pass</strong>: every block has real filleted edges instead of flat chamfers; the hood is a crowned surface that rolls down to the grille, '
         'the fenders have a rolled top edge, the roof cap is crowned and the windshield wraps round; panel lines are grooves cut into the panels and recesses are real pockets; '
         'revolved tyres with separate rounded tread blocks; door inset panels, hinges, grab handles, rubber window surrounds, fairing louvres, perforated heat shields, air tanks. '
         'The viewer shades smoothly (hard edges stay crisp) and has ambient occlusion baked in, so crevices and grooves read dark.',
         '<strong>Refinement pass</strong>: denser tessellation everywhere (finer fillets and round parts); new wheels from the sheet\'s close-up '
         '(tall bulged sidewalls, 24 big lugs running down the sidewalls, ten-spoke deep-dish rims with a bright lip and an eight-nut hub); '
         'crisp mitred arch flares; glowing white-hot cores in every lit lamp; an orange peak visor with amber markers over the windshield; '
         'a wider black hood band and vent slots on the shoulders; belt trim, kick panels, rain gutters and cab-back panels; thicker ribbed stacks; '
         'a big octagon-framed deck hatch with a grab bar; rear side markers, a louvred vent and a rack rail; chamfered rear blocks and clevis D-ring shackles. '
         'Bigger wheels (radius 21 mm) in deeper arches with thick angular arch bands like the sheet: the orange front band drops straight down behind the wheel as its mudguard, green bands over the rear wheels; mud flaps on silver hangers behind the last wheels; every wheel clears its neighbours by at least 0.66 mm.']

JOINTS = [['Hip hinge (each leg)', 'A silver pin (r 2.0) through grey lugs on the chassis and the thigh knuckle (r 4.5), 0.4 mm clearance all round. The leg swings 90° down, so the truck underside becomes the shin front. A bump on the knuckle clicks into dimples in the lug in both truck and robot mode.'],
          ['Thigh slider (each leg)', 'A solid grey thigh (26 × 37 mm) hides in a hollow inside the shin; the shin slides 30 mm down it, 0.3 mm clearance, detents at both ends.'],
          ['Thigh armour slider (each leg)', 'A 4.4 mm grey side block slides 5 mm out of a recess in the thigh on a tongue and lands flush, 0.3 mm clearance, detents.'],
          ['Thigh front slider (each leg)', 'A 4.4 mm grey front block slides 5 mm forward on a tongue and lands flush, 0.3 mm clearance, detents.'],
          ['Stance slide (each leg)', 'The thigh knuckle slides 6 mm outwards along its hip pin, between the chassis lugs, so the legs stand apart, and clicks into the outer lug.'],
          ['Ankle slider (each leg)', 'The foot (rear face plus the bottom of the shin between the wheels) slides 8 mm down on a grey tongue in a pocket in the shin frame, 0.3 mm clearance, detents at both ends.'],
          ['Toe slider (each foot)', 'The rear bumper half with the toe lights and shackle slides 8 mm forward on a tongue in the foot panel, 0.3 mm clearance, detents.'],
          ['Knee cap hinge (each leg)', 'The grey pad on the shin front flips 180° up over the knee on a silver pin (r 1.0, 0.35 mm clearance), showing two amber knee lights; it clicks down and up.'],
          ['Heel slider (each foot)', 'The top of the rear face slides 6 mm back on a green tongue in the panel below it, 0.3 mm clearance, detents at both ends.'],
          ['Leg magnets (truck)', 'Four 6 × 2 mm disc magnets per leg, pressed into pockets on the inner faces, hold the two leg halves together in truck mode (opposite poles out on the two legs).'],
          ['Wheel axles (all six)', 'Each wheel turns on a silver axle (r 2.0) with an outer retaining collar, printed in place with 0.4 mm clearance.']]

NOTES = ['Only the legs move in step 2; the cab, chassis, fenders and stacks are still one rigid truck front.',
         'The legs hang behind the waist for now; they move under it when the torso is reworked with the arms.',
         'Shin armour (knee pad, green shin plate, yellow chevrons) sits on the truck underside, out of sight until the legs swing down.',
         'The D-ring shackles moved under the rear bumper, so the foot sole (the bumper back face) is flat; the toe lights are on the bumper underside.']

def checks(f):
    t, tb = f['truck'], f['truck_body']
    r = f['robot']
    return [f'Truck L × W × H: {t[1]:.0f} × {t[0]:.0f} × {tb[2]:.0f} mm ({t[2]:.0f} to the stack tops).',
            f'After the legs: {r[0]:.0f} mm wide, {r[2]:.0f} mm from the foot soles to the stack tops.',
            f'Collision sweep: {sum(len(w) for _, _, w in f["sweep"])} clashing pairs over {len(f["sweep"])} strokes.']
