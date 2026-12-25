"""Words for model H's Truck_to_Rover.html (kept apart from the geometry)."""
import model_h

BLURB = ('Model H: Rover Mk II rebuilt from scratch. Step 1 is the truck alone, modelled from the Rover Mk II truck sheet '
         '(244 mm long; the robot now stands about 276 mm tall to the tips of the head fins, 283 mm to the stack tips, taller than on the sheet because of its longer thighs). Next, pieces are broken off it one '
         'joint at a time until it is the robot. Step 2 is the legs: the green rear body splits into two legs that swing down on ratchet hips, '
         'slide 59 mm down grey thighs hidden inside them and spread apart, then open up: the feet slide out of the shins, the outer part of each shin turns round with its two wheels so the wheels are at the back of the leg, the toes slide forward and the knee caps flip up. '
         'Step 3 is the skirt and the arms: a separate skirt joins the torso to the legs and carries the load between them. The torso lifts on it, turns 180 degrees and drops its feet into sockets; two plates of the deck swing back and down as the back skirt, and the arms on them carry the torso\'s back; a latch then holds it down; each whole side of the cab pulls out in two stages and becomes an arm, with a shoulder half that was folded into the empty engine bay. On top of each shoulder a dark cap with a louvred air intake slides up; the crown of the fender flips in, so the wheel is bare behind a slim light grey upper arm; and the hood\'s outer strip lifts, turns 106 degrees and locks as a swept shoulder blade with a light grey band and an amber lamp. The panel behind the wheel and the step box are the pointed elbow guard, the cab side with its door unfolds as the forearm, and the outer face of the side tank flips over it as an orange shell with light grey plates. A folded fist slides out of the door. '
         'Step 4 is the chest: the nose folds up in front of the windshield and the upper cab turns 180 degrees with it. Then the hood folds in two and lowers the grille below the windows, where it is the abs; the headlights fold back along the sides of the belly, so the waist is narrow; and the two halves of the windshield tilt forward until they stand upright, so the two windows side by side are the chest, as on the robot sheet: light grey visor band, dark glass with crossed wipers, orange frame, and an amber lamp under each. The louvred rack behind the cab is the back: two orange-framed panels with an amber lamp under each, and a light grey spine plate that carries on as vertebrae down to the waist. The stacks stay attached: each pair slides up and swings in over the rack, and rises beside the head. '
         'Step 5 is the head: the middle of the cab roof opens back like a hatch, and the head swings up out of the cab on its collar. '
         'In robot mode each leg poses on six clicking print-in-place joints (hip, thigh twist, leg out, knee, ankle tilt and roll), and the hips and knees lock so the poses hold; the arms swing and bend and the head turns: use Pose the robot. '
         'GUIDE.md has the full build, transformation and joint guide.')

WHERE = [[k.replace('_', ' (each side)'), v] for k, v in model_h.GROUPS.items()]

ADDED = ['<strong>Truck sheet</strong>: orange cab and nose, chrome grille of four broad plates with light grey flank plates, between black headlight housings with two slanted amber strips each, silver bumper with fog lamps and shackles, split windshield under a light grey visor band, two roof lamps in dark pods, black fairing, mirrors, twin chrome stacks with bent tops on silver boxes behind the cab, orange step boxes, green armoured rear body with yellow chevrons and corner caps, six equal wheels, rear face with a yellow light bar, red tail lamps and a black bumper.',
         '<strong>Detail pass</strong> (from the sheet\'s close-ups): off-road wheels with big staggered tread blocks running onto the shoulders, '
         'gunmetal eight-spoke rims, silver hubs and lug nuts; thick faceted arch flares; bevelled chrome grille; '
         'wedge upper headlights in dark bezels with a running lamp, lower lamps in orange fascias; bolted silver bumper posts, tow frame, skid plate, '
         'fog lamps over vent slats; raised hood middle with twin scoops between orange hood shoulders; marker lamps in the cowl; '
         'roof pods; door vents and B-pillar trims; ringed stacks with collars; '
         'L brackets on the stack boxes; layered rear armour plates with bolts, a vent and a bracket between the wheels; rack boxes; '
         'rear face with a three-bar light, upper vent, lamp blocks in yellow C-brackets, red tail lamps standing out in black bezels, '
         'D-ring shackles and a hitch plate.',
         '<strong>Surfacing pass</strong>: every block has real filleted edges instead of flat chamfers; the hood is a crowned surface that rolls down to the grille, '
         'the fenders have a rolled top edge, the roof cap is crowned and the halves of the windshield turn back a little; panel lines are grooves cut into the panels and recesses are real pockets; '
         'revolved tyres with separate rounded tread blocks; door inset panels, hinges, grab handles, rubber window surrounds, fairing louvres, perforated heat shields, air tanks. '
         'The viewer shades smoothly (hard edges stay crisp) and has ambient occlusion baked in, so crevices and grooves read dark.',
         '<strong>Refinement pass</strong>: denser tessellation everywhere (finer fillets and round parts); new wheels from the sheet\'s close-up '
         '(tall bulged sidewalls, 24 big lugs running down the sidewalls, ten-spoke deep-dish rims with a bright lip and an eight-nut hub); '
         'crisp mitred arch flares; glowing white-hot cores in every lit lamp; a light grey visor over the windshield; '
         'vent slots on the hood shoulders; belt trim, kick panels, rain gutters and cab-back panels; thicker ribbed stacks; '
         'rear side markers, a louvred vent and a rack rail; chamfered rear blocks and clevis D-ring shackles. '
         'Bigger wheels (radius 21 mm) in deeper arches with thick angular arch bands like the sheet: the orange front band drops straight down behind the wheel as its mudguard, green bands over the rear wheels; mud flaps on silver hangers behind the last wheels; every wheel clears its neighbours by at least 0.66 mm.']

JOINTS = [['Skirt: torso lift, turn and seat', "The torso's post (r 3.6, 0.3 mm clearance, captive flange) lifts 29 mm in the skirt, turns 180° and drops 5 mm back. A rib and two feet, 28 mm wide together, then stand in sockets in the skirt, so it can't turn."],
          ['Skirt: front and side skirts', "Front skirts hinge along X and lift with the thighs. Side skirts slide 9.8 mm out on captive pins, flare 12° and drop a 12 mm blade. In the truck the ends of those pins stand over the torso's feet, so the cab can't lift off."],
          ['Back skirt (each side)', "A bracket lies in the truck's deck and swings 270° up, back and down on a pin (r 1.0, 0.3 mm). The arm on its back reaches 11 mm behind the skirt and carries the torso's floor; its lower edge leans on the skirt. The seated torso keeps it from swinging back. The green flap hangs from it on a second pin (r 0.8, 0.3 mm), 26° out, and lifts up to 60° more when the thigh swings back."],
          ['Waist latch', "A grey lever with a yellow tongue on the skirt's back, on a pin (r 1.1, 0.3 mm). Pressed in, its two-fingered hook closes over a bar under the torso's floor. The hook is an arc round its own pin, so pulling on the torso can't open it. Clicks shut and open; opens 28°."],
          ['Shoulder link (each arm)', 'A link hidden behind the front wheel, on a 10 mm shaft in the cab side. The whole side slides 39 mm out in two stages (27.2 mm on the shaft, 12 mm along the shoulder pin), swings 148° up beside the chest and pushes back in 2.5 mm to lock: a wing on the shaft drops into a socket. Once the link has swung, it is out of line with its channel, so the shoulder can\'t slide back in.'],
          ['Chest turntable', 'The upper cab turns 180° on a flanged boss (r 6.5, 0.35 mm clearance) on the lower cab, taking the folded nose with it. Clicks at both ends.'],
          ['Nose hinge', "The rear half of the hood is a swing arm on a hinge in the foot of the windshield (knuckle r 3.0, 0.3 mm). It folds 90° up, turns with the cab, then swings 180° down. A rib on the torso base stands in a groove in it, so the chest can't turn."],
          ['Hood fold', "The front half of the hood folds 180° on a hinge across the hood's middle (r 1.9), behind its twin scoops, while the arm swings down, and lies flat behind the grille."],
          ['Grille hinge', "The grille folds 90° on a pin (r 0.8, 0.3 mm) at the front of the hood, under the cap of its black shell. On the robot the grille's foot stands in a socket in the front of the skirt, with a tab each side that holds it down."],
          ['Headlight hinge (each side)', 'Each headlight unit folds 70° back on an upright hinge beside the grille and lies along the side of the belly; clicks at both ends.'],
          ['Windshield halves (each side)', 'Each half of the windshield is one thick block: light grey visor band, window with crossed wipers, light grey lower frame, orange frame and side, and a dark foot with an amber lamp that is the truck\'s cowl. It tilts 38° forward on three lugs (pin r 1.05, 0.3 mm) at the foot of the glass, so the raked window stands upright on the robot. A nib on the middle lug stops it there, the cab stops it in the truck; clicks at both ends.'],
          ['Roof hatch', 'The middle strip of the cab roof and fairing opens 180° back on two pins (r 1.5, 0.3 mm) at the fairing\'s rear edge and lies flat behind the head, over the rack; its front end is the green collar above the spine plate. Click bumps hold it shut and open.'],
          ['Head lift', 'The head lies face down in a well in the cab. It hangs on a collar with two arms on pins (r 1.6, 0.3 mm) in the fairing and swings 90° up. A tab on each side of the collar stops it level; clicks at both ends.'],
          ['Head turn', 'The head turns on a post (r 2.6) with a coned flange (r 4.4) held inside it, 0.3 mm clearance; clicks every 30°, 60° to each side.'],
          ['Arm swing and elbow (each arm)', 'The arm swings 0 to 90° forward on the wheel\'s axle line (clicks every 15°); the elbow bends 0 to 60° (clicks every 30°). The panel behind the front wheel and the step box move with the forearm as its pointed elbow guard.'],
          ['Shoulder blade (each arm)', 'The hood\'s outer strip is a plate on a hidden post. It lifts 4.2 mm on the post, turns 106° outwards and presses back in. A key under it drops into one of two slots, so it can\'t turn in truck or robot mode.'],
          ['Shoulder top (each arm)', 'A dark cap with a closed louvred air intake, stored in the empty engine bay. It slides 16.4 mm up on a T rail in the shoulder (0.24 to 0.3 mm); the rail\'s end stops it, clicks at both ends.'],
          ['Fender crown (each arm)', 'The top of the front fender flips 180° in on a hinge along its inner edge (0.2 to 0.3 mm). The wheel is bare, and the crown\'s hidden light grey side is the front of the upper arm. Clicks at both ends.'],
          ['Bumper end (each arm)', 'The bumper end, with its fog lamp and half of the bumper\'s middle, folds 180° on a pin (0.3 mm) and lies flat behind the shoulder; clicks at both ends. The band with the lower lamp goes with it.'],
          ['Door and elbow drum (each arm)', 'The cab side unfolds 180° on a hinge at the elbow and lies along the forearm. The ribbed air tank behind the cab is part of it: it turns up into the gap between the upper arm and the forearm and hides the elbow.'],
          ['Forearm shell (each arm)', 'The outer face of the green side tank and the silver block beside it flips 180° over the silver boxes on a hinge along the tank\'s top edge (pin r 0.9, 0.25 to 0.3 mm). Its hidden side is an orange shell with three closed light grey plates; under it lie three more. Clicks at both ends.'],
          ['Forearm plate (each arm)', 'An orange armour plate slides 13 mm up the front of the forearm on a rail (0.3 mm) and covers the hollow behind the door; clicks at both ends.'],
          ['Fist (each arm)', 'Stored in the door folded in two. It slides 24 mm out of the end, the outer half with the ring and little finger swings 180° round beside the inner half, and pushing the fist 4 mm back in locks it open.'],
          ['Stacks (each side)', 'Each pair of stacks stays attached: it slides 27 mm up on a rail, then its arm swings 90° in on a pin on the back of the upper cab. Stops and clicks at both ends.'],
          ['Hip ratchet (each leg)', 'Toothed knuckle (r 6, grooves every 15°) on a silver pin (r 2.4, 0.4 mm clearance) in the skirt; a spring pawl finger (5.2 × 1.4 mm) clicks into it. Swings 90° down to robot mode, then ±45° for posing.'],
          ['Thigh twist (each leg)', 'Carrier under the hip plate turns on a captive post (r 3, head r 5.5, 0.35 to 0.4 mm clearance); face detents every 15°, stop peg at ±30°.'],
          ['Leg out (each leg)', 'The thigh rocks sideways on a dome under the carrier, on a pin (r 2.0, 0.35 mm); detents at 0, 15 and 30°, fan slot stops.'],
          ['Thigh slider (each leg)', 'The shin slides 59 mm down the thigh and knee block (the top of the knee block shows as the knee), 0.3 mm clearance, detents at both ends.'],
          ['Thigh armour and front plates', 'Grey side and front plates slide 5 mm out on tongues and land flush, 0.3 mm clearance, detents.'],
          ['Stance slide (each leg)', 'The hip knuckle slides 4.4 mm out along its pin, clear of the other leg; the last 1.6 mm locks the hip.'],
          ['Knee ratchet (each leg)', 'Knee block hangs on a pin (r 2.0, 0.35 mm) through a toothed knuckle on the thigh; a pawl in the block clicks every 15°, 0 to 90°.'],
          ['Knee lock (each leg)', 'A yellow push-push key (2.4 × 2.2 mm bar, 3.6 × 3.4 mm button on the outer side) runs through the knee block along the pin. Its tooth sits in one of four slots in the knee knuckle (0, 30, 60, 90°). Push the inner end to unlock (it pops 7 mm out of the outer side); push it flush to lock. 0.3 mm clearance, detents at both ends.'],
          ['Hip lock (each leg)', 'Dog teeth on the hip knuckle\'s outer end drop into sockets in the skirt\'s outer lug with the last 1.6 mm of the stance slide: locked at −45, 0 and +45°. Slide the leg in to unlock and swing it.'],
          ['Knee cap hinge (each leg)', 'The grey pad flips 180° up on a pin (r 1.0, 0.35 mm), showing its dark ribbed side between two yellow strips; clicks down and up.'],
          ['Wheel pod (each leg)', 'The outer part of the shin with its two wheels sits on one captive pivot (0.3 mm). It pulls 3 mm out, turns 180° and presses back in, where two pegs drop into the shin and stop it turning. Clicks home and pulled out.'],
          ['Ankle gimbal (each foot)', 'The foot slides 11 mm out on a tongue, then tilts on an X pin (r 1.5) in an ankle block and rolls on a Z pin (r 1.5), 0.35 mm clearance, detents at −15, 0 and +15° on both.'],
          ['Toe and heel sliders', 'The toe slides 8 mm forward and the heel 6 mm back on tongues, 0.3 mm clearance, detents.'],
          ['Leg magnets (truck)', 'Eight 6 × 2 mm disc magnets, four per leg on the inner faces, hold the legs together in truck mode (north out on the left leg, south out on the right).'],
          ['Wheel axles (all six)', 'Each wheel turns on a silver axle (r 2.0) with an outer retaining collar, printed in place with 0.4 mm clearance.']]

NOTES = ['The skirt is a part of its own between the torso and the legs, and carries the load between them. Turning the torso on it puts the chest over the legs. To fold back, pull the waist latch open before you lift the torso. The open roof hatch is the top of the backpack.',
         'With the arms hanging, raise them first: Arm swing 15° to spread the legs to 15°, 30° or more to twist them or spread them further.',
         'Hips lock at −45/0/+45 (leg slid out) and knees at 0/30/60/90 (yellow key flush); off those angles only the pawl holds. Posing limits: spread the legs before twisting them (legs together: ±10° both, ±25° one); with the toe down, keep the ankle roll at 0. Return every joint to 0 before folding back to the truck.',
         'Shin armour (knee pad, green shin plate, grey V frame) sits on the truck underside, out of sight until the legs swing down. The truck\'s deck ends up on the backs of the legs.',
         'The D-ring shackles moved under the rear bumper, so the foot sole (the bumper back face) is flat; the toe lights are on the bumper underside.']

def checks(f):
    t, tb = f['truck'], f['truck_body']
    r = f['robot']
    return [f'Truck L × W × H: {t[1]:.0f} × {t[0]:.0f} × {t[2]:.0f} mm, the stacks included.',
            f'Robot so far: {r[0]:.0f} mm wide, {r[2]:.0f} mm from the foot soles to the top.',
            f'Collision sweep: {sum(len(w) for _, _, w in f["sweep"])} clashing pairs over {len(f["sweep"])} strokes.']
