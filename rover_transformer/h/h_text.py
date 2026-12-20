"""Words for model H's Truck_to_Rover.html (kept apart from the geometry)."""
import model_h

BLURB = ('Model H: Rover Mk II rebuilt from scratch. Step 1 is the truck alone, modelled from the Rover Mk II truck sheet '
         '(240 mm long, so the robot comes out about 235 mm tall like the robot sheet). Next, pieces are broken off it one '
         'joint at a time until it is the robot.')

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

JOINTS = [['None yet', 'Step 1 is the truck. Joints are added one at a time in the next steps.']]

NOTES = ['Every part is rigid in step 1.']

def checks(f):
    t, tb = f['truck'], f['truck_body']
    return [f'Truck L × W × H: {t[1]:.0f} × {t[0]:.0f} × {tb[2]:.0f} mm ({t[2]:.0f} to the stack tops).']
