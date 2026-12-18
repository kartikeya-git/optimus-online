"""Relay Prime v3 Masterpiece Torso:
- Armored mechanical shoulder-socket housings & torso flank hydraulics (closes hollow armpit void!)
- Engraved multi-layer V-tapered Pearl White abdomen + twin 2-stage chrome/gunmetal hydraulic pistons
- Stiffened Ø11.0/Ø7.3 mm M3-core telescoping cab mast & M4-bolted waist turntable
- Heavy bolted chrome semi exhaust stacks with multi-band heat-shield straps & louvered vents."""
from .kit import *

def make(d):
    q=d.family('torso')
    p=d.family('torso',True,True)

    # Heavy structural chassis spine & machined waist turntable
    q('vertebra','K',bevel('y',110,152,-26,26,42,65,4))
    q('waist_ring','S',mech_drum('y',148,156,0,44,17.5,grooves=1,g_depth=0.9,g_width=1.6))
    q('turntable','G',C('y',152,156.5,0,44,14.5))
    q('cab_lower','B',bevel('y',107,152,-40,40,45,71,3,1))
    q('cab_band','A',bevel('y',107,151,-41,41,61,75,2,1))
    q('engine_bulkhead','G',panel('y',109,114,-34,34,42,70,6))

    # Deeply tapered dark-gunmetal exposed mechanical waist core (narrow heroic V-waist matching concept art!)
    p('torso_flank','K',loft('y',[
        (136.8,[(19.5,26.2),(30.5,28.0),(31.5,42.5),(19.5,44.0)]),
        (144.0,[(19.0,26.8),(28.5,28.8),(29.5,42.0),(19.0,43.5)]),
        (150.5,[(18.5,27.5),(26.8,29.5),(27.8,41.5),(18.5,43.0)])]))
    p('flank_armor','G',loft('y',[
        (137.8,[(28.0,29.0),(30.8,30.0),(31.2,41.0),(28.0,42.0)]),
        (149.5,[(25.5,30.2),(27.8,31.2),(28.2,40.2),(25.5,41.2)])]))
    for i in range(2):
        p('flank_rib'+str(i),'L' if i==0 else 'S',chisel('z',25.8,28.0,[(21.0,138.2+5.8*i),(28.5,138.2+5.8*i),(27.5,141.6+5.8*i),(21.0,141.6+5.8*i)],0.76,0.95))

    # Swept angled collar cowls framing the helmet (replaces tall boxy grey towers!)
    p('collar','K',loft('y',[
        (60.0,[(21.2,26.0),(33.0,30.5),(33.5,58.5),(21.2,59.5)]),
        (88.5,[(21.2,25.0),(32.5,29.5),(32.5,59.5),(21.2,60.5)])]).cut(C('x',18,41,72,22,2.65)))
    p('collar_trim','A',chisel('y',58.5,67.5,[(22.0,27.0),(32.2,31.0),(32.0,42.5),(22.0,40.5)],0.82,0.95))
    p('collar_vent','K',panel('y',57.2,61.0,23.5,30.5,30.5,38.5,1))
    for i in range(3):p('collar_bar'+str(i),'S',B(24.4,29.8,56.8,58.2,31.5+2.2*i,32.5+2.2*i))
    p('helmet_runner','K',panel('x',20.8,24,62,108,29,67,3))
    p('gill','B',profile('x',33,37,[(65,48),(96,48),(104,58),(104,67),(65,67)]))
    p('door_hinge','G',panel('x',40,41.2,108,128,51,60,1))
    p('door_lower','A',panel('x',41,41.8,109,125,53,58,.7))
    q('neck_seal','G',bevel('y',61,72,-20,20,23,28,2).cut(B(-3.1,3.1,60,74,18,27),C('x',-42,42,72,22,2.49)))

    # Athletic curved V-tapered dark-gunmetal inner abs + oblique Pearl-White armor ribs!
    q('waist_coupler','K',bevel('y',137,154,-19.5,19.5,23,48,5,2))
    q('abdominal_hi','K',curved_loft('x',[
        (-13.5,[(136.2,20.8),(143.8,21.2),(143.8,26.5),(136.2,26.5)]),
        (-10.0,[(136.0,19.1),(143.9,19.5),(143.9,26.2),(136.0,26.2)]),
        ( -6.8,[(135.8,17.8),(144.0,18.2),(144.0,26.0),(135.8,26.0)]),
        ( -3.4,[(135.6,17.0),(144.1,17.4),(144.1,26.0),(135.6,26.0)]),
        (  0.0,[(135.5,16.6),(144.2,17.0),(144.2,26.0),(135.5,26.0)]),
        (  3.4,[(135.6,17.0),(144.1,17.4),(144.1,26.0),(135.6,26.0)]),
        (  6.8,[(135.8,17.8),(144.0,18.2),(144.0,26.0),(135.8,26.0)]),
        ( 10.0,[(136.0,19.1),(143.9,19.5),(143.9,26.2),(136.0,26.2)]),
        ( 13.5,[(136.2,20.8),(143.8,21.2),(143.8,26.5),(136.2,26.5)])]))
    q('abdominal_lo','W',curved_loft('x',[
        (-10.8,[(144.6,21.2),(152.0,21.8),(152.0,26.5),(144.6,26.5)]),
        ( -8.0,[(144.5,19.5),(152.1,20.0),(152.1,26.2),(144.5,26.2)]),
        ( -5.5,[(144.4,18.2),(152.2,18.6),(152.2,26.0),(144.4,26.0)]),
        ( -2.8,[(144.3,17.4),(152.4,17.8),(152.4,26.0),(144.3,26.0)]),
        (  0.0,[(144.2,17.0),(152.5,17.4),(152.5,26.0),(144.2,26.0)]),
        (  2.8,[(144.3,17.4),(152.4,17.8),(152.4,26.0),(144.3,26.0)]),
        (  5.5,[(144.4,18.2),(152.2,18.6),(152.2,26.0),(144.4,26.0)]),
        (  8.0,[(144.5,19.5),(152.1,20.0),(152.1,26.2),(144.5,26.2)]),
        ( 10.8,[(144.6,21.2),(152.0,21.8),(152.0,26.5),(144.6,26.5)])]))
    # Rover Mk II multi-tier oblique white/silver rib struts + exposed amber waist damper!
    p('oblique_rib','W',rover_slab('z',21.8,-5.2,[(7.2,135.8),(15.2,136.2),(12.4,144.2),(6.2,143.4)],k=0.75))
    p('oblique_strut','S',rover_slab('z',20.5,-3.6,[(11.5,137.0),(16.8,137.4),(14.8,142.8),(10.2,142.2)],k=0.55))
    p('oblique_damper','L',rover_slab('z',19.8,-2.8,[(8.5,144.8),(12.6,144.8),(11.4,150.2),(7.8,149.8)],k=0.40))
    q('belt_vent','K',hex_plate('z',16.2,19.8,-7.5,7.5,142.8,145.6,1.2,0.8,0.78,0.95))
    q('ab_amber','L',chevron_plate('z',16.1,18.2,-5.4,5.4,137.8,141.6,1.2,0.72,0.95))
    p('abs_link','S',C('y',136.0,152,16.8,26.8,2.8))
    p('abs_collar','G',mech_drum('y',139.2,148,16.8,26.8,3.8,grooves=2,g_depth=0.45,g_width=0.85))
    p('abs_end_hi','K',C('y',136.2,138.8,16.8,26.8,3.6))
    p('abs_end_lo','K',C('y',148.5,151.5,16.8,26.8,3.6))

    # Sleek curved Cobalt-Blue & Chrome lower exhaust manifold bolster curving cleanly under cab-mounted chrome stacks!
    p('stack_root','B',bevel('x',36,48,134,150,57,71,3))
    p('stack_block','B',curved_loft('x',[
        (42.5,rounded_poly(octa(132.5,151.5,55.0,73.5,3.2), 2.4, 4)),
        (47.5,rounded_poly(octa(133.0,151.0,55.5,73.2,3.1), 2.4, 4)),
        (52.5,rounded_poly(octa(133.5,150.5,56.0,72.8,3.0), 2.2, 4))]))
    p('stack_frame','S',C('z',62.0,73.8,48.5,142.0,4.6))
    p('stack_beacon','S',mech_drum('x',44.0,53.6,142.0,63.5,4.2,grooves=1,g_depth=0.45,g_width=0.9))

    # M4x45 reinforced waist journal
    q('waist_journal','G',C('y',144,185,0,44,6).fuse(C('y',181.4,185,0,44,9)).cut(C('y',143,186,0,44,2.15)))

    # Stiffened Ø11.0/Ø7.3 mm telescoping cab mast with internal M3 steel rod bore
    q('mast_base','K',bevel('z',42,74,-9.0,9.0,107.0,125.0,3))
    socket=C('z',5,80,0,116,6.05).fuse(C('z',5,68,0,116,7.35))
    for n,(g,c,sh) in list(d.shapes.items()):
        if g!='torso':continue
        l,h=bounds(sh)
        if l[0]<7.8 and h[0]>-7.8 and h[1]>107.5 and l[1]<124.5:
            d.shapes[n]=(g,c,sh.cut(socket))
    d.add('sleeve','outer_lift','S',C('z',42,91,0,116,5.50).cut(C('z',40,95,0,116,4.05),C('z',40,87,0,116,4.75)))
    m=d.family('mast')
    m('inner_lift','G',C('z',47.4,100,0,116,3.65).cut(C('z',45,98,0,116,1.60)))
    m('tilt_boss','G',C('x',-3.4,3.4,116,100,3.85))
    m('tilt_pin','S',C('x',-6.7,6.7,116,100,1.58))
    d.add('sleeve','outer_stop','K',C('z',42,44.6,0,116,6.75).cut(C('z',41,46,0,116,4.75)))
    m('inner_stop','S',C('z',42,44.6,0,116,4.45).fuse(C('z',44,47.1,0,116,3.55),C('z',46,54.6,0,116,1.50)))

    q('neck_guide','G',C('y',52,109,0,46,3.4))
    for n,(g,c,sh) in list(d.shapes.items()):
        if g=='torso' and n!='waist_journal' and bounds(sh)[1,1]>143:
            d.shapes[n]=(g,c,sh.cut(C('y',143.6,159,0,44,6.23)))
        if n in ('tilt_boss','inner_lift'):
            d.shapes[n]=(g,c,sh.cut(C('x',-8,8,116,100,1.8)))

    # Shrouded lateral arm bridge + broad dark-gunmetal ribcage lat gusset
    p('arm_bridge','K',bevel('x',7,41.2,121,135,42,56,3,1))
    p('arm_bridge_collar','G',C('x',37.5,41.4,128,48.3,6.7))
    way=slot('x',7.08,43,127,48.3,2,0,5.56)
    for n,(g,c,obj) in list(d.shapes.items()):
        if g!='torso':continue
        l,h=bounds(obj)
        if h[1]>121 and l[1]<135 and l[2]<54 and h[2]>42:
            d.shapes[n]=(g,c,obj.cut(way,mirror(way)))
    p('arm_crank_pin','S',C('x',30,42,100.5,27.5,2.26))
    p('arm_crank_boss','G',C('x',31,38.62,100.5,27.5,4.9))

    # Rover Mk II swept angled collar marker pylons flanking the helmet (with glowing amber collar beacons & silver bevels!)
    p('intake_tower','K',loft('y',[
        (43.5,[(20.8,25.5),(33.5,31.0),(33.7,63.5),(20.8,64.5)]),
        (65.0,[(20.8,25.0),(33.0,30.0),(33.7,64.5),(20.8,65.5)])]))
    p('tower_cap','A',rover_slab('y',47.2,-4.6,[(21.4,27.2),(33.2,32.5),(33.0,61.0),(21.4,60.0)],k=0.80))
    p('tower_edge_s','S',rover_slab('z',26.5,-3.6,[(21.2,44.2),(24.6,44.2),(25.2,61.5),(21.6,61.5)],k=0.45))
    p('tower_inlet','D',panel('z',23.8,27.0,24.8,32.5,45.5,59.5,1))
    p('tower_amber','L',rover_slab('z',25.4,-2.8,[(25.6,54.8),(31.8,54.8),(31.4,58.6),(25.6,58.6)],k=0.40))
    for i in range(2):p('tower_blade'+str(i),'S',rover_slab('z',25.4,-2.6,[(25.4,46.4+4.0*i),(31.8,46.4+4.0*i),(31.2,48.6+4.0*i),(25.8,48.6+4.0*i)],k=0.35))
    p('tower_web','G',profile('x',30,34,[(44,27),(50,27),(61,42),(61,50),(51,45)]))
