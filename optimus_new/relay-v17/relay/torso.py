"""Chassis, abdomen, turntable, cab mast and exhaust stacks."""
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

    # Dark oblique facets taper the sill at the rear of the waist.
    for name in ['cab_band','cab_lower']:
        g,col,body=d.shapes[name]
        notch=profile('z',42,78,[(41.8,130),(42,156),(20,156),(28,149),(35,143)])
        d.shapes[name]=(g,col,body.cut(notch,mirror(notch)))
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
    p('oblique_rib','W',chisel('z',16.8,21.5,[(7.2,136.2),(14.2,136.5),(11.8,143.5),(6.2,142.8)],0.78,0.95))
    q('belt_vent','K',hex_plate('z',16.2,19.8,-7.5,7.5,142.8,145.6,1.2,0.8,0.78,0.95))
    q('ab_amber','L',chevron_plate('z',16.1,18.2,-5.4,5.4,137.8,141.6,1.2,0.72,0.95))
    p('abs_link','S',C('y',136.0,152,16.8,26.8,2.8))
    p('abs_collar','G',mech_drum('y',139.2,148,16.8,26.8,3.8,grooves=2,g_depth=0.45,g_width=0.85))
    p('abs_end_hi','K',C('y',136.2,138.8,16.8,26.8,3.6))
    p('abs_end_lo','K',C('y',148.5,151.5,16.8,26.8,3.6))

    # Sleek curved Cobalt-Blue & Chrome lower exhaust manifold bolster curving cleanly under cab-mounted chrome stacks!
    # The exhaust feet retract visually into two oblique ribs. A narrow
    # light edge continues the abdomen toward the hip instead of a square sill.
    p('stack_root','K',loft('y',[
        (133.45,octa(34,46.5,55.5,70.5,3)),(138,octa(30,48.5,53,71,4.3)),
        (145,octa(24.4,42.1,52,70,3.6)),(150,octa(23,34,53,68.5,3))]))
    p('stack_block','G',chisel('z',55.4,72.4,[(33,135.6),(46.8,133.7),(49,138),(40.5,147.8),(32.4,150.4),(28.6,146.3)],.88,.89))
    p('stack_bevel','J',chisel('z',66.3,73.1,[(36,135.5),(46,134.2),(46.8,137.1),(37.2,147.1),(32,148.8)],.94,.88))
    p('stack_throat','D',chisel('z',70,73.6,[(37.3,137),(44.4,136.1),(36.6,145.3),(33.7,146)],.92,.96))
    for i in range(3):
        x=36.8-1.12*i
        y=138.1+2.13*i
        p('stack_gill'+str(i),'G',chisel('z',72,74,[(x,y),(x+5.1-i*.86,y-.55),(x+4.4-i*.86,y+.65),(x-.2,y+1.2)],.97,.96))
    # Visible lower waist pivot shield faces the robot front.
    q('midriff','K',loft('y',[(146,octa(-17,17,18,30,3)),(151,octa(-14.3,14.3,16.9,31,4)),(155.9,octa(-11.3,11.3,19,33,3))]))
    q('midriff_rail','G',mech_drum('x',-12.5,12.5,149.7,19.8,3.76,grooves=3,g_depth=.52,g_width=.78))
    p('abdominal_return','S',chisel('z',15.7,22.2,[(12.3,142),(17.9,138.8),(16.4,146),(10.5,153.8),(9.5,148.7)],.87,.91))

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
    p('arm_bridge','K',bevel('x',7.7,41.2,113,129,54.5,66.5,3,1))
    p('arm_bridge_collar','G',C('x',37.5,41.4,121,60.5,6.15))
    way=slot('x',7.08,43,120,60.5,2,0,4.64)
    for n,(g,c,obj) in list(d.shapes.items()):
        if g!='torso':continue
        l,h=bounds(obj)
        if h[1]>114 and l[1]<127 and l[2]<66 and h[2]>55:
            d.shapes[n]=(g,c,obj.cut(way,mirror(way)))

    p('arm_crank_boss','G',C('x',31,38.62,100.5,27.5,4.9))

    # The crank journal slides within a socket so the inner guard meets
    # the shoulder in the wider stance. The projecting stub belongs to the guard.
    p('crank_socket','K',C('x',22,34,100.5,27.5,4.2))
    # Open V about the neck instead of the square vent stacks.
    p('collar_fin','K',loft('x',[
        (20.85,[(57,34),(60,29),(71,29),(71,61),(59,62)]),
        (28,[(50,36),(61,30),(71,33),(70,62),(48,62)]),
        (34,[(42,44),(57,33),(70,40),(68,61),(48,62)])]))
    p('collar_front','G',chisel('z',29,40,[(21.5,59.4),(33.8,43.3),(34,57.1),(27,63),(21.5,65)],.86,.97))
    p('collar_rim','S',chisel('z',28.4,34,[(22.5,59.5),(33,45.6),(32.7,49.4),(23.8,62.6)],.91,.96))
    p('rising_plate','G',chisel('z',16.6,31.2,[(19.8,137.5),(31.6,135.6),(30.1,142),(20,153.7),(16.1,150)],.82,.94))
    p('abdomen_strake','W',chisel('z',15.9,27.4,[(24.4,136),(29.6,136),(27.6,141.8),(20,150.8),(19,146)],.9,.97))
    p('abdomen_cheek','K',chisel('z',17.2,36,[(24.2,149),(33,135.9),(39.4,135.9),(37.8,139.9),(31.4,150.2)],.87,.92))
    p('abdomen_glint','H',chisel('z',16.5,21,[(28,148.4),(34.5,138.4),(36,139),(31,147.9)],.89,.97))
    p('hip_spline','G',loft('y',[(135.3,octa(29.5,38.9,27.7,47.6,3)),(141,octa(21,38,22.5,49,3.4)),(150.8,octa(22,33,29,49.4,3.4))]))
    p('shoulder_drum','G',mech_drum('x',34,41.61,121,60.5,6.38,grooves=2,g_depth=.62,g_width=1.25).cut(way))
