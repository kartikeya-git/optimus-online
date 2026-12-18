"""Relay Prime v14 — Rover Mk II Staggered 3-Row Chevron-Lugged Heavy Off-Road Semi Wheels:
- Exact Ø49.2 mm outer diameter (R=24.6) & X-width identical to v13 for zero-alert clearance
- 3-row staggered alternating chevron tread lugs (22 pitch x 3 rows, Rover Mk II signature!)
- Multi-step deep-dish mirror-chrome & gunmetal alloy rim with 8 recessed cooling pockets & 8 hub bolts."""
from .kit import *

def make(d):
    from math import sin,cos,pi
    for g,y,x in [('front',75,52),('drive',235,46),('tail',292,46)]:
        p=d.family(g,True)
        def ring(n,c,a,b,r,R):
            sh=C('x',x+a,x+b,y,24.6,R)
            if r:sh=sh.cut(C('x',x+a-1,x+b+1,y,24.6,r))
            p(g+n,c,sh)
        # Sculpted heavy tire casing + stepped sidewall armor shoulder (R<=23.6 carcass + lugs to R=24.6!)
        ring('_tire','D',0.2,17.0,14.5,23.2)
        ring('_sidewall','K',0.6,17.8,15.4,22.4)
        ring('_sidewall_rib','D',17.3,18.3,18.8,21.0)
        # Multi-step Rover Mk II deep-dish alloy rim + recessed dark brake rotor & 8 cooling bores
        rim_base=C('x',x,x+18.6,y,24.6,15.8).cut(C('x',x-1,x+19.6,y,24.6,3.3))
        p(g+'_rim','G',rim_base)
        ring('_rotor','K',16.8,18.3,6.4,13.8)
        ring('_lip','S',17.7,19.3,13.6,15.4)
        ring('_lip_inner','G',18.2,19.1,12.2,13.9)
        dish=C('x',x+18.0,x+19.0,y,24.6,12.4).cut(C('x',x+17.5,x+19.5,y,24.6,3.3))
        for k in range(8):
            ang=2*pi*(k+0.5)/8
            dish=dish.cut(C('x',x+17.8,x+19.4,y+10.0*cos(ang),24.6+10.0*sin(ang),1.45))
        p(g+'_dish','S',dish)
        ring('_flange','G',18.6,19.5,5.8,8.8)
        # Gleaming deep-dish chrome locking center hub cap with M4x22 socket-cap bore
        ring('_hub','S',18.6,20.2,2.15,6.1)
        ring('_boss','K',19.7,20.7,2.15,3.8)
        # 8 machined perimeter lug bolts (Rover Mk II pattern!)
        for k in range(8):
            ang=2*pi*k/8
            p(g+'_lug'+str(k),'G',hex_nut('x',x+18.8,x+19.9,y+7.3*cos(ang),24.6+7.3*sin(ang),0.95))
        # Rover Mk II 3-row staggered alternating chevron off-road tread blocks (22 pitches x 3 rows, exact Z=0 ground!)
        pitch=1.95
        w_t=17.2
        row_bends=[0.52, -0.52, 0.52]
        row_phase=[-3.6, 0.0, 3.6]
        row_h=[1.50, 1.65, 1.50]
        for row in range(3):
            lo=x + 0.70 + row*(w_t - 1.4)/3.0
            hi=lo + (w_t - 1.4)/3.0 - 0.52
            bend=row_bends[row]
            r0=24.6 - row_h[row]
            pts=[(lo, y-pitch), (hi, y-pitch+bend), (hi, y+pitch+bend), (lo, y+pitch)]
            lug=rover_slab('z', 24.6+r0, row_h[row], pts, k=0.22)
            ring_lugs=[move(lug, rx(q*360.0/22.0 + row_phase[row], y, 24.6)) for q in range(22)]
            p(g+'_tread_r'+str(row),'D',Compound(children=ring_lugs))
