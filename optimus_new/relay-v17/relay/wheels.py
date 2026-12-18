"""Six treaded wheels with recessed rims and stepped hubs."""
from .kit import *

def make(d):
    from math import sin,cos,pi
    for g,y,x in [('front',75,52),('drive',235,46),('tail',292,46)]:
        p=d.family(g,True)
        def ring(n,c,a,b,r,R):
            sh=C('x',x+a,x+b,y,24.6,R)
            if r:sh=sh.cut(C('x',x+a-1,x+b+1,y,24.6,r))
            p(g+n,c,sh)
        # Sculpted heavy tire casing + stepped sidewall armor shoulder
        ring('_tire','K',0,17.2,14.5,23.42)
        ring('_sidewall','K',0.6,18.1,15.4,22.6)
        ring('_sidewall_rib','D',17.6,18.4,19.4,21.2)
        # Multi-step deep-dish alloy rim + recessed dark ventilated brake rotor ring
        ring('_rim','G',0,18.6,3.3,15.8)
        ring('_rotor','K',16.8,18.3,6.4,13.6)
        ring('_lip','S',17.7,19.3,13.5,15.2)
        ring('_lip_inner','G',18.2,19.0,12.6,13.8)
        ring('_dish','S',18.0,18.9,3.3,12.7)
        ring('_flange','G',18.6,19.4,5.8,8.6)
        # Gleaming deep-dish chrome locking center hub cap with M4x22 socket-cap bore (matches reference — NO yellow rims!)
        ring('_hub','S',18.6,20.2,2.15,6.0)
        ring('_boss','K',19.7,20.7,2.15,3.8)
        # 5 radial spoke ribs + 10 raised machined hex lug nuts
        for i in range(5):
            ang=2*pi*i/5
            ca,sa=cos(ang),sin(ang)
            nx,ny=-sa*1.3, ca*1.3
            pts=[(y+7.6*ca+nx,24.6+7.6*sa+ny),(y+13.0*ca+nx*0.7,24.6+13.0*sa+ny*0.7),
                 (y+13.0*ca-nx*0.7,24.6+13.0*sa-ny*0.7),(y+7.6*ca-nx,24.6+7.6*sa-ny)]
            p(g+'_spoke'+str(i),'K',chisel('x',18.3+x,19.2+x,pts,0.80,0.95))
        for i in range(10):
            t=2*pi*i/10
            p(g+'_lug'+str(i),'K',hex_nut('x',x+18.7,x+19.7,y+10.2*cos(t),24.6+10.2*sin(t),1.15))
        # Split chevrons with a central groove and a ramp onto the sidewall.
        # Keep the old tread radius and the two flat contact pads at zero roll.
        for side in range(2):
            def half(z,a,b,h):
                def at(d):return x+(d if side else 17.2-d)
                return (z,[(at(a),y-h),(at(b),y-h+.88),(at(b),y+h+.88),(at(a),y+h)])
            lug=loft('z',[half(47.5,.28,8.32,1.96),half(48.53,.39,8.18,1.85),half(49.2,1.25,8,1.57)])
            for i in range(32):
                p(g+'_lug_tread'+str(side)+'_'+str(i),'D',move(lug,rx(11.25*i,y,24.6)))
