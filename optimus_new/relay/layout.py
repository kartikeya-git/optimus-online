"""Relay Prime v2 Kinematics: Truck +Y aft, +Z up.
Robot starts standing with legs along +Y and chest toward +Z.
Zero-partsforming 41-stroke reversible transformation (upgraded from 38-stroke relay03):
  + visor    (180 deg) : flips cab roof sunshade + 5 amber markers inside backpack in robot mode
  + tips     ( 90 deg) : folds iconic upswept robot shoulder spikes flush into truck fenders
  + blasters ( 36 mm ) : retracts outer-forearm twin cannons flush under truck fuel tanks
  + Ø51 mm tires       : wheel centres at Z=25.5, Y=75 (front), Y=235 (drive), Y=292 (tail)
  + 36 mm toe tuck     : tucks rear boots cleanly under the blue tandem rear fenders
"""
from .source import rig,np
from math import sin,cos,radians
I=np.eye(4)
def T(x=0,y=0,z=0):
    a=I.copy();a[:3,3]=[x,y,z];return a
def rot(axis,deg,x,y,z):
    c,s=cos(radians(deg)),sin(radians(deg));a=I.copy()
    i,j=(axis+1)%3,(axis+2)%3
    a[i,i]=a[j,j]=c;a[i,j]=-s;a[j,i]=s
    return T(x,y,z)@a@T(-x,-y,-z)
def rx(d,y=0,z=0):return rot(0,d,0,y,z)
def ry(d,x=0,z=0):return rot(1,d,x,0,z)
def rz(d,x=0,y=0):return rot(2,d,x,y,0)
SIDES=[(1,'R'),(-1,'L')]
standing=T(0,44,391)@rz(180)@rx(-90)

# Individual, reversible strokes. Every row in one phase precedes the next sheet.
STAGES=[
 ('align',1,12,'Straighten both legs at the hip pins'),
 ('turn_half',1,90,'Start the hip turn with both thighs together'),
 ('turn',1,90,'Finish the half-turn with both legs facing backward'),
 ('wings',1,180,'Unfold both halves of the roof fairing'),
 ('release',1,53,'Pull out the back and cab top on the twin-rail mast'),
 ('stacks',1,90,'Swing the twin chrome exhaust stacks 90 deg from the backpack'),
 ('open',1,90,'Open the cab pocket'),
 ('visor',1,180,'Flip the roof sunshade and five amber markers forward'),
 ('blasters',1,24,'Retract the twin forearm blasters flush along the tank rail'),
 ('grip',1,23,'Retract the fists into the forearms'),
 ('elbows',1,22,'Straighten both pinned elbows'),
 ('twist',1,90,'Turn the white forearm fuel-tank panels outward'),
 ('reach',1,7.5,'Retract both elbow stems'),
 ('head',1,44,'Lower the helmet through the collar'),
 ('lip',2,45,'Swing the chest arm out, keeping the grille level'),
 ('nose_out',2,45,'Bring the link perpendicular to the chassis'),
 ('lamps',2,180,'Reverse the chest vents to reveal twin quad headlamps'),
 ('nose_fold',2,45,'Turn the grille with the pivot arm'),
 ('nose_up',2,45,'Seat the grille in the upright position'),
 ('batten',2,22,'Run the fender headlamp blocks up their side slots'),
 ('width',2,23,'Spread the bumper corners'),
 ('bonnet',2,2,'Engage the upper shoulders of both slots'),
 ('lights',3,42,'Extend the hollow sculpted hood and both fender blocks together'),
 ('drawstep',3,2,'Release the upper arms'),
 ('level',3,9,'Align the shoulder wheel centres'),
 ('joint',3,90,'Fold the white upper arm links'),
 ('tips',3,90,'Fold both upswept shoulder spikes flush into the fender crown'),
 ('arches',3,90,'Turn the shoulder wheel arches'),
 ('corners',3,8,'Seat the bumper wings against the arches'),
 ('bumper',3,15.2,'Extend both fog lamp sleeves along the cross rail'),
 ('lower',3,30,'Set the front axle height'),
 ('track',3,23,'Seat the shoulders on the front track'),
 ('steps',3,20,'Fold the upper arms into the red cab steps and white side tanks'),
 ('forward',3,90,'Fold the cab forward'),
 ('top',4,180,'Turn the truck top half a turn'),
 ('seat',4,65,'Tuck the cab down onto the chassis'),
 ('toes',5,36,'Retract the toes cleanly under the rear tandem tail'),
 ('deck',5,180,'Turn the knee plates to expose the 5th-wheel trailer coupling'),
 ('unlock',5,16,'Pull both shin lock bolts out to their collars'),
 ('shorten',5,50,'Slide the thighs inside the shins'),
 ('lock',5,16,'Seat the bolts in the second thigh bores')]

def cab(opening,turn,lift):
    return T(0,0,lift)@rx(opening,116,100)@rz(turn,0,116)

def frames(t,roll=0):
    q={n:max(0,min(1,t-i))*v for i,(n,_,v,_) in enumerate(STAGES)}
    def r(n):return dict((a,b)for a,_,b,_ in STAGES)[n]-q[n]
    U=ry(r('turn_half')+r('turn'),0,44)
    B=cab(q['open']-q['forward'],r('top'),12+q['release']-q['seat'])
    # Grille is drawn around the outside of the folded hood.
    bar=rx(r('lip')+r('nose_out')+r('nose_fold')+r('nose_up'),72,22)
    G=bar@rx(-r('lip')-r('nose_out'),22,22)
    D={'swing':U@bar,'waist':I,'torso':U,'grille':U@G,'head':U@T(0,-r('head'),0),
       'bonnet':U@T(0,r('bonnet')+r('lights'),0),'cab':U@B,
       'visor':U@B@rx(-r('visor'),87,111)}
    lift=12+q['release']-q['seat']
    D['sleeve']=U@T(0,0,23*lift/65)
    D['mast']=U@T(0,0,lift)@rz(r('top'),0,116)
    for s,k in SIDES:
        def put(g,m):D[g+k]=m
        put('roof',U@B@ry(-s*r('wings'),s*20,118))
        put('pod',U@G@rz(s*r('lamps'),s*22.8,.3))
        wing=U@G@T(-s*(r('width')+r('corners')),0,0)
        put('corner',wing)
        put('pad',wing@T(0,-q['bumper'],0))
        F=T(s*r('track'),r('lower')*.3+r('level'),r('lower'))@rx(r('arches'),75,24.6)
        put('runner',U@T(0,r('lower')*.3+r('level'),r('lower')))
        put('shoulder',U@F)
        put('tip',U@F@ry(s*r('tips'),s*66.5,66.5))
        put('front',U@F@rx(roll,75,24.6))
        put('block',U@T(0,r('lights'),-r('batten')))
        put('joint',U@rx(q['joint'],100.5,27.5))
        put('step',U@T(s*r('steps'),-r('drawstep'),0))
        S=T(s*r('steps'),-r('drawstep')+r('reach'),0)@ry(s*q['twist'],s*61,33)
        put('slider',U@S)
        put('stack',U@B@rx(-r('stacks'),142,95))
        A=S@T(s*61,155,33)@rx(-r('elbows'))@T(0,24,0)
        put('arm',U@A)
        put('blaster',U@A@T(0,r('blasters'),0))
        put('hand',U@A@T(0,-q['grip'],0))
        hip=rz(-s*r('align'),s*22,188)
        put('thigh',hip)
        leg=hip@T(0,r('shorten'),0)
        put('shin',leg)
        put('lock',leg@T(s*(q['unlock']-q['lock']),0,0))
        ankle=leg@rz(s*r('align'),s*22,318)
        put('foot',ankle)
        put('toe',ankle@T(0,0,r('toes')))
        put('knee',leg@ry(s*r('deck'),s*21,76))
        for g,y in [('drive',235),('tail',292)]:put(g,leg@rx(roll,y,24.6))
    return D
