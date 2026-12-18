"""Render the exported coloured CAD tessellations via the native Sculta CLI."""
import re, argparse, json, os, shutil, struct, subprocess
from pathlib import Path

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'output'/'preview'
CACHE=ROOT/'.cache'/'sculta'
SCULTA=os.getenv('SCULTA_BIN') or str(ROOT.parent.parent/'work/sculta-env/bin/sculta')
if Path(SCULTA).is_file():SCULTA=str(Path(SCULTA).resolve())
else:SCULTA=shutil.which('sculta')
# Studio palette, linear RGB. The unmodified GLBs retain the original paint.
paint=dict(A=[.72,.183,.044],O=[.385,.074,.018],B=[.037,.147,.10],J=[.02,.067,.048],W=[.75,.727,.676],H=[.64,.27,.055],S=[.57,.59,.63],G=[.106,.115,.13],K=[.036,.039,.045],D=[.016,.017,.02])
def study_glb(buf):
    js=struct.unpack_from('<I',buf,12)[0]
    doc=json.loads(buf[20:20+js])
    for m in doc['materials']:
        if m['name'] in paint:
            m['pbrMetallicRoughness']['baseColorFactor']=paint[m['name']]+[1.]
    meta=json.dumps(doc,separators=(',',':')).encode()
    meta+=b' '*(-len(meta)%4)
    tail=buf[20+js:]
    return (struct.pack('<4sIII4s',b'glTF',2,20+len(meta)+len(tail),len(meta),b'JSON')+meta+tail)

def stage(asset, study):
    src=ROOT/'output'/'sculta'/asset
    script=src/'main.sculta'
    if not study:
        return script
    # Change only the material metadata. Keep all original binary mesh buffers.
    dest=CACHE/(asset+'-study')
    dest.mkdir(parents=True,exist_ok=True)
    def publish(name,data):
        temp=dest/(name+'.'+str(os.getpid()))
        temp.write_bytes(data)
        temp.replace(dest/name)
    for name in re.findall(r'load\("([^"]+)"',script.read_text()):
        buf=(src/name).read_bytes()
        publish(name,study_glb(buf))
    publish(script.name,script.read_bytes())
    # Publish the same study palette on a single, reusable GLB.
    target=OUT/(asset+'-study.glb')
    tmp=target.with_suffix('.'+str(os.getpid())+'.tmp')
    tmp.write_bytes(study_glb((OUT/(asset+'.glb')).read_bytes()))
    tmp.replace(target)
    return dest/script.name

# Each shot specifies the model, paint scheme, pixel size, eye, centre, lens.
# Positive lens = perspective vertical FOV. Negative = parallel field in mm.
shots={
'front':('robot',True,1200,1536,(0,-1100,191),(0,0,191),-416),
'concept':('robot',True,1550,1783,(310,-1130,294),(0,0,191),21.25),
'robot':('robot',False,1240,1538,(495,-1065,317),(0,0,189),21.86),
'truck':('truck',False,1880,1205,(615,-570,272),(0,155,79.5),14.83),
'back':('robot',True,1200,1536,(0,1100,191),(0,0,191),-416),
'profile':('robot',True,920,1536,(1100,10,191),(0,10,191),-416),
'top':('robot',True,1360,1100,(0,9,1050),(0,9,190),-210),
'angle':('robot',True,1240,1438,(598,-956,582),(0,0,189),21.7),
'study_truck':('truck',True,1580,1013,(615,-570,272),(0,155,79.5),14.83),
'robot_front':('robot',False,1050,1459,(5,-1100,270),(0,0,192),22.6),
'robot_back':('robot',False,900,1161,(-535,1000,365),(0,0,188),23),
'arm':('robot',False,1016,1270,(450,-588,308),(69,-17,259),18.28),
'helmet':('robot',False,1240,905,(185,-460,380),(0,-15,340),11.9),
'legs':('robot',False,980,1166,(345,-784,240),(0,-7,126),19.8),
'chest':('robot',False,1440,972,(196,-670,387),(0,-10,304),14.3),
'nose':('truck',False,1240,890,(336,-535,244),(0,60,74),16.32),
'truck_side':('truck',False,1520,821,(1050,145,148),(0,165,84),11.7),
'rear':('truck',False,1220,830,(-596,850,360),(0,181,78),17.6),
'gauntlet':('robot',True,1350,1720,(445,-718,319),(78,-10,265),17.85),
'belt':('robot',True,1500,1050,(167,-658,297),(0,-6,232),11.8),
'pack':('robot',True,1560,1200,(-215,740,405),(0,19,296),15.4),
}
def render(names,scale=1):
    if not SCULTA:raise SystemExit('Set SCULTA_BIN to the native Sculta executable')
    CACHE.mkdir(parents=True,exist_ok=True)
    dest=OUT if scale==1 else CACHE/'draft'
    dest.mkdir(parents=True,exist_ok=True)
    files={}
    for name in names:
        asset,study,w,h,eye,at,lens=shots[name]
        if (asset,study) not in files:files[asset,study]=stage(asset,study)
        params=dict(eye=[v/1000 for v in eye],target=[v/1000 for v in at],up=([0,1,0] if name=='top' else [0,0,1]),width=round(w*scale),height=round(h*scale))
        if lens>0:params['fov_y_degrees']=lens
        else:params['ortho_height']=-lens/1000
        cam=CACHE/(name+'.json');cam.write_text(json.dumps(params))
        print(name,flush=True)
        subprocess.run([SCULTA,'render','--scene','--strict','--camera',str(cam),'--out',str(dest/(name+'.png')),files[asset,study].name],check=True,cwd=files[asset,study].parent)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('names',nargs='*');p.add_argument('--scale',type=float,default=1)
    args=p.parse_args()
    render(args.names or list(shots),args.scale)
