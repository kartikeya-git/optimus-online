"""Prepare native Sculta scenes from complete, individually tessellated solids."""
from .data import assembly,OUT
from .layout import frames,STAGES,standing,I,rig,rx
import json, struct, numpy as np

def split(D,mode):
    tr=frames(0 if mode=='robot' else len(STAGES))
    base=rx(-90)@(standing if mode=='robot' else I)
    groups=[]
    for name,p in sorted(D.items(),key=lambda kv:-len(kv[1].f)):
        xyz=rig.apply(base@tr[p.group],p.v)/1000
        lo,hi=xyz.min(0),xyz.max(0)
        for g in groups:
            if g['count']+len(p.f)>185000:continue
            if np.any(np.all((g['max'][:g['size']]>lo-.00001)&(g['min'][:g['size']]<hi+.00001),1)):continue
            break
        else:
            g=dict(size=0,count=0,min=np.empty((len(D),3)),max=np.empty((len(D),3)),items=[])
            groups.append(g)
        g['min'][g['size']]=lo;g['max'][g['size']]=hi
        g['count']+=len(p.f);g['size']+=1
        g['items'].append((float(np.linalg.norm(hi-lo)),name,xyz,p.f,p.color))
    return groups

def write(dest,items,materials):
    blob=bytearray()
    doc=dict(asset={'version':'2.0','generator':'Relay 17 / Sculta'},scene=0,scenes=[dict(nodes=[0])],nodes=[dict(mesh=0)],meshes=[dict(primitives=[])],materials=materials,accessors=[],bufferViews=[])
    codes=[m['name'] for m in materials]
    def acc(raw,kind,typ):
        idx=len(doc['bufferViews'])
        doc['bufferViews'].append(dict(buffer=0,byteOffset=len(blob),byteLength=raw.nbytes))
        doc['accessors'].append(dict(bufferView=idx,componentType=typ,count=len(raw),type=kind,min=np.atleast_1d(raw.min(0)).tolist(),max=np.atleast_1d(raw.max(0)).tolist()))
        blob.extend(raw.tobytes())
        return idx
    for _,name,v,f,color in sorted(items,key=lambda e:e[0]):
        doc['meshes'][0]['primitives'].append(dict(extras=dict(name=name),material=codes.index(color),attributes={'POSITION':acc(v.astype('<f4'),'VEC3',5126)},indices=acc(f.ravel().astype('<u4'),'SCALAR',5125)))
    doc['buffers']=[dict(byteLength=len(blob))]
    raw=json.dumps(doc,separators=(',',':')).encode()
    raw+=b' '*(-len(raw)%4)
    dest.write_bytes(struct.pack('<4sIII4s',b'glTF',2,28+len(raw)+len(blob),len(raw),b'JSON')+raw+struct.pack('<I4s',len(blob),b'BIN\0')+blob)

def run():
    D=assembly()
    for mode in ('robot','truck'):
        path=OUT/'sculta'/mode
        path.mkdir(exist_ok=True,parents=True)
        with (OUT/'preview'/(mode+'.glb')).open('rb') as fp:
            size=struct.unpack('<4sIII4s',fp.read(20))[3]
            gltf=json.loads(fp.read(size))
        parts=split(D,mode)
        total=sum(p['count'] for p in parts)
        assert total==sum(gltf['accessors'][pr['indices']]['count']//3 for m in gltf['meshes'] for pr in m['primitives'])
        code=[]
        for i,g in enumerate(parts):
            name='batch%02d'%i
            write(path/(name+'.glb'),g['items'],gltf['materials'])
            code.append(f'{name} = load("{name}.glb", yup=true)')
        (path/'main.sculta').write_text('\n'.join(code)+'\n')
        print(mode,len(D),len(parts),total)
if __name__=='__main__':run()
