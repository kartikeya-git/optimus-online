"""Static colour inspection assets. Classic Optimus Prime Red/Blue/White primary, Orange/Green alternate."""
from .source import CACHE,OUT,np,json,rig
from .data import assembly
from .layout import frames,STAGES,standing,rx,rz,I
import struct

# Primary Palette: Reference Armored Optimus Prime (Deep Metallic Crimson, Royal Cobalt Blue, Satin Titanium-White, Mirror Chrome, Stealth Charcoal, Glowing Amber-Orange LED)
COLORS=dict(
    A=[.52,.016,.018],   # Deep Metallic Crimson Red
    O=[.30,.008,.010],   # Deep Crimson Shadow Trim
    B=[.012,.072,.42],   # Rich Royal Cobalt Blue
    J=[.008,.034,.19],   # Midnight Navy Trim
    W=[.84,.87,.91],     # Satin Titanium-White / Light Pearl-Silver Armor
    S=[.82,.86,.90],     # Mirror Brushed Chrome Silver
    D=[.014,.016,.020],  # Matte Heavy Tire Rubber Black
    G=[.11,.13,.17],     # Dark Anodized Titanium Gunmetal
    K=[.026,.030,.038],  # Stealth Charcoal Inner Frame
    L=[1.,.40,.025],     # Luminous Warm Amber-Orange LED
    R=[.82,.016,.012],   # Glowing Brake Tail Red
    V=[.010,.018,.036],  # Deep Tinted Glossy Cab Glass
    I=[.02,.88,1.])      # Luminous Electric Cyan Optics

# Alternate Palette: Exact Rover Mk II Colorway (Burnt Orange #EC722D / Forest-Teal #26644F / Warm Bone-White #DBD8CF / Cyan #42FCF1 / Amber #EBA448)
ALT=dict(COLORS,
    A=[.84,.168,.026],
    O=[.40,.066,.012],
    B=[.019,.128,.078],
    J=[.006,.040,.028],
    W=[.71,.69,.63],
    L=[.92,.48,.055],
    I=[.055,.97,.89])

def assemble(items,t,upright=False):
    tr=frames(t)
    return {k:standing@m if upright else m for k,m in tr.items()}

def glb(items,t,name,angle=0,upright=False,include=None,palette=COLORS):
    pose=assemble(items,t,upright)
    view=rx(-90)@rz(angle)
    doc={'asset':{'version':'2.0','generator':'RelayPrimeV2'},'scene':0,'scenes':[{'nodes':[]}],
         'nodes':[],'meshes':[],'materials':[],'bufferViews':[],'accessors':[]}
    blob=bytearray()
    def acc(values,kind,component=5126):
        k=len(doc['accessors'])
        doc['bufferViews'].append(dict(buffer=0,byteOffset=len(blob),byteLength=values.nbytes))
        blob.extend(values.tobytes())
        doc['accessors'].append(dict(bufferView=k,componentType=component,count=len(values),type=kind,
              min=np.atleast_1d(values.min(0)).tolist(),max=np.atleast_1d(values.max(0)).tolist()))
        return k
    for key,rgb in palette.items():
        mat=dict(name=key,pbrMetallicRoughness=dict(
            baseColorFactor=list(rgb)+[1.],
            metallicFactor=.75 if key=='S' else (.48 if key=='G' else .08),
            roughnessFactor=.18 if key in ('V','S') else (.82 if key=='D' else .38)))
        if key in ('L','I'):mat.update(emissiveFactor=[min(1.0,1.2*x) for x in rgb])
        doc['materials'].append(mat)
    groups={}
    for l in items.values():
        if include is not None and not include(l):continue
        xyz=rig.apply(view@pose[l.group],l.v)
        groups.setdefault(l.group,{}).setdefault(l.color,[]).append(xyz[l.f])
    for group,sub in groups.items():
        primitives=[]
        for c,ts in sub.items():
            tri=np.vstack(ts)
            fn=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
            fn/=np.maximum(1.e-14,np.linalg.norm(fn,axis=1))[:,None]
            # 32-degree crease-preserving smooth vertex normals (silky curves + razor-sharp mecha bevel edges!)
            pts=tri.reshape(-1,3)
            keys=np.round(pts*1000).astype(np.int64)
            vnorm=np.repeat(fn,3,axis=0).copy()
            _,inv=np.unique(keys,axis=0,return_inverse=True)
            order=np.argsort(inv,kind='mergesort')
            s_inv=inv[order]
            splits=np.flatnonzero(np.diff(s_inv))+1
            groups_idx=np.split(order,splits)
            cos_thresh=0.788 # cos(38 deg): silky high-poly curves + crisp >40 deg mecha bevel edges!
            for idxs in groups_idx:
                if len(idxs)<=1:continue
                ns=vnorm[idxs]
                dots=ns@ns.T
                mask=dots>=cos_thresh
                avg=mask@ns
                avg/=np.maximum(1.e-14,np.linalg.norm(avg,axis=1))[:,None]
                vnorm[idxs]=avg
            data=np.hstack([pts.round(5)/1000,vnorm.round(5)]).astype('<f4')
            verts,ix=np.unique(data,return_inverse=True,axis=0)
            attributes=dict(POSITION=acc(verts[:,:3],'VEC3'),NORMAL=acc(verts[:,3:],'VEC3'))
            primitives.append(dict(attributes=attributes,indices=acc(ix.ravel().astype('<u4'),'SCALAR',5125),material=list(palette).index(c)))
        j=len(doc['meshes'])
        doc['meshes'].append(dict(name=group,primitives=primitives))
        doc['nodes'].append(dict(mesh=j,name=group))
        doc['scenes'][0]['nodes'].append(j)
    doc['buffers']=[dict(byteLength=len(blob))]
    meta=json.dumps(doc,separators=(',',':')).encode()
    meta+=b' '*((-len(meta))%4)
    path=OUT/'preview'/(name+'.glb')
    path.write_bytes(struct.pack('<4sIII4s',b'glTF',2,28+len(meta)+len(blob),len(meta),b'JSON')+meta+
                     struct.pack('<I4s',len(blob),b'BIN\0')+blob)
    print(path.name,len(blob),flush=True)

if __name__=='__main__':
    D=assembly();N=len(STAGES)
    glb(D,0,'robot',upright=True)
    glb(D,N,'truck')
    glb(D,0,'robot_back',180,True)
    glb(D,0,'robot_front',0,True)
    glb(D,N,'truck_side',0)
    glb(D,N,'truck_rear',0)
    glb(D,0,'robot_alt',upright=True,palette=ALT)
    glb(D,N,'truck_alt',palette=ALT)
