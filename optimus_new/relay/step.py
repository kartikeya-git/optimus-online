"""Full-scale, named original BREP solids. Never construct STEP from display meshes."""
from .data import assembly
from .layout import STAGES,standing,frames,rig
from .views import COLORS
from .source import CACHE,OUT,np,json
from .screen import groups
import build123d as b
from OCP.STEPControl import STEPControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepBndLib import BRepBndLib
from OCP.Bnd import Bnd_Box
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
import sys

def box(sh):
    bnd=Bnd_Box()
    BRepBndLib.AddOptimal_s(sh,bnd,False,False)
    return np.array([bnd.CornerMin().Coord(),bnd.CornerMax().Coord()])
def verify(path,nominal,solids):
    r=STEPControl_Reader()
    assert r.ReadFile(str(path))==IFSelect_RetDone
    assert r.TransferRoots()
    sh=r.OneShape()
    exp=TopExp_Explorer(sh,TopAbs_SOLID)
    qty=0
    while exp.More():
        qty+=1
        exp.Next()
    bounds=box(sh)
    print(path.name,qty,'solids',bounds.round(4),flush=True)
    assert solids==qty,(solids,qty)
    assert abs(nominal-bounds).max()<.002
    return dict(solids=qty,bounds_mm=bounds.tolist(),size_mm=(bounds[1]-bounds[0]).tolist(),
                reimport_max_extent_error_mm=float(abs(nominal-bounds).max()))
def main():
    D=assembly();manifest=json.loads((CACHE/"manifest.json").read_text())
    shapes={};count=0
    for n,p in D.items():
        sh=b.import_brep(str(CACHE/manifest[n]['section']/(n+'.brep')))
        assert sh.is_valid and len(sh.solids()),n
        count+=len(sh.solids())
        shapes[n]=sh
    print(len(shapes),count,'model solids checked')
    out={}
    for name,t,base in [('robot',0,standing),('truck',len(STAGES),np.eye(4))]:
        parts=[]
        pose=frames(t)
        for g,ls in groups(D).items():
            solids=[]
            for p in ls:
                shape=rig.place(shapes[p.name],base@pose[g])
                shape.label=p.name
                shape.color=b.Color(*COLORS[p.color])
                solids.append(shape)
            parts.append(b.Compound(children=solids,label=g))
        model=b.Compound(children=parts,label='Relay_'+name)
        path=OUT/'step'/(name+'.step')
        nominal=box(model.wrapped)
        print(name,'nominal',nominal)
        assert b.export_step(model,path)
        out[name]=verify(path,nominal,count)
    (OUT/'checks'/'step.json').write_text(json.dumps(out,indent=2))
if __name__=='__main__':main()
