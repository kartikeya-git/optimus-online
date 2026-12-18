"""Interactive fit instructions made from the STL triangles and verified assembly cuts."""
import base64
from .printkit import load,tri,META,DIR
from .source import ROOT,OUT,bb,rig,json,np
from .layout import STAGES,frames

def export():
    model,report=load()
    fit=json.loads((META/'assembly.json').read_text())
    assert not fit['interlocked'] and len(fit['paths'])+1==len(report)
    pose=frames(len(STAGES))
    parts=[];blob=bytearray()
    for name,q in report.items():
        v,f=tri(model[name])
        pts=rig.apply(pose[q['group']],v)
        xyz=pts[f].reshape(-1,3)
        parts.append(dict(group=name,start=len(blob)//12,count=len(xyz),plate=q['plate'],bounds=bb(pts).round(4).tolist()))
        data=np.empty(len(xyz),dtype=[('xyz','<i2',3),('a','u1',3),('b','u1',3)])
        data['xyz']=np.round(xyz*64)
        data['a']=[120,148,162];data['b']=[249,140,49]
        blob.extend(data.tobytes())
    template=(ROOT/'relay'/'inspect.html').read_text()
    style=template[template.index('<style>')+7:template.index('</style>')]
    shader=template[template.index("const $="):template.index('let stage=')]
    drag=template[template.index('canvas.onpointerdown'):template.index('window.onresize')]
    doc=(ROOT/'relay'/'bench.html').read_text().replace('@style@',style).replace('@shader@',shader).replace('@drag@',drag)
    doc=doc.replace('@data@',json.dumps(dict(parts=parts,paths=fit['paths']),separators=(',',':')))
    (OUT/'assembly.html').write_text(doc.replace('@mesh@',base64.b64encode(blob).decode()))
if __name__=='__main__':export()
