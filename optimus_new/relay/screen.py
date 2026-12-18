"""Batch all motifs sharing a rigid motion, then check every relative stroke."""
from .sweep import Tree,run_stage,dll
from .layout import *
from .data import Piece,OUT,json
from .source import bb
import sys,itertools
def groups(parts):
    groups={}
    for p in parts.values():groups.setdefault(p.group,[]).append(p)
    return groups
def combine(items,name):
    n=0;tris=[]
    for part in items:
        tris.append(part.f+n)
        n+=len(part.v)
    return Piece(name,name,np.vstack([i.v for i in items]),np.vstack(tris),'',0)
def which(parts,a,b,t,e=.06,angle=0):
    d=groups(parts)
    tr=frames(t,roll=angle)
    trees={l.name:Tree(l) for g in (a,b) for l in d[g]}
    for x in trees.values():x.place(tr[x.link.group])
    ans=[]
    for u,v in itertools.product(d[a],d[b]):
        if trees[u.name].close(trees[v.name],e):ans.append((u.name,v.name))
    for x in trees.values():dll.release(x.p)
    return ans
def check(parts,margin=.08,save=False,names=[]):
    data=groups(parts)
    trees={k:Tree(combine(ls,k)) for k,ls in data.items()}
    scenarios=[(name,lambda q,i=i:frames(i+q)) for i,(name,*_) in enumerate(STAGES)]
    scenarios.append(('drive',lambda q:frames(len(STAGES),roll=360*q)))
    rows=[]
    for i,(name,fn) in enumerate(scenarios):
        if names and name not in names:continue
        row=run_stage(trees,name,fn,margin)
        rows.append(row)
        for a,b,t,_ in row['alerts']:
            if 'L' in (a[-1],b[-1]):continue
            print('  ',a,b,t,which(parts,a,b,i+t,margin+.01,360*t if name=='drive' else 0)[:9],flush=True)
    for v in trees.values():dll.release(v.p)
    if save:
        (OUT/'checks'/'motion.json').write_text(json.dumps(dict(margin_mm=margin,sweeps=rows),indent=2))
    return rows
