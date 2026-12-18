"""Adaptive interval checks. No baseline subtraction. No adjacent-body exception.
For a move with one rigid group motion, bound the possible displacement of
either mesh in the other frame, using the smaller bound. For opposed motions
of a mirrored pair, sum their independent world-frame bounds.
"""
import ctypes as ct
from itertools import combinations
import json,subprocess,sys,time
import numpy as np
from .source import rig
from .source import OUT,ROOT
transform=rig.apply

import shutil, os
_ext = '.dll' if sys.platform == 'win32' else '.dylib'
lib=ROOT/'.cache'/('relaySurface'+_ext)
source=ROOT/'relay'/'surface.cpp'
if not lib.exists() or lib.stat().st_mtime<source.stat().st_mtime:
    cxx = shutil.which('clang++')
    if not cxx:
        for cand in [
            r'C:\Users\shakra\AppData\Local\Microsoft\WinGet\Packages\MartinStorsjo.LLVM-MinGW.UCRT_Microsoft.Winget.Source_8wekyb3d8bbwe\llvm-mingw-20261202-ucrt-x86_64\bin\clang++.exe',
            r'C:\Program Files\LLVM\bin\clang++.exe',
        ]:
            if os.path.exists(cand):
                cxx = cand
                break
    assert cxx, 'clang++ not found'
    flags = [cxx,'-O3','-std=c++17','-shared']
    if sys.platform == 'win32':
        flags += ['-static-libstdc++','-static-libgcc']
    flags += [str(source),'-o',str(lib)]
    subprocess.run(flags,check=True)
if sys.platform == 'win32':
    os.add_dll_directory(str(lib.parent))
dll=ct.CDLL(str(lib));ptr=ct.c_void_p
dll.create.argtypes=[ct.c_int,ptr];dll.create.restype=ptr
dll.update.argtypes=[ptr,ptr];dll.update.restype=None
dll.check.argtypes=[ptr,ptr,ct.c_double,ptr];dll.check.restype=ct.c_int
dll.release.argtypes=[ptr];dll.release.restype=None
EPS=.04
LIMIT=15

class Tree:
    def __init__(self,link):
        self.link=link
        self.m=np.eye(4)
        self.tri=np.ascontiguousarray(link.v[link.f])
        self.p=dll.create(len(self.tri),self.tri.ctypes.data)
        self.lo,self.hi=link.v.min(0),link.v.max(0)
    def place(self,m):
        if np.array_equal(self.m,m):return
        self.m=m
        v=transform(m,self.link.v)
        self.lo,self.hi=v.min(0),v.max(0)
        self.tri=np.ascontiguousarray(v[self.link.f])
        dll.update(self.p,self.tri.ctypes.data)
    def close(self,b,e):
        if np.any(np.minimum(self.hi,b.hi)+e<np.maximum(self.lo,b.lo)):return False
        ids=np.zeros(2,np.int32)
        return dll.check(self.p,b.p,e,ids.ctypes.data)!=0

def inverse(m):
    r=np.eye(4);r[:3,:3]=m[:3,:3].T
    r[:3,3]=-r[:3,:3]@m[:3,3]
    return r

def run_stage(trees,name,frame,margin=EPS):
    # A 1% chord upper-bounds normalized arc speed after inflation.
    # Each single-axis stroke is <= 360 degrees, so arc/chord < 1.00017.
    a,b=frame(0),frame(.01)
    delta={g:b[g]@inverse(a[g]) for g in a}
    def speed(n,group):
        l=trees[n].link
        start=transform(a[l.group],l.v)
        disp=transform(delta[group],start)-start
        return np.linalg.norm(disp,axis=1).max()*100.03
    still={k for k,m in delta.items() if np.allclose(m,np.eye(4),atol=1e-10)}
    speed_cache={}
    def get(n,g):
        if (n,g) not in speed_cache:speed_cache[n,g]=speed(n,g)
        return speed_cache[n,g]
    def relevant():
        for n,k in combinations(trees,2):
            g,h=trees[n].link.group,trees[k].link.group
            if np.array_equal(delta[g],delta[h]) or np.max(abs(delta[g]-delta[h]))<1.e-10:continue
            if g in still or h in still:
                moving=h if g in still else g
                v=min(get(n,moving),get(k,moving))
            else:v=get(n,g)+get(k,h)
            yield n,k,v
    jobs=list(relevant())
    issues={};calls=0;positions=0;deepest=0
    def visit(mid,half,pairs,depth):
        nonlocal calls,positions,deepest
        if not pairs:return
        deepest=max(depth,deepest);positions+=1
        pose=frame(mid)
        more=[]
        for n,k,v in pairs:
            if (n,k) in issues:continue
            p,q=trees[n],trees[k]
            p.place(pose[p.link.group]);q.place(pose[q.link.group])
            calls+=1
            if not p.close(q,margin+half*v):continue
            if depth>=LIMIT or p.close(q,margin):
                issues[n,k]=[n,k,round(mid,7),'contact' if p.close(q,1e-6) else 'proximity or unresolved']
            else:more.append((n,k,v))
        if more:
            visit(mid-half/2,half/2,more,depth+1)
            visit(mid+half/2,half/2,more,depth+1)
    visit(.5,.5,jobs,0)
    r=dict(stage=name,moving_pairs=len(jobs),intervals=positions,pair_bounds=calls,
           max_depth=deepest,alerts=list(issues.values()))
    print(name,len(jobs),positions,calls,list(issues.values())[:14],flush=True)
    return r

