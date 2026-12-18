from .data import assembly,OUT
from .screen import check,groups,Tree,which,dll,json
from .layout import *
from itertools import combinations
from .screen import combine
import sys
def main():
    D=assembly();bodies=groups(D);tests=sys.argv[1:]
    if not tests or 'end' in tests:
        pairs={k:Tree(combine(ls,k)) for k,ls in bodies.items()}
        rows=[]
        for t in [0,len(STAGES)]:
            pose=frames(t)
            for k,v in pairs.items():v.place(pose[k])
            for a,b in combinations(pairs,2):
                if pairs[a].close(pairs[b],.08):
                    conflicts=which(D,a,b,t,.081)
                    rows.append([t,a,b,conflicts])
                    if 'L' not in (a[-1],b[-1]):print(t,a,b,conflicts[:5])
        print('static',len(rows))
        if not tests:(OUT/'checks'/'static.json').write_text(json.dumps(rows,indent=1))
        for p in pairs.values():dll.release(p.p)
    if tests!=['end']:
        sweeps=check(D,save=not tests,names=tests)
        assert not any(s['alerts'] for s in sweeps)
    if not tests or 'end' in tests:assert not rows
if __name__=='__main__':main()
