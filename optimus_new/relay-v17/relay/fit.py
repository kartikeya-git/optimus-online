"""Plan straight insertion of subassemblies, using all pairs of reopened print meshes."""
from .printkit import *
from scipy.sparse.csgraph import connected_components
def fit(M,report):
    pose=frames(len(STAGES))
    fitted_parts=fitted(M,report)
    ts={k:Tree(p) for k,p in fitted_parts.items()}
    for t in ts.values():t.place(pose[t.link.group])
    dll.insert_test.argtypes=[ptr,ptr,ptr,ct.c_double]
    dll.insert_test.restype=ct.c_int
    order=sorted(M)
    dim=len(order)
    blocked=np.zeros((6,dim,dim),bool)
    axes=['+X','+Y','+Z','-X','-Y','-Z']
    for i,n in enumerate(order):
        for j in range(i):
            a,b=ts[n],ts[order[j]]
            assert not a.close(b,.08),(n,order[j])
            for k in range(6):
                x=np.ascontiguousarray((500 if k<3 else -500)*np.eye(3)[k%3])
                if np.any((a.lo+np.minimum(x,0)>b.hi+.1)|(a.hi+np.maximum(x,0)<b.lo-.1)):continue
                if dll.insert_test(a.p,b.p,x.ctypes.data,.08):
                    blocked[k,i,j]=blocked[(k+3)%6,j,i]=True
    for t in ts.values():dll.release(t.p)
    # A sink in a blocking graph can slide away as one unit without hitting
    # anything that remains. Recurse on both subsets, then reverse the cuts.
    paths=[];failed=[]
    def labels(ids):return [order[i] for i in ids]
    def solve(ids):
        if len(ids)<2:return
        choices=[]
        # Keep the testable modules together where an approach allows it.
        modules=[['waist','waist_journal']+[order[v] for v in ids if order[v].startswith(
             ('hip_pin','thigh','shin','ankle_pin','deck_axis','slide_pin','foot','toe','drive','tail','knee','lock'))],
             ['cab','visor','visor_pin','mast','tilt_pin','inner_stop','sleeve','roofL','roofR','roof_pin_L','roof_pin_R','stackR','stackL','pipeR','pipeL','stack_pin_R','stack_pin_L'],
             ['swing','wing_rail','grille','cornerR','cornerL','padR','padL'],['bonnet','blockL','blockR','mantleL','mantleR','mantle_pin_L','mantle_pin_R']]
        for side in 'RL':
            modules+=[['block'+side,'mantle'+side,'mantle_pin_'+side],['pipe'+side,'stack'+side],[q+side for q in ['thigh','shin','ankle_pin_','deck_axis_','slide_pin_','foot','toe','toe_pin_','drive','tail','knee','lock']],
                      [q+side for q in ['step','slider','arm','blaster','hand','pivot_pin_']],
                      ['foot'+side,'toe'+side,'toe_pin_'+side],['corner'+side,'pad'+side],
                      ['step'+side,'slider'+side],['arm'+side,'blaster'+side,'hand'+side],
                      ['shoulder'+side,'crest'+side,'crest_pin_'+side,'tip'+side,'tip_pin_'+side,'front'+side,'runner'+side]]
        modules.extend([['cab','mast','tilt_pin'],['sleeve','inner_stop']])
        for subset in modules:
            if not set(subset)<set(labels(ids)):continue
            bit=np.isin(labels(ids),subset)
            for d in range(6):
                if not np.any(blocked[d][np.ix_(ids[bit],ids[~bit])]):
                    choices.append(((-1,0,0,d),d,ids[bit],ids[~bit]))
        for k in range(6):
            adj=blocked[k][np.ix_(ids,ids)]
            count,c=connected_components(adj,connection='strong')
            for i in range(count):
                bit=c==i
                if bit.all() or np.any(adj[bit][:,~bit]):continue
                move=ids[bit];fixed=ids[~bit]
                if 'torso' in labels(move):
                    move,fixed=fixed,move
                    direction=(k+3)%6
                else:direction=k
                # Prefer splitting at module boundaries and keeping pins local.
                clusters={report[order[v]]['group'] for v in move}
                pin=any(order[v].startswith(PINS) for v in move)
                score=(int(len(move)>len(fixed)),len(clusters),len(move),direction) if not pin else (-.5,len(clusters),len(move),direction)
                choices.append((score,direction,move,fixed))
        if not choices:
            print('interlocked',labels(ids))
            failed.append(labels(ids))
            return
        _,d,m,f=min(choices,key=lambda t:t[0])
        solve(f);solve(m)
        paths.append(dict(moving=labels(m),stationary=labels(f),approach=axes[d],pairs=len(m)*len(f)))
    solve(np.arange(dim))
    result=dict(posture='truck',margin_mm=.08,paths=paths,interlocked=failed,pairs=sum(k['pairs'] for k in paths))
    (META/'assembly.json').write_text(json.dumps(result,indent=1))
    with (DIR/'assembly.csv').open('w') as fp:
        w=csv.writer(fp);w.writerow(['step','bring these parts','from side','to this set','tested pairs'])
        for i,q in enumerate(paths,1):
            w.writerow([i,' '.join(q['moving']),q['approach'],' '.join(q['stationary']),q['pairs']])
    print(len(paths),'insertions',result['pairs'],'pairs')
    assert not failed and len(paths)==dim-1 and result['pairs']==dim*(dim-1)//2
def verify(M,report):
    endpoints={}
    for n,t in [('robot',0),('truck',len(STAGES))]:
        tr=frames(t)
        bodies={k:m.transform(tr[report[k]['group']][:3]) for k,m in M.items()}
        hits=[];nearest=[]
        for a,b in combinations(bodies,2):
            x,y=bodies[a],bodies[b]
            i,j=np.array(x.bounding_box()).reshape(2,3)
            l,h=np.array(y.bounding_box()).reshape(2,3)
            if np.any(np.maximum(i,l)>np.minimum(j,h)+1):continue
            common=x^y
            assert common.status()==md.Error.NoError
            if abs(common.volume())>1e-5:hits.append([a,b,common.volume()])
            nearest.append([a,b,x.min_gap(y,1)])
        endpoints[n]=dict(overlaps_mm3=hits,gaps_mm=sorted(nearest,key=lambda pair:pair[2]))
        print(n,hits,endpoints[n]['gaps_mm'][:4])
    (META/'kit_endpoints.json').write_text(json.dumps(endpoints,indent=1))
    assert not any(r['overlaps_mm3'] for r in endpoints.values())
    rows=check(fitted(M,report),margin=.20)
    (META/'kit_motion.json').write_text(json.dumps(dict(margin_mm=.20,sweeps=rows),indent=2))
    assert not any(r['alerts'] for r in rows)
if __name__=='__main__':
    import sys
    M,R=load()
    fit(M,R)
    if 'paths' not in sys.argv:verify(M,R)
