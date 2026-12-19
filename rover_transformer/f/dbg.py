import sys, numpy as np, model_f, kin
m = model_f.build(cavities='nocav' not in sys.argv)
poses = kin.run(m)
def bb(n, k):
    b = kin.placed(m, poses[k], n).bounding_box(); return np.round(b, 1)
def ibb(a, b, k):
    s = kin.placed(m, poses[k], a) ^ kin.placed(m, poses[k], b)
    return np.round(s.bounding_box(), 1), round(s.volume())
k = int(sys.argv[1])
for n in sys.argv[2:]:
    if n == 'nocav': continue
    if '/' in n:
        a, b = n.split('/'); print(n, ibb(a, b, k))
    else:
        print(n, bb(n, k))
