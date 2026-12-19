import sys, numpy as np, kin, run, importlib
mod = importlib.import_module(sys.argv[1] if len(sys.argv) > 1 else 'model_d')
m = mod.build()
poses = kin.run(m)
pairs = kin.rigid_pairs(m, poses)
print('parts', len(m.parts), 'strokes', len(m.strokes), 'pairs', len(pairs))
print('robot overlaps', {k: round(v) for k, v in kin.overlaps(m, poses[0], pairs, 2).items()})
print('truck overlaps', {k: round(v) for k, v in kin.overlaps(m, poses[-1], pairs, 2).items()})
for k, l, w in kin.sweep(m, poses, samples=6, tol=2):
    print(k + 1, l, {a: round(v) for a, v in w.items()} if w else 'clear')
lo, hi = run.bbox(m, poses[-1], m.S)
print('truck bbox', lo.round(), hi.round())
