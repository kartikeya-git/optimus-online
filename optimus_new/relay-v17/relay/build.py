from .kit import *
from importlib import import_module
import sys
keys=['wheels','lower','arms','torso','cab','nose','head','trim','mantle','detail','yoke']
def build():
    catalog={};meshes={}
    for k in keys:
        if not sys.argv[1:] or k in sys.argv[1:]:
            d=Design()
            import_module('.'+k,package='relay').make(d)
            from .tracks import mount
            mount(d,k)
            d.write(k)
        path=CACHE/k
        if not (path/'parts.json').exists():continue
        records=json.loads((path/'parts.json').read_text())
        assert not set(records)&set(catalog),set(records)&set(catalog)
        catalog.update(records)
        with np.load(path/'parts.npz') as a:meshes.update(dict(a))
    np.savez(CACHE/'mesh.npz',**meshes)
    (CACHE/'manifest.json').write_text(json.dumps(catalog,indent=1))
if __name__=='__main__':build()
