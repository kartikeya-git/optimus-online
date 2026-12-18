"""Optional re-packing of the generated STLs onto 210 mm plates."""
from pathlib import Path
from axes import wheels
import lib3mf as l
import trimesh as tm, numpy as np
root=Path(__file__).resolve().parent
plates={
'00_Fit':[(13,63,95),(14,96,95),(15,129,95)],
'01_Upper':[(1,15,14),(3,100,15),(2,11,89),(4,48,85),(-4,128,85),(5,49,145),(-5,132,145),(6,16,136),(-6,16,168)],
'02_Lower':[(8,6,20),(-8,111,20),(7,18,79),(-7,125,79),(9,42,119),(-9,123,119)],
'03_Wheels':[(10,24,50),(-10,24,113),(11,86,51),(-11,86,114),(12,145,51),(-12,145,114)]}
w=l.get_wrapper()
for file,layout in plates.items():
    model=w.CreateModel()
    bounds=[]
    for j,x,y in layout:
        k=abs(j)
        src=next((root/('Fit_test' if k>13 else 'STL')).glob(f'{k:02}_*'+('' if k<4 or k>12 else '_A' if j>0 else '_B')+'.stl'))
        t=tm.load(src)
        if k in (4,5,7,8,10,11,12):
            t.apply_transform(tm.transformations.rotation_matrix(-np.sign(j)*np.deg2rad(90-(wheels[k][3] if k in wheels else 0)),[0,1,0]))
        # Leave the hip shields flat on their backs and the outer arm and leg pads on the bed.
        if k==3:t.apply_transform(tm.transformations.rotation_matrix(-np.pi/2,[1,0,0]))
        if k in (5,8):t.apply_transform(tm.transformations.rotation_matrix(np.pi,[0,1,0]))
        if k==6:t.apply_transform(tm.transformations.rotation_matrix(np.pi,[1,0,0]))
        t.apply_translation(-t.bounds[0]+(x,y,0))
        for a in bounds:assert ((a[0]-t.bounds[1])>5).any() or ((t.bounds[0]-a[1])>5).any()
        assert np.max(t.bounds[1])<206
        bed_area=t.area_faces[t.triangles[:,:,2].max(axis=1)<.03].sum()
        print(src.stem, round(bed_area,2), "mm2 at bed")
        assert bed_area>20
        bounds.append(t.bounds)
        obj=model.AddMeshObject();obj.SetName(src.stem)
        obj.SetGeometry([l.Position(tuple(v)) for v in t.vertices.tolist()],[l.Triangle(tuple(f)) for f in t.faces.tolist()])
        assert obj.IsManifoldAndOriented() and obj.IsValid()
        model.AddBuildItem(obj,w.GetIdentityTransform())
    dest=root/('Fit_test' if file=='00_Fit' else 'Plates')/(file+'.3mf')
    dest.parent.mkdir(exist_ok=True)
    model.QueryWriter('3mf').WriteToFile(str(dest))
    check=w.CreateModel()
    reader=check.QueryReader('3mf')
    reader.ReadFromFile(str(dest))
    items=check.GetMeshObjects()
    print(file,items.Count(),reader.GetWarningCount())
    assert items.Count()==len(layout)
    while items.MoveNext():assert items.GetCurrentMeshObject().IsManifoldAndOriented()
