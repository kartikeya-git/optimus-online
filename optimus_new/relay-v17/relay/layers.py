"""Planar printability screen on each STL in its actual assigned bed orientation.

This does not generate toolpaths or account for bridging, variable line widths,
printer compensation, supports or material. A new island has no overlap with
the preceding section, so flag its height for slicer inspection.
"""
from .printkit import load, META, DIR, json, np
import csv

def screen(m,q,h=.20,width=.40):
    body=m.transform(np.array(q['to_bed'])[:3])
    top=body.bounding_box()[-1]
    below=None
    islands=[];slivers=[];volume=0.;first=0.
    for z in np.arange(h/2,top,h):
        section=body.slice(z)
        area=section.area()
        assert area>0,(z,top)
        volume+=area*h
        if below is None:first=area
        else:
            for piece in section.decompose():
                if (piece^below).area()<=1e-7:
                    islands.append([round(z,3),round(piece.area(),4)])
                if piece.offset(-width/2).is_empty():
                    slivers.append([round(z,3),round(piece.area(),4)])
        below=section
    assert volume>0
    return dict(midplane_volume_mm3=round(volume,2),first_layer_area_mm2=round(first,3),
        height_to_short_side=round(top/min(q['size'][:2]),2),
        unsupported_islands_z_area=islands,sub_line_islands_z_area=slivers)

def run():
    models,report=load()
    checks={k:screen(v,report[k]) for k,v in models.items()}
    data=dict(layer_height_mm=.2,assumed_line_width_mm=.4,parts=checks)
    (META/'layers.json').write_text(json.dumps(data,indent=1))
    with (DIR/'print_review.csv').open('w') as f:
        w=csv.writer(f)
        w.writerow(['plate','part','first_section_mm2','height_over_short_side',
                    'unsupported_start_heights_mm','narrow_island_heights_mm'])
        for k in sorted(checks,key=lambda k:(report[k]['plate'],k)):
            q=checks[k]
            def heights(label):return ' '.join(str(z) for z in sorted(set(x[0] for x in q[label])))
            w.writerow([report[k]['plate'],k,q['first_layer_area_mm2'],q['height_to_short_side'],
                        heights('unsupported_islands_z_area'),heights('sub_line_islands_z_area')])
    print('Parts sliced',len(checks))
    for label in ['unsupported_islands_z_area','sub_line_islands_z_area']:
        print(label,{k:len(v[label]) for k,v in checks.items() if v[label]})

if __name__=='__main__':run()
