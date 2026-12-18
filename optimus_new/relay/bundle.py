"""Portable fit kit. Keep the heavy STEP pair and archived references separate."""
from .source import OUT,ROOT
from .layout import STAGES
from zipfile import ZipFile,ZIP_DEFLATED
import json,re

def build():
    def report(name):
        return json.loads((OUT/'checks'/f'{name}.json').read_text())
    fit=report('assembly')
    parts=set(report('prototype'))
    assert not fit['interlocked'] and len(fit['paths'])==len(parts)-1
    assert fit['pairs']==len(parts)*(len(parts)-1)//2
    assert {p.stem for p in (OUT/'prototype/parts').glob('*.stl')}==parts
    assert set(report('layers')['parts'])==parts
    stages=[s[0] for s in STAGES]+['drive']
    for kind in ['motion','kit_motion']:
        sweeps=report(kind)['sweeps']
        assert [r['stage'] for r in sweeps]==stages and not any(t['alerts'] for t in sweeps)
    for kind in ['arm_trial','trial']:
        trial=report(kind)
        assert not any(r['blocked'] for r in trial['assembly'])
        assert not any(r['alerts'] for r in trial['motion'])
    dest=OUT/'Relay-fit-prototype.zip'
    files=[OUT/'assembly.html',OUT/'inspect.html',ROOT/'docs/design.md',*sorted((OUT/'prototype').rglob('*')),
           *sorted((OUT/'trial').rglob('*')),*sorted((OUT/'checks').glob('*.json')),
           OUT/'motion.csv',*sorted((OUT/'preview').glob('*.png'))]
    with ZipFile(dest,'w',compression=ZIP_DEFLATED) as z:
        for f in files:
            if not f.is_file():continue
            if f.name=='design.md':
                doc=re.sub(r'\[([^\]]+)\]\(\.\./(?:archive|output/step)/[^)]*\)',r'\1',f.read_text())
                z.writestr('docs/design.md',doc)
            elif f.name=='inspect.html':
                text=f.read_text().replace('const portable=false','const portable=true')
                z.writestr('output/inspect.html',re.sub(r'<a href="step/[^"]*">[^<]*</a>','',text))
            else:z.write(f,f.relative_to(ROOT))
    with ZipFile(dest) as z:
        assert z.testzip() is None
        assert len([n for n in z.namelist() if n.startswith('output/prototype/parts/')])==len(parts)
        print(len(z.namelist()),'files',dest.stat().st_size,'bytes')
if __name__=='__main__':build()
