"""Check the delivered assembly, both paint schemes and the motion reports."""
from pathlib import Path
import csv
import json
import re
import struct

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'output'
PREVIEW = OUT / 'preview'


def read_glb(path):
    raw = path.read_bytes()
    magic, version, size, header, tag = struct.unpack('<4sIII4s', raw[:20])
    assert (magic, version, size, tag) == (b'glTF', 2, len(raw), b'JSON'), path
    return json.loads(raw[20:20+header]), raw[20+header:]


def count_faces(doc):
    return sum(doc['accessors'][p['indices']]['count'] // 3
               for mesh in doc['meshes'] for p in mesh['primitives'])


def scene(mode):
    main, data = read_glb(PREVIEW / f'{mode}.glb')
    alt, study = read_glb(PREVIEW / f'{mode}-study.glb')
    assert main.pop('materials') != alt.pop('materials')
    assert data == study and main == alt
    base = OUT / 'sculta' / mode
    batches = re.findall(r'load\("([^"]+)"', (base / 'main.sculta').read_text())
    assert set(base.glob('batch*.glb')) == {base / name for name in batches}
    names = set()
    faces = 0
    for filename in batches:
        doc, _ = read_glb(base / filename)
        batch_count = count_faces(doc)
        assert 0 < batch_count <= 185000
        faces += batch_count
        for p in doc['meshes'][0]['primitives']:
            name = p['extras']['name']
            assert name not in names, name
            names.add(name)
    assert count_faces(main) == faces
    print(mode, len(names), 'named entries,', faces, 'faces,', len(batches), 'batches')
    return names


def report(name):
    return json.loads((OUT / 'checks' / (name+'.json')).read_text())


def run():
    a, b = scene('robot'), scene('truck')
    assert a == b and len(a) == 2367
    for mode, size in [('robot', [237.79, 151.42, 376.97]), ('truck', [158.5, 349.71, 171.81])]:
        data = report('step')[mode]
        assert [round(x, 2) for x in data['size_mm']] == size
        assert data['solids'] == 2390
    with (OUT / 'motion.csv').open() as f:
        table = list(csv.DictReader(f))
    assert [int(row['stop']) for row in table] == list(range(47))
    assert report('joints')['samples'] == 1081
    assert not report('static')
    assert not any(p['overlaps_mm3'] for p in report('kit_endpoints').values())
    stages = []
    for name in ('motion', 'kit_motion'):
        rows = report(name)['sweeps']
        assert len(rows) == 46 and rows[-1]['stage'] == 'drive'
        assert not any(row['alerts'] for row in rows)
        stages.append([row['stage'] for row in rows])
    assert stages[0] == stages[1]
    kit = report('assembly')
    assert not kit['interlocked'] and kit['pairs'] == 4005 and len(kit['paths']) == 89
    assert len(list((OUT / 'prototype' / 'parts').glob('*.stl'))) == 90
    print('Both motion reports, STEP sizes, joints and kit passed')
    for path, pattern in [
        (ROOT / 'README.md', r'\]\(([^)]+)\)'),
        (OUT / 'reference.html', r'(?:src|href)="([^"]+)"'),
        (OUT / 'compare.html', r'(?:src|href)="([^"]+)"')
    ]:
        for link in re.findall(pattern, path.read_text()):
            if not link.startswith('https://'):
                assert (path.parent / link.split('#')[0]).is_file(), link
    print('Local document links passed')


if __name__ == '__main__':
    run()
