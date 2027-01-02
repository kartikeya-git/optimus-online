"""Less light silver, more colour: which surfaces of model I change colour, after everything else is built. Only colours change here, never a shape.
A rule: part, from which colours, to which colour, and (optional) which of its pieces: a test of the piece's middle in the truck's drawing (side A)."""
import numpy as np

LIGHT = ('silver', 'steelL', 'chrome')
T = lambda y0, y1: (lambda x, y, z: y0 < y < y1)          # pieces whose middle lies between two Y in the truck's drawing
# (the silver that stays: mask, grille, exhausts, bumper guards, the frames of the headlights, the shins' vent frames and knee uprights: metal parts that should read as metal)
RULES = [
    ('thigh', ('silver', 'steelL'), 'white'), ('kneeb', LIGHT, 'bronze'), ('tcap', LIGHT, 'dark'),
    ('rbody', ('silver',), 'bronze', T(173, 176)), ('rbody', ('silver',), 'orange', T(214, 217)), ('rbody', ('silver',), 'bronze', lambda x, y, z: x < 5 or x > 37), ('rbody', ('steelL',), 'steel'),
    ('calf1', ('silver',), 'orange'), ('calf2', ('silver',), 'orange'), ('ax1', ('steelL',), 'orange'), ('sole', ('steelL',), 'dark'), ('sole', ('silver',), 'bronze'), ('tail', ('silver',), 'bronze'), ('tail', ('steelL',), 'dark'),
    ('rwh1', ('steelL', 'steel'), 'silver'), ('rwh2', ('steelL', 'steel'), 'silver'),
    ('fskirt', ('silver',), 'green'), ('waist', ('silver',), 'green', lambda x, y, z: abs(x) > 8), ('fskirt', ('steelL',), 'bronze'), ('sskirt', ('silver',), 'bronze'), ('waist', ('steelL',), 'bronze'),
    ('fender', ('silver',), 'green', lambda x, y, z: z < 44), ('fender', ('steelL',), 'steel'), ('farm', ('silver',), 'steel'), ('tank', ('silver',), 'steel'), ('door', LIGHT, 'dark'), ('slink', LIGHT, 'dark'), ('pack', LIGHT, 'dark'),
]


# After the table, for every part: no yellow and no gold, they become white; the dark structure becomes silver, in two tones so that its shapes still show.
# What stays black: tyres, the glass of the windows, and the hollows behind slats and grilles.
WHITE = {'bronze': 'white', 'amber': 'white', 'flame': 'white'}
# Since 2027-01-02 the second tone is gunmetal: in the user's pictures bright armour lies over dark mechanics, and two nearly equal greys ran into each other. Parts that are all mechanics are gunmetal throughout.
# 'plate' (bright armour) and 'gun' (gunmetal) are set by the shapes themselves; no rule here changes them
SILVER = {'dark': 'silver', 'steel': 'gun', 'steelL': 'gun'}
MECH = ('slink', 'tcap', 'shang', 'bshelf', 'farm', 'waist', 'latch')
BLACK = ('fist', 'farm', 'tank', 'toe', 'door', 'slink', 'sarm', 'kneeb', 'claw1', 'claw2', 'tcap', 'hipj', 'waist')          # here black is a surface, not a hollow


def repaint(base, names, mids, rules=None):
    """colour names of a part's pieces -> new ones"""
    out = list(names)
    for i, (c, p) in enumerate(zip(names, mids)):
        for r in rules or RULES:
            if r[0] == base and c in r[1] and (len(r) < 4 or r[3](*p)):
                out[i] = r[2]; break
        if base in MECH and c in ('silver', 'steelL', 'steel', 'dark', 'chrome', 'black'):
            out[i] = 'gun'; continue
        out[i] = 'silver' if out[i] == 'black' and base in BLACK else {**WHITE, **SILVER}.get(out[i], out[i])
    return out


def apply(m):
    from head_i import names
    import model_h as mh
    from chest_i import C
    raw = lambda c: mh.EYE if c == 'eye' else mh.PANE if c == 'glass' else C[c]
    for n, p in m.parts.items():
        base = n[:-2] if n[-2:] in ('_A', '_B') else n
        s = -1 if n.endswith('_B') else 1; J = names(p.pieces); old = [c for _, c in J]; mid = [(np.array(q.bounding_box())[:3] + np.array(q.bounding_box())[3:]) / 2 * [s, 1, 1] if not q.is_empty() else np.zeros(3) for q, _ in J]
        new = repaint(base, old, mid); p.pieces = [(q, raw(c)) for (q, _), c in zip(J, new)]; m.mats[n] = ['black' if c == 'glass' else c for c in new]
        if n.endswith(('_A', '_B')):
            m.mats.pop(n[:-1], None) if n[:-1] + 'A' in m.mats and n[:-1] + 'B' in m.mats else None
