"""Cross-sections that show how the knee and hip locks work:  python lock_diagram_h.py  ->  renders/locks_section.png
Knee: a cut across the knee (perpendicular to the knee pin) through the lock key's tooth, in the thigh's frame.
Hip: a cut across the hip pin through the outer lug's sockets, in the skirt's frame."""
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import model_h as mh, kin

HERE = Path(__file__).resolve().parent
X2Z = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])     # (x, y, z) -> (y, z, x): slice along the old X

def section(m, P, frame, names, x):
    S = X2Z @ np.linalg.inv(P[frame])
    out = {}
    for n in names:
        cs = kin.placed(m, P, n, S).slice(x)
        out[n] = [np.asarray(p) for p in cs.to_polygons()]
    return out

def draw(ax, sec, colours, title, centre, half, notes=()):
    for n, polys in sec.items():
        for p in polys:
            if len(p) > 2:
                ax.add_patch(Polygon(p, closed=True, fc=colours[n][0], ec=colours[n][1], lw=0.6))
    ax.set_xlim(centre[0] - half, centre[0] + half); ax.set_ylim(centre[1] - half, centre[1] + half)
    ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(title, fontsize=10, loc='left')
    for xy, t in notes:
        ax.annotate(t, xy=xy, xytext=(xy[0] + 3.5, xy[1] + 3.5), fontsize=7.5, arrowprops=dict(arrowstyle='-', lw=0.6))

def main():
    m = mh.build(); P = kin.run(m); R = P[-1]
    ky, kz = mh.KNEE_AX
    kc = {'thigh_A': ('#c9ccce', '#555'), 'kneeb_A': ('#3a3f44', '#111'), 'klock_A': ('#f6c324', '#7a5d00'), 'rbody_A': ('#21493c', '#0c1f19')}
    hc = {'waist': ('#3a3f44', '#111'), 'hipj_A': ('#8d9296', '#333')}
    fig, axs = plt.subplots(2, 4, figsize=(15, 8.6))
    xk = 21.7                                                     # through the key's tooth
    a = np.radians(mh.KEY_ANG)
    tooth = (ky + 5.8 * np.cos(a), kz + 5.8 * np.sin(a))
    steps = [('KNEE 1  Locked at 0°: the key\'s tooth sits in a slot', {'knee': (0, 0)}, (), [(tooth, 'tooth in slot')]),
             ('2  Push the key\'s inner end: it slides 7 mm out\n    of the outer side, tooth clear of the knuckle', {'knee': (0, 0)}, ('knee',), []),
             ('3  Unlocked: the knee bends on its 15° clicks', {'knee': (15, 0)}, ('knee',), []),
             ('4  At 30° push the stud back flush: locked again', {'knee': (30, 0)}, (), [])]
    for ax, (t, vals, unl, notes) in zip(axs[0], steps):
        PP = kin.apply(m, R, mh.pose_moves(vals, unlock=unl), 1.0)
        draw(ax, section(m, PP, 'thigh_A', list(kc), xk), kc, t, (ky + 2.0, kz - 2.0), 11.0, notes)
        ax.plot([ky], [kz], 'k+', ms=6)
    hy, hz = mh.HIP
    xh = 24.9                                                    # through the outer lug's sockets (skirt frame)
    steps = [('HIP 5  Locked at 0°: the leg is slid out and\n    its knuckle\'s dogs sit in the lug\'s sockets', {'hip': (0, 0)}, ()),
             ('6  Slide the leg 1.6 mm in: the dogs leave\n    the sockets (cut shows the empty sockets)', {'hip': (0, 0)}, ('hip',)),
             ('7  Unlocked: swing the hip (15° clicks)', {'hip': (25, 0)}, ('hip',)),
             ('8  At +45° slide the leg out: locked again', {'hip': (45, 0)}, ())]
    for ax, (t, vals, unl) in zip(axs[1], steps):
        PP = kin.apply(m, R, mh.pose_moves(vals, unlock=unl), 1.0)
        draw(ax, section(m, PP, 'waist', list(hc), xh), hc, t, (hy - 1.0, hz + 1.0), 9.0)
        ax.plot([hy], [hz], 'k+', ms=6)
    handles = [plt.Rectangle((0, 0), 1, 1, fc=kc[k][0], ec=kc[k][1]) for k in kc] + [plt.Rectangle((0, 0), 1, 1, fc=hc['hipj_A'][0], ec='#333')]
    fig.legend(handles, ['thigh (knee knuckle with 4 lock slots)', 'knee block', 'yellow knee lock key', 'shin', 'hip knuckle with its dogs (skirt in dark grey)'],
               loc='lower center', ncol=5, fontsize=8.5, frameon=False)
    fig.suptitle('Model H: how the knee and hip locks work.  Top: cut across the knee pin through the key\'s tooth.  Bottom: cut across the hip pin at the skirt\'s outer lug', fontsize=12, weight='bold', x=0.02, ha='left')
    fig.tight_layout(rect=(0, 0.04, 1, 0.95), h_pad=3.0)
    fig.subplots_adjust(hspace=0.3)
    out = HERE / 'renders' / 'locks_section.png'
    fig.savefig(out, dpi=130)
    print(out)

if __name__ == '__main__':
    main()
