"""render_leg.py leg.npz out.png view[,view..] [samples] [px]: Cycles render with worn painted-metal materials"""
import bpy, sys, numpy as np, math, os
from mathutils import Vector, Matrix
src, out, views = sys.argv[1:4]
samples = int(sys.argv[4]) if len(sys.argv) > 4 else 32
PX = int(sys.argv[5]) if len(sys.argv) > 5 else 700
PLAIN = os.environ.get('PLAIN')
bpy.ops.wm.read_factory_settings(use_empty=True)
S = bpy.context.scene
S.render.engine = 'CYCLES'; S.cycles.samples = samples; S.cycles.use_denoising = True; S.cycles.max_bounces = 5
S.view_settings.view_transform = 'AgX'; S.view_settings.look = 'AgX - Medium High Contrast'
MAT = dict(green=((.016,.058,.036), .4, .40), bell=((.13,.155,.125), .95, .22), silver=((.36,.35,.33), .9, .36), chrome=((.55,.54,.52), 1, .24),
           steelL=((.24,.235,.225), .9, .42), steel=((.10,.10,.105), .9, .36), dark=((.022,.023,.026), .8, .42), black=((.008,.008,.01), .4, .55),
           bronze=((.30,.155,.06), 1, .30), amber=((.72,.26,.012), .25, .34), orange=((.46,.055,.010), .3, .36), flame=((.80,.24,.02), .2, .4), rubber=((.022,.021,.021), 0, .62))
def mat(n):
    (c, met, ro) = MAT[n]
    m = bpy.data.materials.new(n); m.use_nodes = True; N = m.node_tree.nodes; L = m.node_tree.links
    b = N['Principled BSDF']; b.inputs['Metallic'].default_value = met; b.inputs['Roughness'].default_value = ro
    b.inputs['Base Color'].default_value = (*c, 1)
    bev = N.new('ShaderNodeBevel'); bev.samples = 4; bev.inputs['Radius'].default_value = .35
    L.new(bev.outputs[0], b.inputs['Normal'])
    if PLAIN: return m
    geo = N.new('ShaderNodeNewGeometry'); tc = N.new('ShaderNodeTexCoord')
    # edge wear: where bevelled normal differs from the true normal, broken up by noise
    dot = N.new('ShaderNodeVectorMath'); dot.operation = 'DOT_PRODUCT'
    L.new(bev.outputs[0], dot.inputs[0]); L.new(geo.outputs['Normal'], dot.inputs[1])
    noi = N.new('ShaderNodeTexNoise'); noi.inputs['Scale'].default_value = .55; noi.inputs['Detail'].default_value = 8; L.new(tc.outputs['Object'], noi.inputs[0])
    fine = N.new('ShaderNodeTexNoise'); fine.inputs['Scale'].default_value = .17; fine.inputs['Detail'].default_value = 10; fine.inputs['Roughness'].default_value = .65; L.new(tc.outputs['Object'], fine.inputs[0])
    r1 = N.new('ShaderNodeMapRange'); r1.inputs[1].default_value = .995; r1.inputs[2].default_value = .93; L.new(dot.outputs['Value'], r1.inputs[0])
    r2 = N.new('ShaderNodeMapRange'); r2.inputs[1].default_value = .42; r2.inputs[2].default_value = .62; L.new(noi.outputs[0], r2.inputs[0])
    mul = N.new('ShaderNodeMath'); mul.operation = 'MULTIPLY'; L.new(r1.outputs[0], mul.inputs[0]); L.new(r2.outputs[0], mul.inputs[1])
    # grime / tone variation
    ramp = N.new('ShaderNodeMapRange'); ramp.inputs[1].default_value = .3; ramp.inputs[2].default_value = .7; ramp.inputs[3].default_value = .34; ramp.inputs[4].default_value = 1.35; L.new(fine.outputs[0], ramp.inputs[0])
    hsv = N.new('ShaderNodeHueSaturation'); hsv.inputs['Color'].default_value = (*c, 1); L.new(ramp.outputs[0], hsv.inputs['Value'])
    mix = N.new('ShaderNodeMix'); mix.data_type = 'RGBA'; mix.inputs[7].default_value = (.42, .40, .36, 1) if n != 'rubber' else (.05, .05, .05, 1)
    ao = N.new('ShaderNodeAmbientOcclusion'); ao.samples = 3; ao.inputs['Distance'].default_value = 3.0
    ar = N.new('ShaderNodeMapRange'); ar.inputs[1].default_value = .25; ar.inputs[2].default_value = .95; ar.inputs[3].default_value = .22; ar.inputs[4].default_value = 1.0; L.new(ao.outputs['AO'], ar.inputs[0])
    dm = N.new('ShaderNodeMix'); dm.data_type = 'RGBA'; dm.inputs[6].default_value = (c[0] * .12, c[1] * .11, c[2] * .10, 1); L.new(ar.outputs[0], dm.inputs[0]); L.new(hsv.outputs[0], dm.inputs[7])
    # fine scratches: stretched noise
    mp = N.new('ShaderNodeMapping'); mp.inputs['Scale'].default_value = (2.2, .25, .9); mp.inputs['Rotation'].default_value = (.4, .9, .5); L.new(tc.outputs['Object'], mp.inputs[0])
    sc = N.new('ShaderNodeTexNoise'); sc.inputs['Scale'].default_value = 1.1; sc.inputs['Detail'].default_value = 6; L.new(mp.outputs[0], sc.inputs[0])
    sr = N.new('ShaderNodeMapRange'); sr.inputs[1].default_value = .66; sr.inputs[2].default_value = .72; sr.inputs[4].default_value = .5; L.new(sc.outputs[0], sr.inputs[0])
    mx = N.new('ShaderNodeMath'); mx.operation = 'MAXIMUM'; L.new(mul.outputs[0], mx.inputs[0]); L.new(sr.outputs[0], mx.inputs[1])
    L.new(mx.outputs[0], mix.inputs[0]); L.new(dm.outputs[2], mix.inputs[6]); L.new(mix.outputs[2], b.inputs['Base Color'])
    rr = N.new('ShaderNodeMapRange'); rr.inputs[1].default_value = .3; rr.inputs[2].default_value = .7; rr.inputs[3].default_value = ro + .16; rr.inputs[4].default_value = max(.12, ro - .1)
    L.new(fine.outputs[0], rr.inputs[0]); L.new(rr.outputs[0], b.inputs['Roughness'])
    return m
mats = {k: mat(k) for k in MAT}
D = np.load(src); objs = []
LEAN = float(os.environ.get('LEAN', 6)); 
for k in D.files:
    if k[0] != 'v': continue
    v, f = D[k], D['f' + k[1:]]
    me = bpy.data.meshes.new(k); me.from_pydata(v.tolist(), [], f.tolist()); me.update(); me.polygons.foreach_set('use_smooth', [True] * len(me.polygons)); me.set_sharp_from_angle(angle=math.radians(24))
    o = bpy.data.objects.new(k, me); S.collection.objects.link(o); me.materials.append(mats[k.split('_')[1]]); objs.append(o)
def light(loc, size, e, col, tgt=(0, 0, 60)):
    l = bpy.data.lights.new('a', 'AREA'); l.size = size; l.energy = e; l.color = col
    o = bpy.data.objects.new('a', l); o.location = loc; o.rotation_euler = (Vector(tgt) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler(); S.collection.objects.link(o); return o
W = bpy.data.worlds.new('w'); S.world = W; W.use_nodes = True; W.node_tree.nodes['Background'].inputs[0].default_value = (.10, .115, .14, 1); W.node_tree.nodes['Background'].inputs[1].default_value = .55
gm = bpy.data.meshes.new('g'); gm.from_pydata([(-900, -900, 0), (900, -900, 0), (900, 900, 0), (-900, 900, 0)], [], [(0, 1, 2, 3)]); g = bpy.data.objects.new('g', gm); S.collection.objects.link(g); g.is_shadow_catcher = True; S.render.film_transparent = True
gmat = bpy.data.materials.new('gm'); gmat.use_nodes = True; gmat.node_tree.nodes['Principled BSDF'].inputs['Base Color'].default_value = (.05, .055, .065, 1); gmat.node_tree.nodes['Principled BSDF'].inputs['Roughness'].default_value = .7; gm.materials.append(gmat)
cam = bpy.data.objects.new('c', bpy.data.cameras.new('c')); S.collection.objects.link(cam); S.camera = cam; cam.data.lens = 70; cam.data.clip_end = 5000
V = dict(R=(-25, 9), L=(-53, 9), front=(0, 3), side=(90, 3), back=(180, 5), b34=(140, 8), inner=(-90, 3), low=(-25, -2))
TOP = float(os.environ.get('TOP', 186)); BOT = float(os.environ.get('BOT', -4)); ASP = float(os.environ.get('ASP', 1.75))
from PIL import Image
ims = []
rig = []
for n in views.split(','):
    mir = n.endswith('m'); az, el = V[n.rstrip('m')]
    a, e = math.radians(az), math.radians(el)
    d = Vector((math.sin(a) * math.cos(e), -math.cos(a) * math.cos(e), math.sin(e)))
    H = TOP - BOT; c = Vector((float(os.environ.get('CX', 6)), float(os.environ.get('CY', 2)), (TOP + BOT) / 2))
    S.render.resolution_x = PX; S.render.resolution_y = int(PX * ASP)
    cam.data.sensor_fit = 'VERTICAL'; cam.data.sensor_height = 24
    dist = H * 1.04 * cam.data.lens / 24
    cam.location = c + d * dist; cam.rotation_euler = (-d).to_track_quat('-Z', 'Y').to_euler()
    for o in rig: bpy.data.objects.remove(o)
    r = (-d).cross(Vector((0, 0, 1))).normalized(); sgn = -1 if n in ('L',) else 1
    rig = [light(c + d * 210 + r * -120 * 1 + Vector((0, 0, 230)), 150, 2.6e6 * .5, (1, .95, .87)), light(c + d * 160 + r * 230 + Vector((0, 0, 60)), 160, 5e5, (.75, .85, 1)),
           light(c - d * 230 + r * 160 + Vector((0, 0, 190)), 90, 1.1e6, (.8, .9, 1)), light(c - d * 200 - r * 200 + Vector((0, 0, 120)), 90, 7e5, (1, .9, .8))]
    S.render.filepath = out + '.%s.png' % n; bpy.ops.render.render(write_still=True)
    im = Image.open(S.render.filepath).convert('RGBA'); h_ = im.height
    yy = np.linspace(0, 1, h_)[:, None, None]; bgc = np.array([[[46, 50, 60]]]) * (1 - yy) + np.array([[[88, 93, 104]]]) * yy
    bgi = Image.fromarray(np.broadcast_to(bgc, (h_, im.width, 3)).astype(np.uint8)).convert('RGBA'); im = Image.alpha_composite(bgi, im).convert('RGB'); ims.append(im.transpose(0) if n == 'L' else im)
W_ = Image.new('RGB', (sum(i.width for i in ims), ims[0].height)); x = 0
for i in ims: W_.paste(i, (x, 0)); x += i.width
W_.save(out)
