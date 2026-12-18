"""Single-session Blender 5.3 OptiX renderer for all 43 Relay Prime v6 transformation steps.
Imports rest_groups.glb ONCE, bakes initial transforms, and renders every step with tailored framing."""
import bpy, sys, os, json
from mathutils import Vector, Matrix

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
glb_path = argv[0]
poses_path = argv[1]
out_dir = argv[2]
os.makedirs(out_dir, exist_ok=True)

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = 'CYCLES'
prefs = bpy.context.preferences.addons['cycles'].preferences
try:
    prefs.compute_device_type = 'OPTIX'
    prefs.get_devices()
    for d in prefs.devices:
        d.use = (d.type in ('OPTIX', 'CUDA'))
    scene.cycles.device = 'GPU'
except Exception:
    scene.cycles.device = 'CPU'

scene.cycles.samples = 48
scene.cycles.use_denoising = True
scene.render.resolution_x = 960
scene.render.resolution_y = 768
scene.render.film_transparent = False
scene.view_settings.view_transform = 'AgX'
scene.view_settings.look = 'AgX - Punchy'
scene.view_settings.exposure = -0.10

# Studio World
world = bpy.data.worlds.new("StudioWorld")
scene.world = world
world.use_nodes = True
nt = world.node_tree
nt.nodes.clear()
bg = nt.nodes.new("ShaderNodeBackground")
bg.inputs[0].default_value = (0.14, 0.16, 0.20, 1.0)
bg.inputs[1].default_value = 0.55
out_w = nt.nodes.new("ShaderNodeOutputWorld")
nt.links.new(bg.outputs[0], out_w.inputs[0])

# Import rest_groups.glb ONCE
bpy.ops.import_scene.gltf(filepath=glb_path)

# Polish materials
for mat in bpy.data.materials:
    if not mat.use_nodes:
        continue
    bsdf = next((n for n in mat.node_tree.nodes if n.type == 'BSDF_PRINCIPLED'), None)
    if bsdf is None:
        continue
    if mat.name in ('A', 'O', 'B', 'J'):
        bsdf.inputs["Metallic"].default_value = 0.22
        bsdf.inputs["Roughness"].default_value = 0.24
        if "Coat Weight" in bsdf.inputs:
            bsdf.inputs["Coat Weight"].default_value = 0.45
            bsdf.inputs["Coat Roughness"].default_value = 0.12
    elif mat.name == 'W':
        bsdf.inputs["Metallic"].default_value = 0.35
        bsdf.inputs["Roughness"].default_value = 0.24
        if "Coat Weight" in bsdf.inputs:
            bsdf.inputs["Coat Weight"].default_value = 0.30
            bsdf.inputs["Coat Roughness"].default_value = 0.14
    elif mat.name == 'S':
        bsdf.inputs["Metallic"].default_value = 0.96
        bsdf.inputs["Roughness"].default_value = 0.12
    elif mat.name == 'G':
        bsdf.inputs["Metallic"].default_value = 0.72
        bsdf.inputs["Roughness"].default_value = 0.26
    elif mat.name == 'V':
        bsdf.inputs["Roughness"].default_value = 0.06
    elif mat.name == 'L':
        if "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = (1.0, 0.38, 0.02, 1.0)
            bsdf.inputs["Emission Strength"].default_value = 4.5
    elif mat.name == 'I':
        if "Emission Color" in bsdf.inputs:
            bsdf.inputs["Emission Color"].default_value = (0.04, 0.88, 1.0, 1.0)
            bsdf.inputs["Emission Strength"].default_value = 5.0

# Bake initial glTF Y-up->Z-up transform into mesh data so matrix_world = exact CAD metres!
group_objs = {}
for obj in list(bpy.context.scene.objects):
    if obj.type == 'MESH':
        mw = obj.matrix_world.copy()
        obj.parent = None
        obj.data.transform(mw)
        obj.matrix_world = Matrix.Identity(4)
        obj.data.update()
        group_objs[obj.name] = obj

# Remove any leftover empties from glTF import
for obj in list(bpy.context.scene.objects):
    if obj.type != 'MESH':
        bpy.data.objects.remove(obj, do_unlink=True)

# Floor
bpy.ops.mesh.primitive_plane_add(size=8.0, location=(0, 0, -0.01))
floor = bpy.context.active_object
fmat = bpy.data.materials.new("StudioFloor")
fmat.use_nodes = True
fbsdf = fmat.node_tree.nodes["Principled BSDF"]
fbsdf.inputs["Base Color"].default_value = (0.075, 0.082, 0.098, 1.0)
fbsdf.inputs["Roughness"].default_value = 0.26
floor.data.materials.append(fmat)

# Lights (repositioned each frame relative to camera & center)
def make_light(name, energy, color):
    ld = bpy.data.lights.new(name, type='AREA')
    ld.energy = energy
    ld.color = color
    lo = bpy.data.objects.new(name, ld)
    bpy.context.collection.objects.link(lo)
    return lo

l_key  = make_light("Key",  24.0, (1.0, 0.97, 0.93))
l_fill = make_light("Fill", 11.0, (0.86, 0.92, 1.0))
l_rim  = make_light("Rim",  18.0, (0.94, 0.97, 1.0))

def aim(obj, loc, target):
    obj.location = loc
    obj.rotation_euler = (Vector(target) - Vector(loc)).to_track_quat('-Z', 'Y').to_euler()

# Camera
cam_data = bpy.data.cameras.new("Cam")
cam_data.lens = 58.0
cam_obj = bpy.data.objects.new("Cam", cam_data)
bpy.context.collection.objects.link(cam_obj)
scene.camera = cam_obj

steps = json.loads(open(poses_path).read())
only = set(int(x) for x in argv[3:]) if len(argv) > 3 else None

for st in steps:
    if only is not None and st["index"] not in only:
        continue
    mats = st["matrices"]
    for name, obj in group_objs.items():
        if name in mats:
            obj.matrix_world = Matrix(mats[name])
    bpy.context.view_layer.update()

    # Compute full-body bounding box
    pts = []
    for obj in group_objs.values():
        for v in obj.bound_box:
            pts.append(obj.matrix_world @ Vector(v))
    mn = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    mx = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    center = (mn + mx) * 0.5
    size = mx - mn
    radius = max(size.x, size.y, size.z) * 0.54

    floor.location = (center.x, center.y, mn.z - 0.0002)

    # Smart focus target & framing radius (keeps clear context while zooming gently onto active zone!)
    fm = st["focus_mode"]
    target = center.copy()
    cam_r = radius * st["zoom"]
    if fm == 'upper':
        target.z = mn.z + size.z * 0.68
        cam_r = radius * 0.78 * st["zoom"]
    elif fm == 'lower':
        target.z = mn.z + size.z * 0.30
        cam_r = radius * 0.74 * st["zoom"]
    elif fm == 'cab':
        if 'cab' in group_objs:
            cpts = [group_objs['cab'].matrix_world @ Vector(v) for v in group_objs['cab'].bound_box]
            target = sum(cpts, Vector((0, 0, 0))) / len(cpts)
            cam_r = radius * 0.62 * st["zoom"]

    cdir = Vector(st["cam_dir"])
    loc = target + cdir * cam_r
    aim(cam_obj, loc, target)

    # Position 3-point lighting relative to camera side so REAR views are just as brightly lit as FRONT views!
    fwd = (target - loc).normalized()
    right = fwd.cross(Vector((0, 0, 1)))
    if right.length < 1e-4:
        right = Vector((1, 0, 0))
    else:
        right.normalize()
    up = Vector((0, 0, 1))
    l_key.data.size  = radius * 2.4
    l_fill.data.size = radius * 3.0
    l_rim.data.size  = radius * 2.2
    aim(l_key,  center - fwd * (radius * 3.2) + right * (radius * 2.4) + up * (radius * 3.2), center)
    aim(l_fill, center - fwd * (radius * 2.6) - right * (radius * 3.2) + up * (radius * 1.8), center)
    aim(l_rim,  center + fwd * (radius * 3.4) - right * (radius * 1.2) + up * (radius * 2.8), center)

    out_png = os.path.join(out_dir, st["filename"])
    scene.render.filepath = out_png
    bpy.ops.render.render(write_still=True)
    print(f"STEP {st['index']:02d}/42 RENDERED: {st['filename']}", flush=True)

print("ALL 43 TRANSFORMATION STEPS RENDERED!", flush=True)
