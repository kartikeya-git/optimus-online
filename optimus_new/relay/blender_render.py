"""Blender 5.3 OptiX collector-grade studio renderer for Relay Prime v2 GLBs.
Calibrated for metre-scale glTF assets with punchy AgX studio lighting and full framing."""
import bpy, sys, os, math
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
glb_dir = argv[0]
out_dir = argv[1]
names = argv[2:] if len(argv) > 2 else ["robot", "robot_front", "robot_back", "truck", "truck_rear", "truck_side", "robot_alt", "truck_alt"]
os.makedirs(out_dir, exist_ok=True)

def setup_cycles():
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
    scene.cycles.samples = 64
    scene.cycles.use_denoising = True
    scene.render.resolution_x = 1280
    scene.render.resolution_y = 1024
    scene.render.film_transparent = False
    scene.view_settings.view_transform = 'AgX'
    scene.view_settings.look = 'AgX - Punchy'
    scene.view_settings.exposure = -0.10

def clear_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    setup_cycles()
    world = bpy.data.worlds.new("StudioWorld")
    bpy.context.scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    bg = nt.nodes.new("ShaderNodeBackground")
    bg.inputs[0].default_value = (0.055, 0.062, 0.080, 1.0)
    bg.inputs[1].default_value = 0.45
    out = nt.nodes.new("ShaderNodeOutputWorld")
    nt.links.new(bg.outputs[0], out.inputs[0])

def add_studio_floor(z_min):
    bpy.ops.mesh.primitive_plane_add(size=8.0, location=(0, 0, z_min - 0.0002))
    fl = bpy.context.active_object
    mat = bpy.data.materials.new("StudioFloor")
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes["Principled BSDF"]
    bsdf.inputs["Base Color"].default_value = (0.060, 0.066, 0.080, 1.0)
    bsdf.inputs["Roughness"].default_value = 0.22
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = 0.35
        bsdf.inputs["Coat Roughness"].default_value = 0.14
    fl.data.materials.append(mat)

def add_lights(center, radius):
    def area(name, loc, target, energy, size, color=(1,1,1)):
        ld = bpy.data.lights.new(name, type='AREA')
        ld.energy = energy
        ld.size = size
        ld.color = color
        lo = bpy.data.objects.new(name, ld)
        bpy.context.collection.objects.link(lo)
        lo.location = loc
        direction = Vector(target) - Vector(loc)
        lo.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()
    c = Vector(center)
    # Properly scaled for ~0.20 m radius assets!
    area("Key",  c + Vector(( radius*3.0, -radius*3.2,  radius*3.4)), c, 24.0, radius*2.4, (1.0, 0.97, 0.93))
    area("Fill", c + Vector((-radius*3.4, -radius*2.2,  radius*1.8)), c, 10.0, radius*3.0, (0.85, 0.92, 1.0))
    area("Rim",  c + Vector((-radius*1.4,  radius*3.6,  radius*2.8)), c, 18.0, radius*2.2, (0.94, 0.97, 1.0))

def render_glb(name):
    path = os.path.join(glb_dir, name + ".glb")
    if not os.path.exists(path):
        print("MISSING:", path)
        return
    clear_scene()
    bpy.ops.import_scene.gltf(filepath=path)
    # Automotive metallic clearcoat, mirror chrome, glossy glass & real emissive amber/cyan LEDs (full OptiX RT speed!)
    for mat in bpy.data.materials:
        if not mat.use_nodes:
            continue
        nt = mat.node_tree
        bsdf = next((n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED'), None)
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
        elif mat.name == 'K':
            bsdf.inputs["Metallic"].default_value = 0.25
            bsdf.inputs["Roughness"].default_value = 0.40
        elif mat.name == 'D':
            bsdf.inputs["Roughness"].default_value = 0.68
        elif mat.name == 'V':
            bsdf.inputs["Roughness"].default_value = 0.06
            if "Coat Weight" in bsdf.inputs:
                bsdf.inputs["Coat Weight"].default_value = 0.85
                bsdf.inputs["Coat Roughness"].default_value = 0.04
        elif mat.name == 'L':
            if "Emission Color" in bsdf.inputs:
                bsdf.inputs["Emission Color"].default_value = (1.0, 0.38, 0.02, 1.0)
                bsdf.inputs["Emission Strength"].default_value = 5.5
        elif mat.name == 'I':
            if "Emission Color" in bsdf.inputs:
                bsdf.inputs["Emission Color"].default_value = (0.04, 0.88, 1.0, 1.0)
                bsdf.inputs["Emission Strength"].default_value = 6.0
        elif mat.name == 'R':
            if "Emission Color" in bsdf.inputs:
                bsdf.inputs["Emission Color"].default_value = (1.0, 0.03, 0.02, 1.0)
                bsdf.inputs["Emission Strength"].default_value = 3.5
    meshes = [o for o in bpy.context.scene.objects if o.type == 'MESH']
    pts = []
    for o in meshes:
        for v in o.bound_box:
            pts.append(o.matrix_world @ Vector(v))
    mn = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    mx = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    center = (mn + mx) * 0.5
    size = mx - mn
    radius = max(size.x, size.y, size.z) * 0.55

    add_studio_floor(mn.z)
    add_lights(center, radius)

    cam_data = bpy.data.cameras.new("Cam")
    cam_data.lens = 58.0
    cam_obj = bpy.data.objects.new("Cam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    bpy.context.scene.camera = cam_obj

    if name == "truck_side":
        cam_data.type = 'ORTHO'
        cam_data.ortho_scale = max(size.x, size.y, size.z) * 1.24
        loc = center + Vector((radius*4.5, 0.0, 0.0))
        target = center
    elif name == "truck_rear":
        loc = center + Vector((radius*2.35, radius*2.65, radius*1.35))
        target = center
    elif "truck" in name:
        loc = center + Vector((radius*2.50, -radius*2.50, radius*1.40))
        target = center
    elif name == "robot_front":
        loc = center + Vector((0.0, -radius*4.4, radius*0.25))
        target = center
    elif name == "robot_back":
        loc = center + Vector((radius*2.65, -radius*3.15, radius*1.15))
        target = center
    else:
        loc = center + Vector((radius*2.60, -radius*3.35, radius*1.25))
        target = center

    cam_obj.location = loc
    direction = target - loc
    cam_obj.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()

    out_png = os.path.join(out_dir, name + ".png")
    bpy.context.scene.render.filepath = out_png
    bpy.ops.render.render(write_still=True)
    print("RENDERED:", out_png, flush=True)

    # Macro close-up renders directly on the loaded scene (zero extra glTF import cost!)
    if name == "robot":
        cam_data.lens = 75.0
        for cname, t_off, c_off in [
            ("closeup_head_chest", Vector((0.0, -0.02, 0.11)),  Vector((0.15, -0.26, 0.17))),
            ("closeup_hand_blaster", Vector((0.08, -0.01, 0.045)), Vector((0.23, -0.22, 0.075))),
            ("closeup_legs_boots", Vector((0.0, 0.0, -0.10)),   Vector((0.22, -0.34, -0.04))),
        ]:
            t = center + t_off
            cam_obj.location = center + c_off
            cam_obj.rotation_euler = (t - cam_obj.location).to_track_quat('-Z', 'Y').to_euler()
            out_c = os.path.join(out_dir, cname + ".png")
            bpy.context.scene.render.filepath = out_c
            bpy.ops.render.render(write_still=True)
            print("RENDERED:", out_c, flush=True)
    elif name == "truck":
        cam_data.lens = 72.0
        t = center + Vector((0.0, -0.150, -0.025))
        cam_obj.location = center + Vector((0.17, -0.34, 0.055))
        cam_obj.rotation_euler = (t - cam_obj.location).to_track_quat('-Z', 'Y').to_euler()
        out_c = os.path.join(out_dir, "closeup_truck_nose.png")
        bpy.context.scene.render.filepath = out_c
        bpy.ops.render.render(write_still=True)
        print("RENDERED:", out_c, flush=True)

for n in names:
    render_glb(n)
