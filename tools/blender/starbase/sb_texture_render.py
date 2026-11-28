"""Check renders of the textured site as the game gets it: the exported prefab glbs (model/source/
KSAStarbase_Prefab_TowerA.glb, KSAStarbase_Prefab_MountA.glb, KSAStarbasePad_Prefab_BaseA.glb: the exported UVs) with each subpart's
texture set from model/textures/<stem>_TextureSets.json (Diffuse, PBR G/B as roughness/metallic, Normal as
an OpenGL tangent-space map), in Cycles under a sun and the repo's HDRI. A plain stand-in Super Heavy +
Starship stands on the mount for scale (not exported anywhere).

    blender -b --factory-startup --python tools/blender/starbase/sb_texture_render.py -- <out dir>
            [--views fullstack,mount,...] [--samples 48] [--scale 1.0]

Views: VIEWS below (target, direction from target to camera, distance, lens, resolution); "fullstack" is
the camera of the reference photo fullstack.jpg (from the north-west: stack left, tower right).
Offline only: it never touches the game.
"""
import json
import math
import os
import sys

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import sb_common as sb  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))

# name -> (target, direction to the camera, distance, lens mm, (res x, res y), sun azimuth offset deg);
# a target may be a texture set's name: the centre of its subparts' bounding box as exported (rest pose)
VIEWS = {
    "fullstack":  ((-16, 0, 72), (0.0, 1.0, -0.29), 240, 50, (900, 1600), -35),
    "overview":   ((-16, 0, 70), (1.0, -1.1, 0.25), 260, 50, (1200, 1000), 35),
    "mount":      ((0, 0, 12), (0.8, -1.0, 0.25), 55, 50, (1200, 900), 35),
    "mount_ne":   ((0, 0, 11), (-0.2, 1.0, 0.12), 48, 40, (1200, 900), -35),
    "tower_base": ((-32, 0, 14), (0.6, 1.0, 0.15), 48, 40, (1000, 1100), -35),
    "arms":       ((-10, 0, 112), (1.0, 0.25, 0.3), 75, 45, (1200, 900), 35),
    "carriage":   ((-24, 0, 112), (1.0, 0.6, 0.15), 40, 45, (1000, 1000), 35),
    "tower_mid":  ((-30, 0, 70), (0.2, 1.0, 0.05), 40, 50, (900, 1200), -35),
    "tower_top":  ((-28, 0, 132), (1.0, -0.8, 0.3), 45, 50, (1000, 1000), 35),
    "qd_arm":     ("QdArm", (1.0, -0.7, 0.45), 26, 35, (1200, 900), 35),
    "chopsticks": ("Carriage", (1.0, -1.1, 0.3), 42, 35, (1200, 900), 35),
    "base":       ((-5, 0, 0), (0.55, -1.0, 0.85), 175, 35, (1200, 800), 35),
}
PREFABS = [("KSAStarbase_Prefab_TowerA.glb", "KSAStarbase", (*sb.SPEC["tower_centre"], 0.0)),
           ("KSAStarbase_Prefab_MountA.glb", "KSAStarbase", (0.0, 0.0, 0.0)),
           ("KSAStarbasePad_Prefab_BaseA.glb", "KSAStarbasePad", (0.0, 0.0, -sb.SPEC["base_top"]))]


def _material(stem, tset, cache):
    key = f"{stem}_{tset}"
    if key in cache:
        return cache[key]
    m = bpy.data.materials.new(key)
    m.use_nodes = True
    nt = m.node_tree
    bsdf = nt.nodes["Principled BSDF"]

    def img(kind, colour):
        n = nt.nodes.new('ShaderNodeTexImage')
        n.image = bpy.data.images.load(os.path.join(REPO, "model", "textures", f"{key}_{kind}.png"), check_existing=True)
        n.image.colorspace_settings.name = 'sRGB' if colour else 'Non-Color'
        n.interpolation = 'Cubic' if not colour else 'Linear'
        return n
    d = img("Diffuse", True)
    nt.links.new(d.outputs["Color"], bsdf.inputs["Base Color"])
    p = img("PBR", False)
    sep = nt.nodes.new('ShaderNodeSeparateColor')
    nt.links.new(p.outputs["Color"], sep.inputs["Color"])
    nt.links.new(sep.outputs[1], bsdf.inputs["Roughness"])
    nt.links.new(sep.outputs[2], bsdf.inputs["Metallic"])
    nm = img("Normal", False)
    nmap = nt.nodes.new('ShaderNodeNormalMap')
    nmap.uv_map = "UVMap"
    nt.links.new(nm.outputs["Color"], nmap.inputs["Color"])
    nt.links.new(nmap.outputs["Normal"], bsdf.inputs["Normal"])
    cache[key] = m
    return m


def _plain(name, rgb, rough, metal):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = (*[(c / 255) ** 2.2 for c in rgb], 1)
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    return m


SET_OBJECTS = {}            # texture set -> mesh objects drawing with it (view targets)


def build_scene():
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    cache = {}
    for glb, stem, loc in PREFABS:
        with open(os.path.join(REPO, "model", "textures", stem + "_TextureSets.json"), encoding="utf-8") as f:
            sets = json.load(f)["subparts"]
        before = set(bpy.data.objects)
        bpy.ops.import_scene.gltf(filepath=os.path.join(REPO, "model", "source", glb))
        new = [o for o in bpy.data.objects if o not in before]
        root = bpy.data.objects.new(stem + " root", None)
        bpy.context.scene.collection.objects.link(root)
        root.matrix_world = Matrix.Translation(Vector(loc)) @ sb.ROOT_ROT
        for o in new:
            if o.parent is None:
                o.parent = root
            if o.type == 'MESH':
                sid = o.data.name.split(".")[0]
                sid = next((k for k in sets if sid == k or o.name.split(".")[0] == k), None)
                if sid is None:
                    print(f"[trender] {o.name}: no texture set")
                    continue
                SET_OBJECTS.setdefault(sets[sid], []).append(o)
                o.data.materials.clear()
                o.data.materials.append(_material(stem, sets[sid], cache))
                for poly in o.data.polygons:
                    poly.material_index = 0
            else:
                o.hide_render = True
    # stand-ins: ground, Super Heavy + Starship (not the subject; plain materials)
    me = bpy.data.meshes.new("_ground")
    s = 1500
    me.from_pydata([(-s, -s, -0.03), (s, -s, -0.03), (s, s, -0.03), (-s, s, -0.03)], [], [(0, 1, 2, 3)])
    g = bpy.data.objects.new("_ground", me)
    bpy.context.scene.collection.objects.link(g)
    me.materials.append(_plain("_ground", (150, 142, 128), 0.9, 0.0))
    S = sb.SPEC
    z0 = S["booster_seat_z"]
    for name, za, zb, top in (("_booster", z0, z0 + S["booster_h"], False), ("_ship", z0 + S["booster_h"], z0 + S["booster_h"] + 50, True)):
        bpy.ops.mesh.primitive_cylinder_add(vertices=64, radius=S["booster_d"] / 2, depth=zb - za, location=(0, 0, (za + zb) / 2))
        o = bpy.context.active_object
        o.name = name
        bpy.ops.object.shade_smooth()
        o.data.materials.append(_plain(name, (175, 177, 180), 0.3, 1.0))
    bpy.ops.mesh.primitive_uv_sphere_add(radius=S["booster_d"] / 2, location=(0, 0, z0 + S["booster_h"] + 50))
    o = bpy.context.active_object
    o.scale.z = 1.6
    o.data.materials.append(bpy.data.materials["_ship"])
    # light: the repo's HDRI, and a sun
    sc = bpy.context.scene
    w = sc.world or bpy.data.worlds.new("World")
    sc.world = w
    w.use_nodes = True
    nt = w.node_tree
    bg = nt.nodes["Background"]
    env = nt.nodes.new('ShaderNodeTexEnvironment')
    hdr = os.path.join(REPO, "golden_gate_hills_1k.exr")
    if os.path.exists(hdr):
        env.image = bpy.data.images.load(hdr)
        nt.links.new(env.outputs["Color"], bg.inputs["Color"])
        bg.inputs["Strength"].default_value = 0.9
    sun = bpy.data.objects.new("_sun", bpy.data.lights.new("_sun", 'SUN'))
    sun.data.energy = 4.5
    sun.data.angle = math.radians(0.6)
    sc.collection.objects.link(sun)
    return sun


def render(out_dir, views=None, samples=48, scale=1.0):
    sun = build_scene()
    sc = bpy.context.scene
    sc.render.engine = 'CYCLES'
    sc.cycles.device = 'CPU'
    sc.cycles.samples = samples
    sc.cycles.use_denoising = True
    sc.view_settings.view_transform = 'AgX'
    sc.view_settings.exposure = -1.0
    sc.view_settings.look = 'AgX - Base Contrast' if 'AgX - Base Contrast' in [i.identifier for i in sc.view_settings.bl_rna.properties['look'].enum_items] else 'None'
    cam = bpy.data.objects.new("_cam", bpy.data.cameras.new("_cam"))
    sc.collection.objects.link(cam)
    sc.camera = cam
    cam.data.clip_start, cam.data.clip_end = 0.5, 5000
    os.makedirs(out_dir, exist_ok=True)
    for name, (target, direction, dist, lens, res, sun_off) in VIEWS.items():
        if views and name not in views:
            continue
        if isinstance(target, str):
            bpy.context.view_layer.update()
            pts = [o.matrix_world @ Vector(c) for o in SET_OBJECTS.get(target, []) for c in o.bound_box]
            if not pts:
                print(f"[trender] {name}: no subpart draws with set {target}")
                continue
            t = (Vector([min(p[k] for p in pts) for k in range(3)]) + Vector([max(p[k] for p in pts) for k in range(3)])) / 2
        else:
            t = Vector(target)
        d = Vector(direction).normalized()
        cam.location = t + d * dist
        cam.rotation_mode = 'QUATERNION'
        cam.rotation_quaternion = (-d).to_track_quat('-Z', 'Y')
        cam.data.lens = lens
        cam.data.sensor_fit = 'AUTO'
        # sun from behind the camera, off to one side, 50 deg up
        az = math.atan2(d.y, d.x) + math.radians(sun_off)
        el = math.radians(50)
        sdir = Vector((math.cos(az) * math.cos(el), math.sin(az) * math.cos(el), math.sin(el)))
        sun.rotation_mode = 'QUATERNION'
        sun.rotation_quaternion = (-sdir).to_track_quat('-Z', 'Y')
        sc.render.resolution_x, sc.render.resolution_y = res
        sc.render.resolution_percentage = int(100 * scale)
        sc.render.filepath = os.path.join(os.path.abspath(out_dir), name + ".png")
        bpy.ops.render.render(write_still=True)
        print(f"[trender] {sc.render.filepath}")


if __name__ == "__main__" and bpy.app.background:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    out = argv[0] if argv and not argv[0].startswith("--") else os.path.join(REPO, "renders")
    views = argv[argv.index("--views") + 1].split(",") if "--views" in argv else None
    samples = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 48
    scale = float(argv[argv.index("--scale") + 1]) if "--scale" in argv else 1.0
    render(out, views, samples, scale)
