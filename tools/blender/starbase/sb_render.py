"""Quick check renders (Workbench) of the Starbase scene, for comparing against reference photos.

    import sb_render
    sb_render.render_standard(out_dir)                      # all STANDARD_VIEWS
    sb_render.render_view(path, target=(x, y, z), direction=(dx, dy, dz), distance=120, lens=50)
    sb_render.render_view(path, target, direction, ortho_scale=160)   # orthographic elevation
"""
import math
import os

import bpy
from mathutils import Vector

# name -> (target, direction from target to camera, distance or None, lens, ortho_scale or None)
STANDARD_VIEWS = {
    # whole site, 3/4 from the mount's far side (like the classic photos from the highway)
    "overview":   ((-16, 0, 70), (1.0, -1.1, 0.25), 260, 50, None),
    # elevation from +Y (side on: tower left, mount right) -- compare with fullstack.jpg
    "side":       ((-16, 0, 74), (0, -1, 0), None, 50, 165),
    # elevation from +X (looking at the tower corner over the mount)
    "front":      ((-16, 0, 74), (1, 0, 0), None, 50, 165),
    "top":        ((-16, 0, 0), (0, 0, 1), None, 50, 70),
    "arms":       ((-6, 0, 80), (0.7, -0.9, 0.55), 75, 50, None),
    "carriage":   ((-24, 0, 75), (1.0, -0.6, 0.15), 45, 50, None),
    "mount":      ((0, 0, 12), (0.8, -1.0, 0.25), 55, 50, None),
    "tower_base": ((-32, 0, 18), (1.0, -0.8, 0.2), 60, 50, None),
    "tower_top":  ((-28, 0, 132), (1.0, -0.8, 0.3), 45, 50, None),
    "qd_arm":     ((-14, 0, 91), (0.6, -1.0, 0.45), 45, 50, None),
}


def _setup(scene, res):
    scene.render.engine = 'BLENDER_WORKBENCH'
    scene.render.resolution_x, scene.render.resolution_y = res
    scene.render.resolution_percentage = 100
    sh = scene.display.shading
    sh.light = 'STUDIO'
    sh.color_type = 'MATERIAL'
    sh.show_shadows = True
    sh.show_cavity = True
    sh.cavity_type = 'WORLD'
    sh.show_object_outline = False
    scene.display.shadow_focus = 0.5
    try:
        sh.background_type = 'VIEWPORT'
        sh.background_color = (0.62, 0.74, 0.90)
    except Exception:
        pass
    scene.world = scene.world or bpy.data.worlds.new("World")
    scene.world.color = (0.62, 0.74, 0.90)


def _camera(scene):
    cam = bpy.data.objects.get("_check_camera")
    if cam is None:
        cam = bpy.data.objects.new("_check_camera", bpy.data.cameras.new("_check_camera"))
        scene.collection.objects.link(cam)
    scene.camera = cam
    return cam


def _ground(scene):
    g = bpy.data.objects.get("_check_ground")
    if g is None:
        me = bpy.data.meshes.new("_check_ground")
        s = 400
        me.from_pydata([(-s, -s, -0.02), (s, -s, -0.02), (s, s, -0.02), (-s, s, -0.02)], [], [(0, 1, 2, 3)])
        m = bpy.data.materials.new("_check_ground")
        m.diffuse_color = (0.55, 0.52, 0.45, 1)
        me.materials.append(m)
        g = bpy.data.objects.new("_check_ground", me)
        scene.collection.objects.link(g)
    return g


def render_view(path, target, direction, distance=None, lens=50, ortho_scale=None, res=(1200, 1600), ground=True):
    scene = bpy.context.scene
    _setup(scene, res)
    if ground:
        _ground(scene)
    cam = _camera(scene)
    t = Vector(target)
    d = Vector(direction).normalized()
    cam.data.clip_end = 5000
    cam.data.clip_start = 0.5
    if ortho_scale:
        cam.data.type = 'ORTHO'
        cam.data.ortho_scale = ortho_scale
        cam.location = t + d * 600
    else:
        cam.data.type = 'PERSP'
        cam.data.lens = lens
        cam.location = t + d * distance
    up = Vector((0, 1, 0)) if abs(d.z) > 0.99 else Vector((0, 0, 1))
    cam.rotation_mode = 'QUATERNION'
    cam.rotation_quaternion = (-d).to_track_quat('-Z', 'Y' if up.y else 'Z')
    if abs(d.z) <= 0.99:
        # keep the horizon level
        cam.rotation_quaternion = (-d).to_track_quat('-Z', 'Y')
    scene.render.filepath = os.path.abspath(path)
    bpy.ops.render.render(write_still=True)
    print(f"[render] {path}")
    return path


def render_standard(out_dir, views=None):
    os.makedirs(out_dir, exist_ok=True)
    out = []
    for name, (target, direction, distance, lens, ortho) in STANDARD_VIEWS.items():
        if views and name not in views:
            continue
        res = (1000, 1500) if name in ("side", "front") else (1200, 1000)
        out.append(render_view(os.path.join(out_dir, name + ".png"), target, direction, distance, lens, ortho, res))
    return out
