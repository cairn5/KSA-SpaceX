"""Compare baked steel in broad hangar light and against a dark sky in Cycles.

blender -b model/KSAStarship.blend --python-exit-code 1 -P tools/blender/steel_preview.py -- studio
Use orbit for the lighting study. Never saves the scene or writes into the mod.
"""
from pathlib import Path
import sys

import bpy
from mathutils import Vector


def card(location, dimensions, colour):
    """Large reflectors make breaks in a highlight easy to see."""
    bpy.ops.mesh.primitive_cube_add(location=location)
    obj = bpy.context.object
    obj.dimensions = dimensions
    obj.visible_camera = False
    mat = bpy.data.materials.new("Hangar")
    mat.use_nodes = True
    tree = mat.node_tree
    emit = tree.nodes.new('ShaderNodeEmission')
    emit.inputs[0].default_value = (*colour, 1)
    tree.links.new(emit.outputs[0], tree.nodes['Material Output'].inputs['Surface'])
    obj.data.materials.append(mat)


def studio(world, root):
    tree = world.node_tree
    env = tree.nodes.new('ShaderNodeTexEnvironment')
    env.image = bpy.data.images.load(str(root / "golden_gate_hills_1k.exr"))
    tree.links.new(env.outputs[0], tree.nodes['Background'].inputs[0])
    tree.nodes['Background'].inputs[1].default_value = 0.22
    card((-35, 42, 0), (200, 1, 90), (.09, .075, .073))
    card((-35, 41, 14), (200, 1, 21), (1.35, 1.28, 1.22))
    card((-35, 40, 5), (200, 1, 4), (4.2, 4.0, 3.9))
    card((-35, 0, -12), (200, 140, 1), (.38, .32, .28))
    card((-35, 0, 32), (200, 140, 1), (.64, .67, .73))
    card((-35, -26, 0), (200, 1, 100), (.09, .09, .11))


def orbit(world):
    # A scaled matte sphere matching the GLSL planet's angular size and albedo.
    # Cycles traces the rays here. Only the game draws the analytic atmospheric rim.
    world.node_tree.nodes['Background'].inputs[1].default_value = 0
    bpy.ops.mesh.primitive_uv_sphere_add(segments=192, ring_count=96, radius=6371, location=(0, 3450, -5810))
    earth = bpy.context.object
    earth.visible_camera = False
    bpy.ops.object.shade_smooth()
    mat = bpy.data.materials.new("Earth")
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes['Principled BSDF']
    bsdf.inputs['Base Color'].default_value = (0.10, 0.24, 0.43, 1)
    bsdf.inputs['Roughness'].default_value = 1
    bsdf.inputs['Specular IOR Level'].default_value = 0
    earth.data.materials.append(mat)
    bpy.ops.object.light_add(type='SUN')
    sun = bpy.context.object
    sun.data.energy = 8
    sun.data.angle = .009
    sun.rotation_euler = Vector((-.52, -.48, -.72)).to_track_quat('-Z', 'Y').to_euler()


def preview(mode):
    if not bpy.app.background or mode not in ('studio', 'orbit'):
        raise ValueError("Run in background mode with -- studio or -- orbit")
    root = Path(bpy.data.filepath).parents[1]
    scene = bpy.context.scene
    for obj in bpy.data.objects:
        obj.hide_render = True
    scene.render.engine = 'CYCLES'
    prefs = bpy.context.preferences.addons['cycles'].preferences
    try:
        prefs.compute_device_type = 'OPTIX'
        prefs.get_devices()
        for device in prefs.devices:
            device.use = device.type == 'OPTIX'
        scene.cycles.device = 'GPU' if any(d.use for d in prefs.devices) else 'CPU'
    except TypeError:
        scene.cycles.device = 'CPU'
    scene.cycles.samples = 56
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 2
    scene.render.resolution_x, scene.render.resolution_y = 1650, 760
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = 'PNG'
    scene.render.film_transparent = False
    scene.render.use_compositing = False
    scene.world = bpy.data.worlds.new(mode)
    scene.world.use_nodes = True
    if mode == 'orbit':
        orbit(scene.world)
        views = [(17, 36, 8), (-22, 58, 5)]
    else:
        studio(scene.world, root)
        views = [(11, 26, -2), (-24, 60, -6)]
    bpy.ops.object.camera_add()
    camera = scene.camera = bpy.context.object
    camera.data.lens = 58
    for name, offset in zip(('Body shell', 'Booster tank shell'), views):
        shell = bpy.data.objects[name]
        pieces = [shell] + [o for o in bpy.data.objects if o.get("ksa_join") == name and not o.get("ksa_bake_only")]
        for obj in pieces:
            obj.hide_render = False
        nodes = shell.data.materials[0].node_tree.nodes
        nodes['SS switch'].outputs[0].default_value = 0
        for channel in ('Diffuse', 'Normal', 'PBR'):
            image = nodes[channel].image
            image.reload()
            if image.size[0] < 4:
                raise RuntimeError(f"Bake {image.name} first")
        centre = shell.matrix_world @ (sum((Vector(c) for c in shell.bound_box), Vector()) / 8)
        camera.location = centre + Vector(offset)
        camera.rotation_euler = (centre - camera.location).to_track_quat('-Z', 'Y').to_euler()
        scene.render.filepath = str(root / 'artifacts' / f'{mode}-{name.split()[0]}.png')
        bpy.ops.render.render(write_still=True)
        for obj in pieces:
            obj.hide_render = True


if __name__ == "__main__":
    preview(sys.argv[-1])
