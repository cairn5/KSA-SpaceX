# Fills a part's texture set (model/textures/KSAStarship_<set>_Diffuse/Normal/PBR.png) with the
# plain look the mod started with: steel, black tiles on a 1.5 m grid, engine metal, a flat normal
# map. It bakes in Cycles from each subpart's region (steel, tile, engine, set by KSA Part UV) onto
# its own UV layout. A set whose three images are all there is left alone, since it may be painted;
# --force redoes them, --only <set> [<set>...] just those. It doesn't save the .blend.
# A material with ksa_flat_diffuse (8-bit sRGB) and ksa_flat_pbr (AO, roughness, metal) is a flat set
# (the skirt liner, skirt_liner.py): filled with that colour and value and a flat normal map, not baked.
#
#   blender -b model/KSAStarship.blend --python tools/blender/init_textures.py -- [--force] [--only Body Nose]
import math
import os
import sys

import bpy
import numpy as np

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
force = "--force" in argv
only = set(argv[argv.index("--only") + 1:]) if "--only" in argv else None

STEM = "KSAStarship"
ATLAS = STEM + "_MeshAtlas"
GRID = 1.5            # tile grid, metres
LINE = 0.04           # tile gap, metres


def srgb(c):
    c = c / 255.0
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


# The original atlas's colours (8-bit sRGB) and PBR values (AO, roughness, metal).
DIFFUSE = {0: (178, 182, 186), 1: (22, 22, 24), 2: (70, 66, 62)}
TILE_LINE = (40, 40, 40)
PBR = {0: (1.0, 90 / 255, 1.0), 1: (1.0, 215 / 255, 0.0), 2: (1.0, 140 / 255, 1.0)}

scene = bpy.context.scene
scene.render.engine = 'CYCLES'
scene.cycles.device = 'CPU'
scene.cycles.samples = 1
scene.render.bake.margin = 16
scene.render.bake.use_clear = True

# The ship's meshes, all evaluated (not saved).
for lc in bpy.context.view_layer.layer_collection.children:
    lc.exclude = False
for o in bpy.data.objects:
    o.hide_viewport = False


bake_coll = bpy.data.collections.new("bake (temporary)")
bpy.context.scene.collection.children.link(bake_coll)


def members(mat):
    """Plain-mesh copies of the subparts drawn with this material, one per mesh (linked duplicates
    share one), as modelled in their own frames: Cycles won't bake onto a mesh that is all geometry
    nodes. A flap's Mirror modifier is left off (its starboard half is the other set). A starboard
    flap set, which no object draws with, bakes from the port flap with the material swapped."""
    port = None
    if mat.get("ksa_texture_set", "").endswith("Starboard"):
        port = bpy.data.materials.get(mat.name.replace("Starboard", "Port"))
    out, seen = [], set()
    for o in bpy.context.scene.objects:
        if o.type != 'MESH' or o.name.startswith("_") or o.get("ksa_copy") or o.data in seen:
            continue
        mirrors = [md for md in o.modifiers if md.type == 'MIRROR']
        for md in mirrors:
            md.show_viewport = False
        dg = bpy.context.evaluated_depsgraph_get()
        me = bpy.data.meshes.new_from_object(o.evaluated_get(dg))
        for md in mirrors:
            md.show_viewport = True
        wanted = port or mat
        if not any(m is not None and m.name == wanted.name for m in me.materials):
            bpy.data.meshes.remove(me)
            continue
        seen.add(o.data)
        if port is not None:
            me.materials.clear()
            me.materials.append(mat)
        uv_map = me.uv_layers.get("UVMap")
        if uv_map is None:
            sys.exit(f"[textures] {o.name} has no UVMap")
        me.uv_layers.active = uv_map
        copy = bpy.data.objects.new(o.name + " (bake)", me)
        bake_coll.objects.link(copy)          # at the origin: its own frame, as the grid reads it
        out.append(copy)
    return out


def rgb_const(nt, rgb):
    n = nt.nodes.new('ShaderNodeRGB')
    n.outputs[0].default_value = (*rgb, 1.0)
    return n.outputs[0]


def by_region(nt, region, values):
    """values[0..2] by region (a float 0, 1, 2)."""
    lo = nt.nodes.new('ShaderNodeMix')
    lo.data_type = 'RGBA'
    is1 = nt.nodes.new('ShaderNodeMath')
    is1.operation = 'COMPARE'
    nt.links.new(region, is1.inputs[0])
    is1.inputs[1].default_value = 1.0
    is1.inputs[2].default_value = 0.5
    nt.links.new(is1.outputs[0], lo.inputs[0])
    nt.links.new(values[0], lo.inputs[6])
    nt.links.new(values[1], lo.inputs[7])
    hi = nt.nodes.new('ShaderNodeMix')
    hi.data_type = 'RGBA'
    is2 = nt.nodes.new('ShaderNodeMath')
    is2.operation = 'GREATER_THAN'
    nt.links.new(region, is2.inputs[0])
    is2.inputs[1].default_value = 1.5
    nt.links.new(is2.outputs[0], hi.inputs[0])
    nt.links.new(lo.outputs[2], hi.inputs[6])
    nt.links.new(values[2], hi.inputs[7])
    return hi.outputs[2]


def grid_lines(nt, kind):
    """1 on a tile gap, from the subpart's own coordinates: round the axis and along it on the hull;
    on a flap (modelled flat: X along the hinge, Y out along the span), along both."""
    coords = nt.nodes.new('ShaderNodeTexCoord').outputs["Object"]
    sep = nt.nodes.new('ShaderNodeSeparateXYZ')
    nt.links.new(coords, sep.inputs[0])
    m = lambda op, a, b=None: _math(nt, op, a, b)
    if kind == "revolved":
        a = sep.outputs[0]
        b = m('MULTIPLY', m('ARCTAN2', m('MULTIPLY', sep.outputs[1], -1.0), sep.outputs[2]), 4.5)
    else:
        a = sep.outputs[0]
        b = sep.outputs[1]
    def gap(c):
        f = m('FRACT', m('DIVIDE', c, GRID))
        return m('LESS_THAN', m('MINIMUM', f, m('SUBTRACT', 1.0, f)), LINE / GRID / 2)
    return m('MAXIMUM', gap(a), gap(b))


def _math(nt, op, a, b=None):
    n = nt.nodes.new('ShaderNodeMath')
    n.operation = op
    for i, v in enumerate((a, b)):
        if v is None:
            continue
        if isinstance(v, bpy.types.NodeSocket):
            nt.links.new(v, n.inputs[i])
        else:
            n.inputs[i].default_value = v
    return n.outputs[0]


def bake_into(mat, objs, image, colour_socket_fn):
    nt = mat.node_tree
    out = next(n for n in nt.nodes if n.type == 'OUTPUT_MATERIAL')
    surface_was = out.inputs[0].links[0].from_socket if out.inputs[0].links else None
    emit = nt.nodes.new('ShaderNodeEmission')
    nt.links.new(colour_socket_fn(nt), emit.inputs[0])
    nt.links.new(emit.outputs[0], out.inputs[0])
    target = nt.nodes.new('ShaderNodeTexImage')
    target.image = image
    uvmap = nt.nodes.new('ShaderNodeUVMap')
    uvmap.uv_map = "UVMap"
    nt.links.new(uvmap.outputs[0], target.inputs[0])
    for n in nt.nodes:
        n.select = False
    target.select = True
    nt.nodes.active = target
    bpy.ops.object.select_all(action='DESELECT')
    for o in objs:
        o.hide_set(False)
        o.select_set(True)
    bpy.context.view_layer.objects.active = objs[0]
    bpy.ops.object.bake(type='EMIT')
    for n in (emit, target, uvmap):
        nt.nodes.remove(n)
    if surface_was is not None:
        nt.links.new(surface_was, out.inputs[0])


def new_image(name, size, colourspace):
    img = bpy.data.images.new(name + "_bake", size, size, alpha=False, float_buffer=False)
    img.colorspace_settings.name = colourspace
    return img


def save(img, path):
    img.filepath_raw = path
    img.file_format = 'PNG'
    img.save()
    print(f"[textures] wrote {os.path.relpath(path)}")


textures_dir = bpy.path.abspath("//textures")
os.makedirs(textures_dir, exist_ok=True)
for mat in bpy.data.materials:
    set_name = mat.get("ksa_texture_set")
    if not set_name or (only and set_name not in only):
        continue
    size = int(mat["ksa_texture_size"])
    paths = {k: os.path.join(textures_dir, f"{STEM}_{set_name}_{k}.png") for k in ("Diffuse", "Normal", "PBR")}
    if not force and all(os.path.exists(p) for p in paths.values()):
        print(f"[textures] {set_name}: already there, left alone")
        continue
    if mat.get("ksa_flat_diffuse") is not None:
        flat = (("Diffuse", [c / 255 for c in mat["ksa_flat_diffuse"]], 'sRGB'),
                ("PBR", list(mat.get("ksa_flat_pbr", PBR[1])), 'Non-Color'),
                ("Normal", [0.5, 0.5, 1.0], 'Non-Color'))
        for kind, value, colourspace in flat:          # a byte image's pixels are its stored values
            img = new_image(f"{set_name}_{kind}", size, colourspace)
            px = np.empty((size * size, 4), dtype=np.float32)
            px[:] = (*value, 1.0)
            img.pixels.foreach_set(px.ravel())
            save(img, paths[kind])
        continue
    objs = members(mat)
    if not objs:
        print(f"[textures] {set_name}: no subpart uses it")
        continue
    grid = mat.get("ksa_tile_grid", "none")

    def diffuse(nt):
        region = nt.nodes.new('ShaderNodeAttribute')
        region.attribute_type = 'GEOMETRY'
        region.attribute_name = "ksa_region_f"
        tile = rgb_const(nt, tuple(srgb(c) for c in DIFFUSE[1]))
        if grid != "none":
            mix = nt.nodes.new('ShaderNodeMix')
            mix.data_type = 'RGBA'
            nt.links.new(grid_lines(nt, grid), mix.inputs[0])
            nt.links.new(tile, mix.inputs[6])
            nt.links.new(rgb_const(nt, tuple(srgb(c) for c in TILE_LINE)), mix.inputs[7])
            tile = mix.outputs[2]
        return by_region(nt, region.outputs["Fac"], [rgb_const(nt, tuple(srgb(c) for c in DIFFUSE[0])), tile,
                                                     rgb_const(nt, tuple(srgb(c) for c in DIFFUSE[2]))])

    def pbr(nt):
        region = nt.nodes.new('ShaderNodeAttribute')
        region.attribute_type = 'GEOMETRY'
        region.attribute_name = "ksa_region_f"
        return by_region(nt, region.outputs["Fac"], [rgb_const(nt, PBR[k]) for k in range(3)])

    img = new_image(f"{set_name}_Diffuse", size, 'sRGB')
    bake_into(mat, objs, img, diffuse)
    save(img, paths["Diffuse"])
    img = new_image(f"{set_name}_PBR", size, 'Non-Color')
    bake_into(mat, objs, img, pbr)
    save(img, paths["PBR"])
    img = new_image(f"{set_name}_Normal", size, 'Non-Color')
    flat = np.empty((size * size, 4), dtype=np.float32)
    flat[:] = (0.5, 0.5, 1.0, 1.0)
    img.pixels.foreach_set(flat.ravel())
    save(img, paths["Normal"])
