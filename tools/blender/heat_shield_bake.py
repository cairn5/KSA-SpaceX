"""Bake the heat shield (tiles + under-seal/mortar, tools/blender/heat_shield.py) onto one light shell
mesh per part, for the game: the full tile geometry is ~1M vertices; a shell with baked colour,
roughness and normal map is ~100k.

Run inside Blender with the ship open (Cycles, GPU when set up):
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/heat_shield_bake.py").read(), ns)
    ns["build"]()      # shells + UVs, then bakes model/textures/KSAStarship_HeatShield<Part>_*.png

Each shell is the under-seal's surface, lifted to the tile tops wherever tiles lie under it (the margin
round the tiles stays flush on the hull), smart-UV unwrapped, and baked selected-to-active from the
tile and under-seal objects: rays from just above the shell find the tile tops, and in the gaps the
mortar or under-seal. The shells are objects "Heat shield bake (<part>)" in the not-exported
collection; export_glb.py exports them (and their texture sets) as each part's heat shield.
"""
import math
import os

import bpy
import numpy as np
from mathutils.kdtree import KDTree

COLL = "Heat shield (not exported)"
TILE_TOP = 0.004 + 0.035          # coating + tile thickness
AO_DISTANCE = 0.015               # ambient occlusion reach: just the tile gaps (a wider reach darkened a band
                                  # either side of every gap: the real shield's gaps are thin, low-contrast lines)
# The tiles sit snug and flush, so their own geometry gives the normal map nothing to show at the
# texture's resolution (body ~8 mm a texel). For the game the normal pass rounds each tile's rim down:
# CHAMFER of the way in from the rim (in "tile_edge" units, 0 centre .. 1 rim: ~1.5 cm on a 0.27 m tile),
# CHAMFER_DEPTH deep. The tile material in the .blend is left as it is.
CHAMFER = 0.06                    # ~0.7 cm (was 0.13, 4 mm deep: the cracks read too deep and dark)
CHAMFER_DEPTH = 0.0015
# Off: rounded rims read as deep dark cracks. The tiles' own slight unevenness (heat_shield.py's tile
# jitter: each tile tilted and raised a touch) gives the texture its life instead.
RIM_ROUNDING = False
# Instead, in the colour pass only, a thin dark border round each tile (BORDER of the way in from the rim,
# in "tile_edge" units: ~5 mm on a 0.27 m tile, less on the small ones), so the tile pattern reads
# without the deep look of rounded rims. The tile material in the .blend is left as it is.
BORDER = 0.045
BORDER_COLOR = (0.004, 0.004, 0.0045, 1.0)
TILE_MATERIAL = "KSAStarship_HeatTile"
PARTS = {   # part: (coating object, tiles object, texture size, flap object or None)
    "Body": ("Heat shield coating", "Heat shield tiles", 4096, None),
    "Nose": ("Heat shield coating", "Heat shield tiles", 4096, None),
    "FlapAft": ("Heat shield coating (Flap aft)", "Heat shield tiles (Flap aft)", 2048, "Flap aft"),
    "FlapForward": ("Heat shield coating (Flap forward)", "Heat shield tiles (Flap forward)", 2048, "Flap forward"),
}
BODY_TOP_X = 16.5
# The solid flap shrouds' cut faces and inside (loft.py DARK_SWATCH, the same squares): a matte dark square
# in UV space each part's shell leaves free, painted into its textures after the bake. part: (u, v) centre
DARK_SWATCH = {"Body": (0.52, 0.04), "Nose": (0.905, 0.04)}
DARK_SIZE = 0.015                 # half size, UV
DARK_COLOR = (0.012, 0.012, 0.013)   # linear: the under-seal's black
DARK_PBR = (0.6, 0.85, 0.0)          # AO, roughness, metal


def _evaluated(obj, mirror=False):
    mm = [] if mirror else [m for m in obj.modifiers if m.type == 'MIRROR']
    for m in mm:
        m.show_viewport = False
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
    for m in mm:
        m.show_viewport = True
    return me


def _material(part, size):
    name = f"KSAStarship_HeatShield{part}"
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m["ksa_texture_set"] = f"HeatShield{part}"
    m["ksa_texture_size"] = size
    m.use_nodes = True
    return m


def _shell(part):
    coat_name, tiles_name, size, flap = PARTS[part]
    coat, tiles = bpy.data.objects[coat_name], bpy.data.objects[tiles_name]
    me = _evaluated(coat)
    # the part's share (nose / body split by face centre)
    if flap is None:
        import bmesh
        bm = bmesh.new(); bm.from_mesh(me)
        nose = part == "Nose"
        bmesh.ops.delete(bm, geom=[f for f in bm.faces if (f.calc_center_median().x >= BODY_TOP_X) != nose], context='FACES')
        bm.to_mesh(me); bm.free()
    n = len(me.vertices)
    co = np.empty(n * 3, np.float32); me.vertices.foreach_get("co", co); co = co.reshape(n, 3)
    nrm = np.empty(n * 3, np.float32); me.vertices.foreach_get("normal", nrm); nrm = nrm.reshape(n, 3)
    # the surface is one consistent winding (a grid laid over the part), but may face in: turn it out
    if flap is None:
        out_dir = co * np.array([0.0, 1.0, 1.0], np.float32)          # away from the hull axis
    else:
        out_dir = co - co.mean(axis=0)                                  # away from the flap's middle
    if np.sum(np.einsum('ij,ij->i', nrm, out_dir)) < 0:
        me.flip_normals(); nrm = -nrm
    fill = me.attributes.get("fill")
    lifted = np.zeros(n, np.float32)
    if fill is not None:
        f = np.empty(n, np.float32); fill.data.foreach_get("value", f)
        lifted = np.where(f > 0.3, 0.035 - 0.001, 0.0) + 0.004            # as the coating group lifts it
    else:
        lifted[:] = 0.004
    # where tiles lie under it: a ray straight out from the under-seal meets a tile within a tile's
    # thickness (and a bit), or this point is already inside one
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree
    tm = _evaluated(tiles)
    tv = np.empty(len(tm.vertices) * 3, np.float32); tm.vertices.foreach_get("co", tv); tv = tv.reshape(-1, 3)
    bvh = BVHTree.FromPolygons([Vector(p) for p in tv], [tuple(p.vertices) for p in tm.polygons])
    bpy.data.meshes.remove(tm)
    base = co - nrm * lifted[:, None]                                    # the hull surface under this point
    # (or, under one of the 2 mm gaps between tiles, a tile wall within 3 mm at mid-tile height)
    mid = 0.004 + 0.0175
    tiled = np.array([bvh.ray_cast(Vector(b - n * 0.002), Vector(n), 0.06)[0] is not None
                      or bvh.find_nearest(Vector(b + n * mid), 0.003)[0] is not None
                      for b, n in zip(base, nrm)])
    target = np.where(tiled, TILE_TOP, lifted)
    co = co + nrm * (target - lifted)[:, None]
    me.vertices.foreach_set("co", co.ravel())
    # one material, smooth, no stale attributes
    for nm in [a.name for a in me.attributes if not a.name.startswith(".") and a.name not in ("position",)
               and a.domain != 'CORNER']:
        try:
            me.attributes.remove(me.attributes[nm])
        except Exception:
            pass
    me.materials.clear(); me.materials.append(_material(part, size))
    for p in me.polygons:
        p.material_index = 0
    me.shade_smooth()
    for uv in list(me.uv_layers):
        me.uv_layers.remove(uv)
    me.uv_layers.new(name="UVMap")
    me.update()
    name = f"Heat shield bake ({part})"
    o = bpy.data.objects.get(name)
    if o is None:
        o = bpy.data.objects.new(name, me)
        bpy.data.collections[COLL].objects.link(o)
    else:
        old = o.data; o.data = me
        if old.users == 0:
            bpy.data.meshes.remove(old)
    me.name = name
    if flap is not None:                                    # in the flap's own frame, as its coating is
        o.parent = bpy.data.objects[flap]; o.matrix_parent_inverse.identity(); o.matrix_basis.identity()
    else:
        o.parent = None; o.matrix_world.identity()
    return o


def _unwrap(o):
    bpy.ops.object.mode_set(mode='OBJECT') if bpy.context.object and bpy.context.object.mode != 'OBJECT' else None
    bpy.ops.object.select_all(action='DESELECT')
    o.hide_set(False); o.select_set(True); bpy.context.view_layer.objects.active = o
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(70), island_margin=0.003, area_weight=0.0, scale_to_bounds=False)
    bpy.ops.uv.pack_islands(margin=0.003, rotate=True)
    bpy.ops.object.mode_set(mode='OBJECT')


class _Chamfer:
    """While open, the tile material's BSDF normal is bumped down at each tile's rim."""
    def __enter__(self):
        self.m = bpy.data.materials.get(TILE_MATERIAL)
        self.nodes = []
        if self.m is None:
            return self
        nt = self.m.node_tree
        bs = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
        self.was = bs.inputs['Normal'].links[0].from_socket if bs.inputs['Normal'].is_linked else None
        at = nt.nodes.new('ShaderNodeAttribute'); at.attribute_type = 'GEOMETRY'; at.attribute_name = "tile_edge"
        mr = nt.nodes.new('ShaderNodeMapRange'); mr.interpolation_type = 'SMOOTHSTEP'
        nt.links.new(at.outputs['Fac'], mr.inputs[0])
        mr.inputs[1].default_value = 1.0; mr.inputs[2].default_value = 1.0 - CHAMFER     # 0 at the rim, 1 inside
        bump = nt.nodes.new('ShaderNodeBump')
        bump.inputs['Strength'].default_value = 1.0; bump.inputs['Distance'].default_value = CHAMFER_DEPTH
        nt.links.new(mr.outputs[0], bump.inputs['Height'])
        if self.was is not None:
            nt.links.new(self.was, bump.inputs['Normal'])
        nt.links.new(bump.outputs[0], bs.inputs['Normal'])
        self.bs, self.nodes = bs, [at, mr, bump]
        return self

    def __exit__(self, *exc):
        if not self.nodes:
            return
        nt = self.m.node_tree
        for n in self.nodes:
            nt.nodes.remove(n)
        if self.was is not None:
            nt.links.new(self.was, self.bs.inputs['Normal'])


class _Border:
    """While open, the tile material's base colour goes near-black in a thin band at each tile's rim."""
    def __enter__(self):
        self.m = bpy.data.materials.get(TILE_MATERIAL)
        self.nodes = []
        if self.m is None:
            return self
        nt = self.m.node_tree
        bs = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
        src = bs.inputs['Base Color']
        self.was = src.links[0].from_socket if src.is_linked else None
        at = nt.nodes.new('ShaderNodeAttribute'); at.attribute_type = 'GEOMETRY'; at.attribute_name = "tile_edge"
        mr = nt.nodes.new('ShaderNodeMapRange'); mr.interpolation_type = 'SMOOTHSTEP'
        nt.links.new(at.outputs['Fac'], mr.inputs[0])
        mr.inputs[1].default_value = 1.0 - BORDER; mr.inputs[2].default_value = 1.0 - BORDER * 0.4   # 1 at the rim
        mix = nt.nodes.new('ShaderNodeMix'); mix.data_type = 'RGBA'
        nt.links.new(mr.outputs[0], mix.inputs[0])
        if self.was is not None:
            nt.links.new(self.was, mix.inputs[6])
        else:
            mix.inputs[6].default_value = src.default_value
        mix.inputs[7].default_value = BORDER_COLOR
        nt.links.new(mix.outputs[2], src)
        self.bs, self.nodes, self.default = bs, [at, mr, mix], tuple(src.default_value)
        return self

    def __exit__(self, *exc):
        if not self.nodes:
            return
        nt = self.m.node_tree
        for n in self.nodes:
            nt.nodes.remove(n)
        if self.was is not None:
            nt.links.new(self.was, self.bs.inputs['Base Color'])


def _bake_pass(low, highs, img, kind, channel):
    """kind 'EMIT' with each high material's `channel` routed to emission, 'NORMAL', or 'AO'."""
    sc = bpy.context.scene
    rewired = []
    if kind == 'EMIT':
        dg = bpy.context.evaluated_depsgraph_get()
        for h in highs:
            # geometry nodes set these materials on the geometry, not in the object's slots
            for m in [x.original if x is not None else None for x in h.evaluated_get(dg).data.materials]:
                if m is None or any(r[0] is m for r in rewired):
                    continue
                nt = m.node_tree
                bs = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
                out = next(n for n in nt.nodes if n.type == 'OUTPUT_MATERIAL' and n.is_active_output)
                was = out.inputs['Surface'].links[0].from_socket
                emit = nt.nodes.new('ShaderNodeEmission')
                if channel == "colour":
                    src = bs.inputs['Base Color']
                    if src.is_linked:
                        nt.links.new(src.links[0].from_socket, emit.inputs['Color'])
                    else:
                        emit.inputs['Color'].default_value = src.default_value
                    extra = None
                else:                                                   # (AO 1, roughness, metal 0)
                    extra = nt.nodes.new('ShaderNodeCombineColor'); extra.inputs[0].default_value = 1.0
                    r = bs.inputs['Roughness']
                    if r.is_linked:
                        nt.links.new(r.links[0].from_socket, extra.inputs[1])
                    else:
                        extra.inputs[1].default_value = r.default_value
                    extra.inputs[2].default_value = 0.0
                    nt.links.new(extra.outputs[0], emit.inputs['Color'])
                nt.links.new(emit.outputs[0], out.inputs['Surface'])
                rewired.append((m, out, was, emit, extra))
    lm = low.data.materials[0]; lnt = lm.node_tree
    tex = lnt.nodes.new('ShaderNodeTexImage'); tex.image = img
    for nd in lnt.nodes:
        nd.select = False
    tex.select = True; lnt.nodes.active = tex
    bpy.ops.object.select_all(action='DESELECT')
    for h in highs:
        h.hide_set(False); h.select_set(True)
    low.hide_render = False                                   # baking needs it renderable
    for h in highs:
        h.hide_render = False
    low.hide_set(False); low.select_set(True); bpy.context.view_layer.objects.active = low
    b = sc.render.bake
    b.use_selected_to_active = True; b.cage_extrusion = 0.01; b.max_ray_distance = 0.12
    b.margin = 8; b.use_clear = True; b.normal_space = 'TANGENT'
    # for AO the shell (at the tile tops) must not shade the gaps under it
    rays = ("visible_camera", "visible_diffuse", "visible_glossy", "visible_transmission", "visible_shadow")
    kept_rays = {r: getattr(low, r) for r in rays}
    kept_dist = sc.world.light_settings.distance if sc.world else None
    if kind == 'AO':
        for r in rays:
            setattr(low, r, False)
        if sc.world:
            sc.world.light_settings.distance = AO_DISTANCE
    try:
        bpy.ops.object.bake(type=kind)
    finally:
        for r, v in kept_rays.items():
            setattr(low, r, v)
        if kept_dist is not None:
            sc.world.light_settings.distance = kept_dist
        b.use_selected_to_active = False
        lnt.nodes.remove(tex)
        for m, out, was, emit, extra in rewired:
            nt = m.node_tree
            nt.links.new(was, out.inputs['Surface'])
            nt.nodes.remove(emit)
            if extra is not None:
                nt.nodes.remove(extra)


def bake(part, samples=4, ao_samples=32):
    coat_name, tiles_name, size, _ = PARTS[part]
    low = bpy.data.objects[f"Heat shield bake ({part})"]
    highs = [bpy.data.objects[tiles_name], bpy.data.objects[coat_name]]
    sc = bpy.context.scene
    keep = (sc.render.engine, sc.cycles.samples, sc.cycles.device, sc.cycles.use_denoising)
    sc.render.engine = 'CYCLES'; sc.cycles.samples = samples; sc.cycles.use_denoising = False
    try:
        prefs = bpy.context.preferences.addons['cycles'].preferences
        prefs.compute_device_type = 'OPTIX'; prefs.get_devices(); sc.cycles.device = 'GPU'
    except Exception:
        sc.cycles.device = 'CPU'
    textures = bpy.path.abspath("//textures")
    written = []
    ao = None
    try:
        for kind_name, cs, kind, channel in (("AO", 'Non-Color', 'AO', None),
                                             ("Diffuse", 'sRGB', 'EMIT', "colour"), ("PBR", 'Non-Color', 'EMIT', "pbr"),
                                             ("Normal", 'Non-Color', 'NORMAL', None)):
            img = bpy.data.images.new(f"_hsb_{part}_{kind_name}", size, size, alpha=False)
            img.colorspace_settings.name = cs
            if kind == 'AO':
                sc.cycles.samples = max(samples, ao_samples)
            if kind == 'NORMAL' and RIM_ROUNDING:
                with _Chamfer():
                    _bake_pass(low, highs, img, kind, channel)
            elif kind_name == "Diffuse" and BORDER > 0:
                with _Border():
                    _bake_pass(low, highs, img, kind, channel)
            else:
                _bake_pass(low, highs, img, kind, channel)
            sc.cycles.samples = samples
            if kind == 'AO':                          # kept for the PBR texture's R channel
                ao = np.empty(size * size * 4, np.float32); img.pixels.foreach_get(ao)
                ao = ao.reshape(-1, 4)[:, 0].copy()
                bpy.data.images.remove(img)
                continue
            if kind_name == "PBR" and ao is not None:
                px = np.empty(size * size * 4, np.float32); img.pixels.foreach_get(px)
                px = px.reshape(-1, 4); px[:, 0] = ao; img.pixels.foreach_set(px.ravel())
            path = os.path.join(textures, f"KSAStarship_HeatShield{part}_{kind_name}.png")
            img.filepath_raw = path; img.file_format = 'PNG'; img.save()
            bpy.data.images.remove(img)
            written.append(os.path.basename(path))
    finally:
        sc.render.engine, sc.cycles.samples, sc.cycles.device, sc.cycles.use_denoising = keep
        low.hide_set(True); low.hide_render = True
    return written


def paint_dark_swatch(part):
    """DARK_SWATCH[part] painted into the part's saved textures: colour, PBR, a flat normal."""
    if part not in DARK_SWATCH:
        return []
    cu, cv = DARK_SWATCH[part]
    done = []
    for kind, value in (("Diffuse", DARK_COLOR), ("PBR", DARK_PBR), ("Normal", (0.5, 0.5, 1.0))):
        path = os.path.join(bpy.path.abspath("//textures"), f"KSAStarship_HeatShield{part}_{kind}.png")
        img = bpy.data.images.load(path, check_existing=False)
        img.colorspace_settings.name = 'sRGB' if kind == "Diffuse" else 'Non-Color'
        w, h = img.size
        px = np.empty(w * h * 4, np.float32); img.pixels.foreach_get(px)
        px = px.reshape(h, w, 4)
        x0, x1 = int((cu - DARK_SIZE) * w), int(math.ceil((cu + DARK_SIZE) * w))
        y0, y1 = int((cv - DARK_SIZE) * h), int(math.ceil((cv + DARK_SIZE) * h))
        if kind == "Diffuse":                         # a byte image's pixels are as stored: sRGB-encoded
            value = tuple(1.055 * c ** (1 / 2.4) - 0.055 if c > 0.0031308 else 12.92 * c for c in value)
        px[y0:y1, x0:x1, :3] = value
        img.pixels.foreach_set(px.ravel())
        img.filepath_raw = path; img.file_format = 'PNG'; img.save()
        bpy.data.images.remove(img)
        done.append(os.path.basename(path))
    return done


def build(parts=tuple(PARTS), do_bake=True):
    out = {}
    for part in parts:
        o = _shell(part)
        _unwrap(o)
        out[part] = {"verts": len(o.data.vertices)}
        if do_bake:
            out[part]["files"] = bake(part)
            paint_dark_swatch(part)
        o.hide_set(True); o.hide_render = True
    return out
