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
# The lip: where the tiles end the shell is cut along their edge (its grid refined there to LIP_STEP, the cut
# found to ~1 mm along each crossing edge) and steps down in a vertical wall, the tiles' own thickness,
# instead of sloping across a grid cell
LIP_STEP = 0.04                   # m: the grid near the tiles' edge is refined to about this (was 0.015: the
                                  # cut is found to ~1 mm on every crossing edge whatever the step, and the
                                  # shield's edges are straight in the hull map, so the finer grid only added
                                  # triangles)
# A cut that lands within LIP_SNAP of a grid vertex (fraction of the crossing edge) moves that vertex onto the
# lip instead of splitting the edge beside it, which left a strip of sliver faces along the lip
LIP_SNAP = 0.25
# The flap coatings are a uniform 20 mm grid (heat_shield.py "Grid Step", fine enough for the edge's curve).
# On the flat underside the shell needs none of that: there its cells are merged 2^FLAP_FLAT_ITER a side
# (20 mm -> 80 mm), from FLAP_FLAT_MARGIN inside where the edge starts curving (the coating's "d_out" <
# -(bevel radius + margin)); the edge band keeps the 20 mm grid, and the coarse cells meet it without T-joints
FLAP_FLAT_ITER = 2
FLAP_FLAT_MARGIN = 0.05
# The texture keeps a strip free for the shrouds' dark swatch: every unwrap is squeezed into U < UV_U_MAX
UV_U_MAX = 0.955
# The solid flap shrouds' cut faces and inside (loft.py DARK_SWATCH, the same squares): a matte dark square
# in UV space each part's shell leaves free, painted into its textures after the bake. part: (u, v) centre
DARK_SWATCH = {"Body": (0.978, 0.5), "Nose": (0.978, 0.5)}     # in the strip UV_U_MAX leaves free
DARK_SIZE = 0.015                 # half size, UV
DARK_COLOR = (0.012, 0.012, 0.013)   # linear: the under-seal's black
DARK_PBR = (0.6, 0.85, 0.0)          # AO, roughness, metal


class _TilesOn:
    """While open, the tile and coating objects' modifiers show in the viewport, whatever loft.py's
    "Shroud editing" checkbox says (it switches the hull tiles off; shells and bakes need them)."""
    def __enter__(self):
        self.kept = []
        for o in bpy.data.objects:
            if not o.name.startswith(("Heat shield tiles", "Heat shield coating")):
                continue
            for m in o.modifiers:
                fc = o.animation_data.drivers.find(f'modifiers["{m.name}"].show_viewport') if o.animation_data else None
                self.kept.append((m, m.show_viewport, fc, fc.mute if fc else None))
                if fc:
                    fc.mute = True
                m.show_viewport = True
        bpy.context.view_layer.update()
        return self

    def __exit__(self, *exc):
        for m, shown, fc, muted in self.kept:
            m.show_viewport = shown
            if fc:
                fc.mute = muted
        bpy.context.view_layer.update()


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
    lip_edges = _lip(me, lifted, bvh, mid, skip_x=BODY_TOP_X if flap is None else None,
                     coarsen=_bevel_radius(coat) if flap is not None else None)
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
    # the lip's top and bottom edges sharp: the wall shades flat, the surfaces either side stay smooth
    sharp = me.attributes.get("sharp_edge") or me.attributes.new("sharp_edge", 'BOOLEAN', 'EDGE')
    flags = np.zeros(len(me.edges), bool); flags[list(lip_edges)] = True
    sharp.data.foreach_set("value", flags)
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


def _bevel_radius(coat):
    """A flap coating's "Bevel Radius" input (where its edge starts curving, inside the outline)."""
    mod = next((m for m in coat.modifiers if m.type == 'NODES'), None)
    if mod is None:
        return None
    return next((getattr(mod.properties.inputs, it.identifier).value for it in mod.node_group.interface.items_tree
                 if it.item_type == 'SOCKET' and it.in_out == 'INPUT' and it.name == "Bevel Radius"), None)


def _coarsen_flat(bm, rb, cls):
    """A flap coating's grid (bmesh, with its "d_out" layer; cls: each vertex tiled or not) -> coarser on the
    flat underside, in place: well inside where the edge starts curving (d_out < -(rb + FLAP_FLAT_MARGIN)), and
    clear of any untiled spot or fill, every 2^FLAP_FLAT_ITER x 2^FLAP_FLAT_ITER block of cells becomes one (the vertices
    inside it dissolved, then those left mid-side with both neighbours gone); the edge band is left as it is."""
    import bmesh
    lay = bm.verts.layers.float.get("d_out")
    if lay is None or rb is None or FLAP_FLAT_ITER <= 0:
        return 0
    k = 2 ** FLAP_FLAT_ITER
    # untiled spots and the coating's fill (lifted flush with the tile tops: its steep sides tilt the normals the
    # shell is lifted along) keep the fine grid, with two coarse cells round them, so the shell there is as it was
    lift = bm.verts.layers.float.get("_lift")
    near = {v for v in bm.verts if not cls[v] or v[lift] > 0.0045}
    ring = set(near)
    for _ in range(2 * k):
        ring = {o for v in ring for e in v.link_edges for o in (e.other_vert(v),) if o not in near}
        near |= ring
    flat = [v for v in bm.verts if v[lay] < -(rb + FLAP_FLAT_MARGIN) and not v.is_boundary and v not in near]
    if not flat:
        return 0
    # on the underside the grid is still the flap-plane lattice (local x, y as laid out): its indices
    xy = np.array([(v.co.x, v.co.y) for v in flat])
    step = np.array([np.median([abs(e.verts[0].co[a] - e.verts[1].co[a]) for v in flat[:2000] for e in v.link_edges
                                if abs(e.verts[0].co[a] - e.verts[1].co[a]) > 1e-5]) for a in (0, 1)])
    ij = np.rint((xy - xy.min(axis=0)) / step).astype(np.int64)
    inner = [v for v, (i, j) in zip(flat, ij) if i % k and j % k]
    bmesh.ops.dissolve_verts(bm, verts=inner)
    side = [v for v, (i, j) in zip(flat, ij) if bool(i % k) != bool(j % k) and v.is_valid and len(v.link_edges) == 2]
    bmesh.ops.dissolve_verts(bm, verts=side)
    return len(inner) + len(side)


def _lip(me, lifted, bvh, mid, skip_x=None, coarsen=None):
    """me (the under-seal surface, normals out; lifted: each vertex's height off the hull) -> the shell, in
    place: lifted to the tile tops where tiles lie under it, cut along the tiles' edge with a vertical wall
    there, and a wall down to the steel from its open edges where they're raised (skip_x: not at that X, where
    the body's and nose's shells meet). coarsen: a flap's bevel radius, to coarsen its flat underside first
    (_coarsen_flat). Returns the indices of the walls' top and bottom edges."""
    import bmesh
    from mathutils import Vector
    bm = bmesh.new(); bm.from_mesh(me)
    bm.verts.ensure_lookup_table()
    lay = bm.verts.layers.float.new("_lift")
    for v, h in zip(bm.verts, lifted):
        v[lay] = float(h)
    bm.normal_update()

    def tiled_at(co, n, h):
        b = co - n * h                                           # the hull under it
        return (bvh.ray_cast(b - n * 0.002, n, 0.06)[0] is not None
                or bvh.find_nearest(b + n * mid, 0.003)[0] is not None)

    cls = {}

    def classify(vs):
        for v in vs:
            cls[v] = tiled_at(v.co, v.normal, v[lay])

    classify(bm.verts)
    if coarsen is not None:
        _coarsen_flat(bm, coarsen, cls)
        bm.normal_update()
    # refine the grid where it crosses the tiles' edge, down to LIP_STEP
    for _ in range(6):
        mixed = [e for e in bm.edges if cls[e.verts[0]] != cls[e.verts[1]] and e.calc_length() > LIP_STEP]
        if not mixed:
            break
        edges = {e2 for e in mixed for f in e.link_faces for e2 in f.edges}
        bmesh.ops.subdivide_edges(bm, edges=list(edges), cuts=1, use_grid_fill=True)
        bm.normal_update()
        classify([v for v in bm.verts if v not in cls])

    # cut every crossing edge where the tiles end (bisection), and split the faces along the cuts
    cut = set()
    crossings = []
    for e in [e for e in bm.edges if cls[e.verts[0]] != cls[e.verts[1]]]:
        a, b = e.verts if cls[e.verts[0]] else (e.verts[1], e.verts[0])          # a tiled, b not
        pa, pb, na, nb, ha, hb = a.co.copy(), b.co.copy(), a.normal.copy(), b.normal.copy(), a[lay], b[lay]
        lo, hi = 0.0, 1.0
        for _ in range(10):
            t = (lo + hi) / 2
            n = (na.lerp(nb, t)).normalized()
            if tiled_at(pa.lerp(pb, t), n, ha + (hb - ha) * t):
                lo = t
            else:
                hi = t
        crossings.append((e, a, b, (lo + hi) / 2))
    # a grid vertex whose every crossing lies within LIP_SNAP of it moves onto the nearest of them (its own
    # crossing edges then need no split): no sliver strip beside the lip. Never both ends of one edge (the
    # other end is then >= 1 - LIP_SNAP from that crossing), never an open edge's vertex (the outline stays)
    near = {}                                     # vertex -> [(fraction from it, point, lift)]
    for e, a, b, t in crossings:
        p, h = a.co.lerp(b.co, t), a[lay] + (b[lay] - a[lay]) * t
        near.setdefault(a, []).append((t, p, h)); near.setdefault(b, []).append((1.0 - t, p, h))
    snapped = {v: min(cs, key=lambda c: c[0]) for v, cs in near.items()
               if not v.is_boundary and max(c[0] for c in cs) < min(LIP_SNAP, 0.5)}
    for v, (_, p, h) in snapped.items():
        v.co = p; v[lay] = h
        cls[v] = None; cut.add(v)
    for e, a, b, t in crossings:
        if a in snapped or b in snapped:
            continue
        pa, pb, ha, hb = a.co.copy(), b.co.copy(), a[lay], b[lay]
        _, v = bmesh.utils.edge_split(e, a, t)
        v.co = pa.lerp(pb, t); v[lay] = ha + (hb - ha) * t
        cls[v] = None; cut.add(v)
    for f in list(bm.faces):
        loop = [l.vert for l in f.loops]
        cv = [v for v in loop if v in cut]
        if len(cv) < 2:
            continue
        # cut vertices alternate tiled/untiled arcs round the face: join each to the next, keeping the
        # untiled arcs as their own faces
        idx = [i for i, v in enumerate(loop) if v in cut]
        pairs = []
        for k in range(len(idx)):
            i, j = idx[k], idx[(k + 1) % len(idx)]
            arc = [loop[(i + m) % len(loop)] for m in range(1, (j - i) % len(loop))]
            if arc and not any(cls[v] for v in arc):
                pairs.append((loop[i], loop[j]))
        for va, vb in pairs:
            if bm.edges.get((va, vb)) is None:
                try:
                    bmesh.ops.connect_verts(bm, verts=[va, vb])
                except Exception:
                    pass
    bm.normal_update()
    # each face's side: tiled or not (its vertices off the cut agree)
    fcls = {}
    for f in bm.faces:
        sides = [cls[v] for v in f.verts if v not in cut]
        fcls[f] = bool(sides) and sum(sides) * 2 >= len(sides)
    # the cut's edges: between a tiled and an untiled face
    cut_edges = [e for e in bm.edges if len(e.link_faces) == 2 and fcls[e.link_faces[0]] != fcls[e.link_faces[1]]]
    key = lambda v: (round(v.co.x, 6), round(v.co.y, 6), round(v.co.z, 6))
    pairs = [(key(e.verts[0]), key(e.verts[1])) for e in cut_edges]
    normal_at = {key(v): v.normal.copy() for e in cut_edges for v in e.verts}
    bmesh.ops.split_edges(bm, edges=cut_edges)
    # lift: tiled side to the tile tops, the rest stays at its own height
    side_of = {}
    for v in bm.verts:
        fs = [fcls[f] for f in v.link_faces if f in fcls]
        tiled = any(fs) if v in cut or cls.get(v) is None else cls[v]
        side_of[v] = tiled
    copies = {}
    n_of, h_of = {}, {}
    for v in bm.verts:
        n = normal_at.get(key(v), v.normal).copy()
        if v in cut or cls.get(v) is None:
            copies.setdefault(key(v), []).append(v)
        target = TILE_TOP if side_of[v] else v[lay]
        v.co = v.co + n * (target - v[lay])
        n_of[v], h_of[v] = n, target
    # the wall: a quad between the two copies of each cut edge, facing away from the tiles
    wall_edges = []
    for ka, kb in pairs:
        ca, cb = copies.get(ka, []), copies.get(kb, [])
        ta = next((v for v in ca if side_of[v]), None); ua = next((v for v in ca if not side_of[v]), None)
        tb = next((v for v in cb if side_of[v]), None); ub = next((v for v in cb if not side_of[v]), None)
        if None in (ta, ua, tb, ub):
            continue
        try:
            f = bm.faces.new((ta, tb, ub, ua))
        except ValueError:
            continue
        f.normal_update()
        # away from the tiles: towards the untiled face beside its bottom edge
        e_low = bm.edges.get((ua, ub))
        out = [g for g in (e_low.link_faces if e_low else []) if g is not f]
        if out:
            d = out[0].calc_center_median() - f.calc_center_median()
            if f.normal.dot(d) < 0:
                f.normal_flip()
        top = bm.edges.get((ta, tb))
        wall_edges += [e for e in (top, e_low) if e is not None]
    # open edges that are raised: a wall down to the steel (2 mm into it)
    down = {}
    for e in [e for e in bm.edges if e.is_boundary]:
        a, b = e.verts
        if min(h_of.get(a, 0.0), h_of.get(b, 0.0)) < 0.01:
            continue
        mx = (a.co.x + b.co.x) / 2
        if skip_x is not None and abs(mx - skip_x) < 0.25:
            continue
        for v in (a, b):
            if v not in down:
                down[v] = bm.verts.new(v.co - n_of[v] * (h_of[v] + 0.002))
        try:
            f = bm.faces.new((a, b, down[b], down[a]))
        except ValueError:
            continue
        f.normal_update()
        inner = e.link_faces[0] if e.link_faces[0] is not f else (e.link_faces[1] if len(e.link_faces) > 1 else None)
        if inner is not None:
            d = f.calc_center_median() - inner.calc_center_median()
            if f.normal.dot(d) < 0:
                f.normal_flip()
        wall_edges += [e, bm.edges.get((down[a], down[b]))]
    wall_edges = [e for e in wall_edges if e is not None]
    bm.verts.layers.float.remove(lay)
    bm.edges.index_update()
    lip = {e.index for e in wall_edges}
    bm.to_mesh(me); bm.free()
    me.update()
    return lip


def _unwrap(o):
    bpy.ops.object.mode_set(mode='OBJECT') if bpy.context.object and bpy.context.object.mode != 'OBJECT' else None
    bpy.ops.object.select_all(action='DESELECT')
    o.hide_set(False); o.select_set(True); bpy.context.view_layer.objects.active = o
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(70), island_margin=0.003, area_weight=0.0, scale_to_bounds=False)
    bpy.ops.uv.pack_islands(margin=0.003, rotate=True)
    bpy.ops.object.mode_set(mode='OBJECT')
    uv = o.data.uv_layers.active.data                     # the strip past UV_U_MAX left free (DARK_SWATCH)
    a = np.empty(len(uv) * 2, np.float32); uv.foreach_get("uv", a); a[0::2] *= UV_U_MAX; uv.foreach_set("uv", a)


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
    with _TilesOn():
        return _bake(part, samples, ao_samples)


def _bake(part, samples=4, ao_samples=32):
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
        with _TilesOn():
            o = _shell(part)
        _unwrap(o)
        out[part] = {"verts": len(o.data.vertices)}
        if do_bake:
            out[part]["files"] = bake(part)
            paint_dark_swatch(part)
        o.hide_set(True); o.hide_render = True
    return out
