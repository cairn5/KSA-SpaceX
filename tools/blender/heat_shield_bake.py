"""Bake the heat shield (tiles + under-seal/mortar, tools/blender/heat_shield.py) onto one light shell
mesh per part, for the game: the full tile geometry is ~1M vertices; a shell with baked colour,
roughness and normal map is ~100k.

Run inside Blender with the ship open (Cycles, GPU when set up):
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/heat_shield_bake.py").read(), ns)
    ns["build"]()      # shells + UVs, then bakes model/textures/KSAStarship_HeatShield<Part>_*.png

Each shell is the part's own surface (the hull's facets; a flap's own mesh), cut along the tiles' edge and lifted
to the tile tops wherever tiles lie on it (the under-seal margin round the tiles stays flush on the hull, a wall
steps down where the tiles end): SIMPLE_SHELLS, a few hundred to ~10k triangles a part. (SIMPLE_SHELLS = False:
the old path, the under-seal's own fine grid lifted the same way.) It is smart-UV unwrapped (its walls on the dark
swatch), and baked selected-to-active from the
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
DARK_SWATCH = {"Body": (0.978, 0.5), "Nose": (0.978, 0.5),      # in the strip UV_U_MAX leaves free
               "FlapAft": (0.978, 0.5), "FlapForward": (0.978, 0.5)}   # (the flaps': their shells' walls only)
DARK_SIZE = 0.015                 # half size, UV
DARK_COLOR = (0.012, 0.012, 0.013)   # linear: the under-seal's black
DARK_PBR = (0.6, 0.85, 0.0)          # AO, roughness, metal
# Simple shells: the old path lifts the under-seal's own grid (~50-100k triangles a part, most of it a fine grid
# on surfaces that are flat or a plain cylinder). SIMPLE_SHELLS builds each shell instead on the part's own
# surface (the hull's facets, its rings thinned where the profile runs straight to within RING_TOL; a flap's own
# mesh), cut along the tiles' edge and the under-seal's outline (taken from the old path's shell, simplified to
# within SHELL_TOL) and lifted along the surface's normal: TILE_TOP where tiles lie, COAT on the under-seal
# margin, with a vertical wall where the tiles end. Hundreds of triangles a part instead of tens of thousands;
# the bake still reads the full tiles and under-seal. False: the old path, as it was.
SIMPLE_SHELLS = True
SHELL_TOL = 0.004                 # m: the tiles' edge and the outline kept to within this (half a body texel: finer
                                  # is only the tiles' few-mm jitter where their rows end untrimmed)
RING_TOL = 0.001                  # m: a hull ring is dropped where the profile runs straight to within this
COAT = 0.004                      # the under-seal's height off the steel
# Each piece of the cut surface takes the class (tiled, margin, bare) of its region, the faces the lines enclose,
# by an area-weighted ray vote; a region with no class above REGION_PURITY of its rays (a line missing round it)
# leaves each face its own vote, and says so
REGION_PURITY = 0.75
# Line ends (not on the base's edge) closer than this are joined; a lone end goes onto the nearest line within it
END_TOL = 0.03
# A vertex lifts along the mean of every face round it where those faces' normals are all within ~30 deg (a smooth
# surface); across a sharper edge, along its classed faces' only
SMOOTH_DOT = 0.866
HULLS = {"Body": "Body shell", "Nose": "Nose shell"}
# A Body/Nose simple shell's faces lie flat on the hull's facets, so its smooth normals were each facet's own, but
# the tiles' sides stand along the hull's smooth normal (radial on the body), up to 2.8 deg off a facet's normal.
# The bake's rays (along the shell's normals) then grazed the tiles' sides in the gaps that run along the hull, and
# where a texel column lined up with a side, a whole row of gaps baked a side's normal: thick black dashes along
# the hull (-15, -16.5, -22.5 deg). HULL_NORMALS gives the shell the hull's smooth normal at every corner (the walls
# keep their own, flat): the rays go down the gaps as the tiles stand, as the old path's fine grid's did
HULL_NORMALS = True
# The shell's walls (where the tiles end) take the dark swatch (DARK_SWATCH: the under-seal's matte black), not a
# bake: rays from a 35 mm wall smear the tile sides and the under-seal into streaks
WALL_SWATCH = True
# Texels no face covers stay black after a bake; with the mip chain the game builds, that black creeps in along
# every UV seam (the bake's 8 px margin is gone by the fourth level down) and draws dark lines along the shell
# from a distance. FILL_EMPTY fills them from the texels round them (push-pull) before saving.
FILL_EMPTY = True
# The under-seal (KSAStarship_TileCoating) is laid in sheets, each a slightly different black, with faint seams:
# too subtle to see in the .blend, but the bake turned the margin band into a row of darker and lighter blocks
# along the shield's edges. UNDERSEAL_PLAIN bakes it as one flat black (DARK_COLOR, DARK_PBR's roughness, no seam
# bump), as the walls and shrouds wear it. The material in the .blend is left as it is.
UNDERSEAL_PLAIN = True
COAT_MATERIAL = "KSAStarship_TileCoating"
# The body's shell is 33 m long and ~16 m round: unwrapped whole, its long strips pack into a square badly. It is
# cut across here for the unwrap (its islands end there; the mesh is welded again after)
UV_CUT_X = {"Body": (0.0,)}
# The bake's rays start this far out from a simple shell: its triangles are large, and where the tiles climb onto a
# flap shroud they stand up to ~2 cm above the shell between its vertices (the old path's fine grid needed 1 cm)
CAGE = 0.03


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
    """The part's shell object: SIMPLE_SHELLS's (_simple_shell), else the old path's (the under-seal's grid,
    _lip, _coarsen_flat)."""
    if SIMPLE_SHELLS:
        me, sharp, walls = _simple_shell(part)
        return _finish(part, me, sharp, walls)
    me, lip_edges = _fine_shell(part)
    return _finish(part, me, lip_edges)


def _fine_shell(part):
    """The old path's shell mesh (the under-seal's own grid, lifted to the tile tops where tiles lie under it,
    cut along their edge with a wall): (mesh, its wall edges). In the part's frame (ship; a flap's own)."""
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
    return me, lip_edges


def _finish(part, me, lip_edges, walls=()):
    """me -> the part's shell object "Heat shield bake (<part>)": one material, smooth with lip_edges sharp, a
    fresh UVMap; walls (face indices) flagged "_hs_wall" for _unwrap."""
    size, flap = PARTS[part][2], PARTS[part][3]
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
    if len(walls):
        wf = np.zeros(len(me.polygons), bool); wf[list(walls)] = True
        me.attributes.new("_hs_wall", 'BOOLEAN', 'FACE').data.foreach_set("value", wf)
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


_DEBUG = {}                       # the last _simple_shell's lines and lost walks, for a look


def _dp(pts, tol):
    """Douglas-Peucker: the indices of pts (Vectors) kept, ends always."""
    if len(pts) < 3:
        return list(range(len(pts)))
    a, b = pts[0], pts[-1]
    ab = b - a
    L = ab.length
    best, bi = -1.0, 0
    for i in range(1, len(pts) - 1):
        d = (ab.cross(pts[i] - a)).length / L if L > 1e-9 else (pts[i] - a).length
        if d > best:
            best, bi = d, i
    if best <= tol:
        return [0, len(pts) - 1]
    left = _dp(pts[:bi + 1], tol)
    right = _dp(pts[bi:], tol)
    return left + [bi + i for i in right[1:]]


def _hull_base(part):
    """Body/Nose: the hull's surface (ship frame): its own segments round, its rings along the part (thinned where
    the profile runs straight to within RING_TOL), and a fan to the nose's point. Its facets stay quads (each is
    flat: two rings' points at the same two angles): cut along a 33 m diagonal, the tiles' edge crossed the
    diagonal at a few degrees and the cut left 1-2 mm slivers all along it, which the ray vote missed."""
    import bmesh
    from mathutils import Vector
    hull = bpy.data.objects[HULLS[part]]
    me = _evaluated(hull, True)
    me.transform(hull.matrix_world)
    co = np.empty(len(me.vertices) * 3); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3)
    bpy.data.meshes.remove(me)
    r = np.hypot(co[:, 1], co[:, 2])
    on = r > 0.01 * r.max()
    xs = np.unique(np.round(co[on, 0], 4))
    # (the outer ring at each x: the body's aft end also has an inner one, a step in)
    prof = [Vector((x, r[on][np.abs(co[on, 0] - x) < 2e-4].max(), 0.0)) for x in xs]
    first = on & (np.abs(co[:, 0] - xs[0]) < 2e-4) & (r > prof[0].y - 1e-4)
    ang = np.sort(np.arctan2(co[first, 2], co[first, 1]))
    ang = ang[np.r_[True, np.diff(ang) > 1e-5]]
    keep = _dp(prof, RING_TOL)
    tip = co[np.argmax(co[:, 0])]
    bm = bmesh.new()
    rings = []
    for i in keep:
        x, rr = prof[i].x, prof[i].y
        rings.append([bm.verts.new((x, rr * math.cos(a), rr * math.sin(a))) for a in ang])
    n = len(ang)
    for ra, rb in zip(rings, rings[1:]):
        for j in range(n):
            bm.faces.new((ra[j], ra[(j + 1) % n], rb[(j + 1) % n], rb[j]))
    if tip[0] > xs[-1] + 1e-4 and math.hypot(tip[1], tip[2]) < 0.01 * r.max():
        apex = bm.verts.new((tip[0], 0.0, 0.0))
        for j in range(n):
            bm.faces.new((rings[-1][j], rings[-1][(j + 1) % n], apex))
    bm.normal_update()
    for f in bm.faces:                                    # outward
        c = f.calc_center_median()
        out = Vector((0.0, c.y, c.z)) if math.hypot(c.y, c.z) > 1e-3 else Vector((1.0, 0.0, 0.0))
        if f.normal.dot(out) < 0:
            f.normal_flip()
    bm.normal_update()
    return bm, {"hull_rings": len(xs), "base_rings": len(keep), "segments": n}


def _hull_normal_fn(part):
    """Body/Nose: p (ship frame) -> the hull's smooth normal there (its profile's, round the ship's axis; each ring's
    the mean of the two profile segments either side, as a smooth-shaded hull of quads has it, in between lerped)."""
    from mathutils import Vector
    hull = bpy.data.objects[HULLS[part]]
    me = _evaluated(hull, True)
    me.transform(hull.matrix_world)
    co = np.empty(len(me.vertices) * 3); me.vertices.foreach_get("co", co); co = co.reshape(-1, 3)
    bpy.data.meshes.remove(me)
    r = np.hypot(co[:, 1], co[:, 2])
    on = r > 0.01 * r.max()
    xs = np.unique(np.round(co[on, 0], 4))
    rs = np.array([r[on][np.abs(co[on, 0] - x) < 2e-4].max() for x in xs])
    tip = co[np.argmax(co[:, 0])]
    if tip[0] > xs[-1] + 1e-4 and math.hypot(tip[1], tip[2]) < 0.01 * r.max():
        xs, rs = np.append(xs, tip[0]), np.append(rs, 0.0)
    d = np.stack([np.diff(xs), np.diff(rs)], 1)
    sn = np.stack([-d[:, 1], d[:, 0]], 1) / np.linalg.norm(d, axis=1)[:, None]   # (x, r) outward, per segment
    vn = np.zeros((len(xs), 2)); vn[:-1] += sn; vn[1:] += sn
    vn /= np.linalg.norm(vn, axis=1)[:, None]

    def fn(p):
        nx = float(np.interp(p[0], xs, vn[:, 0])); nr = float(np.interp(p[0], xs, vn[:, 1]))
        rr = math.hypot(p[1], p[2])
        if rr < 1e-6:
            return Vector((1.0, 0.0, 0.0))
        return Vector((nx, nr * p[1] / rr, nr * p[2] / rr)).normalized()
    return fn


def _hull_normals(part, o):
    """o's custom normals: the hull's smooth normal (_hull_normal_fn) at every corner but a wall's (a face standing
    across the hull's normal keeps its own). Returns (corners set, wall faces)."""
    fn = _hull_normal_fn(part)
    me = o.data
    vn = [fn(v.co) for v in me.vertices]
    out, walls = [None] * len(me.loops), 0
    for p in me.polygons:
        wall = p.normal.dot(fn(p.center)) < 0.5
        walls += wall
        for li in p.loop_indices:
            out[li] = tuple(p.normal) if wall else tuple(vn[me.loops[li].vertex_index])
    me.normals_split_custom_set(out)
    me.update()
    return len(out), walls


def _flap_base(part):
    """A flap's own surface (its evaluated mesh, port side, the flap's frame) as triangles."""
    import bmesh
    me = _evaluated(bpy.data.objects[PARTS[part][3]])
    bm = bmesh.new(); bm.from_mesh(me)
    bpy.data.meshes.remove(me)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-6)
    bmesh.ops.triangulate(bm, faces=bm.faces[:], quad_method='BEAUTY', ngon_method='BEAUTY')
    bm.normal_update()
    return bm, {"flap_tris": len(bm.faces)}


def _x2(a, b):
    return a[0] * b[1] - a[1] * b[0]


class _Plane:
    """A base triangle's plane, in double precision (mathutils is single, and the body's triangles are 33 m
    long): 2D coordinates in it (from its centroid), and back."""
    def __init__(self, f, corners):
        P = [tuple(float(c) for c in v) for v in corners]
        self.o = tuple(sum(p[k] for p in P) / len(P) for k in range(3))
        e1 = [P[1][k] - P[0][k] for k in range(3)]
        e2 = [P[2][k] - P[0][k] for k in range(3)]
        n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]]
        ln = math.sqrt(sum(c * c for c in n)) or 1.0
        lu = math.sqrt(sum(c * c for c in e1)) or 1.0
        self.n = tuple(c / ln for c in n)
        self.u = tuple(c / lu for c in e1)
        nn, u = self.n, self.u
        self.w = (nn[1] * u[2] - nn[2] * u[1], nn[2] * u[0] - nn[0] * u[2], nn[0] * u[1] - nn[1] * u[0])
        self.c2 = [self.to2(p) for p in P]

    def to2(self, p):
        d = (float(p[0]) - self.o[0], float(p[1]) - self.o[1], float(p[2]) - self.o[2])
        return (d[0] * self.u[0] + d[1] * self.u[1] + d[2] * self.u[2], d[0] * self.w[0] + d[1] * self.w[1] + d[2] * self.w[2])

    def to3(self, q):
        from mathutils import Vector
        return Vector(tuple(self.o[k] + self.u[k] * q[0] + self.w[k] * q[1] for k in range(3)))


def _simple_shell(part):
    """The part's simple shell: (mesh, sharp edge indices, wall face indices). See SIMPLE_SHELLS.

    The old path's shell says where the tiles and the under-seal margin are: its faces, dropped onto the base
    surface, give the tiles' edge (between tiled and margin faces) and the outline (its open edges, where they
    aren't the base's own). Those lines, simplified, are walked across the base's triangles (each piece split
    where it crosses a triangle's edge), each triangle cut by its pieces in its own plane (constrained Delaunay),
    and every new triangle told tiled, margin or bare by a ray out to the old shell. Then each vertex is lifted
    along the surface's (mitred) normal and a wall closes every edge where tiled meets margin or bare."""
    import bmesh
    from collections import defaultdict
    from mathutils import Vector
    from mathutils.bvhtree import BVHTree
    from mathutils.geometry import delaunay_2d_cdt
    flap = PARTS[part][3]
    me_f, _ = _fine_shell(part)
    base, stats = _flap_base(part) if flap else _hull_base(part)
    base.verts.index_update(); base.edges.index_update(); base.faces.index_update()   # (triangulate leaves them stale)
    base.verts.ensure_lookup_table(); base.edges.ensure_lookup_table(); base.faces.ensure_lookup_table()
    bvh_b = BVHTree.FromBMesh(base)
    planes = {}

    def plane(f):
        p = planes.get(f.index)
        if p is None:
            p = planes[f.index] = _Plane(f, [bc[l.vert.index] for l in f.loops])
        return p

    # the old shell, classified: 2 tiled, 1 margin, 0 wall (by its height off the base, and which way it faces)
    F = bmesh.new(); F.from_mesh(me_f); bpy.data.meshes.remove(me_f)
    F.normal_update(); F.verts.ensure_lookup_table(); F.faces.ensure_lookup_table()
    fcls = {}
    for f in F.faces:
        c = f.calc_center_median()
        loc, n, _, _ = bvh_b.find_nearest(c)
        if loc is None or abs(f.normal.dot(n)) < 0.5:
            fcls[f.index] = 0
        else:
            fcls[f.index] = 2 if (c - loc).dot(n) > 0.02 else 1
    # the old path's lip test misses tiles bent round a flap's edge (it left a band of the aft flap's edge at the
    # under-seal's height, which baked black): a margin face with a tile straight out from it is tiled after all
    tm = _evaluated(bpy.data.objects[PARTS[part][1]])
    tv = np.empty(len(tm.vertices) * 3, np.float32); tm.vertices.foreach_get("co", tv); tv = tv.reshape(-1, 3)
    bvh_t = BVHTree.FromPolygons([Vector(q) for q in tv], [tuple(q.vertices) for q in tm.polygons])
    bpy.data.meshes.remove(tm)
    retiled = 0
    for f in F.faces:
        if fcls[f.index] != 1:
            continue
        c = f.calc_center_median()
        loc, n, _, _ = bvh_b.find_nearest(c)
        hits = []
        for q in [c] + [c.lerp(v.co, 0.6) for v in f.verts]:
            b = bvh_b.find_nearest(q)[0]
            hits.append(b is not None and bvh_t.ray_cast(b - n * 0.002, n, 0.08)[0] is not None)
        # under tiles: its middle, or nearly all round it (a gap can let one ray through); not a margin face
        # beside the tiles' edge, whose rays towards the edge catch the last tile
        if hits[0] or sum(hits[1:]) >= max(3, len(hits) - 2):
            fcls[f.index] = 2
            retiled += 1
    live = [f for f in F.faces if fcls[f.index]]
    bvh_f = BVHTree.FromPolygons([v.co.copy() for v in F.verts], [[v.index for v in f.verts] for f in live])
    live_cls = [fcls[f.index] for f in live]
    # the base's open edges (the body/nose split, the aft end, ...): lines along them aren't cut, ends on them snap
    bnd = [e for e in base.edges if e.is_boundary]
    BA = np.array([e.verts[0].co[:] for e in bnd]).reshape(-1, 3)
    BB = np.array([e.verts[1].co[:] for e in bnd]).reshape(-1, 3)

    def to_boundary(p):
        if not len(bnd):
            return 1e9, None
        P = np.array(p[:])
        d = BB - BA
        t = np.clip(np.einsum('ij,ij->i', P - BA, d) / np.maximum(np.einsum('ij,ij->i', d, d), 1e-18), 0.0, 1.0)
        q = BA + d * t[:, None]
        k = int(np.argmin(np.linalg.norm(q - P, axis=1)))
        return float(np.linalg.norm(q[k] - P)), Vector(q[k])

    BTOL = 0.003
    # the lines, on the old shell: the tiled faces' edge (the lip's top edges, and where they meet the outline),
    # and the margin's open edges (the under-seal's outline; its edges along a lip have the wall beside them)
    F.edges.ensure_lookup_table()
    def across(e, w):
        """the face on the far side of wall w from its edge e"""
        opp = next((x for x in w.edges if not (set(x.verts) & set(e.verts))), None)
        gs = [g for g in opp.link_faces if g is not w] if opp is not None else []
        return gs[0] if gs else None
    sel = set()
    for e in F.edges:
        fs = list(e.link_faces)
        cs = [fcls[f.index] for f in fs]
        if cs == [1]:
            sel.add(e)                                                  # the margin's outline
        if cs.count(2) != 1:
            continue
        others = [f for f in fs if fcls[f.index] != 2]
        if not others or fcls[others[0].index] == 1:
            sel.add(e)
        else:                                                           # a wall: tiled beyond it too?
            g = across(e, others[0])
            if g is None or fcls[g.index] != 2:
                sel.add(e)

    def down(v):
        """v dropped onto the base along its tiled/margin faces' normal"""
        fs = [f for f in v.link_faces if fcls[f.index]]
        n = sum((f.normal for f in fs), Vector())
        if n.length > 1e-9:
            hit = bvh_b.ray_cast(v.co, -n.normalized(), 0.1)[0]
            if hit is not None:
                return hit
        return bvh_b.find_nearest(v.co)[0]
    dropped = {}

    def at(v):
        q = dropped.get(v)
        if q is None:
            q = dropped[v] = down(v)
        return q
    sel = {e for e in sel if not (to_boundary(at(e.verts[0]))[0] < BTOL and to_boundary(at(e.verts[1]))[0] < BTOL)}
    adj = defaultdict(list)
    for e in sel:
        for v in e.verts:
            adj[v].append(e)
    lines, seen = [], set()

    def chain(v, e):
        pts = [at(v)]
        while True:
            seen.add(e)
            v = e.other_vert(v)
            pts.append(at(v))
            if len(adj[v]) != 2:
                return pts
            nxt = [x for x in adj[v] if x not in seen]
            if not nxt:
                return pts
            e = nxt[0]
    for v in list(adj):
        if len(adj[v]) != 2:
            for e in adj[v]:
                if e not in seen:
                    lines.append(chain(v, e))
    for e in sel:
        if e not in seen:
            lines.append(chain(e.verts[0], e))
    F.free()
    simple = []
    for pts in lines:
        if len(pts) > 3 and (pts[0] - pts[-1]).length < 1e-6:             # a loop: two halves
            m = len(pts) // 2
            a, b = pts[:m + 1], pts[m:]
            simple.append([a[i] for i in _dp(a, SHELL_TOL)] + [b[i] for i in _dp(b, SHELL_TOL)][1:])
        else:
            simple.append([pts[i] for i in _dp(pts, SHELL_TOL)])
    # the lines' loose ends joined: where the tiles' edge meets the outline (or another piece of it) the old shell's
    # lip top and the margin's edge drop onto the base a few mm to a cm apart, and a gap there let a region's class
    # run on into the next (ends on the base's own edge are closed by it)
    _DEBUG.clear()
    simple = [pts for pts in simple if len(pts) >= 2]
    ends = [(i, k) for i in range(len(simple)) for k in (0, -1)
            if to_boundary(simple[i][k])[0] >= BTOL and not (k == -1 and (simple[i][0] - simple[i][-1]).length < 1e-6)]
    root = {e: e for e in ends}

    def find(e):
        while root[e] != e:
            root[e] = root[root[e]]
            e = root[e]
        return e
    for x, ea in enumerate(ends):
        for eb in ends[x + 1:]:
            if (simple[ea[0]][ea[1]] - simple[eb[0]][eb[1]]).length < END_TOL:
                root[find(ea)] = find(eb)
    groups = defaultdict(list)
    for e in ends:
        groups[find(e)].append(e)
    n_joined, n_loose = 0, 0
    for g in groups.values():
        if len(g) > 1:
            m = sum((simple[i][k] for i, k in g), Vector()) / len(g)
            n_joined += sum(1 for i, k in g if (simple[i][k] - m).length > 1e-7)
            for i, k in g:
                simple[i][k] = m.copy()
            continue
        i, k = g[0]                                                     # alone: onto the nearest other line
        p = simple[i][k]
        best = None
        for j, pts in enumerate(simple):
            for s_ in range(len(pts) - 1):
                if j == i and (s_ == (0 if k == 0 else len(pts) - 2)):
                    continue
                a_, b_ = pts[s_], pts[s_ + 1]
                ab = b_ - a_
                t = max(0.0, min(1.0, (p - a_).dot(ab) / max(ab.length_squared, 1e-18)))
                q = a_ + ab * t
                d = (q - p).length
                if d < END_TOL and (best is None or d < best[0]):
                    best = (d, j, s_, t, q)
        if best is None:
            n_loose += 1
            _DEBUG.setdefault("loose_ends", []).append(tuple(p))
            continue
        _, j, s_, t, q = best
        if t <= 1e-9:
            q = simple[j][s_]
        elif t >= 1.0 - 1e-9:
            q = simple[j][s_ + 1]
        else:
            simple[j].insert(s_ + 1, q.copy())
        simple[i][k] = q.copy()
        n_joined += 1
    stats_join = {"ends_joined": n_joined, "ends_loose": n_loose}
    _DEBUG["lines"] = [[tuple(p) for p in pts] for pts in simple]
    # the lines walked across the base's triangles
    reg = {}

    def canon(p):
        k = (round(p.x, 5), round(p.y, 5), round(p.z, 5))
        q = reg.get(k)
        if q is None:
            q = reg[k] = p.copy().freeze()
        return q
    bc = {v.index: canon(v.co) for v in base.verts}                    # (a BMVert's .co is a fresh wrapper)
    edge_pts = defaultdict(list)
    face_segs = defaultdict(list)

    def settle(p, f):
        """p (on f) -> a corner of f if it's on one, else registered on f's edge if it's on one."""
        vs = [l.vert for l in f.loops]
        for v in vs:
            if (p - bc[v.index]).length < 1e-5:
                return bc[v.index]
        k = len(vs)
        for i in range(k):
            a, b = bc[vs[i].index], bc[vs[(i + 1) % k].index]
            ab = b - a
            t = (p - a).dot(ab) / max(ab.length_squared, 1e-18)
            if 0.0 < t < 1.0 and (a + ab * t - p).length < 1e-5:
                q = canon(a.lerp(b, t))
                edge_pts[base.edges.get((vs[i], vs[(i + 1) % k])).index].append(q)
                return q
        return canon(p)

    def locate(p):
        loc, _, i, _ = bvh_b.find_nearest(p)
        f = base.faces[i]
        return settle(loc, f), f

    def belongs(f, q):
        """q is f's corner, or on one of its edges"""
        return (any(q is bc[v.index] for v in f.verts)
                or any(any(q is x for x in edge_pts.get(e.index, ())) for e in f.edges))

    lost = [0]

    def walk(a, fa, b, fb):
        """a -> b across the base: along the base's cut by the plane through a and b that holds their normals
        (in each triangle the cut runs edge to edge, so the walk can't turn back on a fold, as a straight line
        aimed at b in each triangle's own plane can). Pieces into face_segs, crossings into edge_pts."""
        A = [float(c) for c in a]
        ab = [float(b[k]) - A[k] for k in range(3)]
        nn = fa.normal + fb.normal
        m = [ab[1] * nn[2] - ab[2] * nn[1], ab[2] * nn[0] - ab[0] * nn[2], ab[0] * nn[1] - ab[1] * nn[0]]
        lm = math.sqrt(sum(c * c for c in m))
        if lm < 1e-15:
            lost[0] += 1
            _DEBUG.setdefault("lost", []).append(("plane", tuple(a), tuple(b)))
            return
        m = [c / lm for c in m]

        def side(v):
            d = sum((float(bc[v.index][k]) - A[k]) * m[k] for k in range(3))
            return d if abs(d) > 1e-12 else 1e-12

        def crossings(f):
            """[(edge, point)] where the cut crosses f's edges"""
            out = []
            for e in f.edges:
                v1, v2 = e.verts
                d1, d2 = side(v1), side(v2)
                if (d1 > 0) == (d2 > 0):
                    continue
                t = d1 / (d1 - d2)
                L = (bc[v2.index] - bc[v1.index]).length
                if t * L < 1e-5:
                    x = bc[v1.index]
                elif (1.0 - t) * L < 1e-5:
                    x = bc[v2.index]
                else:
                    x = canon(bc[v1.index].lerp(bc[v2.index], t))
                out.append((e, x))
            return out

        def ahead(x):
            return sum((float(x[k]) - A[k]) * ab[k] for k in range(3))
        # the first triangle: a's (or, a on its edge or corner, the one beside it the cut leaves a by, towards b)
        near = {fa}
        for v in fa.verts:
            if a is bc[v.index]:
                near.update(v.link_faces)
        for e in fa.edges:
            if any(a is x for x in edge_pts.get(e.index, ())):
                near.update(e.link_faces)
        best = None
        for g in near:
            if g is fb or belongs(g, b):
                if a is not b:
                    face_segs[g.index].append((a, b))
                return
            for e, x in crossings(g):
                h = ahead(x)
                if x is not a and h > 1e-12 and (best is None or h > best[0]):
                    best = (h, g, e, x)
        if best is None:
            lost[0] += 1
            _DEBUG.setdefault("lost", []).append(("start", tuple(a), tuple(b)))
            return
        _, f, e, x = best
        p = a
        for _ in range(2000):
            if x is not p:
                face_segs[f.index].append((p, x))
            if not any(x is bc[v.index] for v in e.verts):
                edge_pts[e.index].append(x)
            others = [g for g in e.link_faces if g is not f]
            if not others:                                              # off the base
                lost[0] += 1
                _DEBUG.setdefault("lost", []).append(("off", tuple(x), tuple(b)))
                return
            p, f = x, others[0]
            if f is fb or belongs(f, b):
                if p is not b:
                    face_segs[f.index].append((p, b))
                return
            nxt = [(e2, x2) for e2, x2 in crossings(f) if e2 is not e]
            if not nxt:
                lost[0] += 1
                _DEBUG.setdefault("lost", []).append(("dead", tuple(p), tuple(b)))
                return
            e, x = nxt[0]
            if ahead(x) > sum(c * c for c in ab) * (1.0 + 1e-6) + 1e-9:  # past b: b wasn't on this cut
                lost[0] += 1
                _DEBUG.setdefault("lost", []).append(("past", tuple(p), tuple(b)))
                return
        lost[0] += 1
        _DEBUG.setdefault("lost", []).append(("loop", tuple(p), tuple(b)))

    n_line_pts = 0
    for pts in simple:
        located = []
        for p in pts:
            d, q = to_boundary(p)
            if d < BTOL:                                                # an end on the base's edge: onto it
                p = q
            located.append(locate(p))
        n_line_pts += len(located)
        for (a, fa), (b, fb) in zip(located, located[1:]):
            if a is not b:
                walk(a, fa, b, fb)
    # each base face (a triangle; a hull's flat quad) cut by its pieces
    tris = []                                                           # (p, q, r, base face)
    line_keys = set()                                                   # the lines' pieces after the cut: {id(p), id(q)}
    for f in base.faces:
        vs = [l.vert for l in f.loops]
        nv = len(vs)
        segs = face_segs.get(f.index, [])
        eps = [edge_pts.get(base.edges.get((vs[i], vs[(i + 1) % nv])).index, []) for i in range(nv)]
        if not segs and not any(eps):
            for i in range(1, nv - 1):
                tris.append((bc[vs[0].index], bc[vs[i].index], bc[vs[i + 1].index], f))
            continue
        pl = plane(f)
        pts, idx, cons = [], {}, []

        def add(p):
            k = id(p)
            if k not in idx:
                idx[k] = len(pts)
                pts.append(p)
            return idx[k]
        for i in range(nv):
            a, b = bc[vs[i].index], bc[vs[(i + 1) % nv].index]
            on = sorted({id(q): q for q in eps[i]}.values(), key=lambda q: (q - a).dot(b - a))
            chain_ = [a] + [q for q in on if q is not a and q is not b] + [b]
            for p, q in zip(chain_, chain_[1:]):
                cons.append((add(p), add(q)))
        n_rim = len(cons)
        for p, q in segs:
            ia, ib = add(p), add(q)
            if ia != ib:
                cons.append((ia, ib))
        # (output 1, the triangles inside the face's own rim: output 0 also fills the convex hull, and a point on the
        # rim a hair outside it, as rounding leaves them, made a hull sliver the whole length of that edge, lying
        # over the next face: along the body's 33 m diagonals those slivers stood up walls inside the tiles)
        vout, eout, fout, overt, oedge, _ = delaunay_2d_cdt([Vector(pl.to2(p)) for p in pts], cons, [], 1, 1e-6, True)
        P3 = [pts[o[0]] if o else canon(pl.to3((v.x, v.y))) for v, o in zip(vout, overt)]
        for (i, j), oe in zip(eout, oedge):
            if any(o >= n_rim for o in oe) and P3[i] is not P3[j]:
                line_keys.add(frozenset((id(P3[i]), id(P3[j]))))
        for tri in fout:
            for k in range(1, len(tri) - 1):
                tris.append((P3[tri[0]], P3[tri[k]], P3[tri[k + 1]], f))
    # the cut surface. Each triangle's own vote (four rays out to the old shell) is kept, but a triangle takes its
    # region's class: the faces the lines enclose (joined across every edge that isn't a line's), by an
    # area-weighted vote of all their rays. A sliver's own rays can miss (they all start within a mm or two of a
    # line), and a sliver told bare between two tiled faces stood up a pair of walls inside the tiles
    S = bmesh.new()
    sv = {}
    L_cls, L_bf = S.faces.layers.int.new("cls"), S.faces.layers.int.new("bf")
    L_vote = S.faces.layers.int.new("vote")                             # 25 * tiled + 5 * margin + bare (rays)
    L_line = S.edges.layers.int.new("line")
    base_n = [f.normal.copy() for f in base.faces]

    def vert(p):
        v = sv.get(id(p))
        if v is None:
            v = sv[id(p)] = S.verts.new(p)
        return v
    for p, q, r, f in tris:
        if ((q - p).cross(r - p)).length < 1e-12:
            continue
        vs = (p, q, r) if (q - p).cross(r - p).dot(f.normal) > 0 else (p, r, q)
        try:
            g = S.faces.new([vert(x) for x in vs])
        except ValueError:
            continue
        c = (p + q + r) / 3.0
        votes = []
        for s in (c, c.lerp(p, 0.5), c.lerp(q, 0.5), c.lerp(r, 0.5)):
            hit, _, i, _ = bvh_f.ray_cast(s - f.normal * 0.003, f.normal, 0.1)
            votes.append(0 if hit is None else live_cls[i])
        g[L_cls] = max(set(votes), key=lambda x: (votes.count(x), x == votes[0]))
        g[L_vote] = 25 * votes.count(2) + 5 * votes.count(1) + votes.count(0)
        g[L_bf] = f.index
    n_marked = 0
    for key in line_keys:
        a, b = tuple(key)
        if a in sv and b in sv:
            e = S.edges.get((sv[a], sv[b]))
            if e is not None:
                e[L_line] = 1
                n_marked += 1
    _DEBUG["line_marks"] = (len(line_keys), n_marked)
    base.free()
    bmesh.ops.remove_doubles(S, verts=S.verts[:], dist=1e-5)
    S.faces.ensure_lookup_table(); S.faces.index_update()
    _DEBUG["line_marks"] += (sum(1 for e in S.edges if e[L_line]), sum(1 for e in S.edges if e[L_line] and len(e.link_faces) == 2))
    region = [-1] * len(S.faces)
    regions = []
    for f0 in S.faces:
        if region[f0.index] >= 0:
            continue
        rid, stack, members = len(regions), [f0], []
        region[f0.index] = rid
        while stack:
            f = stack.pop()
            members.append(f)
            for e in f.edges:
                if e[L_line]:
                    continue
                for g in e.link_faces:
                    if region[g.index] < 0:
                        region[g.index] = rid
                        stack.append(g)
        regions.append(members)
    mixed, kept_own = [], 0
    for members in regions:
        w = [0.0, 0.0, 0.0]
        for f in members:
            a, v = f.calc_area(), f[L_vote]
            w[2] += a * (v // 25); w[1] += a * (v // 5 % 5); w[0] += a * (v % 5)
        tot = sum(w)
        if tot <= 0.0:
            continue
        c = max(range(3), key=lambda k: (w[k], k))
        purity = w[c] / tot
        if purity < 0.98 and tot > 4e-4:
            mixed.append((round(tot / 4.0, 4), round(purity, 3), len(members),
                          tuple(round(x, 2) for x in members[0].calc_center_median())))
        if purity < REGION_PURITY:               # no clear majority: a line missing round it? each face its own vote
            kept_own += len(members)
            continue
        for f in members:
            f[L_cls] = c
    mixed.sort(key=lambda m: -m[0] * (1.0 - m[1]))
    if globals().get("_DEBUG_KEEP_S"):
        L_reg = S.faces.layers.int.new("region")
        for f in S.faces:
            f[L_reg] = region[f.index]
        _DEBUG["S"] = bpy.data.meshes.new("_hs_debug_S"); S.to_mesh(_DEBUG["S"])
    _DEBUG["mixed_regions"] = mixed
    # lifted: each vertex along the surface's (mitred) normal; a wall wherever tiles end
    H = {2: TILE_TOP, 1: COAT, 0: -0.002}
    out = bmesh.new()
    copies = {}

    def odir(v):
        # on a smooth surface (the hull's facets, a flap's face) every face round v, whatever its class: each copy
        # of v (tile top, margin, wall foot) then lies on one line, and a wall never leans over its neighbours.
        # Across a sharp edge (a flap's rim) only the classed faces', as before: the tiles stand off their own face
        alln = []
        for f in v.link_faces:
            m = base_n[f[L_bf]]
            if all(m.dot(k) < 1.0 - 1e-6 for k in alln):
                alln.append(m)
        if all(a.dot(b) > SMOOTH_DOT for a in alln for b in alln):
            ns_ = alln
        else:
            ns_ = []
            for f in v.link_faces:
                m = base_n[f[L_bf]]
                if f[L_cls] and all(m.dot(k) < 1.0 - 1e-6 for k in ns_):
                    ns_.append(m)
        if not ns_:
            ns_ = alln[:1] or [v.normal]
        n = sum(ns_, Vector()).normalized()
        return n / max(min(n.dot(m) for m in ns_), 0.5)
    dirs = {}

    def vc(v, c):
        k = (v.index, c)
        if k not in copies:
            if v not in dirs:
                dirs[v] = odir(v)
            h = H[c]
            if c == 2:                  # where the tiles stand higher (climbing onto a flap shroud), up to them
                n = dirs[v].normalized()
                hit = bvh_t.ray_cast(v.co + n * 0.12, -n, 0.12)
                if hit[0] is not None:
                    h = min(max(h, (hit[0] - v.co).dot(dirs[v]) / dirs[v].length_squared), 0.1)
            copies[k] = out.verts.new(v.co + dirs[v] * h)
        return copies[k]
    S.verts.index_update()
    n_faces = {1: 0, 2: 0}
    tops = []
    for f in S.faces:
        c = f[L_cls]
        if c:
            try:
                tops.append((out.faces.new([vc(v, c) for v in f.verts]), base_n[f[L_bf]]))
                n_faces[c] += 1
            except ValueError:
                pass
    off_line = 0
    walls = []
    split = lambda e: flap is None and all(abs(v.co.x - BODY_TOP_X) < 1e-3 for v in e.verts)
    for e in S.edges:
        cs = [f[L_cls] for f in e.link_faces]
        if 2 not in cs:
            continue
        others = [c for c in cs if c != 2]
        if len(cs) >= 2 and not others:
            continue
        if not others and split(e):
            continue
        other = max(others, default=0)
        off_line += len(cs) >= 2 and not e[L_line]
        f = next(f for f in e.link_faces if f[L_cls] == 2)
        lp = next(lp for lp in f.loops if lp.edge == e)
        a, b = lp.vert, lp.link_loop_next.vert
        try:
            walls.append(out.faces.new([vc(b, 2), vc(a, 2), vc(a, other), vc(b, other)]))
        except ValueError:
            pass
    S.free()
    out.normal_update()
    out.faces.index_update(); out.edges.index_update()
    sharp = {e.index for w in walls for e in w.edges}
    wall_idx = [w.index for w in walls]
    # a lifted face turned over (facing in) draws a dark notch: there should be none
    rev = [g for g, n in tops if g.calc_area() > 1e-9 and g.normal.dot(n) < 0.0]
    stats["turned_over"] = (len(rev), round(sum(g.calc_area() for g in rev), 5))
    me = bpy.data.meshes.new(f"Heat shield bake ({part})")
    out.to_mesh(me)
    out.free()
    stats.update(stats_join)
    stats.update({"retiled": retiled, "line_points": n_line_pts, "lines": len(simple), "lost_segments": lost[0],
                  "tiled_faces": n_faces[2], "margin_faces": n_faces[1], "walls": len(walls),
                  "walls_off_line": off_line, "regions": len(regions), "mixed_regions": len(mixed),
                  "faces_own_vote": kept_own})
    if mixed:
        print(f"[heat shield] {part} mixed regions (area m2, purity, faces, at): {mixed[:8]}")
    print(f"[heat shield] {part} simple shell: {sum(len(p.vertices) - 2 for p in me.polygons)} triangles {stats}")
    return me, sharp, wall_idx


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


def _cut_at_x(me, xs):
    """me cut across at each ship X in xs (its edges there split: its islands end there), in place."""
    import bmesh
    bm = bmesh.new(); bm.from_mesh(me)
    for x in xs:
        bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:], plane_co=(x, 0.0, 0.0),
                               plane_no=(1.0, 0.0, 0.0), dist=1e-6)
        bmesh.ops.split_edges(bm, edges=[e for e in bm.edges if all(abs(v.co.x - x) < 1e-6 for v in e.verts)
                                         and len(e.link_faces) == 2])
    bm.to_mesh(me); bm.free()


def _weld_at_x(me, xs):
    import bmesh
    bm = bmesh.new(); bm.from_mesh(me)
    for x in xs:
        bmesh.ops.remove_doubles(bm, verts=[v for v in bm.verts if abs(v.co.x - x) < 1e-6], dist=1e-6)
    bm.to_mesh(me); bm.free()


def _unwrap(o):
    bpy.ops.object.mode_set(mode='OBJECT') if bpy.context.object and bpy.context.object.mode != 'OBJECT' else None
    bpy.ops.object.select_all(action='DESELECT')
    o.hide_set(False); o.select_set(True); bpy.context.view_layer.objects.active = o
    part = o.name[o.name.rindex("(") + 1:-1] if o.name.endswith(")") else None
    cuts = UV_CUT_X.get(part, ()) if SIMPLE_SHELLS else ()
    if cuts:
        _cut_at_x(o.data, cuts)
    me = o.data
    wall = me.attributes.get("_hs_wall")
    wf = np.zeros(len(me.polygons), bool)
    if wall is not None:
        wall.data.foreach_get("value", wf)
    swatch = WALL_SWATCH and wf.any() and o.name.endswith(tuple(f"({p})" for p in DARK_SWATCH))
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    if swatch:                                            # the walls take the swatch, not the unwrap
        import bmesh
        kept_mode = tuple(bpy.context.tool_settings.mesh_select_mode)
        bpy.context.tool_settings.mesh_select_mode = (False, False, True)
        bm = bmesh.from_edit_mesh(o.data)
        bm.faces.ensure_lookup_table()
        for f in bm.faces:
            f.select_set(False)
        for f in bm.faces:
            if not wf[f.index]:
                f.select_set(True)
        bmesh.update_edit_mesh(o.data)
    bpy.ops.uv.smart_project(angle_limit=math.radians(70), island_margin=0.003, area_weight=0.0, scale_to_bounds=False)
    bpy.ops.uv.pack_islands(margin=0.003, rotate=True)
    bpy.ops.object.mode_set(mode='OBJECT')
    if swatch:
        bpy.context.tool_settings.mesh_select_mode = kept_mode
    me = o.data
    uv = me.uv_layers.active.data                         # the strip past UV_U_MAX left free (DARK_SWATCH)
    a = np.empty(len(uv) * 2, np.float32); uv.foreach_get("uv", a); a[0::2] *= UV_U_MAX
    if swatch:                                            # each wall quad over the middle of the dark square
        cu, cv = DARK_SWATCH[o.name[o.name.rindex("(") + 1:-1]]
        s = DARK_SIZE * 0.5
        corner = [(cu - s, cv + s), (cu + s, cv + s), (cu + s, cv - s), (cu - s, cv - s)]
        a = a.reshape(-1, 2)
        for p in me.polygons:
            if wf[p.index]:
                for k, li in enumerate(p.loop_indices):
                    a[li] = corner[k % 4]
        a = a.ravel()
    uv.foreach_set("uv", a)
    if wall is not None:
        me.attributes.remove(me.attributes["_hs_wall"])
    if cuts:
        _weld_at_x(me, cuts)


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
    b.use_selected_to_active = True; b.max_ray_distance = 0.12
    b.cage_extrusion = CAGE if SIMPLE_SHELLS else 0.01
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


class _PlainUnderseal:
    """While open (UNDERSEAL_PLAIN), the under-seal material bakes as one flat black: its sheet colour, roughness
    and seam bump replaced by DARK_COLOR, DARK_PBR's roughness and no bump (the mortar mix, when on, kept)."""
    def __enter__(self):
        self.undo = []
        m = bpy.data.materials.get(COAT_MATERIAL)
        if not UNDERSEAL_PLAIN or m is None or m.node_tree is None:
            return self
        nt = m.node_tree
        bs = next((n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED'), None)
        if bs is None:
            return self
        col = bs.inputs['Base Color']
        mix = col.links[0].from_node if col.is_linked else None
        target = mix.inputs[6] if (mix is not None and mix.type == 'MIX' and len(mix.inputs) > 7) else col
        plain = tuple(DARK_COLOR) + (1.0,)
        for sock, value in ((target, plain), (bs.inputs['Roughness'], DARK_PBR[1]), (bs.inputs['Normal'], None)):
            src = sock.links[0].from_socket if sock.is_linked else None
            old = tuple(sock.default_value) if hasattr(sock.default_value, "__len__") else sock.default_value
            for l in list(sock.links):
                nt.links.remove(l)
            if value is not None:
                sock.default_value = value
            self.undo.append((nt, sock, src, old))
        return self

    def __exit__(self, *exc):
        for nt, sock, src, old in reversed(self.undo):
            if old is not None and not isinstance(sock, bpy.types.NodeSocketVector):
                try:
                    sock.default_value = old
                except Exception:
                    pass
            if src is not None:
                nt.links.new(src, sock)


def _fill_empty(px, size):
    """px (size*size*4 floats, as an image's pixels): every texel no face covered (RGB all 0) filled from the
    covered texels round it (push-pull: each coarser level the mean of the covered texels under it)."""
    a = px.reshape(size, size, 4)
    m = a[:, :, :3].max(axis=2) > 0.0
    if m.all() or not m.any():
        return 0
    c = np.where(m[:, :, None], a[:, :, :3], 0.0).astype(np.float32)
    w = m.astype(np.float32)
    levels = []
    while c.shape[0] > 1 and c.shape[0] % 2 == 0:
        levels.append((c, w))
        h = c.shape[0] // 2
        c = c.reshape(h, 2, h, 2, 3).sum(axis=(1, 3))
        w = w.reshape(h, 2, h, 2).sum(axis=(1, 3))
    up = c / np.maximum(w, 1e-9)[:, :, None]
    for c, w in reversed(levels):
        up = np.repeat(np.repeat(up, 2, axis=0), 2, axis=1)
        up = np.where((w > 0)[:, :, None], c / np.maximum(w, 1e-9)[:, :, None], up)
    a[:, :, :3] = np.where(m[:, :, None], a[:, :, :3], up)
    return int((~m).sum())


def bake(part, samples=4, ao_samples=32):
    with _TilesOn(), _PlainUnderseal():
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
            if (kind_name == "PBR" and ao is not None) or FILL_EMPTY:
                px = np.empty(size * size * 4, np.float32); img.pixels.foreach_get(px)
                px = px.reshape(-1, 4)
                if kind_name == "PBR" and ao is not None:
                    px[:, 0] = ao
                if FILL_EMPTY:
                    _fill_empty(px, size)
                img.pixels.foreach_set(px.ravel())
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
        if SIMPLE_SHELLS and HULL_NORMALS and PARTS[part][3] is None:
            out[part]["hull_normals"] = _hull_normals(part, o)
            print(f"[heat shield] {part} hull normals: {out[part]['hull_normals']} (corners, walls kept flat)")
        if do_bake:
            out[part]["files"] = bake(part)
            paint_dark_swatch(part)
        o.hide_set(True); o.hide_render = True
    return out
