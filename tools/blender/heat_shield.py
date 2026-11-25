"""Procedural heat shield for KSAStarship.blend: real 3D hexagonal tiles over an under-seal coating.

Run inside Blender (Text editor or the MCP):
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/heat_shield.py").read(), ns)
    ns["build"]()                 # makes the paint zone if missing, then the tiles and coating
    ns["make_zone"](force=True)   # rebuild the paint zone from the hull (loses any painting)

Three objects in a top-level collection "Heat shield (not exported)", outside the part collections so
tools/Bundle's export never picks them up (the ship is assembled in place, hull axis on world X, belly
towards -Y):

  * "Heat shield paint zone": a mesh shaped to the body and nose shells, hidden and not rendered.
    Weight-paint its vertex groups to say where things go: "Tiles" (> 0.5 gets tiles) and "Underseal"
    (> 0.5 gets the black coating). It starts with the windward side (100 deg either side of the belly)
    tiled, wrapping right round towards the nose tip, and the under-seal 12 cm wider.
  * "Heat shield tiles": hexagonal tiles laid snugly against their neighbours. Tiles shrink as the
    hull narrows towards the nose (Shrink From/To Radius, Smallest Tile), so flat tiles still sit
    close on the tighter curve. Rows are spaced 1.5 a apart (a = that row's tile radius) measured along
    the hull surface; each row starts at the belly centreline and adds tiles exactly one tile width
    (sqrt(3) a) apart round the hull, alternate rows offset half a tile so they nest. On the barrel that packs with no gaps; on the tapering nose a hex pattern can't fit
    everywhere, so seams open towards the sides. Every tile vertex is then pushed onto the hull
    (bottom on the coating, top one tile thickness out), so the tile faces sit flush with the curve.
  * "Heat shield coating": the paint zone's under-seal area lifted a few mm, matte black; near the
    nose tip, where tiles must be glued on rather than clipped, it turns to brown mortar and rises
    flush with the tile faces, filling the gaps.

Tile size: no official figure; about 18,000 tiles over roughly 800-900 m2 of windward hull and nose
gives ~0.045 m2 each, a hexagon ~23 cm flat to flat (corner radius 0.135 m).
"""
import math

import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

COLL = "Heat shield (not exported)"
HULL_OBJECTS = ("Body shell", "Nose shell")
ZONE = "Heat shield paint zone"
BELLY = math.pi          # belly direction round the X axis: atan2(z, y) of -Y
FAR = 30.0               # rays start this far out from the axis and look inward


class B:
    """Tiny node-tree builder: numbers become default values."""

    def __init__(self, tree):
        self.t, self.N, self.L = tree, tree.nodes, tree.links
        self.x = 0

    def node(self, kind, **props):
        n = self.N.new(kind)
        for k, v in props.items():
            setattr(n, k, v)
        n.location = (self.x, 0)
        self.x += 30
        return n

    def link(self, a, sock):
        if isinstance(a, (int, float, tuple, bool, str)) or isinstance(a, (bpy.types.Material, bpy.types.Object)):
            sock.default_value = a
        else:
            self.L.new(a, sock)

    def math(self, op, a, b=None, c=None):
        n = self.node('ShaderNodeMath', operation=op)
        self.link(a, n.inputs[0])
        if b is not None:
            self.link(b, n.inputs[1])
        if c is not None:
            self.link(c, n.inputs[2])
        return n.outputs[0]

    def vmath(self, op, a, b=None, out=0):
        n = self.node('ShaderNodeVectorMath', operation=op)
        self.link(a, n.inputs[0])
        if b is not None:
            self.link(b, n.inputs[3 if op == 'SCALE' else 1])
        return n.outputs[out]

    def xyz(self, x, y, z):
        n = self.node('ShaderNodeCombineXYZ')
        for i, v in enumerate((x, y, z)):
            self.link(v, n.inputs[i])
        return n.outputs[0]

    def sep(self, v):
        n = self.node('ShaderNodeSeparateXYZ')
        self.link(v, n.inputs[0])
        return n.outputs

    def cmp(self, op, a, b):
        n = self.node('FunctionNodeCompare', data_type='FLOAT', operation=op)
        self.link(a, n.inputs['A']); self.link(b, n.inputs['B'])
        return n.outputs[0]

    def boolean(self, op, a, b=None):
        n = self.node('FunctionNodeBooleanMath', operation=op)
        self.link(a, n.inputs[0])
        if b is not None:
            self.link(b, n.inputs[1])
        return n.outputs[0]

    def named(self, name, data_type='FLOAT'):
        n = self.node('GeometryNodeInputNamedAttribute', data_type=data_type)
        n.inputs['Name'].default_value = name
        return n.outputs[0]

    def store(self, geo, name, value, data_type='FLOAT', domain='POINT'):
        n = self.node('GeometryNodeStoreNamedAttribute', data_type=data_type, domain=domain)
        self.link(geo, n.inputs['Geometry']); n.inputs['Name'].default_value = name
        self.link(value, n.inputs['Value'])
        return n.outputs[0]

    def sample_index(self, geo, value, index, data_type='FLOAT'):
        n = self.node('GeometryNodeSampleIndex', data_type=data_type, domain='POINT', clamp=True)
        self.link(geo, n.inputs['Geometry']); self.link(value, n.inputs['Value']); self.link(index, n.inputs['Index'])
        return n.outputs[0]

    def object_geo(self, obj_socket):
        oi = self.node('GeometryNodeObjectInfo', transform_space='RELATIVE')
        self.link(obj_socket, oi.inputs['Object'])
        return oi.outputs['Geometry']

    def hull(self, gi):
        join = self.node('GeometryNodeJoinGeometry')
        for nm in ("Body", "Nose"):
            self.L.new(self.object_geo(gi.outputs[nm]), join.inputs[0])
        return join.outputs[0]

    def ray_in(self, hull, x, theta):
        """Inward ray at ship-X x, angle theta (atan2(z, y)): (node, outward direction, radius)."""
        out_dir = self.xyz(0.0, self.math('COSINE', theta), self.math('SINE', theta))
        rc = self.node('GeometryNodeRaycast')
        self.link(hull, rc.inputs['Target Geometry'])
        self.link(self.vmath('ADD', self.xyz(x, 0.0, 0.0), self.vmath('SCALE', out_dir, FAR)), rc.inputs['Source Position'])
        self.link(self.vmath('SCALE', out_dir, -1.0), rc.inputs['Ray Direction'])
        rc.inputs['Ray Length'].default_value = FAR
        return rc, out_dir, self.math('SUBTRACT', FAR, rc.outputs['Hit Distance'])

    def outward(self, rc, out_dir):
        """Hit normal turned to face out, whichever way the hull mesh's faces wind."""
        side = self.math('SIGN', self.vmath('DOT_PRODUCT', rc.outputs['Hit Normal'], out_dir, out=1))
        return self.vmath('SCALE', rc.outputs['Hit Normal'], side)


def _group(name, inputs):
    ng = bpy.data.node_groups.get(name) or bpy.data.node_groups.new(name, 'GeometryNodeTree')
    ng.nodes.clear()
    ng.interface.clear()
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for nm, typ, default, desc in inputs:
        s = ng.interface.new_socket(nm, in_out='INPUT', socket_type=typ, description=desc)
        if default is not None:
            s.default_value = default
    return ng, ng.nodes.new('NodeGroupInput'), ng.nodes.new('NodeGroupOutput')


OBJ = 'NodeSocketObject'
FLT = 'NodeSocketFloat'
INT = 'NodeSocketInt'


def build_tiles(tile_mat):
    ng, gi, go = _group("KSA Heat Shield Tiles", [
        ("Body", OBJ, None, "Body shell"), ("Nose", OBJ, None, "Nose shell"), ("Zone", OBJ, None, "Paint zone"),
        ("Tile Radius", FLT, 0.135, "Hexagon corner radius on the barrel, m (flat to flat = 1.732 x this)"),
        ("Shrink From Radius", FLT, 4.2, "Tiles start getting smaller where the hull radius drops below this, m"),
        ("Shrink To Radius", FLT, 0.8, "They reach Smallest Tile here, m"),
        ("Smallest Tile", FLT, 0.35, "Smallest tile, as a fraction of Tile Radius"),
        ("Tile Thickness", FLT, 0.035, "m"),
        ("Coating Thickness", FLT, 0.004, "Tiles sit on the coating, m"),
        ("Missing Tiles", FLT, 0.0, "Fraction of tiles left off (the coating shows)"),
        ("Tip Radius", FLT, 1.0, "Inside this hull radius the tip is tiled from a flat grid across the tip, m"),
        ("Tip Tile", FLT, 0.4, "Tip tile size, as a fraction of Tile Radius"),
        ("Tip Grid", INT, 40, "Tip grid points per side (enough to span 2 x Tip Radius)"),
        ("Seam Gap", FLT, 0.004, "Joint between the tip tiles and the side rows, m"),
        ("Start X", FLT, -16.45, "Aft end of the tiled hull (ship X, m)"),
        ("End X", FLT, 34.28, "Nose tip (ship X, m)"),
        ("Profile Samples", INT, 2500, "Samples of the hull profile, for distances along the surface"),
        ("Rows", INT, 400, "Enough rows to reach the tip"),
        ("Columns", INT, 140, "Enough tiles to go right round the widest row"),
    ])
    b = B(ng)
    G = gi.outputs
    hull = b.hull(gi)
    a = G["Tile Radius"]

    # --- the hull profile: radius against distance along the surface, from the aft end -------------
    prof = b.node('GeometryNodePoints'); b.link(G["Profile Samples"], prof.inputs['Count'])
    k = b.node('GeometryNodeInputIndex').outputs[0]
    dx = b.math('DIVIDE', b.math('SUBTRACT', G["End X"], G["Start X"]), b.math('SUBTRACT', G["Profile Samples"], 1))
    px = b.math('MULTIPLY_ADD', k, dx, G["Start X"])
    prc, _, pr = b.ray_in(hull, px, BELLY)
    g = b.store(prof.outputs[0], "px", px)
    g = b.store(g, "pr", pr)
    g = b.store(g, "phit", prc.outputs['Is Hit'], data_type='BOOLEAN')
    prev_r = b.sample_index(g, b.named("pr"), b.math('MAXIMUM', b.math('SUBTRACT', k, 1), 0))
    step = b.math('MULTIPLY', b.math('SQRT', b.math('ADD', b.math('MULTIPLY', dx, dx),
                                                    b.math('POWER', b.math('SUBTRACT', b.named("pr"), prev_r), 2.0))),
                  b.cmp('GREATER_THAN', k, 0.5))
    acc = b.node('GeometryNodeAccumulateField', data_type='FLOAT', domain='POINT')
    b.link(step, acc.inputs['Value'])
    g = b.store(g, "ps", acc.outputs['Leading'])
    # tile size here: shrinks as the hull narrows, so flat tiles still sit close on the tighter curve
    shrink = b.node('ShaderNodeMapRange', interpolation_type='SMOOTHSTEP')
    b.link(b.named("pr"), shrink.inputs[0]); b.link(G["Shrink From Radius"], shrink.inputs[1])
    b.link(G["Shrink To Radius"], shrink.inputs[2]); b.link(1.0, shrink.inputs[3]); b.link(G["Smallest Tile"], shrink.inputs[4])
    g = b.store(g, "pa", b.math('MULTIPLY', a, shrink.outputs[0]))
    # rows so far: each row takes 1.5 x its own tile radius of surface
    acc2 = b.node('GeometryNodeAccumulateField', data_type='FLOAT', domain='POINT')
    b.link(b.math('DIVIDE', step, b.math('MULTIPLY', b.named("pa"), 1.5)), acc2.inputs['Value'])
    g = b.store(g, "pn", acc2.outputs['Leading'])
    dl = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(g, dl.inputs['Geometry']); b.link(b.boolean('NOT', b.named("phit", 'BOOLEAN')), dl.inputs['Selection'])
    spp = b.node('GeometryNodeSetPosition')                     # lay the profile out along X by row count
    b.link(dl.outputs[0], spp.inputs['Geometry']); b.link(b.xyz(b.named("pn"), 0.0, 0.0), spp.inputs['Position'])
    profile = spp.outputs[0]
    stat = b.node('GeometryNodeAttributeStatistic', data_type='FLOAT', domain='POINT')
    b.link(profile, stat.inputs['Geometry']); b.link(b.named("pn"), stat.inputs['Attribute'])
    n_max = stat.outputs['Max']
    # the seam ring's position along the ship: interpolated between the profile samples either side
    # of Tip Radius (the samples alone are 2 cm apart, which would open the joint up)
    def stat_of(name, sel, out):
        n = b.node('GeometryNodeAttributeStatistic', data_type='FLOAT', domain='POINT')
        b.link(profile, n.inputs['Geometry']); b.link(b.named(name), n.inputs['Attribute']); b.link(sel, n.inputs['Selection'])
        return n.outputs[out]

    wide = b.cmp('GREATER_THAN', b.named("pr"), G["Tip Radius"])
    x_lo, r_lo = stat_of("px", wide, 'Max'), stat_of("pr", wide, 'Min')
    x_hi, r_hi = stat_of("px", b.boolean('NOT', wide), 'Min'), stat_of("pr", b.boolean('NOT', wide), 'Max')
    f = b.math('DIVIDE', b.math('SUBTRACT', r_lo, G["Tip Radius"]), b.math('MAXIMUM', b.math('SUBTRACT', r_lo, r_hi), 1e-6))
    x_seam = b.math('MULTIPLY_ADD', f, b.math('SUBTRACT', x_hi, x_lo), x_lo)

    # --- tile centres: rows along the surface, snug neighbours from the belly line outward ---------
    pts = b.node('GeometryNodePoints'); b.link(b.math('MULTIPLY', G["Rows"], G["Columns"]), pts.inputs['Count'])
    idx = b.node('GeometryNodeInputIndex').outputs[0]
    i = b.math('FLOOR', b.math('DIVIDE', idx, G["Columns"]))
    j = b.math('FLOORED_MODULO', idx, G["Columns"])
    n_row = b.math('ADD', i, 0.5)                    # this row's centre, in rows along the profile
    near = b.node('GeometryNodeSampleNearest', domain='POINT')
    b.link(profile, near.inputs['Geometry']); b.link(b.xyz(n_row, 0.0, 0.0), near.inputs['Sample Position'])
    # interpolate between the two profile samples either side of this row: the nearest sample alone
    # rounds row positions to the sample spacing and opens thin seams between some rows
    k0 = near.outputs['Index']
    lo = b.math('MAXIMUM', b.math('SUBTRACT', k0, b.cmp('GREATER_THAN', b.sample_index(profile, b.named("pn"), k0), n_row)), 0.0)
    hi = b.math('ADD', lo, 1.0)
    n_lo, n_hi = b.sample_index(profile, b.named("pn"), lo), b.sample_index(profile, b.named("pn"), hi)
    t = b.node('ShaderNodeMapRange', clamp=True)
    b.link(n_row, t.inputs[0]); b.link(n_lo, t.inputs[1]); b.link(n_hi, t.inputs[2])
    t = t.outputs[0]

    def lerp(name):
        v0 = b.sample_index(profile, b.named(name), lo)
        return b.math('MULTIPLY_ADD', t, b.math('SUBTRACT', b.sample_index(profile, b.named(name), hi), v0), v0)

    x_row, r_row, a_row = lerp("px"), lerp("pr"), lerp("pa")
    w = b.math('MULTIPLY', a_row, math.sqrt(3.0))    # this row's tiles: flat to flat, neighbours this far apart
    odd = b.math('FLOORED_MODULO', i, 2.0)
    jj = b.math('ADD', b.math('SUBTRACT', j, b.math('FLOOR', b.math('MULTIPLY', G["Columns"], 0.5))), b.math('MULTIPLY', odd, 0.5))
    arc = b.math('MULTIPLY', jj, w)                  # distance round the hull from the belly line
    theta = b.math('ADD', BELLY, b.math('DIVIDE', arc, b.math('MAXIMUM', r_row, 0.01)))
    rc, out_dir, _ = b.ray_in(hull, x_row, theta)
    normal = b.outward(rc, out_dir)
    zone = b.object_geo(G["Zone"])
    sz = b.node('GeometryNodeSampleNearestSurface', data_type='FLOAT')
    b.link(zone, sz.inputs['Mesh']); b.link(b.named("Tiles"), sz.inputs['Value'])
    b.link(rc.outputs['Hit Position'], sz.inputs['Sample Position'])
    rnd = b.node('FunctionNodeRandomValue', data_type='FLOAT'); rnd.inputs['Seed'].default_value = 7
    ok = b.boolean('AND', b.cmp('LESS_THAN', b.math('ABSOLUTE', arc), b.math('SUBTRACT', b.math('MULTIPLY', r_row, math.pi),
                                                                               b.math('MULTIPLY', w, 0.5))),
                   b.cmp('GREATER_THAN', r_row, b.math('MULTIPLY_ADD', a_row, -0.85, G["Tip Radius"])))
    ok = b.boolean('AND', ok, rc.outputs['Is Hit'])
    ok = b.boolean('AND', ok, b.cmp('GREATER_THAN', sz.outputs['Value'], 0.5))
    ok = b.boolean('AND', ok, b.cmp('GREATER_EQUAL', rnd.outputs[0], G["Missing Tiles"]))
    g = b.store(pts.outputs[0], "keep", ok, data_type='BOOLEAN')     # store before anything moves or goes
    g = b.store(g, "tile_normal", normal, data_type='FLOAT_VECTOR')
    g = b.store(g, "tile_scale", b.math('DIVIDE', a_row, a))
    sp = b.node('GeometryNodeSetPosition'); b.link(g, sp.inputs['Geometry']); b.link(rc.outputs['Hit Position'], sp.inputs['Position'])
    dk = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(sp.outputs[0], dk.inputs['Geometry']); b.link(b.boolean('NOT', b.named("keep", 'BOOLEAN')), dk.inputs['Selection'])

    # --- the tile: a hexagonal prism, corners along the ship axis ----------------------------------
    cyl = b.node('GeometryNodeMeshCylinder', fill_type='TRIANGLE_FAN')
    cyl.inputs['Vertices'].default_value = 6
    cyl.inputs['Fill Segments'].default_value = 2
    b.link(a, cyl.inputs['Radius']); b.link(G["Tile Thickness"], cyl.inputs['Depth'])
    top = b.cmp('GREATER_THAN', b.sep(b.node('GeometryNodeInputPosition').outputs[0])[2], 0.0)
    tile = b.store(cyl.outputs['Mesh'], "tile_top", top)
    sm = b.node('GeometryNodeSetMaterial'); b.link(tile, sm.inputs['Geometry']); sm.inputs['Material'].default_value = tile_mat
    al1 = b.node('FunctionNodeAlignRotationToVector', axis='Z'); b.link(b.named("tile_normal", 'FLOAT_VECTOR'), al1.inputs['Vector'])
    al2 = b.node('FunctionNodeAlignRotationToVector', axis='X', pivot_axis='Z')
    b.link(al1.outputs[0], al2.inputs['Rotation']); al2.inputs['Vector'].default_value = (1.0, 0.0, 0.0)
    inst = b.node('GeometryNodeInstanceOnPoints')
    b.link(dk.outputs[0], inst.inputs['Points']); b.link(sm.outputs[0], inst.inputs['Instance']); b.link(al2.outputs[0], inst.inputs['Rotation'])
    ts = b.named("tile_scale")
    b.link(b.xyz(ts, ts, 1.0), inst.inputs['Scale'])            # smaller across, same thickness
    rnd2 = b.node('FunctionNodeRandomValue', data_type='FLOAT')
    g = b.store(inst.outputs[0], "tile_random", rnd2.outputs[0], domain='INSTANCE')
    real = b.node('GeometryNodeRealizeInstances'); b.link(g, real.inputs['Geometry'])

    # --- the tip: a flat hex grid across the tip (in the YZ plane), each tile projected straight back
    # along the ship axis onto the nose. A gap-free flat grid projects to a gap-free covering, so the
    # tip is tiled smoothly right to the point; it meets the side rows at Tip Radius (in the mortar).
    at = b.math('MULTIPLY', a, G["Tip Tile"])
    wt = b.math('MULTIPLY', at, math.sqrt(3.0))
    tp = b.node('GeometryNodePoints'); b.link(b.math('MULTIPLY', G["Tip Grid"], G["Tip Grid"]), tp.inputs['Count'])
    ti = b.node('GeometryNodeInputIndex').outputs[0]
    ii = b.math('FLOOR', b.math('DIVIDE', ti, G["Tip Grid"]))
    jt = b.math('FLOORED_MODULO', ti, G["Tip Grid"])
    half = b.math('MULTIPLY', G["Tip Grid"], 0.5)
    ty = b.math('MULTIPLY', b.math('ADD', b.math('SUBTRACT', jt, half), b.math('MULTIPLY', b.math('FLOORED_MODULO', ii, 2.0), 0.5)), wt)
    tz = b.math('MULTIPLY', b.math('SUBTRACT', ii, half), b.math('MULTIPLY', at, 1.5))
    tr = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', ty, ty), b.math('MULTIPLY', tz, tz)))
    front = b.math('ADD', G["End X"], 1.0)
    trc = b.node('GeometryNodeRaycast')
    b.link(hull, trc.inputs['Target Geometry']); b.link(b.xyz(front, ty, tz), trc.inputs['Source Position'])
    trc.inputs['Ray Direction'].default_value = (-1.0, 0.0, 0.0); trc.inputs['Ray Length'].default_value = 10.0
    szt = b.node('GeometryNodeSampleNearestSurface', data_type='FLOAT')
    b.link(zone, szt.inputs['Mesh']); b.link(b.named("Tiles"), szt.inputs['Value'])
    b.link(trc.outputs['Hit Position'], szt.inputs['Sample Position'])
    tok = b.boolean('AND', b.cmp('LESS_THAN', tr, b.math('MULTIPLY_ADD', at, 0.85, G["Tip Radius"])), trc.outputs['Is Hit'])
    tok = b.boolean('AND', tok, b.cmp('GREATER_THAN', szt.outputs['Value'], 0.5))
    tg = b.store(tp.outputs[0], "keep", tok, data_type='BOOLEAN')
    tsp = b.node('GeometryNodeSetPosition'); b.link(tg, tsp.inputs['Geometry']); b.link(b.xyz(front, ty, tz), tsp.inputs['Position'])
    tdk = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(tsp.outputs[0], tdk.inputs['Geometry']); b.link(b.boolean('NOT', b.named("keep", 'BOOLEAN')), tdk.inputs['Selection'])
    tcyl = b.node('GeometryNodeMeshCylinder', fill_type='TRIANGLE_FAN')
    tcyl.inputs['Vertices'].default_value = 6
    tcyl.inputs['Fill Segments'].default_value = 2
    b.link(at, tcyl.inputs['Radius']); b.link(G["Tile Thickness"], tcyl.inputs['Depth'])
    ttop = b.cmp('GREATER_THAN', b.sep(b.node('GeometryNodeInputPosition').outputs[0])[2], 0.0)
    ttile = b.store(tcyl.outputs['Mesh'], "tile_top", ttop)
    ttile = b.store(ttile, "tip_tile", 1.0)
    tsm = b.node('GeometryNodeSetMaterial'); b.link(ttile, tsm.inputs['Geometry']); tsm.inputs['Material'].default_value = tile_mat
    tinst = b.node('GeometryNodeInstanceOnPoints')
    b.link(tdk.outputs[0], tinst.inputs['Points']); b.link(tsm.outputs[0], tinst.inputs['Instance'])
    tinst.inputs['Rotation'].default_value = (0.0, math.pi / 2, 0.0)   # tile axis along +X, corners along Z
    trnd = b.node('FunctionNodeRandomValue', data_type='FLOAT'); trnd.inputs['Seed'].default_value = 3
    tg = b.store(tinst.outputs[0], "tile_random", trnd.outputs[0], domain='INSTANCE')
    treal = b.node('GeometryNodeRealizeInstances'); b.link(tg, treal.inputs['Geometry'])
    half_gap = b.math('MULTIPLY', G["Seam Gap"], 0.5)
    rp = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    rtrim = b.node('GeometryNodeSetPosition'); b.link(real.outputs[0], rtrim.inputs['Geometry'])
    b.link(b.xyz(b.math('MINIMUM', rp[0], b.math('SUBTRACT', x_seam, half_gap)), rp[1], rp[2]), rtrim.inputs['Position'])
    tp3 = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    tr3 = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', tp3[1], tp3[1]), b.math('MULTIPLY', tp3[2], tp3[2])))
    k3 = b.math('MINIMUM', 1.0, b.math('DIVIDE', b.math('SUBTRACT', G["Tip Radius"], half_gap), b.math('MAXIMUM', tr3, 1e-6)))
    ttrim = b.node('GeometryNodeSetPosition'); b.link(treal.outputs[0], ttrim.inputs['Geometry'])
    b.link(b.xyz(tp3[0], b.math('MULTIPLY', tp3[1], k3), b.math('MULTIPLY', tp3[2], k3)), ttrim.inputs['Position'])
    join = b.node('GeometryNodeJoinGeometry')
    b.L.new(rtrim.outputs[0], join.inputs[0]); b.L.new(ttrim.outputs[0], join.inputs[0])

    # --- flush: every vertex onto the hull, bottom on the coating, top one tile thickness out ------
    # (side tiles along radial rays from the axis; tip tiles straight back along the ship axis)
    lift = b.math('MULTIPLY_ADD', b.named("tile_top"), G["Tile Thickness"], G["Coating Thickness"])
    pos = b.node('GeometryNodeInputPosition').outputs[0]
    p = b.sep(pos)
    rv, out_v, _ = b.ray_in(hull, p[0], b.math('ARCTAN2', p[2], p[1]))
    flush = b.vmath('ADD', rv.outputs['Hit Position'], b.vmath('SCALE', b.outward(rv, out_v), lift))
    xr = b.node('GeometryNodeRaycast')
    b.link(hull, xr.inputs['Target Geometry']); b.link(b.xyz(front, p[1], p[2]), xr.inputs['Source Position'])
    xr.inputs['Ray Direction'].default_value = (-1.0, 0.0, 0.0); xr.inputs['Ray Length'].default_value = 10.0
    xside = b.math('SIGN', b.sep(xr.outputs['Hit Normal'])[0])         # tip faces +X: make the normal face out
    xn = b.vmath('SCALE', xr.outputs['Hit Normal'], xside)
    tflush = b.vmath('ADD', xr.outputs['Hit Position'], b.vmath('SCALE', xn, lift))
    is_tip = b.cmp('GREATER_THAN', b.named("tip_tile"), 0.5)
    mixp = b.node('ShaderNodeMix', data_type='VECTOR'); b.link(is_tip, mixp.inputs[0])
    b.link(flush, mixp.inputs[4]); b.link(tflush, mixp.inputs[5])
    hit = b.boolean('OR', b.boolean('AND', is_tip, xr.outputs['Is Hit']), b.boolean('AND', b.boolean('NOT', is_tip), rv.outputs['Is Hit']))
    spv = b.node('GeometryNodeSetPosition')
    b.link(join.outputs[0], spv.inputs['Geometry']); b.link(mixp.outputs[1], spv.inputs['Position']); b.link(hit, spv.inputs['Selection'])
    b.link(spv.outputs[0], go.inputs[0])
    return ng


def build_coating(coat_mat):
    ng, gi, go = _group("KSA Heat Shield Coating", [
        ("Zone", OBJ, None, "Paint zone"),
        ("Coating Thickness", FLT, 0.004, "How far the coating sits off the steel, m"),
        ("Tile Thickness", FLT, 0.035, "Keep equal to the tiles' Tile Thickness: mortar fills the gaps up to the tile faces, m"),
        ("Mortar Recess", FLT, 0.001, "Mortar top this far under the tile faces (stops the two surfaces flickering), m"),
        ("Mortar From Radius", FLT, 1.8, "Black under-seal above this hull radius, m"),
        ("Mortar To Radius", FLT, 1.2, "Brown mortar (glued tiles) below this hull radius, m"),
    ])
    b = B(ng)
    G = gi.outputs
    zone = b.object_geo(G["Zone"])
    dl = b.node('GeometryNodeDeleteGeometry', domain='FACE')
    b.link(zone, dl.inputs['Geometry']); b.link(b.cmp('LESS_THAN', b.named("Underseal"), 0.5), dl.inputs['Selection'])
    p = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    R = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', p[1], p[1]), b.math('MULTIPLY', p[2], p[2])))
    mr = b.node('ShaderNodeMapRange', interpolation_type='SMOOTHSTEP')
    b.link(R, mr.inputs[0]); b.link(G["Mortar From Radius"], mr.inputs[1]); b.link(G["Mortar To Radius"], mr.inputs[2])
    g = b.store(dl.outputs[0], "mortar", mr.outputs[0])
    sp = b.node('GeometryNodeSetPosition'); b.link(g, sp.inputs['Geometry'])
    # where it is mortar (past halfway through the blend) it fills the gaps right up to the tile faces
    is_mortar = b.cmp('GREATER_THAN', mr.outputs[0], 0.5)
    lift = b.math('MULTIPLY_ADD', is_mortar, b.math('SUBTRACT', G["Tile Thickness"], G["Mortar Recess"]), G["Coating Thickness"])
    b.link(b.vmath('SCALE', b.node('GeometryNodeInputNormal').outputs[0], lift), sp.inputs['Offset'])
    sm = b.node('GeometryNodeSetMaterial'); b.link(sp.outputs[0], sm.inputs['Geometry']); sm.inputs['Material'].default_value = coat_mat
    sh = b.node('GeometryNodeSetShadeSmooth'); b.link(sm.outputs[0], sh.inputs['Mesh'])
    b.link(sh.outputs[0], go.inputs[0])
    return ng


def _tile_material():
    m = bpy.data.materials.get("KSAStarship_HeatTile") or bpy.data.materials.new("KSAStarship_HeatTile")
    m.use_nodes = True
    nt = m.node_tree; nt.nodes.clear()
    at = nt.nodes.new('ShaderNodeAttribute'); at.attribute_type = 'GEOMETRY'; at.attribute_name = "tile_random"
    ramp = nt.nodes.new('ShaderNodeValToRGB')  # mostly black, a few greyer (replaced/weathered) tiles
    e = ramp.color_ramp.elements
    e[0].position, e[0].color = 0.0, (0.018, 0.018, 0.02, 1)
    e[1].position, e[1].color = 1.0, (0.042, 0.042, 0.045, 1)
    mid = e.new(0.95); mid.color = (0.026, 0.026, 0.028, 1)
    nt.links.new(at.outputs['Fac'], ramp.inputs[0])
    rough = nt.nodes.new('ShaderNodeMapRange')
    rough.inputs[3].default_value, rough.inputs[4].default_value = 0.65, 0.85
    nt.links.new(at.outputs['Fac'], rough.inputs[0])
    bs = nt.nodes.new('ShaderNodeBsdfPrincipled')
    nt.links.new(ramp.outputs['Color'], bs.inputs['Base Color']); nt.links.new(rough.outputs[0], bs.inputs['Roughness'])
    out = nt.nodes.new('ShaderNodeOutputMaterial'); nt.links.new(bs.outputs[0], out.inputs['Surface'])
    for n_, node in enumerate((at, ramp, rough, bs, out)):
        node.location = (-900 + 250 * n_, 0)
    return m


def _coat_material(sheet_round=1.83, sheet_along=0.39, seam=0.004):
    """Matte black under-seal laid in rectangular sheets turned 90 deg to the steel's panels (the steel's
    are long along the ship: ring height x bay width; these are long round the hull), with faint seams
    and a slightly different finish per sheet; brown mortar where the coating's "mortar" attribute says."""
    m = bpy.data.materials.get("KSAStarship_TileCoating") or bpy.data.materials.new("KSAStarship_TileCoating")
    m.use_nodes = True
    nt = m.node_tree; nt.nodes.clear()
    b = B(nt)
    p = b.sep(b.node('ShaderNodeNewGeometry').outputs['Position'])     # world = ship frame (object at origin)
    R = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', p[1], p[1]), b.math('MULTIPLY', p[2], p[2])))
    arc = b.math('MULTIPLY', b.math('ARCTAN2', p[2], p[1]), 4.5)        # round the hull, at the barrel radius
    cu = b.math('DIVIDE', arc, sheet_round)
    cv = b.math('DIVIDE', p[0], sheet_along)
    cu = b.math('ADD', cu, b.math('MULTIPLY', b.math('FLOORED_MODULO', b.math('FLOOR', cv), 2.0), 0.5))  # staggered courses

    def edge_dist(c, size):
        return b.math('MULTIPLY', b.math('ABSOLUTE', b.math('SUBTRACT', b.math('FRACT', b.math('ADD', c, 0.5)), 0.5)), size)

    d = b.math('MINIMUM', edge_dist(cu, sheet_round), edge_dist(cv, sheet_along))
    seam_m = b.math('EXPONENT', b.math('MULTIPLY', b.math('POWER', b.math('DIVIDE', d, seam), 2.0), -1.0))
    wn = b.node('ShaderNodeTexWhiteNoise', noise_dimensions='3D')
    b.link(b.xyz(b.math('FLOOR', cu), b.math('FLOOR', cv), 3.0), wn.inputs['Vector'])
    sheet = wn.outputs['Value']
    tone = b.math('MULTIPLY_ADD', sheet, 0.008, 0.009)                  # 0.009..0.017 per sheet
    tone = b.math('MULTIPLY_ADD', seam_m, -0.004, tone)                 # seams a touch darker
    col = b.xyz(tone, tone, b.math('MULTIPLY', tone, 1.05))
    at = b.node('ShaderNodeAttribute', attribute_type='GEOMETRY', attribute_name="mortar")
    mix = b.node('ShaderNodeMix', data_type='RGBA')
    b.link(at.outputs['Fac'], mix.inputs[0]); b.link(col, mix.inputs[6])
    mix.inputs[7].default_value = (0.16, 0.09, 0.045, 1)                # brown mortar
    rough = b.math('MULTIPLY_ADD', sheet, 0.1, 0.82)
    rough = b.math('MULTIPLY_ADD', seam_m, 0.06, rough)
    bump = b.node('ShaderNodeBump'); bump.inputs['Strength'].default_value = 0.4
    bump.inputs['Distance'].default_value = 0.002
    b.link(b.math('MULTIPLY', seam_m, -1.0), bump.inputs['Height'])
    bs = b.node('ShaderNodeBsdfPrincipled')
    b.link(mix.outputs[2], bs.inputs['Base Color']); b.link(rough, bs.inputs['Roughness']); b.link(bump.outputs[0], bs.inputs['Normal'])
    out = b.node('ShaderNodeOutputMaterial'); b.link(bs.outputs[0], out.inputs['Surface'])
    for n_, node in enumerate(nt.nodes):
        node.location = ((n_ % 8) * 220 - 1600, -(n_ // 8) * 250)
    return m


def _collection():
    coll = bpy.data.collections.get(COLL)
    if coll is None:
        coll = bpy.data.collections.new(COLL)
        bpy.context.scene.collection.children.link(coll)
    return coll


def make_zone(force=False, step_x=0.12, steps_round=180, coverage_deg=100.0, wrap_from=3.2, wrap_to=2.6,
              underseal_margin=0.4):
    """The paint zone: a mesh on the body and nose shells (rings every step_x along the ship,
    steps_round round it), with "Tiles" and "Underseal" vertex groups. Keeps an existing zone (and
    its painting) unless force."""
    old = bpy.data.objects.get(ZONE)
    if old is not None and not force:
        return old
    dg = bpy.context.evaluated_depsgraph_get()
    verts, polys, xmax = [], [], -1e9
    for nm in HULL_OBJECTS:
        ev = bpy.data.objects[nm].evaluated_get(dg)
        me = ev.to_mesh()
        base = len(verts)
        for v in me.vertices:
            co = ev.matrix_world @ v.co
            verts.append(co); xmax = max(xmax, co.x)
        polys += [[base + i for i in p.vertices] for p in me.polygons]
        ev.to_mesh_clear()
    bvh = BVHTree.FromPolygons(verts, polys)
    cov = math.radians(coverage_deg)
    rows, x = [], -16.5 + 1e-3
    while x < xmax:
        ring = []
        for k in range(steps_round):
            th = BELLY + 2 * math.pi * k / steps_round
            d = Vector((0.0, math.cos(th), math.sin(th)))
            hit = bvh.ray_cast(Vector((x, 0, 0)) + d * FAR, -d, FAR)
            if hit[0] is None:
                break
            ring.append((hit[0], th))
        if len(ring) < steps_round:
            break
        rows.append(ring)
        x += step_x
    mverts, weights = [], []
    for ring in rows:
        for co, th in ring:
            r = math.hypot(co.y, co.z)
            t = min(max((wrap_from - r) / (wrap_from - wrap_to), 0.0), 1.0)
            t = t * t * (3 - 2 * t)                         # smoothstep: full wrap towards the tip
            c = cov + t * (math.pi - cov)
            off = abs((th - BELLY + math.pi) % (2 * math.pi) - math.pi)
            beyond = max(0.0, off - c) * r                  # metres outside the tiled side
            mverts.append(co)
            weights.append((1.0 if beyond <= 0.0 else 0.0, 1.0 if beyond <= underseal_margin else 0.0))
    faces = []
    n = steps_round
    for a_ in range(len(rows) - 1):
        for k in range(n):
            faces.append((a_ * n + k, a_ * n + (k + 1) % n, (a_ + 1) * n + (k + 1) % n, (a_ + 1) * n + k))
    tip = len(mverts)
    mverts.append(Vector((xmax, 0.0, 0.0))); weights.append((1.0, 1.0))
    last = (len(rows) - 1) * n
    faces += [(last + k, last + (k + 1) % n, tip) for k in range(n)]
    me = bpy.data.meshes.new(ZONE)
    me.from_pydata([tuple(v) for v in mverts], [], faces)
    me.update()
    # outward normals
    f0 = me.polygons[0]
    if f0.normal.dot(Vector((0.0, f0.center.y, f0.center.z)).normalized()) < 0:
        me.flip_normals()
    if old is not None:
        old_me = old.data
        old.data = me
        bpy.data.meshes.remove(old_me)
        obj = old
        for vg in list(obj.vertex_groups):
            obj.vertex_groups.remove(vg)
    else:
        obj = bpy.data.objects.new(ZONE, me)
        _collection().objects.link(obj)
    tg, ug = obj.vertex_groups.new(name="Tiles"), obj.vertex_groups.new(name="Underseal")
    for vi, (wt, wu) in enumerate(weights):
        tg.add([vi], wt, 'REPLACE'); ug.add([vi], wu, 'REPLACE')
    obj.display_type = 'WIRE'
    obj.hide_render = True
    obj.hide_set(True)
    return obj


def _object(name, group, coll, objects):
    o = bpy.data.objects.get(name)
    if o is None:
        o = bpy.data.objects.new(name, bpy.data.meshes.new(name))
    for c in list(o.users_collection):
        c.objects.unlink(o)
    coll.objects.link(o)
    mod = next((m for m in o.modifiers if m.type == 'NODES'), None) or o.modifiers.new(group.name, 'NODES')
    mod.node_group = group
    # a modifier made before the group's sockets were (re)built keeps zeros: push the defaults in
    for it in group.interface.items_tree:
        if it.item_type == 'SOCKET' and it.in_out == 'INPUT':
            target = getattr(mod.properties.inputs, it.identifier)   # Blender 5.x modifier inputs
            if it.name in objects:
                target.value = objects[it.name]
            elif hasattr(it, "default_value"):
                target.value = it.default_value
    return o


def build():
    coll = _collection()
    zone = make_zone()
    hull = {"Body": bpy.data.objects[HULL_OBJECTS[0]], "Nose": bpy.data.objects[HULL_OBJECTS[1]], "Zone": zone}
    tiles = _object("Heat shield tiles", build_tiles(_tile_material()), coll, hull)
    coat = _object("Heat shield coating", build_coating(_coat_material()), coll, hull)
    return tiles, coat, zone


# ---------------------------------------------------------------------------------------------------
# Flaps: tiles on the windward side (local -Z), round the rounded edge and onto the top.
#
# The flap is a slab in its own XY plane (thickness along local Z). One hex lattice is laid in that
# plane and "unrolled" across the edge: a lattice point inside the planform lands on the underside;
# one up to Edge Length outside it lands round the edge; one further out lands on the top, the same
# distance back in from the edge (up to Wrap Width). Distances survive the fold, so tiles stay snug
# as they wrap. Every tile vertex is then snapped onto the flap surface, so tiles bend over the edge.
# The tiles/coating objects are parented to their flap and carry the flap's Mirror modifier, so the
# starboard flap gets them too.

FLAP_OBJECTS = ("Flap aft", "Flap forward")


def _port_flap(b, gi):
    """The flap's own (port) surface in its local space: the evaluated flap minus its mirrored copy."""
    oi = b.node('GeometryNodeObjectInfo', transform_space='ORIGINAL')
    b.link(gi.outputs["Flap"], oi.inputs['Object'])
    p = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    lo, hi = b.sep(gi.outputs["Keep Min"]), b.sep(gi.outputs["Keep Max"])
    out = None
    for k in range(3):
        o = b.boolean('OR', b.cmp('LESS_THAN', p[k], lo[k]), b.cmp('GREATER_THAN', p[k], hi[k]))
        out = o if out is None else b.boolean('OR', out, o)
    dl = b.node('GeometryNodeDeleteGeometry', domain='FACE')
    b.link(oi.outputs['Geometry'], dl.inputs['Geometry']); b.link(out, dl.inputs['Selection'])
    return dl.outputs[0]


def _planform(b, port):
    """The flap's outline, flattened to z = 0, as a filled convex polygon."""
    p = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    sp = b.node('GeometryNodeSetPosition'); b.link(port, sp.inputs['Geometry'])
    b.link(b.xyz(p[0], p[1], 0.0), sp.inputs['Position'])
    hull = b.node('GeometryNodeConvexHull'); b.link(sp.outputs[0], hull.inputs['Geometry'])
    return hull.outputs[0]


def _proximity(b, target, pos, element):
    n = b.node('GeometryNodeProximity', target_element=element)
    b.link(target, n.inputs['Target']); b.link(pos, n.inputs['Source Position'])
    return n.outputs['Position'], n.outputs['Distance']


def _nearest_normal(b, mesh, pos):
    n = b.node('GeometryNodeSampleNearestSurface', data_type='FLOAT_VECTOR')
    b.link(mesh, n.inputs['Mesh']); b.link(b.node('GeometryNodeInputNormal').outputs[0], n.inputs['Value'])
    b.link(pos, n.inputs['Sample Position'])
    return n.outputs['Value']


def _unroll(b, G, plan, port, q):
    """Lattice point q (flap plane, z = 0) -> point on the flap: underside inside the planform,
    round the edge just outside it, back in on the top further out. Returns (surface point,
    outward normal, signed distance outside the outline, edge length)."""
    c, dist = _proximity(b, plan, q, 'EDGES')                        # nearest point on the outline
    _, din = _proximity(b, plan, q, 'FACES')
    inside = b.cmp('LESS_THAN', din, 0.0005)
    d = b.math('MULTIPLY', dist, b.math('SUBTRACT', 1.0, b.math('MULTIPLY', inside, 2.0)))   # signed, + outside
    out2 = b.vmath('NORMALIZE', b.vmath('SUBTRACT', q, c))
    Le, Re = G["Edge Length"], G["Half Thickness"]
    phi = b.math('MULTIPLY', b.math('DIVIDE', b.math('MAXIMUM', d, 0.0), Le), math.pi)
    phi = b.math('MINIMUM', phi, math.pi)
    edge2 = b.vmath('ADD', c, b.vmath('SCALE', out2, b.math('MULTIPLY', Re, b.math('SINE', phi))))
    top2 = b.vmath('SUBTRACT', c, b.vmath('SCALE', out2, b.math('SUBTRACT', d, Le)))
    on_edge = b.cmp('GREATER_THAN', d, 0.0)
    on_top = b.cmp('GREATER_THAN', d, Le)
    mix1 = b.node('ShaderNodeMix', data_type='VECTOR'); b.link(on_edge, mix1.inputs[0])
    b.link(q, mix1.inputs[4]); b.link(edge2, mix1.inputs[5])
    mix2 = b.node('ShaderNodeMix', data_type='VECTOR'); b.link(on_top, mix2.inputs[0])
    b.link(mix1.outputs[1], mix2.inputs[4]); b.link(top2, mix2.inputs[5])
    p2 = b.sep(mix2.outputs[1])
    zt = b.math('SUBTRACT', G["Mid Z"], b.math('MULTIPLY', Re, b.math('COSINE', phi)))
    target = b.xyz(p2[0], p2[1], zt)
    surf, _ = _proximity(b, port, target, 'FACES')
    normal = b.vmath('NORMALIZE', _nearest_normal(b, port, target))
    return surf, normal, d, Le


FLAP_COMMON = [
    ("Flap", OBJ, None, "The flap object"),
    ("Keep Min", 'NodeSocketVector', (0, 0, 0), "Flap's own bounding box (local), to drop its mirrored copy"),
    ("Keep Max", 'NodeSocketVector', (0, 0, 0), ""),
    ("Mid Z", FLT, 0.2, "Local Z of the flap's mid-plane"),
    ("Half Thickness", FLT, 0.18, "m"),
    ("Edge Length", FLT, 0.6, "Distance round the edge from underside to top, m"),
    ("Wrap Width", FLT, 0.3, "How far the tiles come back in on the top, m"),
    ("Coating Thickness", FLT, 0.004, "m"),
]


def build_flap_tiles(tile_mat):
    ng, gi, go = _group("KSA Heat Shield Flap Tiles", FLAP_COMMON + [
        ("Tile Radius", FLT, 0.11, "Hexagon corner radius, m"),
        ("Tile Thickness", FLT, 0.035, "m"),
        ("Grid Origin", 'NodeSocketVector', (0, 0, 0), "Lattice corner (local), clear of the unrolled edge"),
        ("Rows", INT, 30, ""), ("Columns", INT, 60, ""),
        ("Missing Tiles", FLT, 0.0, ""),
    ])
    b = B(ng)
    G = gi.outputs
    port = _port_flap(b, gi)
    plan = _planform(b, port)
    a = G["Tile Radius"]
    w = b.math('MULTIPLY', a, math.sqrt(3.0))
    pitch = b.math('MULTIPLY', a, 1.5)
    pts = b.node('GeometryNodePoints'); b.link(b.math('MULTIPLY', G["Rows"], G["Columns"]), pts.inputs['Count'])
    idx = b.node('GeometryNodeInputIndex').outputs[0]
    i = b.math('FLOOR', b.math('DIVIDE', idx, G["Columns"]))
    j = b.math('FLOORED_MODULO', idx, G["Columns"])
    org = b.sep(G["Grid Origin"])
    qx = b.math('ADD', org[0], b.math('MULTIPLY', b.math('ADD', j, b.math('MULTIPLY', b.math('FLOORED_MODULO', i, 2.0), 0.5)), w))
    qy = b.math('MULTIPLY_ADD', i, pitch, org[1])
    q = b.xyz(qx, qy, 0.0)
    surf, normal, d, Le = _unroll(b, gi.outputs, plan, port, q)
    rnd = b.node('FunctionNodeRandomValue', data_type='FLOAT'); rnd.inputs['Seed'].default_value = 11
    keep = b.boolean('AND', b.cmp('LESS_THAN', d, b.math('ADD', Le, G["Wrap Width"])),
                     b.cmp('GREATER_EQUAL', rnd.outputs[0], G["Missing Tiles"]))
    g = b.store(pts.outputs[0], "keep", keep, data_type='BOOLEAN')
    g = b.store(g, "tile_normal", normal, data_type='FLOAT_VECTOR')
    sp = b.node('GeometryNodeSetPosition'); b.link(g, sp.inputs['Geometry']); b.link(surf, sp.inputs['Position'])
    dk = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(sp.outputs[0], dk.inputs['Geometry']); b.link(b.boolean('NOT', b.named("keep", 'BOOLEAN')), dk.inputs['Selection'])
    cyl = b.node('GeometryNodeMeshCylinder', fill_type='TRIANGLE_FAN')
    cyl.inputs['Vertices'].default_value = 6
    cyl.inputs['Fill Segments'].default_value = 2
    b.link(a, cyl.inputs['Radius']); b.link(G["Tile Thickness"], cyl.inputs['Depth'])
    top = b.cmp('GREATER_THAN', b.sep(b.node('GeometryNodeInputPosition').outputs[0])[2], 0.0)
    tile = b.store(cyl.outputs['Mesh'], "tile_top", top)
    sm = b.node('GeometryNodeSetMaterial'); b.link(tile, sm.inputs['Geometry']); sm.inputs['Material'].default_value = tile_mat
    al1 = b.node('FunctionNodeAlignRotationToVector', axis='Z'); b.link(b.named("tile_normal", 'FLOAT_VECTOR'), al1.inputs['Vector'])
    al2 = b.node('FunctionNodeAlignRotationToVector', axis='X', pivot_axis='Z')
    b.link(al1.outputs[0], al2.inputs['Rotation']); al2.inputs['Vector'].default_value = (1.0, 0.0, 0.0)
    inst = b.node('GeometryNodeInstanceOnPoints')
    b.link(dk.outputs[0], inst.inputs['Points']); b.link(sm.outputs[0], inst.inputs['Instance']); b.link(al2.outputs[0], inst.inputs['Rotation'])
    rnd2 = b.node('FunctionNodeRandomValue', data_type='FLOAT')
    g = b.store(inst.outputs[0], "tile_random", rnd2.outputs[0], domain='INSTANCE')
    real = b.node('GeometryNodeRealizeInstances'); b.link(g, real.inputs['Geometry'])
    # flush: every vertex onto the flap surface, bottom on the coating, top one tile thickness out
    pv = b.node('GeometryNodeInputPosition').outputs[0]
    sv, _ = _proximity(b, port, pv, 'FACES')
    nv = b.vmath('NORMALIZE', _nearest_normal(b, port, pv))
    lift = b.math('MULTIPLY_ADD', b.named("tile_top"), G["Tile Thickness"], G["Coating Thickness"])
    spv = b.node('GeometryNodeSetPosition')
    b.link(real.outputs[0], spv.inputs['Geometry']); b.link(b.vmath('ADD', sv, b.vmath('SCALE', nv, lift)), spv.inputs['Position'])
    b.link(spv.outputs[0], go.inputs[0])
    return ng


def build_flap_coating(coat_mat):
    """The under-seal: a fine grid in the flap plane put through the same unroll as the tiles, so it
    covers the underside, the edge and the top band, and nothing else."""
    ng, gi, go = _group("KSA Heat Shield Flap Coating", FLAP_COMMON + [
        ("Margin", FLT, 0.08, "Coating beyond the tiles on the top, m"),
        ("Grid Origin", 'NodeSocketVector', (0, 0, 0), "Lattice corner (local)"),
        ("Grid Size", 'NodeSocketVector', (1, 1, 0), "Lattice extent (local), m"),
        ("Grid Step", FLT, 0.04, "m"),
    ])
    b = B(ng)
    G = gi.outputs
    port = _port_flap(b, gi)
    plan = _planform(b, port)
    size = b.sep(G["Grid Size"])
    grid = b.node('GeometryNodeMeshGrid')
    b.link(size[0], grid.inputs['Size X']); b.link(size[1], grid.inputs['Size Y'])
    b.link(b.math('ADD', b.math('FLOOR', b.math('DIVIDE', size[0], G["Grid Step"])), 1.0), grid.inputs['Vertices X'])
    b.link(b.math('ADD', b.math('FLOOR', b.math('DIVIDE', size[1], G["Grid Step"])), 1.0), grid.inputs['Vertices Y'])
    centre = b.vmath('ADD', G["Grid Origin"], b.vmath('SCALE', G["Grid Size"], 0.5))
    q = b.vmath('ADD', b.node('GeometryNodeInputPosition').outputs[0], centre)
    surf, normal, d, Le = _unroll(b, G, plan, port, q)
    g = b.store(grid.outputs['Mesh'], "d_out", d)
    g = b.store(g, "c_pos", b.vmath('ADD', surf, b.vmath('SCALE', normal, G["Coating Thickness"])), data_type='FLOAT_VECTOR')
    dl = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(g, dl.inputs['Geometry'])
    b.link(b.cmp('GREATER_THAN', b.named("d_out"), b.math('ADD', Le, b.math('ADD', G["Wrap Width"], G["Margin"]))),
           dl.inputs['Selection'])
    sp = b.node('GeometryNodeSetPosition'); b.link(dl.outputs[0], sp.inputs['Geometry'])
    b.link(b.named("c_pos", 'FLOAT_VECTOR'), sp.inputs['Position'])
    sm = b.node('GeometryNodeSetMaterial'); b.link(sp.outputs[0], sm.inputs['Geometry']); sm.inputs['Material'].default_value = coat_mat
    sh = b.node('GeometryNodeSetShadeSmooth'); b.link(sm.outputs[0], sh.inputs['Mesh'])
    b.link(sh.outputs[0], go.inputs[0])
    return ng


def _flap_inputs(flap, tile_radius=0.11, wrap=0.3):
    """Per-flap inputs measured from its base mesh and Bevel modifier."""
    co = [v.co for v in flap.data.vertices]
    lo = Vector([min(v[k] for v in co) for k in range(3)])
    hi = Vector([max(v[k] for v in co) for k in range(3)])
    h = hi.z - lo.z
    bev = next((m for m in flap.modifiers if m.type == 'BEVEL'), None)
    rb = min(bev.width, h / 2) if bev else 0.0
    edge = math.pi * rb + (h - 2 * rb)          # underside to top, round the bevelled edge
    pad = edge + wrap + 2 * tile_radius
    w, pitch = tile_radius * math.sqrt(3.0), tile_radius * 1.5
    m = Vector((0.05, 0.05, 0.05))
    return {"Keep Min": lo - m, "Keep Max": hi + m, "Mid Z": (lo.z + hi.z) / 2, "Half Thickness": h / 2,
            "Edge Length": edge, "Wrap Width": wrap, "Tile Radius": tile_radius,
            "Grid Origin": Vector((lo.x - pad, lo.y - pad, 0.0)),
            "Grid Size": Vector((hi.x - lo.x + 2 * pad, hi.y - lo.y + 2 * pad, 0.0)),
            "Columns": int((hi.x - lo.x + 2 * pad) / w) + 2, "Rows": int((hi.y - lo.y + 2 * pad) / pitch) + 2}


def _flap_object(name, group, coll, flap, values):
    o = _object(name, group, coll, {"Flap": flap})
    o.parent = flap
    o.matrix_parent_inverse.identity()
    o.matrix_basis.identity()
    mod = next(m for m in o.modifiers if m.type == 'NODES')
    for it in group.interface.items_tree:
        if it.item_type == 'SOCKET' and it.in_out == 'INPUT' and it.name in values:
            getattr(mod.properties.inputs, it.identifier).value = values[it.name]
    fm = next((m for m in flap.modifiers if m.type == 'MIRROR'), None)
    mm = next((m for m in o.modifiers if m.type == 'MIRROR'), None)
    if fm is not None:
        mm = mm or o.modifiers.new("Mirror (starboard)", 'MIRROR')
        mm.use_axis = fm.use_axis
        mm.use_bisect_axis, mm.use_bisect_flip_axis = fm.use_bisect_axis, fm.use_bisect_flip_axis
        mm.mirror_object = fm.mirror_object
        mm.use_mirror_merge = False
    return o


def build_flaps():
    coll = _collection()
    tg, cg = build_flap_tiles(_tile_material()), build_flap_coating(_coat_material())
    made = []
    for nm in FLAP_OBJECTS:
        flap = bpy.data.objects[nm]
        vals = _flap_inputs(flap)
        made.append(_flap_object(f"Heat shield tiles ({nm})", tg, coll, flap, vals))
        made.append(_flap_object(f"Heat shield coating ({nm})", cg, coll, flap, vals))
    return made
