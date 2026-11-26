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
  * "Heat shield tiles": hexagonal tiles, a Tile Gap apart, flush with the hull. Identical flat tiles
    can only cover a surface that unrolls flat (a cylinder, a true cone); the ogive nose curves both
    ways, and closed rows round a narrowing hull must drop tiles somewhere. So the tiles are laid out
    flat in a map of the hull and every tile vertex is carried onto the hull through the same map:
    neighbours keep their shared edges, with no gaps or overlaps opening anywhere.
      - Side tiles: the conformal map (u = integral of ds / r along the surface, angle round). It keeps
        angles, so every tile stays a regular hexagon, its size in proportion to the hull radius: the
        Tile Radius on the barrel (a whole number of tiles round it, so rows close on top), shrinking
        steadily up the nose. Rows start at the aft end; each row has a tile on the belly line or
        straddling it.
      - The point: where side tiles would get smaller than Smallest Tile, a joint ring (Seam Gap) hands
        over to a flat grid of the smallest tiles round the point, carried onto the nose by distance
        from the point along the surface and angle round. Lengths along the hull are kept; round it
        the tiles narrow towards the joint (about a third, where the hull's circle is smaller than
        that distance's).
    Tiles crossing the shield's edges (the sides, the fin band, the hoop on top) are trimmed to them
    in the map, so the edges are straight lines.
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
MORTAR = 0.0             # the tiles' and coating's mortar (smears, joints, filled gaps): off for now (messy)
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


def _hex_edge(b, p, a):
    """0 at a tile's centre, 1 anywhere on its rim (hexagon with corners along local X, corner radius a)."""
    c30, s30 = math.cos(math.radians(30)), 0.5
    d1 = b.math('ABSOLUTE', b.math('ADD', b.math('MULTIPLY', p[0], c30), b.math('MULTIPLY', p[1], s30)))
    d2 = b.math('ABSOLUTE', p[1])
    d3 = b.math('ABSOLUTE', b.math('SUBTRACT', b.math('MULTIPLY', p[1], s30), b.math('MULTIPLY', p[0], c30)))
    return b.math('DIVIDE', b.math('MAXIMUM', b.math('MAXIMUM', d1, d2), d3), b.math('MULTIPLY', a, c30))


def _tile_gaps(b, geo, smear_from, smear_to):
    """Measure the gap round every tile and set its smear. From the middle of each top edge a short ray
    goes out sideways (just under the top face) until it meets a neighbouring tile; the six readings
    are averaged per tile ("tile_gap", up to 3 cm). Smear = how tightly it curves ("tile_R", local
    radius of curvature) times how gappy it is. Needs "tile_id" = the tile's position in the realized
    mesh, and "tile_top", "tile_edge", "tile_normal", "tile_R" on the vertices."""
    sel = b.boolean('AND', b.cmp('GREATER_THAN', b.named("tile_top"), 0.99), b.cmp('GREATER_THAN', b.named("tile_edge"), 0.99))
    m2p = b.node('GeometryNodeMeshToPoints', mode='EDGES')
    b.link(geo, m2p.inputs['Mesh']); b.link(sel, m2p.inputs['Selection'])
    rim = m2p.outputs['Points']
    pos = b.node('GeometryNodeInputPosition').outputs[0]
    tid = b.named("tile_id")
    # rim points per tile (6, or more on a subdivided tile), and where each tile's run of them starts
    cnt = b.node('GeometryNodeAccumulateField', data_type='FLOAT', domain='POINT')
    b.link(1.0, cnt.inputs['Value']); b.link(tid, cnt.inputs['Group ID'])
    n_rim = cnt.outputs['Total']
    eg = b.node('GeometryNodeAccumulateField', data_type='FLOAT', domain='EDGE')        # rim edges before, all
    b.link(sel, eg.inputs['Value'])
    et = b.node('GeometryNodeAccumulateField', data_type='FLOAT', domain='EDGE')        # rim edges before, this tile
    b.link(sel, et.inputs['Value']); b.link(tid, et.inputs['Group ID'])
    geo = b.store(geo, "rim_first", b.math('SUBTRACT', eg.outputs['Trailing'], et.outputs['Trailing']), domain='EDGE')
    acc = b.node('GeometryNodeAccumulateField', data_type='FLOAT_VECTOR', domain='POINT')
    b.link(pos, acc.inputs['Value']); b.link(tid, acc.inputs['Group ID'])
    centre = b.vmath('SCALE', acc.outputs['Total'], b.math('DIVIDE', 1.0, n_rim))
    out = b.vmath('NORMALIZE', b.vmath('SUBTRACT', pos, centre))
    n = b.vmath('NORMALIZE', b.named("tile_normal", 'FLOAT_VECTOR'))
    # a point 3 cm out from the edge, just under the top face: covered by a neighbouring tile (seen
    # from above) means the neighbour is within 3 cm; then a ray
    # back towards this tile, stopping short of its own wall, finds the neighbour's near wall: the
    # gap is what's left (0 if the walls touch). Not inside anything: the edge is open (3 cm or more).
    reach = 0.03
    start = b.vmath('ADD', b.vmath('ADD', pos, b.vmath('SCALE', out, reach)), b.vmath('SCALE', n, -0.004))
    back = b.vmath('SCALE', out, -1.0)

    def cast(direction, length):
        r = b.node('GeometryNodeRaycast')
        b.link(geo, r.inputs['Target Geometry']); b.link(start, r.inputs['Source Position'])
        b.link(direction, r.inputs['Ray Direction']); r.inputs['Ray Length'].default_value = length
        behind = b.cmp('GREATER_THAN', b.vmath('DOT_PRODUCT', r.outputs['Hit Normal'], direction, out=1), 0.0)
        return r, b.boolean('AND', r.outputs['Is Hit'], behind)

    # which tile covers the probe point: look straight down on it from above the tiles
    down = b.node('GeometryNodeRaycast', data_type='FLOAT')
    b.link(geo, down.inputs['Target Geometry']); b.link(b.named("tile_id"), down.inputs['Attribute'])
    b.link(b.vmath('ADD', start, b.vmath('SCALE', n, 0.1)), down.inputs['Source Position'])
    b.link(b.vmath('SCALE', n, -1.0), down.inputs['Ray Direction']); down.inputs['Ray Length'].default_value = 0.2
    in_nb = b.boolean('AND', down.outputs['Is Hit'],
                      b.cmp('GREATER_THAN', b.math('ABSOLUTE', b.math('SUBTRACT', down.outputs['Attribute'], tid)), 0.5))
    r_back, wall = cast(back, reach - 0.0005)
    near_gap = b.node('ShaderNodeMix', data_type='FLOAT')
    b.link(wall, near_gap.inputs[0]); near_gap.inputs[2].default_value = 0.0
    b.link(b.math('MAXIMUM', b.math('SUBTRACT', reach, r_back.outputs['Hit Distance']), 0.0), near_gap.inputs[3])
    gap = b.node('ShaderNodeMix', data_type='FLOAT')
    b.link(in_nb, gap.inputs[0]); gap.inputs[2].default_value = reach; b.link(near_gap.outputs[0], gap.inputs[3])
    acc2 = b.node('GeometryNodeAccumulateField', data_type='FLOAT', domain='POINT')
    b.link(gap.outputs[0], acc2.inputs['Value']); b.link(tid, acc2.inputs['Group ID'])
    rim = b.store(rim, "tgap", b.math('DIVIDE', acc2.outputs['Total'], n_rim))
    rim = b.store(rim, "egap", gap.outputs[0])
    tile_gap = b.sample_index(rim, b.named("tgap"), b.math('ROUND', b.named("rim_first")))
    g = b.store(geo, "tile_gap", tile_gap)
    # the gap at each vertex: from the nearest edge middle (a wall's corners take the gap it faces)
    ne = b.node('GeometryNodeSampleNearest', domain='POINT')
    b.link(rim, ne.inputs['Geometry']); b.link(b.node('GeometryNodeInputPosition').outputs[0], ne.inputs['Sample Position'])
    g = b.store(g, "edge_gap", b.sample_index(rim, b.named("egap"), ne.outputs['Index']))
    curv = b.node('ShaderNodeMapRange', interpolation_type='SMOOTHSTEP')
    b.link(b.named("tile_R"), curv.inputs[0]); b.link(smear_from, curv.inputs[1]); b.link(smear_to, curv.inputs[2])
    gappy = b.node('ShaderNodeMapRange', interpolation_type='SMOOTHSTEP')
    b.link(b.named("tile_gap"), gappy.inputs[0]); b.link(0.002, gappy.inputs[1]); b.link(0.012, gappy.inputs[2])
    gappy.inputs[3].default_value = 0.6     # even snug tiles (2 mm) carry a good share
    # glued tiles (their "joint", set by zone: the nose ahead of the joint ring, the flaps' edge bands)
    # carry smears all over, their randomness from the tile material; elsewhere the curvature falloff
    return b.store(g, "smear", b.math('MAXIMUM', b.named("joint"), b.math('MULTIPLY', curv.outputs[0], gappy.outputs[0])))


JITTER_INPUTS = [
    ("Tile Shift Jitter", FLT, 0.0004, "Each tile shifted up to this in the surface (the gaps vary), m"),
    ("Tile Turn Jitter", FLT, 0.4, "Each tile turned up to this, degrees"),
    ("Tile Height Jitter", FLT, 0.0006, "Each tile's face up to this proud of or below its neighbours', m"),
    ("Tile Tilt Jitter", FLT, 0.0008, "Each tile's face tipped up to this at its rim, m"),
]


def _rand(b, k):
    """Another per-tile random number in 0..1, from the tile's "tile_random"."""
    return b.math('FRACT', b.math('MULTIPLY', b.named("tile_random"), k))


def _jitter_plane(b, G, geo, radius):
    """Shift and turn every tile a little in the layout plane (before it is carried onto the hull), so
    the tiles aren't machine-perfect. `radius` is the tile's corner radius in plane units; "tile_a" is
    the same in metres."""
    loc = b.sep(b.named("tile_local", 'FLOAT_VECTOR'))
    rs = b.math('MULTIPLY', radius, b.named("tile_shrink"))
    ang = b.math('MULTIPLY', b.math('MULTIPLY_ADD', _rand(b, 13.1), 2.0, -1.0), b.math('RADIANS', G["Tile Turn Jitter"]))
    per_m = b.math('DIVIDE', radius, b.math('MAXIMUM', b.named("tile_a"), 1e-6))     # plane units per metre
    sh = b.math('MULTIPLY', b.math('MULTIPLY', _rand(b, 19.7), G["Tile Shift Jitter"]), per_m)
    sa = b.math('MULTIPLY', _rand(b, 17.3), 2 * math.pi)
    dx = b.math('ADD', b.math('MULTIPLY', b.math('MULTIPLY', ang, -1.0), b.math('MULTIPLY', loc[1], rs)), b.math('MULTIPLY', sh, b.math('COSINE', sa)))
    dy = b.math('ADD', b.math('MULTIPLY', ang, b.math('MULTIPLY', loc[0], rs)), b.math('MULTIPLY', sh, b.math('SINE', sa)))
    sp = b.node('GeometryNodeSetPosition'); b.link(geo, sp.inputs['Geometry']); b.link(b.xyz(dx, dy, 0.0), sp.inputs['Offset'])
    return sp.outputs[0]


def _jitter_lift(b, G):
    """Extra lift for a tile's top face: a little proud or low, and tipped a little."""
    loc = b.sep(b.named("tile_local", 'FLOAT_VECTOR'))
    h = b.math('MULTIPLY', b.math('MULTIPLY_ADD', _rand(b, 23.9), 2.0, -1.0), G["Tile Height Jitter"])
    ta = b.math('MULTIPLY', _rand(b, 29.3), 2 * math.pi)
    tilt = b.math('MULTIPLY', b.math('ADD', b.math('MULTIPLY', loc[0], b.math('COSINE', ta)), b.math('MULTIPLY', loc[1], b.math('SINE', ta))),
                  b.math('MULTIPLY', _rand(b, 31.7), G["Tile Tilt Jitter"]))
    return b.math('MULTIPLY', b.named("tile_top"), b.math('ADD', h, tilt))


def _tile_id(b, pts, offset=0.0):
    idx = b.node('GeometryNodeInputIndex').outputs[0]
    return b.store(pts, "tile_id", b.math('ADD', idx, offset))


def _mortar(b, G, tiles_geo):
    """Returns (fill, colour), both from the nearest tile's "joint": where the tiles are glued (the
    nose's point, the flaps' edges) the coating is mortar, risen flush to fill every gap; elsewhere it
    is black under-seal."""
    n = b.node('GeometryNodeSampleNearestSurface', data_type='FLOAT')
    b.link(tiles_geo, n.inputs['Mesh']); b.link(b.named("joint"), n.inputs['Value'])
    b.link(b.node('GeometryNodeInputPosition').outputs[0], n.inputs['Sample Position'])
    return n.outputs['Value'], n.outputs['Value']


MORTAR_INPUTS = [
    ("Tiles", OBJ, None, "The tiles object: the coating is mortar where its tiles are glued (their \"joint\")"),
]


FIN_INPUTS = [
    ("Fin Extra", 'NodeSocketFloat', 12.5, "Extra coverage in the band behind the forward fins (their entry wake), degrees"),
    ("Fin Band Aft X", 'NodeSocketFloat', 20.45, "Aft end of the band: about one fin chord behind the trailing edge, m"),
    ("Fin Band Fwd X", 'NodeSocketFloat', 24.65, "Forward end of the band (a quarter chord forward of the fins' trailing edge), m"),
    ("Fin Band Ramp", 'NodeSocketFloat', 0.8, "Length of the diagonal step at each end of the band, m"),
]


def _cov_x(b, G, x):
    """Half-angle of the tiled side at ship X: Coverage, plus Fin Extra in a trapezoidal band behind the
    forward fins (steps up at their trailing edge, runs about a chord aft, steps back down)."""
    half = b.math('MULTIPLY', G["Fin Band Ramp"], 0.5)
    up = b.node('ShaderNodeMapRange', clamp=True)                   # rising at the aft end
    b.link(x, up.inputs[0]); b.link(b.math('SUBTRACT', G["Fin Band Aft X"], half), up.inputs[1])
    b.link(b.math('ADD', G["Fin Band Aft X"], half), up.inputs[2])
    down = b.node('ShaderNodeMapRange', clamp=True)                 # falling at the trailing edge
    b.link(x, down.inputs[0]); b.link(b.math('ADD', G["Fin Band Fwd X"], half), down.inputs[1])
    b.link(b.math('SUBTRACT', G["Fin Band Fwd X"], half), down.inputs[2])
    t = b.math('MINIMUM', up.outputs[0], down.outputs[0])
    return b.math('RADIANS', b.math('MULTIPLY_ADD', t, G["Fin Extra"], G["Coverage"]))


def fin_coverage_deg(x, coverage=95.0, extra=12.5, aft=20.45, fwd=24.65, ramp=0.8):
    up = min(max((x - (aft - ramp / 2)) / ramp, 0.0), 1.0)
    down = min(max(((fwd + ramp / 2) - x) / ramp, 0.0), 1.0)
    return coverage + extra * min(up, down)


def build_tiles(tile_mat):
    ng, gi, go = _group("KSA Heat Shield Tiles", FIN_INPUTS + [
        ("Body", OBJ, None, "Body shell"), ("Nose", OBJ, None, "Nose shell"), ("Zone", OBJ, None, "Paint zone"),
        ("Tile Radius", FLT, 0.135, "Hexagon corner radius on the barrel, m (flat to flat = 1.732 x this)"),
        ("Smallest Tile", FLT, 0.35, "Smallest tile, as a fraction of Tile Radius: up the nose tiles shrink with the hull radius to this, and the point is tiled at this size"),
        ("Tile Gap", FLT, 0.002, "Gap between neighbouring tiles, m"),
        ("Blend 1", OBJ, None, "A shroud (loft.py): hull tiles near it are glued (mortared), so its tiles and the hull's meet in mortar"),
        ("Blend 2", OBJ, None, "Another shroud"),
        ("Blend Width", FLT, 0.2, "How far from a shroud hull tiles are glued, m"),
        ("Tile Thickness", FLT, 0.035, "m"),
        ("Coating Thickness", FLT, 0.004, "Tiles sit on the coating, m"),
        ("Missing Tiles", FLT, 0.0, "Fraction of tiles left off (the coating shows)"),
        ("Tip Grid", INT, 80, "Tip grid points per side (enough to span the tiled point: twice its distance along the surface from the joint ring)"),
        ("Coverage", FLT, 95.0, "Tiled side either side of the belly, degrees (the edges are trimmed to this line)"),
        ("Wrap Radius", FLT, 2.9, "Forward of the ring where the hull radius is this, the tiles go right round (a straight hoop edge on top), m"),
        ("Seam Gap", FLT, 0.004, "Joint ring between the side tiles and the point's, m"),
        ("Smear From Radius", FLT, 1.45, "Mortar smears on the tiles start where the local radius of curvature drops below this, m"),
        ("Smear To Radius", FLT, 0.9, "Full smearing below this local radius of curvature, m"),
    ] + JITTER_INPUTS + [
        ("Start X", FLT, -16.45, "Aft end of the tiled hull (ship X, m)"),
        ("End X", FLT, 34.28, "Nose tip (ship X, m)"),
        ("Profile Samples", INT, 5000, "Samples of the hull profile, for distances along the surface"),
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
    # local radius of curvature: the tighter of the hoop and the profile (meridian) curvature
    g = b.store(g, "phitf", prc.outputs['Is Hit'])
    H = 5.0
    kp = b.math('ADD', k, H)
    r0 = b.named("pr")
    r_p = b.sample_index(g, b.named("pr"), kp)
    r_p = b.math('MULTIPLY_ADD', b.sample_index(g, b.named("phitf"), kp), b.math('SUBTRACT', r_p, r0), r0)   # past the tip: one-sided
    r_m = b.sample_index(g, b.named("pr"), b.math('MAXIMUM', b.math('SUBTRACT', k, H), 0.0))
    hdx = b.math('MULTIPLY', dx, H)
    d1 = b.math('DIVIDE', b.math('SUBTRACT', r_p, r_m), b.math('MULTIPLY', hdx, 2.0))
    d2 = b.math('DIVIDE', b.math('ADD', b.math('SUBTRACT', r_p, b.math('MULTIPLY', r0, 2.0)), r_m), b.math('MULTIPLY', hdx, hdx))
    q1 = b.math('ADD', 1.0, b.math('MULTIPLY', d1, d1))
    k_mer = b.math('DIVIDE', b.math('ABSOLUTE', d2), b.math('POWER', q1, 1.5))
    k_hoop = b.math('DIVIDE', 1.0, b.math('MAXIMUM', b.math('MULTIPLY', r0, b.math('SQRT', q1)), 1e-4))
    g = b.store(g, "pR", b.math('DIVIDE', 1.0, b.math('MAXIMUM', b.math('MAXIMUM', k_mer, k_hoop), 1e-3)))
    # the outward normal in the (x, r) plane, and u = integral of ds / r: the conformal coordinate
    g = b.store(g, "pnx", b.math('DIVIDE', b.math('MULTIPLY', d1, -1.0), b.math('SQRT', q1)))
    g = b.store(g, "pnr", b.math('DIVIDE', 1.0, b.math('SQRT', q1)))
    accu = b.node('GeometryNodeAccumulateField', data_type='FLOAT', domain='POINT')
    b.link(b.math('DIVIDE', step, b.math('MAXIMUM', b.named("pr"), 0.05)), accu.inputs['Value'])
    g = b.store(g, "pu", accu.outputs['Leading'])
    dl = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(g, dl.inputs['Geometry']); b.link(b.boolean('NOT', b.named("phit", 'BOOLEAN')), dl.inputs['Selection'])

    def laid_out(key):
        """The profile laid out along X by `key`, for looking values up by it."""
        sp = b.node('GeometryNodeSetPosition')
        b.link(dl.outputs[0], sp.inputs['Geometry']); b.link(b.xyz(b.named(key), 0.0, 0.0), sp.inputs['Position'])
        return sp.outputs[0]

    profile_x, profile_u, profile_s = laid_out("px"), laid_out("pu"), laid_out("ps")

    def lookup(prof, key, v, names):
        """Profile values where `key` is v, interpolated between the two samples either side (the
        nearest sample alone would put tile corners on a 2 cm staircase)."""
        near = b.node('GeometryNodeSampleNearest', domain='POINT')
        b.link(prof, near.inputs['Geometry']); b.link(b.xyz(v, 0.0, 0.0), near.inputs['Sample Position'])
        k0 = near.outputs['Index']
        lo = b.math('MAXIMUM', b.math('SUBTRACT', k0, b.cmp('GREATER_THAN', b.sample_index(prof, b.named(key), k0), v)), 0.0)
        hi = b.math('ADD', lo, 1.0)
        t = b.node('ShaderNodeMapRange', clamp=True)
        b.link(v, t.inputs[0]); b.link(b.sample_index(prof, b.named(key), lo), t.inputs[1])
        b.link(b.sample_index(prof, b.named(key), hi), t.inputs[2])
        out = []
        for name in names:
            v0 = b.sample_index(prof, b.named(name), lo)
            out.append(b.math('MULTIPLY_ADD', t.outputs[0], b.math('SUBTRACT', b.sample_index(prof, b.named(name), hi), v0), v0))
        return out

    def stat(name, out, sel=None):
        n = b.node('GeometryNodeAttributeStatistic', data_type='FLOAT', domain='POINT')
        b.link(profile_x, n.inputs['Geometry']); b.link(b.named(name), n.inputs['Attribute'])
        if sel is not None:
            b.link(sel, n.inputs['Selection'])
        return n.outputs[out]

    def at_radius(name, radius):
        """`name` at the ring where the nose's radius is `radius` (between profile samples)."""
        wide = b.cmp('GREATER_THAN', b.named("pr"), radius)
        v_lo, r_lo = stat(name, 'Max', wide), stat("pr", 'Min', wide)
        v_hi, r_hi = stat(name, 'Min', b.boolean('NOT', wide)), stat("pr", 'Max', b.boolean('NOT', wide))
        f = b.math('DIVIDE', b.math('SUBTRACT', r_lo, radius), b.math('MAXIMUM', b.math('SUBTRACT', r_lo, r_hi), 1e-6))
        return b.math('MULTIPLY_ADD', f, b.math('SUBTRACT', v_hi, v_lo), v_lo)

    def onto_hull(x, r, nx, nr, theta, lift):
        """The hull point at (x, r) and angle theta, lifted `lift` along its outward normal."""
        ln = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', nx, nx), b.math('MULTIPLY', nr, nr)))
        nx, nr = b.math('DIVIDE', nx, ln), b.math('DIVIDE', nr, ln)
        rr = b.math('MULTIPLY_ADD', nr, lift, r)
        return b.xyz(b.math('MULTIPLY_ADD', nx, lift, x), b.math('MULTIPLY', rr, b.math('COSINE', theta)),
                     b.math('MULTIPLY', rr, b.math('SINE', theta)))

    def normal_3d(nx, nr, theta):
        return b.vmath('NORMALIZE', b.xyz(nx, b.math('MULTIPLY', nr, b.math('COSINE', theta)), b.math('MULTIPLY', nr, b.math('SINE', theta))))

    def prototype(radius):
        """One tile, flat in the map: a hexagon (corners along map X) with "tile_top" on its top face."""
        cyl = b.node('GeometryNodeMeshCylinder', fill_type='TRIANGLE_FAN')
        cyl.inputs['Vertices'].default_value = 6
        cyl.inputs['Fill Segments'].default_value = 2
        b.link(radius, cyl.inputs['Radius']); cyl.inputs['Depth'].default_value = 1.0
        cp = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
        t = b.store(cyl.outputs['Mesh'], "tile_top", b.cmp('GREATER_THAN', cp[2], 0.0))
        t = b.store(t, "tile_edge", _hex_edge(b, cp, radius))
        t = b.store(t, "tile_local", b.xyz(b.math('DIVIDE', cp[0], radius), b.math('DIVIDE', cp[1], radius), 0.0), data_type='FLOAT_VECTOR')
        sm = b.node('GeometryNodeSetMaterial'); b.link(t, sm.inputs['Geometry']); sm.inputs['Material'].default_value = tile_mat
        return sm.outputs[0]

    def place(points, radius, seed):
        """A tile on every point (shrunk by its "tile_shrink" for the gap), realized: each vertex keeps
        its position in the map, to be carried onto the hull."""
        inst = b.node('GeometryNodeInstanceOnPoints')
        b.link(points, inst.inputs['Points']); b.link(prototype(radius), inst.inputs['Instance'])
        sh = b.named("tile_shrink")
        b.link(b.xyz(sh, sh, 1.0), inst.inputs['Scale'])
        rnd = b.node('FunctionNodeRandomValue', data_type='FLOAT'); rnd.inputs['Seed'].default_value = seed
        g = b.store(inst.outputs[0], "tile_random", rnd.outputs[0], domain='INSTANCE')
        real = b.node('GeometryNodeRealizeInstances'); b.link(g, real.inputs['Geometry'])
        return real.outputs[0]

    zone = b.object_geo(G["Zone"])

    def in_zone(pos):
        sz = b.node('GeometryNodeSampleNearestSurface', data_type='FLOAT')
        b.link(zone, sz.inputs['Mesh']); b.link(b.named("Tiles"), sz.inputs['Value']); b.link(pos, sz.inputs['Sample Position'])
        return b.cmp('GREATER_THAN', sz.outputs['Value'], 0.5)

    lift = b.math('ADD', b.math('MULTIPLY_ADD', b.named("tile_top"), G["Tile Thickness"], G["Coating Thickness"]), _jitter_lift(b, G))

    # --- the map's sizes ---------------------------------------------------------------------------
    r_bar = stat("pr", 'Max')                                   # the barrel
    n_round = b.math('ROUND', b.math('DIVIDE', b.math('MULTIPLY', r_bar, 2 * math.pi), b.math('MULTIPLY', a, math.sqrt(3.0))))
    c = b.math('DIVIDE', 2 * math.pi, b.math('MULTIPLY', n_round, math.sqrt(3.0)))   # tile radius in the map: whole tiles round
    r_sw = b.math('MULTIPLY', r_bar, G["Smallest Tile"])         # where the side tiles reach the smallest size
    u_sw, s_sw = at_radius("pu", r_sw), at_radius("ps", r_sw)
    x_wrap, u_wrap = at_radius("px", G["Wrap Radius"]), at_radius("pu", G["Wrap Radius"])
    half_gap = b.math('MULTIPLY', G["Seam Gap"], 0.5)
    # the point: past the last profile sample the surface runs straight in to (End X, 0)
    n_prof = b.node('GeometryNodeAttributeDomainSize', component='POINTCLOUD'); b.link(profile_x, n_prof.inputs['Geometry'])
    last = b.math('SUBTRACT', n_prof.outputs['Point Count'], 1.0)
    x_last, r_last, s_last = (b.sample_index(profile_x, b.named(nm), last) for nm in ("px", "pr", "ps"))
    nx_last, nr_last = (b.sample_index(profile_x, b.named(nm), last) for nm in ("pnx", "pnr"))
    d_tip = b.math('MAXIMUM', b.math('SQRT', b.math('ADD', b.math('POWER', b.math('SUBTRACT', G["End X"], x_last), 2.0),
                                                     b.math('MULTIPLY', r_last, r_last))), 1e-4)
    s_tip = b.math('ADD', s_last, d_tip)
    rho_sw = b.math('SUBTRACT', s_tip, s_sw)

    def at_s(s):
        x, r, nx, nr, R = lookup(profile_s, "ps", s, ("px", "pr", "pnx", "pnr", "pR"))
        t = b.node('ShaderNodeMapRange', clamp=True)
        b.link(s, t.inputs[0]); b.link(s_last, t.inputs[1]); b.link(s_tip, t.inputs[2])
        t = t.outputs[0]
        return (b.math('MULTIPLY_ADD', t, b.math('SUBTRACT', G["End X"], x_last), x),
                b.math('MULTIPLY', r, b.math('SUBTRACT', 1.0, t)),
                b.math('MULTIPLY_ADD', t, b.math('SUBTRACT', 1.0, nx_last), nx),
                b.math('MULTIPLY_ADD', t, b.math('MULTIPLY', nr_last, -1.0), nr), R)

    # --- side tiles: the conformal grid ------------------------------------------------------------
    pts = b.node('GeometryNodePoints'); b.link(b.math('MULTIPLY', G["Rows"], G["Columns"]), pts.inputs['Count'])
    idx = b.node('GeometryNodeInputIndex').outputs[0]
    i = b.math('FLOOR', b.math('DIVIDE', idx, G["Columns"]))
    j = b.math('FLOORED_MODULO', idx, G["Columns"])
    U = b.math('MULTIPLY', c, b.math('MULTIPLY_ADD', i, 1.5, 1.0))       # rows 1.5 c apart, the first touching the aft end
    odd = b.math('FLOORED_MODULO', i, 2.0)
    phi = b.math('MULTIPLY', b.math('ADD', b.math('SUBTRACT', j, b.math('FLOOR', b.math('MULTIPLY', n_round, 0.5))),
                                    b.math('MULTIPLY', odd, 0.5)), b.math('MULTIPLY', c, math.sqrt(3.0)))
    xA, rA, nxA, nrA, RA = lookup(profile_u, "pu", U, ("px", "pr", "pnx", "pnr", "pR"))
    thA = b.math('ADD', BELLY, phi)
    fwd = b.cmp('GREATER_EQUAL', xA, x_wrap)                        # forward of the hoop: tiles go right round
    cov_side = _cov_x(b, G, xA)
    cov_row = b.math('MULTIPLY_ADD', fwd, b.math('SUBTRACT', math.pi, cov_side), cov_side)
    near_side = b.cmp('LESS_THAN', b.math('ABSOLUTE', phi), b.math('ADD', cov_row, b.math('MULTIPLY', c, math.sqrt(3.0) / 2)))
    near_hoop = b.cmp('GREATER_THAN', U, b.math('MULTIPLY_ADD', c, -1.2, u_wrap))
    # the paint zone, asked from just inside the straight edge so tiles crossing it are kept (and trimmed)
    th_chk = b.math('ADD', BELLY, b.math('MULTIPLY', b.math('SIGN', phi),
                                         b.math('MINIMUM', b.math('ABSOLUTE', phi), b.math('SUBTRACT', cov_row, c))))
    rck, _, _ = b.ray_in(hull, xA, th_chk)
    rnd = b.node('FunctionNodeRandomValue', data_type='FLOAT'); rnd.inputs['Seed'].default_value = 7
    ok = b.boolean('AND', b.cmp('LESS_THAN', j, n_round), b.boolean('OR', near_side, near_hoop))
    ok = b.boolean('AND', ok, b.cmp('LESS_THAN', b.math('MULTIPLY_ADD', c, -1.0, U), u_sw))   # any of it short of the joint: cut to it
    ok = b.boolean('AND', ok, rck.outputs['Is Hit'])
    ok = b.boolean('AND', ok, in_zone(rck.outputs['Hit Position']))
    ok = b.boolean('AND', ok, b.cmp('GREATER_EQUAL', rnd.outputs[0], G["Missing Tiles"]))
    # which edge trims this tile if it crosses one: the hoop (on top) or a side edge, whichever is nearer
    to_hoop = b.math('SUBTRACT', u_wrap, U)
    to_side = b.math('SUBTRACT', b.math('ABSOLUTE', phi), cov_side)
    hoop = b.boolean('OR', fwd, b.boolean('AND', b.cmp('GREATER_THAN', to_side, 0.0), b.cmp('LESS_THAN', to_hoop, to_side)))
    g = b.store(pts.outputs[0], "keep", ok, data_type='BOOLEAN')
    g = b.store(g, "tile_normal", normal_3d(nxA, nrA, thA), data_type='FLOAT_VECTOR')
    g = b.store(g, "tile_R", RA)
    g = b.store(g, "tile_a", b.math('MULTIPLY', c, rA))                 # corner radius on the hull, m
    # clipped on (no mortar in the joints), except round the shrouds, where tiles blend into theirs
    near_any = None
    for key in ("Blend 1", "Blend 2"):
        geo_b = b.object_geo(G[key])
        prox = b.node('GeometryNodeProximity', target_element='FACES')
        b.link(geo_b, prox.inputs['Target']); b.link(rck.outputs['Hit Position'], prox.inputs['Source Position'])
        has = b.node('GeometryNodeAttributeDomainSize', component='MESH'); b.link(geo_b, has.inputs['Geometry'])
        near = b.boolean('AND', b.cmp('LESS_THAN', prox.outputs['Distance'], G["Blend Width"]),
                         b.cmp('GREATER_THAN', has.outputs['Face Count'], 0.5))
        near_any = near if near_any is None else b.boolean('OR', near_any, near)
    g = b.store(g, "joint", near_any)
    g = b.store(g, "tile_hoop", hoop)
    g = b.store(g, "tile_shrink", b.math('SUBTRACT', 1.0, b.math('DIVIDE', G["Tile Gap"],
                                                                    b.math('MULTIPLY', b.math('MULTIPLY', c, math.sqrt(3.0)), rA))))
    sp = b.node('GeometryNodeSetPosition'); b.link(g, sp.inputs['Geometry']); b.link(b.xyz(U, phi, 0.0), sp.inputs['Position'])
    dk = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(sp.outputs[0], dk.inputs['Geometry']); b.link(b.boolean('NOT', b.named("keep", 'BOOLEAN')), dk.inputs['Selection'])
    side_pts = _tile_id(b, dk.outputs[0])
    n_side = b.node('GeometryNodeAttributeDomainSize', component='POINTCLOUD'); b.link(side_pts, n_side.inputs['Geometry'])
    side = _jitter_plane(b, G, place(side_pts, c, 11), c)
    # each vertex: trimmed to the shield's edges in the map, then carried onto the hull
    vp = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    vU, vphi = vp[0], vp[1]
    (xv,) = lookup(profile_u, "pu", vU, ("px",))
    cov_v = _cov_x(b, G, xv)
    outside = b.boolean('AND', b.cmp('GREATER_THAN', b.math('ABSOLUTE', vphi), cov_v), b.cmp('LESS_THAN', vU, u_wrap))
    is_hoop = b.cmp('GREATER_THAN', b.named("tile_hoop"), 0.5)
    to_side_v = b.boolean('AND', outside, b.boolean('NOT', is_hoop))
    to_hoop_v = b.boolean('AND', outside, is_hoop)
    vphi2 = b.math('ADD', vphi, b.math('MULTIPLY', to_side_v, b.math('SUBTRACT', b.math('MULTIPLY', b.math('SIGN', vphi), cov_v), vphi)))
    vU2 = b.math('ADD', vU, b.math('MULTIPLY', to_hoop_v, b.math('SUBTRACT', u_wrap, vU)))
    vU3 = b.math('MAXIMUM', b.math('MINIMUM', vU2, b.math('SUBTRACT', u_sw, b.math('DIVIDE', half_gap, r_sw))), 0.0)
    x3, r3, nx3, nr3 = lookup(profile_u, "pu", vU3, ("px", "pr", "pnx", "pnr"))
    # (u along the ship, angle round, out) is left-handed on the hull: turn the faces back out
    flip = b.node('GeometryNodeFlipFaces'); b.link(side, flip.inputs['Mesh'])
    spa = b.node('GeometryNodeSetPosition'); b.link(flip.outputs[0], spa.inputs['Geometry'])
    b.link(onto_hull(x3, r3, nx3, nr3, b.math('ADD', BELLY, vphi2), lift), spa.inputs['Position'])

    # --- the point: a flat grid of the smallest tiles round it ----------------------------------
    # laid out by distance from the point along the surface and angle round (azimuthal equidistant):
    # distances along the hull are kept, so tiles keep their length; round the hull they narrow a
    # little towards the joint, where the hull is narrower than that distance's circle.
    at = b.math('MULTIPLY', c, r_sw)
    tp = b.node('GeometryNodePoints'); b.link(b.math('MULTIPLY', G["Tip Grid"], G["Tip Grid"]), tp.inputs['Count'])
    ti = b.node('GeometryNodeInputIndex').outputs[0]
    ii = b.math('FLOOR', b.math('DIVIDE', ti, G["Tip Grid"]))
    jt = b.math('FLOORED_MODULO', ti, G["Tip Grid"])
    half = b.math('FLOOR', b.math('MULTIPLY', G["Tip Grid"], 0.5))
    tX = b.math('MULTIPLY', b.math('SUBTRACT', ii, half), b.math('MULTIPLY', at, 1.5))
    tY = b.math('MULTIPLY', b.math('ADD', b.math('SUBTRACT', jt, half), b.math('MULTIPLY', b.math('FLOORED_MODULO', b.math('SUBTRACT', ii, half), 2.0), 0.5)),
                b.math('MULTIPLY', at, math.sqrt(3.0)))
    rho = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', tX, tX), b.math('MULTIPLY', tY, tY)))
    phB = b.math('ARCTAN2', tY, tX)
    xB, rB, nxB, nrB, RB = at_s(b.math('SUBTRACT', s_tip, rho))
    thB = b.math('ADD', BELLY, phB)
    trnd = b.node('FunctionNodeRandomValue', data_type='FLOAT'); trnd.inputs['Seed'].default_value = 3
    tok = b.cmp('LESS_THAN', b.math('MULTIPLY_ADD', at, -1.0, rho), rho_sw)                  # any of it inside the joint: cut to it
    tok = b.boolean('AND', tok, in_zone(onto_hull(xB, rB, nxB, nrB, thB, 0.0)))
    tok = b.boolean('AND', tok, b.cmp('GREATER_EQUAL', trnd.outputs[0], G["Missing Tiles"]))
    tg = b.store(tp.outputs[0], "keep", tok, data_type='BOOLEAN')
    tg = b.store(tg, "tile_normal", normal_3d(nxB, nrB, thB), data_type='FLOAT_VECTOR')
    tg = b.store(tg, "tile_R", RB)
    tg = b.store(tg, "tile_a", at)
    tg = b.store(tg, "joint", 1.0)                                       # glued on: mortar in every joint
    tg = b.store(tg, "tile_hoop", 1.0)
    tg = b.store(tg, "tile_shrink", b.math('SUBTRACT', 1.0, b.math('DIVIDE', G["Tile Gap"], b.math('MULTIPLY', at, math.sqrt(3.0)))))
    tsp = b.node('GeometryNodeSetPosition'); b.link(tg, tsp.inputs['Geometry']); b.link(b.xyz(tX, tY, 0.0), tsp.inputs['Position'])
    tdk = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(tsp.outputs[0], tdk.inputs['Geometry']); b.link(b.boolean('NOT', b.named("keep", 'BOOLEAN')), tdk.inputs['Selection'])
    tip = _jitter_plane(b, G, place(_tile_id(b, tdk.outputs[0], n_side.outputs['Point Count']), at, 3), at)
    wp = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    wrho = b.math('MINIMUM', b.math('SQRT', b.math('ADD', b.math('MULTIPLY', wp[0], wp[0]), b.math('MULTIPLY', wp[1], wp[1]))),
                  b.math('SUBTRACT', rho_sw, half_gap))
    x4, r4, nx4, nr4, _ = at_s(b.math('SUBTRACT', s_tip, wrho))
    spb = b.node('GeometryNodeSetPosition'); b.link(tip, spb.inputs['Geometry'])
    b.link(onto_hull(x4, r4, nx4, nr4, b.math('ADD', BELLY, b.math('ARCTAN2', wp[1], wp[0])), lift), spb.inputs['Position'])

    join = b.node('GeometryNodeJoinGeometry')
    b.L.new(spa.outputs[0], join.inputs[0]); b.L.new(spb.outputs[0], join.inputs[0])   # side, then tip (as tile_id counts)
    b.link(_tile_gaps(b, join.outputs[0], G["Smear From Radius"], G["Smear To Radius"]), go.inputs[0])
    return ng


def build_coating(coat_mat):
    ng, gi, go = _group("KSA Heat Shield Coating", MORTAR_INPUTS + FIN_INPUTS + [
        ("Zone", OBJ, None, "Paint zone"),
        ("Coating Thickness", FLT, 0.004, "How far the coating sits off the steel, m"),
        ("Tile Thickness", FLT, 0.035, "Keep equal to the tiles' Tile Thickness: mortar fills the gaps up to the tile faces, m"),
        ("Mortar Recess", FLT, 0.002, "Mortar top this far under the tile faces (clear of the tiles' height jitter), m"),
        ("Coverage", FLT, 95.0, "Keep equal to the tiles' Coverage, degrees"),
        ("Wrap X", FLT, 29.0, "Ship X of the tiles' hoop edge (set by build()), m"),
        ("Underseal Margin", FLT, 0.4, "Under-seal beyond the tiles' edge, m"),
    ])
    b = B(ng)
    G = gi.outputs
    zone = b.object_geo(G["Zone"])
    # every face touching the painted under-seal, then the edge vertices pulled onto a straight line
    dl = b.node('GeometryNodeDeleteGeometry', domain='FACE')
    b.link(zone, dl.inputs['Geometry']); b.link(b.cmp('LESS_THAN', b.named("Underseal"), 0.01), dl.inputs['Selection'])
    q = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    qr = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', q[1], q[1]), b.math('MULTIPLY', q[2], q[2])))
    cov = _cov_x(b, G, q[0])
    lim = b.math('ADD', cov, b.math('DIVIDE', G["Underseal Margin"], b.math('MAXIMUM', qr, 0.1)))
    x_edge = b.math('SUBTRACT', G["Wrap X"], G["Underseal Margin"])
    vth = b.math('SUBTRACT', b.math('FLOORED_MODULO', b.math('ADD', b.math('SUBTRACT', b.math('ARCTAN2', q[2], q[1]), BELLY),
                                                             math.pi), 2 * math.pi), math.pi)
    past_side = b.math('MULTIPLY', b.math('SUBTRACT', b.math('ABSOLUTE', vth), lim), qr)   # m past the side edge
    past_hoop = b.math('SUBTRACT', x_edge, q[0])                                         # m aft of the hoop edge
    outside = b.boolean('AND', b.cmp('GREATER_THAN', past_side, 0.0), b.cmp('GREATER_THAN', past_hoop, 0.0))
    hoop = b.cmp('LESS_THAN', past_hoop, past_side)
    to_side = b.boolean('AND', outside, b.boolean('NOT', hoop))
    to_hoop = b.boolean('AND', outside, hoop)
    vth2 = b.math('ADD', vth, b.math('MULTIPLY', to_side, b.math('SUBTRACT', b.math('MULTIPLY', b.math('SIGN', vth), lim), vth)))
    nth = b.math('ADD', vth2, BELLY)
    xq = b.math('ADD', q[0], b.math('MULTIPLY', to_hoop, b.math('SUBTRACT', x_edge, q[0])))
    moved = b.xyz(xq, b.math('MULTIPLY', qr, b.math('COSINE', nth)), b.math('MULTIPLY', qr, b.math('SINE', nth)))
    onto, _ = _proximity(b, zone, moved, 'FACES')                                       # back onto the hull
    # faces wholly past the edge go; those straddling it have their outside corners pulled onto it
    cut = b.node('GeometryNodeDeleteGeometry', domain='FACE'); b.link(dl.outputs[0], cut.inputs['Geometry'])
    b.link(b.cmp('GREATER_THAN', b.math('MINIMUM', past_side, past_hoop), 0.15), cut.inputs['Selection'])
    edge = b.node('GeometryNodeSetPosition'); b.link(cut.outputs[0], edge.inputs['Geometry'])
    b.link(onto, edge.inputs['Position'])
    dl = edge
    fill, mortar = _mortar(b, G, b.object_geo(G["Tiles"]))
    g = b.store(dl.outputs[0], "mortar", mortar)
    g = b.store(g, "fill", fill)
    sp = b.node('GeometryNodeSetPosition'); b.link(g, sp.inputs['Geometry'])
    # where the tiles are glued it fills the gaps right up to the tile faces
    is_mortar = b.cmp('GREATER_THAN', b.named("fill"), 0.3)
    lift = b.math('MULTIPLY_ADD', is_mortar, b.math('SUBTRACT', G["Tile Thickness"], G["Mortar Recess"]), G["Coating Thickness"])
    b.link(b.vmath('SCALE', b.node('GeometryNodeInputNormal').outputs[0], lift), sp.inputs['Offset'])
    sm = b.node('GeometryNodeSetMaterial'); b.link(sp.outputs[0], sm.inputs['Geometry']); sm.inputs['Material'].default_value = coat_mat
    sh = b.node('GeometryNodeSetShadeSmooth'); b.link(sm.outputs[0], sh.inputs['Mesh'])
    b.link(sh.outputs[0], go.inputs[0])
    return ng


def _tile_material():
    """Black tiles, a few greyer; where the tiles carry a "smear" factor (high curvature: nose, fins),
    brown mortar smeared onto their rims as if applied in a rush: thin, dusty, wiped streaks, much more
    on some tiles than others."""
    m = bpy.data.materials.get("KSAStarship_HeatTile") or bpy.data.materials.new("KSAStarship_HeatTile")
    m.use_nodes = True
    nt = m.node_tree; nt.nodes.clear()
    b = B(nt)

    def attr(name):
        return b.node('ShaderNodeAttribute', attribute_type='GEOMETRY', attribute_name=name).outputs['Fac']

    def noise(vec, scale, detail, rough, distortion=0.0):
        n = b.node('ShaderNodeTexNoise', noise_dimensions='4D')
        b.link(vec, n.inputs['Vector']); n.inputs['Scale'].default_value = scale
        n.inputs['Detail'].default_value = detail; n.inputs['Roughness'].default_value = rough
        n.inputs['Distortion'].default_value = distortion
        b.link(b.math('MULTIPLY', rnd, 37.0), n.inputs['W'])       # every tile its own pattern
        return n.outputs['Fac']

    def smooth(v, f0, f1):
        n = b.node('ShaderNodeMapRange', interpolation_type='SMOOTHSTEP')
        b.link(v, n.inputs[0]); b.link(f0, n.inputs[1]); b.link(f1, n.inputs[2])
        return n.outputs[0]

    rnd, edge, smear = attr("tile_random"), attr("tile_edge"), attr("smear")
    pos = b.node('ShaderNodeNewGeometry').outputs['Position']
    ramp = b.node('ShaderNodeValToRGB')  # black, a little tile to tile; a few slightly greyer (replaced) tiles
    e = ramp.color_ramp.elements
    e[0].position, e[0].color = 0.0, (0.020, 0.020, 0.022, 1)
    e[1].position, e[1].color = 1.0, (0.030, 0.030, 0.032, 1)
    mid = e.new(0.96); mid.color = (0.023, 0.023, 0.025, 1)
    b.link(rnd, ramp.inputs[0])
    rough = b.math('MULTIPLY_ADD', rnd, 0.07, 0.72)

    # how far in from the rim the mortar reaches: wobbles round the rim, different per tile
    reach = b.math('MULTIPLY_ADD', noise(pos, 18.0, 3.0, 0.6, 0.6), 0.45, b.math('MULTIPLY_ADD', rnd, 0.15, 0.55))
    rim = smooth(edge, b.math('SUBTRACT', 1.0, reach), 1.0)
    # wiped streaks: stretched noise in a direction that turns from tile to tile
    ang = b.math('MULTIPLY', rnd, 6.283)
    rot = b.node('ShaderNodeVectorRotate', rotation_type='Z_AXIS'); b.link(pos, rot.inputs['Vector']); b.link(ang, rot.inputs['Angle'])
    wipe = noise(b.vmath('MULTIPLY', rot.outputs[0], (60.0, 6.0, 6.0)), 1.0, 4.0, 0.65, 0.3)
    wipe = smooth(wipe, 0.38, 0.62)
    blot = smooth(noise(pos, 9.0, 3.0, 0.55, 0.8), 0.35, 0.6)   # patchy: whole runs of rim left almost clean
    dust = noise(pos, 260.0, 2.0, 0.5)                            # powdery, thin
    per_tile = b.math('POWER', b.math('FRACT', b.math('MULTIPLY', rnd, 7.31)), 1.6)   # some tiles a lot, most a little
    cover = b.math('MULTIPLY', rim, b.math('MULTIPLY', b.math('MAXIMUM', wipe, b.math('MULTIPLY', blot, 0.7)), per_tile))
    cover = b.math('MULTIPLY', cover, b.math('MULTIPLY_ADD', dust, 0.6, 0.55))
    cover = b.math('MINIMUM', b.math('MULTIPLY', cover, b.math('MULTIPLY', smear, 1.6)), 0.9)
    # "Mortar" switch (1 on, 0 off): smears, joint bands and the coating's mortar together
    mortar_on = b.node('ShaderNodeValue'); mortar_on.name = mortar_on.label = "Mortar"
    mortar_on.outputs[0].default_value = MORTAR
    cover = b.math('MULTIPLY', cover, mortar_on.outputs[0])
    # mortar in the joints of glued tiles ("joint"): a thin, even, off-white band round the rim (both
    # neighbours' bands make the joint), its width wobbling only a little; drawn over the smears below
    ta, joint = attr("tile_a"), attr("joint")
    from_rim = b.math('MULTIPLY', b.math('SUBTRACT', 1.0, edge), b.math('MULTIPLY', ta, 0.866))     # m in from the rim
    jw = b.math('MULTIPLY_ADD', noise(pos, 30.0, 2.0, 0.5, 0.2), 0.001, 0.0015)                    # ~2 mm
    band = b.math('SUBTRACT', 1.0, smooth(from_rim, b.math('MULTIPLY', jw, 0.6), jw))
    jamt = b.math('MULTIPLY', b.math('MULTIPLY', joint, band), b.math('MULTIPLY_ADD', dust, 0.15, 0.85))
    jamt = b.math('MULTIPLY', jamt, mortar_on.outputs[0])
    mortar = b.node('ShaderNodeMix', data_type='RGBA')
    b.link(dust, mortar.inputs[0])
    mortar.inputs[6].default_value = (0.45, 0.39, 0.30, 1)      # mortar, browny off-white
    mortar.inputs[7].default_value = (0.58, 0.52, 0.42, 1)      # dried, dusty
    col = b.node('ShaderNodeMix', data_type='RGBA')
    b.link(cover, col.inputs[0]); b.link(ramp.outputs['Color'], col.inputs[6]); b.link(mortar.outputs[2], col.inputs[7])
    rough = b.math('MULTIPLY_ADD', cover, b.math('SUBTRACT', 0.95, rough), rough)
    jcol = b.node('ShaderNodeMix', data_type='RGBA')
    b.link(b.math('MINIMUM', jamt, 1.0), jcol.inputs[0]); b.link(col.outputs[2], jcol.inputs[6])
    jcol.inputs[7].default_value = (0.55, 0.48, 0.38, 1)          # joint mortar, browny off-white
    rough = b.math('MULTIPLY_ADD', jamt, b.math('SUBTRACT', 0.92, rough), rough)
    bs = b.node('ShaderNodeBsdfPrincipled')
    b.link(jcol.outputs[2], bs.inputs['Base Color']); b.link(rough, bs.inputs['Roughness'])
    out = b.node('ShaderNodeOutputMaterial'); b.link(bs.outputs[0], out.inputs['Surface'])
    for n_, node in enumerate(nt.nodes):
        node.location = ((n_ % 8) * 220 - 1600, -(n_ // 8) * 250)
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
    # "Mortar" switch (1 on, 0 off): smears, joint bands and the coating's mortar together
    mortar_on = b.node('ShaderNodeValue'); mortar_on.name = mortar_on.label = "Mortar"
    mortar_on.outputs[0].default_value = MORTAR
    b.link(b.math('MULTIPLY', at.outputs['Fac'], mortar_on.outputs[0]), mix.inputs[0]); b.link(col, mix.inputs[6])
    mix.inputs[7].default_value = (0.55, 0.48, 0.38, 1)                 # mortar filling the joints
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


def wrap_x(rows, wrap_radius):
    """Ship X where the nose's radius drops to wrap_radius (interpolated between rings)."""
    prev = None
    for ring in rows:
        co = ring[0][0]
        r = math.hypot(co.y, co.z)
        if prev is not None and prev[1] > wrap_radius >= r:
            f = (prev[1] - wrap_radius) / max(prev[1] - r, 1e-9)
            return prev[0] + f * (co.x - prev[0])
        prev = (co.x, r)
    return rows[-1][0][0].x


def hull_rings(step_x=0.12, steps_round=180):
    """Rings of points on the body and nose shells, every step_x along the ship."""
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
    return rows, xmax


def make_zone(force=False, step_x=0.12, steps_round=180, coverage_deg=95.0, wrap_radius=2.9,
              underseal_margin=0.4):
    """The paint zone: a mesh on the body and nose shells (rings every step_x along the ship,
    steps_round round it), with "Tiles" and "Underseal" vertex groups. Keeps an existing zone (and
    its painting) unless force."""
    old = bpy.data.objects.get(ZONE)
    if old is not None and not force:
        return old
    cov = math.radians(coverage_deg)
    rows, xmax = hull_rings(step_x, steps_round)
    x_wrap = wrap_x(rows, wrap_radius)
    mverts, weights = [], []
    for ring in rows:
        for co, th in ring:
            r = math.hypot(co.y, co.z)
            off = abs((th - BELLY + math.pi) % (2 * math.pi) - math.pi)
            side = max(0.0, off - math.radians(fin_coverage_deg(co.x, coverage_deg))) * r   # m past the side edge
            hoop = max(0.0, x_wrap - co.x)                  # metres aft of the hoop edge
            beyond = min(side, hoop)                        # tiled: inside the side edges or forward of the hoop
            mverts.append(co)
            weights.append((1.0, 1.0))    # removal mask: the tiles/coating inputs decide the shape; paint 0 to remove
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
    blend = {"Blend 1": bpy.data.objects.get("Flap shroud aft"), "Blend 2": bpy.data.objects.get("Flap shroud forward")}
    tiles = _object("Heat shield tiles", build_tiles(_tile_material()), coll, dict(hull, **blend))
    coat = _object("Heat shield coating", build_coating(_coat_material()), coll, dict(hull, Tiles=tiles))
    # the coating's hoop edge: where the tiles' Wrap Radius ring is
    tmod = next(m for m in tiles.modifiers if m.type == 'NODES')
    wr = next(getattr(tmod.properties.inputs, it.identifier).value for it in tmod.node_group.interface.items_tree
              if it.item_type == 'SOCKET' and it.in_out == 'INPUT' and it.name == "Wrap Radius")
    cmod = next(m for m in coat.modifiers if m.type == 'NODES')
    for it in cmod.node_group.interface.items_tree:
        if it.item_type == 'SOCKET' and it.in_out == 'INPUT' and it.name == "Wrap X":
            getattr(cmod.properties.inputs, it.identifier).value = wrap_x(hull_rings(0.03, 8)[0], wr)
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
    # the face's own normal: smoothed corner normals blend across the big flat faces into the bevel
    fn = b.node('GeometryNodeFieldOnDomain', data_type='FLOAT_VECTOR', domain='FACE')
    b.link(b.node('GeometryNodeInputNormal').outputs[0], fn.inputs[0])
    b.link(mesh, n.inputs['Mesh']); b.link(fn.outputs[0], n.inputs['Value'])
    b.link(pos, n.inputs['Sample Position'])
    return n.outputs['Value']


def _outward_normal(b, G, plan, port, at):
    """The flap's surface normal near point `at`, turned to face away from the flap's mid-plane (the
    flap mesh's own normals don't all face out)."""
    n = b.vmath('NORMALIZE', _nearest_normal(b, port, at))
    a = b.sep(at)
    inside, _ = _proximity(b, plan, b.xyz(a[0], a[1], 0.0), 'FACES')     # nearest point of the planform
    i = b.sep(inside)
    ref = b.xyz(i[0], i[1], G["Mid Z"])
    side = b.math('SIGN', b.vmath('DOT_PRODUCT', n, b.vmath('SUBTRACT', at, ref), out=1))
    side = b.math('ADD', side, b.math('MULTIPLY', b.cmp('EQUAL', side, 0.0), 1.0))
    return b.vmath('SCALE', n, side)


def _outline_frame(b, plan, q):
    """Where flap-plane point q is against the planform's outline: (nearest outline point, distance,
    signed distance + outside, outward direction)."""
    c, dist = _proximity(b, plan, q, 'EDGES')                        # nearest point on the outline
    # inside or out: the outline is convex, so q - c points away from its middle outside it and towards
    # it inside (exact right up to the edge, where a distance-to-the-face test misjudged points mm inside)
    cen = b.node('GeometryNodeAttributeStatistic', data_type='FLOAT_VECTOR', domain='POINT')
    b.link(plan, cen.inputs['Geometry']); b.link(b.node('GeometryNodeInputPosition').outputs[0], cen.inputs['Attribute'])
    side = b.vmath('DOT_PRODUCT', b.vmath('SUBTRACT', q, c), b.vmath('SUBTRACT', c, cen.outputs['Mean']), out=1)
    sgn = b.math('SUBTRACT', b.math('MULTIPLY', b.cmp('GREATER_THAN', side, 0.0), 2.0), 1.0)
    d = b.math('MULTIPLY', dist, sgn)                                # signed, + outside
    outv = b.vmath('SCALE', b.vmath('NORMALIZE', b.vmath('SUBTRACT', q, c)), sgn)   # outward, either side
    # on the outline itself (the lattice lines up with straight edges, so whole rows of tile corners land
    # there) q - c is ~0 and has no direction: take it from a point nudged out from the planform's middle
    q2 = b.vmath('ADD', q, b.vmath('SCALE', b.vmath('NORMALIZE', b.vmath('SUBTRACT', q, cen.outputs['Mean'])), 0.003))
    c2, _ = _proximity(b, plan, q2, 'EDGES')
    pick_o = b.node('ShaderNodeMix', data_type='VECTOR')
    b.link(b.cmp('LESS_THAN', dist, 0.001), pick_o.inputs[0]); b.link(outv, pick_o.inputs[4])
    b.link(b.vmath('NORMALIZE', b.vmath('SUBTRACT', q2, c2)), pick_o.inputs[5])
    outv = pick_o.outputs[1]
    return c, dist, d, outv


def _unroll(b, G, plan, port, q, clamp=None):
    """Lattice point q (flap plane, z = 0) -> point on the flap, as if the flap's skin were unrolled flat
    across its edge. The edge's cross-section is the real one: bottom face, a quarter round (Bevel
    Radius), the flat side, another quarter round, the top face. d = how far q lies outside the outline
    (the flap's outermost extent); the bevel starts curving one bevel radius inside it. Returns
    (surface point, smooth outward normal, d, edge length)."""
    c, dist, d, outv = _outline_frame(b, plan, q)
    rb, Re, Le = G["Bevel Radius"], G["Half Thickness"], G["Edge Length"]
    zb = b.math('SUBTRACT', G["Mid Z"], Re)
    zt = b.math('ADD', G["Mid Z"], Re)
    Lq = b.math('MULTIPLY', rb, math.pi / 2)                         # a quarter round
    Lf = b.math('MAXIMUM', b.math('SUBTRACT', b.math('MULTIPLY', Re, 2.0), b.math('MULTIPLY', rb, 2.0)), 0.0)
    d_map = d if clamp is None else b.math('MINIMUM', d, clamp)     # past the clamp: pulled back onto it
    s_ = b.math('ADD', d_map, rb)                                    # distance round from where the bevel starts
    al = b.math('DIVIDE', b.math('MAXIMUM', s_, 0.0), rb)
    be = b.math('DIVIDE', b.math('MAXIMUM', b.math('SUBTRACT', s_, b.math('ADD', Lq, Lf)), 0.0), rb)
    pieces = [  # (u outward from the outline, z, normal u, normal z), last first
        (b.math('SUBTRACT', b.math('MULTIPLY', rb, -1.0), b.math('SUBTRACT', s_, Le)), zt, 0.0, 1.0),          # top
        (b.math('MULTIPLY_ADD', rb, b.math('COSINE', be), b.math('MULTIPLY', rb, -1.0)),
         b.math('ADD', b.math('SUBTRACT', zt, rb), b.math('MULTIPLY', rb, b.math('SINE', be))),
         b.math('COSINE', be), b.math('SINE', be)),                                                         # upper round
        (0.0, b.math('ADD', b.math('ADD', zb, rb), b.math('SUBTRACT', s_, Lq)), 1.0, 0.0),                  # flat side
        (b.math('MULTIPLY_ADD', rb, b.math('SINE', al), b.math('MULTIPLY', rb, -1.0)),
         b.math('SUBTRACT', b.math('ADD', zb, rb), b.math('MULTIPLY', rb, b.math('COSINE', al))),
         b.math('SINE', al), b.math('MULTIPLY', b.math('COSINE', al), -1.0)),                               # lower round
        (d_map, zb, 0.0, -1.0),                                                                             # underside
    ]
    limits = [None, Le, b.math('ADD', Lq, Lf), Lq, 0.0]

    def choose(k):
        v = pieces[0][k]
        for piece, lim in zip(pieces[1:], limits[1:]):
            m = b.node('ShaderNodeMix', data_type='FLOAT')
            b.link(b.cmp('LESS_EQUAL', s_, lim), m.inputs[0]); b.link(v, m.inputs[2]); b.link(piece[k], m.inputs[3])
            v = m.outputs[0]
        return v

    u, z, nu, nz = choose(0), choose(1), choose(2), choose(3)
    target = b.vmath('ADD', b.vmath('ADD', c, b.vmath('SCALE', outv, u)), b.xyz(0.0, 0.0, z))
    # the analytic slab: flat faces at Mid Z +- Half Thickness, the edge rounded as above. (Snapping onto
    # the mesh tore tiles: round the edge its bevel is a 5-segment polygon within ~2 mm of the arc and
    # the nearest face jumps between segments; at a bevelled planform corner it grabbed the corner's
    # own faces and pulled vertices 5-15 cm in.)
    surf = target
    normal = b.vmath('NORMALIZE', b.vmath('ADD', b.vmath('SCALE', outv, nu), b.xyz(0.0, 0.0, nz)))
    return surf, normal, d, Le, outv


def _flap_limit(b, G, outv, Le, margin):
    """How far past the outline tiles (and under-seal, + margin) reach: round every edge, stopping
    where the top face begins (plus Wrap Width onto the top, 0 by default)."""
    # d counts from the outline, but the edge starts curving one bevel radius inside it, so the edge's
    # far end (the start of the top face) is at d = Edge Length - Bevel Radius
    return b.math('ADD', b.math('ADD', b.math('SUBTRACT', Le, G["Bevel Radius"]), G["Wrap Width"]), margin)


FLAP_COMMON = [
    ("Flap", OBJ, None, "The flap object"),
    ("Keep Min", 'NodeSocketVector', (0, 0, 0), "Flap's own bounding box (local), to drop its mirrored copy"),
    ("Keep Max", 'NodeSocketVector', (0, 0, 0), ""),
    ("Mid Z", FLT, 0.2, "Local Z of the flap's mid-plane"),
    ("Half Thickness", FLT, 0.18, "m"),
    ("Edge Length", FLT, 0.6, "Distance round the edge from underside to top, m"),
    ("Bevel Radius", FLT, 0.1, "The flap edge's rounding radius, m"),
    ("Wrap Width", FLT, 0.0, "How far the tiles come back in on the top past the edge, m"),
    ("Coating Thickness", FLT, 0.004, "m"),
]


def build_flap_tiles(tile_mat):
    """Two lattices: Tile Radius tiles over the flat underside and smaller Edge Tile Radius ones over the
    edge band (from Edge Band Start, just before the edge starts curving, round the edge), as tiles get
    smaller where they must bend tighter. Each is cut to the seam between them, as at the nose's joint
    ring: every tile reaching the seam kept and trimmed to it. The edge tiles are glued (mortar painted
    into their joints), the underside ones not."""
    ng, gi, go = _group("KSA Heat Shield Flap Tiles", FLAP_COMMON + [
        ("Tile Radius", FLT, 0.11, "Hexagon corner radius on the underside, m"),
        ("Edge Tile Radius", FLT, 0.05, "Hexagon corner radius round the edge, m"),
        ("Edge Band Start", FLT, -0.2, "Where the edge tiles start: signed distance from the outline (- inside), m"),
        ("Seam Gap", FLT, 0.003, "Joint between the underside and edge tiles, m"),
        ("Tile Thickness", FLT, 0.035, "m"),
        ("Grid Origin", 'NodeSocketVector', (0, 0, 0), "Lattice corner (local), clear of the unrolled edge"),
        ("Rows", INT, 30, ""), ("Columns", INT, 60, ""),
        ("Edge Rows", INT, 60, ""), ("Edge Columns", INT, 120, ""),
        ("Missing Tiles", FLT, 0.0, ""),
        ("Tile Gap", FLT, 0.002, "Gap between neighbouring tiles, m"),
        ("Subdivide Below Radius", FLT, 1.0, "Tiles curving tighter than this (round the edges) are subdivided to bend smoothly, m"),
        ("Smear From Radius", FLT, 2.2, "Mortar smears start where the local radius of curvature drops below this, m"),
        ("Smear To Radius", FLT, 1.0, "Full smearing below this, m"),
    ] + JITTER_INPUTS)
    b = B(ng)
    G = gi.outputs
    port = _port_flap(b, gi)
    plan = _planform(b, port)
    seam = G["Edge Band Start"]
    half_gap = b.math('MULTIPLY', G["Seam Gap"], 0.5)
    limit = _flap_limit(b, G, None, G["Edge Length"], 0.0)

    def lattice(a, rows, cols, edge_band, seed, id_offset=0.0, sub_level=2):
        """A tile on every lattice point on its side of the seam, realized flat in the flap plane, its
        vertices pulled back to the seam where they cross it. Returns (geometry, tile count)."""
        w = b.math('MULTIPLY', a, math.sqrt(3.0))
        pitch = b.math('MULTIPLY', a, 1.5)
        pts = b.node('GeometryNodePoints'); b.link(b.math('MULTIPLY', rows, cols), pts.inputs['Count'])
        idx = b.node('GeometryNodeInputIndex').outputs[0]
        i = b.math('FLOOR', b.math('DIVIDE', idx, cols))
        j = b.math('FLOORED_MODULO', idx, cols)
        org = b.sep(G["Grid Origin"])
        # rows run across the flap (along Y), stacked along X: the tiles have their corners along X
        qx = b.math('MULTIPLY_ADD', i, pitch, org[0])
        qy = b.math('ADD', org[1], b.math('MULTIPLY', b.math('ADD', j, b.math('MULTIPLY', b.math('FLOORED_MODULO', i, 2.0), 0.5)), w))
        q = b.xyz(qx, qy, 0.0)
        surf, normal, d, Le, outv = _unroll(b, G, plan, port, q)
        rnd = b.node('FunctionNodeRandomValue', data_type='FLOAT'); rnd.inputs['Seed'].default_value = seed
        # tiles reaching past the limit or the seam by up to a tile radius are kept and trimmed flush,
        # so the rows end in straight lines instead of hexagon points
        if edge_band:
            side_ok = b.boolean('AND', b.cmp('GREATER_THAN', b.math('ADD', d, a), seam), b.cmp('LESS_THAN', d, b.math('ADD', limit, a)))
        else:
            side_ok = b.cmp('LESS_THAN', b.math('SUBTRACT', d, a), seam)
        keep = b.boolean('AND', side_ok, b.cmp('GREATER_EQUAL', rnd.outputs[0], G["Missing Tiles"]))
        g = b.store(pts.outputs[0], "keep", keep, data_type='BOOLEAN')
        g = b.store(g, "tile_normal", normal, data_type='FLOAT_VECTOR')
        # local radius of curvature from how fast the surface normal turns either way across the tile
        pick = b.node('ShaderNodeMix', data_type='VECTOR')
        b.link(b.cmp('GREATER_THAN', b.math('ABSOLUTE', b.sep(normal)[0]), 0.9), pick.inputs[0])
        pick.inputs[4].default_value = (1.0, 0.0, 0.0); pick.inputs[5].default_value = (0.0, 1.0, 0.0)
        t1 = b.vmath('NORMALIZE', b.vmath('CROSS_PRODUCT', normal, pick.outputs[1]))
        t2 = b.vmath('CROSS_PRODUCT', normal, t1)
        delta = 0.06

        def turn(tdir):
            nn = b.vmath('NORMALIZE', _nearest_normal(b, port, b.vmath('ADD', surf, b.vmath('SCALE', tdir, delta))))
            nn = b.vmath('SCALE', nn, b.math('SIGN', b.vmath('DOT_PRODUCT', nn, normal, out=1)))
            return b.vmath('LENGTH', b.vmath('SUBTRACT', nn, normal), out=1)

        kappa = b.math('DIVIDE', b.math('MAXIMUM', turn(t1), turn(t2)), delta)
        g = b.store(g, "tile_R", b.math('DIVIDE', 1.0, b.math('MAXIMUM', kappa, 1e-3)))   # local radius of curvature
        g = b.store(g, "tile_a", a)
        g = b.store(g, "tile_shrink", b.math('SUBTRACT', 1.0, b.math('DIVIDE', G["Tile Gap"], w)))
        g = b.store(g, "joint", 1.0 if edge_band else 0.0)               # edge tiles glued: mortar in the joints
        g = b.store(g, "tile_d", d)
        sp = b.node('GeometryNodeSetPosition'); b.link(g, sp.inputs['Geometry']); b.link(q, sp.inputs['Position'])   # stays flat
        dk = b.node('GeometryNodeDeleteGeometry', domain='POINT')
        b.link(sp.outputs[0], dk.inputs['Geometry']); b.link(b.boolean('NOT', b.named("keep", 'BOOLEAN')), dk.inputs['Selection'])
        kept = dk.outputs[0]
        count = b.node('GeometryNodeAttributeDomainSize', component='POINTCLOUD'); b.link(kept, count.inputs['Geometry'])
        cyl = b.node('GeometryNodeMeshCylinder', fill_type='TRIANGLE_FAN')
        cyl.inputs['Vertices'].default_value = 6
        cyl.inputs['Fill Segments'].default_value = 2
        b.link(a, cyl.inputs['Radius']); b.link(G["Tile Thickness"], cyl.inputs['Depth'])
        top = b.cmp('GREATER_THAN', b.sep(b.node('GeometryNodeInputPosition').outputs[0])[2], 0.0)
        tile = b.store(cyl.outputs['Mesh'], "tile_top", top)
        cp = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
        tile = b.store(tile, "tile_edge", _hex_edge(b, cp, a))
        tile = b.store(tile, "tile_local", b.xyz(b.math('DIVIDE', cp[0], a), b.math('DIVIDE', cp[1], a), 0.0), data_type='FLOAT_VECTOR')
        sm = b.node('GeometryNodeSetMaterial'); b.link(tile, sm.inputs['Geometry']); sm.inputs['Material'].default_value = tile_mat
        # so their tops follow the edge's curve to under a millimetre (the mortar under them can't show
        # through): twice for big tiles, once for the small edge ones
        sub = b.node('GeometryNodeSubdivideMesh'); b.link(sm.outputs[0], sub.inputs['Mesh']); sub.inputs['Level'].default_value = sub_level
        # triangles only: the seam cut pulls vertices back onto the seam, and a quad bent that way can go
        # concave and leave a hole
        tri_p = b.node('GeometryNodeTriangulate'); b.link(sm.outputs[0], tri_p.inputs['Mesh'])
        tri_s = b.node('GeometryNodeTriangulate'); b.link(sub.outputs[0], tri_s.inputs['Mesh'])
        protos = b.node('GeometryNodeGeometryToInstance')
        # the multi-input lists the last link first: index 0 subdivided, 1 plain
        b.L.new(tri_p.outputs[0], protos.inputs[0]); b.L.new(tri_s.outputs[0], protos.inputs[0])
        inst = b.node('GeometryNodeInstanceOnPoints')                   # flat in the flap plane, corners along X
        b.link(_tile_id(b, kept, id_offset), inst.inputs['Points']); b.link(protos.outputs[0], inst.inputs['Instance'])
        inst.inputs['Pick Instance'].default_value = True
        # the fine tile where it bends, or where the seam cuts it (small faces: the cut can't fold them)
        crosses = b.cmp('LESS_THAN', b.math('ABSOLUTE', b.math('SUBTRACT', b.named("tile_d"), seam)), a)
        plain = b.boolean('AND', b.cmp('GREATER_EQUAL', b.named("tile_R"), G["Subdivide Below Radius"]), b.boolean('NOT', crosses))
        b.link(plain, inst.inputs['Instance Index'])
        shrink = b.math('SUBTRACT', 1.0, b.math('DIVIDE', G["Tile Gap"], w))      # the lattice is gap-free: open the gap
        b.link(b.xyz(shrink, shrink, 1.0), inst.inputs['Scale'])
        rnd2 = b.node('FunctionNodeRandomValue', data_type='FLOAT'); rnd2.inputs['Seed'].default_value = seed + 1
        g = b.store(inst.outputs[0], "tile_random", rnd2.outputs[0], domain='INSTANCE')
        real = b.node('GeometryNodeRealizeInstances'); b.link(g, real.inputs['Geometry'])
        geo = _jitter_plane(b, G, real.outputs[0], a)
        # cut to the seam: vertices across it go back to it along the outward direction
        _, _, dv, ov = _outline_frame(b, plan, b.node('GeometryNodeInputPosition').outputs[0])
        if edge_band:
            move = b.math('MAXIMUM', b.math('SUBTRACT', b.math('ADD', seam, half_gap), dv), 0.0)              # out to the seam
        else:
            move = b.math('MULTIPLY', b.math('MAXIMUM', b.math('SUBTRACT', dv, b.math('SUBTRACT', seam, half_gap)), 0.0), -1.0)
        cut = b.node('GeometryNodeSetPosition'); b.link(geo, cut.inputs['Geometry']); b.link(b.vmath('SCALE', ov, move), cut.inputs['Offset'])
        return cut.outputs[0], count.outputs['Point Count']

    under, n_under = lattice(G["Tile Radius"], G["Rows"], G["Columns"], False, 11)
    edge, _ = lattice(G["Edge Tile Radius"], G["Edge Rows"], G["Edge Columns"], True, 21, n_under, sub_level=1)
    join = b.node('GeometryNodeJoinGeometry')
    b.L.new(under, join.inputs[0]); b.L.new(edge, join.inputs[0])          # underside, then edge (as tile_id counts)
    # fold: every vertex goes through the same unroll as the lattice (like a decal laid over the edge),
    # then out along its own surface normal: bottom on the coating, top one tile thickness out.
    pv = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    # vertices past the end of the edge are pulled back onto it: no tile spills onto the top
    sv, nv, _, _, _ = _unroll(b, G, plan, port, b.xyz(pv[0], pv[1], 0.0), clamp=limit)
    lift = b.math('ADD', b.math('MULTIPLY_ADD', b.named("tile_top"), G["Tile Thickness"], G["Coating Thickness"]), _jitter_lift(b, G))
    spv = b.node('GeometryNodeSetPosition')
    b.link(join.outputs[0], spv.inputs['Geometry']); b.link(b.vmath('ADD', sv, b.vmath('SCALE', nv, lift)), spv.inputs['Position'])
    # the fold reflects the tiles (flat +Z becomes the outward face below the flap): turn them back out
    flipped = b.node('GeometryNodeFlipFaces'); b.link(spv.outputs[0], flipped.inputs['Mesh'])
    gg = _tile_gaps(b, flipped.outputs[0], G["Smear From Radius"], G["Smear To Radius"])
    # smooth only where the tiles bend (round the edge): flat elsewhere, where tiles cut at the seam leave
    # sliver triangles whose smoothed normals would shade as dark wedges
    top_face = b.boolean('AND', b.cmp('GREATER_THAN', b.named("tile_top"), 0.999),
                         b.cmp('LESS_THAN', b.named("tile_R"), G["Subdivide Below Radius"]))
    ss = b.node('GeometryNodeSetShadeSmooth', domain='FACE'); b.link(gg, ss.inputs['Mesh']); b.link(top_face, ss.inputs['Selection'])
    sharp = b.boolean('OR', b.cmp('LESS_THAN', b.named("tile_top"), 0.999),
                      b.boolean('AND', b.cmp('GREATER_THAN', b.named("tile_top"), 0.999), b.cmp('GREATER_THAN', b.named("tile_edge"), 0.999)))
    ge = b.node('GeometryNodeStoreNamedAttribute', data_type='BOOLEAN', domain='EDGE')
    b.link(ss.outputs[0], ge.inputs['Geometry']); ge.inputs['Name'].default_value = "sharp_edge"; b.link(sharp, ge.inputs['Value'])
    b.link(ge.outputs[0], go.inputs[0])
    return ng


def build_flap_coating(coat_mat):
    """The under-seal: a fine grid in the flap plane put through the same unroll as the tiles, so it
    covers the underside, the edge and the top band, and nothing else."""
    ng, gi, go = _group("KSA Heat Shield Flap Coating", FLAP_COMMON + MORTAR_INPUTS + [
        ("Margin", FLT, 0.0, "Coating beyond the tiles onto the top, m"),
        ("Grid Origin", 'NodeSocketVector', (0, 0, 0), "Lattice corner (local)"),
        ("Grid Size", 'NodeSocketVector', (1, 1, 0), "Lattice extent (local), m"),
        ("Grid Step", FLT, 0.02, "m (fine enough to follow the edge's curve under the tiles)"),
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
    surf, normal, d, Le, outv = _unroll(b, G, plan, port, q, clamp=_flap_limit(b, G, None, G["Edge Length"], G["Margin"]))
    g = b.store(grid.outputs['Mesh'], "d_out", d)
    g = b.store(g, "d_lim", _flap_limit(b, G, outv, Le, G["Margin"]))
    g = b.store(g, "c_pos", b.vmath('ADD', surf, b.vmath('SCALE', normal, G["Coating Thickness"])), data_type='FLOAT_VECTOR')
    g = b.store(g, "c_nrm", normal, data_type='FLOAT_VECTOR')      # outward (the grid's own normals face in)
    dl = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(g, dl.inputs['Geometry'])
    b.link(b.cmp('GREATER_THAN', b.named("d_out"), b.named("d_lim")), dl.inputs['Selection'])
    sp = b.node('GeometryNodeSetPosition'); b.link(dl.outputs[0], sp.inputs['Geometry'])
    b.link(b.named("c_pos", 'FLOAT_VECTOR'), sp.inputs['Position'])
    tiles_local = b.node('GeometryNodeObjectInfo', transform_space='ORIGINAL')
    b.link(G["Tiles"], tiles_local.inputs['Object'])
    fill_f, mortar_f = _mortar(b, G, tiles_local.outputs['Geometry'])
    g2 = b.store(sp.outputs[0], "mortar", mortar_f)
    g2 = b.store(g2, "fill", fill_f)
    sp2 = b.node('GeometryNodeSetPosition'); b.link(g2, sp2.inputs['Geometry'])
    lift_m = b.math('MULTIPLY', b.cmp('GREATER_THAN', b.named("fill"), 0.3), b.math('SUBTRACT', 0.035, 0.002))
    b.link(b.vmath('SCALE', b.named("c_nrm", 'FLOAT_VECTOR'), lift_m), sp2.inputs['Offset'])
    sp = b.node('GeometryNodeFlipFaces'); b.link(sp2.outputs[0], sp.inputs['Mesh'])   # face out, as the tiles do
    sm = b.node('GeometryNodeSetMaterial'); b.link(sp.outputs[0], sm.inputs['Geometry']); sm.inputs['Material'].default_value = coat_mat
    sh = b.node('GeometryNodeSetShadeSmooth'); b.link(sm.outputs[0], sh.inputs['Mesh'])
    b.link(sh.outputs[0], go.inputs[0])
    return ng


def _flap_inputs(flap, tile_radius=0.11, wrap=None, edge_tile_radius=0.05):
    """Per-flap inputs measured from its base mesh and Bevel modifier."""
    co = [v.co for v in flap.data.vertices]
    lo = Vector([min(v[k] for v in co) for k in range(3)])
    hi = Vector([max(v[k] for v in co) for k in range(3)])
    h = hi.z - lo.z
    bev = next((m for m in flap.modifiers if m.type == 'BEVEL'), None)
    rb = min(bev.width, h / 2) if bev else 0.0
    if wrap is None:      # stop just short of the top face: the real bevel is a polygon, a little flatter than the arc
        wrap = -0.4 * rb
    edge = math.pi * rb + (h - 2 * rb)          # underside to top, round the bevelled edge
    pad = edge + wrap + 2 * tile_radius
    w, pitch = tile_radius * math.sqrt(3.0), tile_radius * 1.5
    m = Vector((0.05, 0.05, 0.05))
    return {"Keep Min": lo - m, "Keep Max": hi + m, "Mid Z": (lo.z + hi.z) / 2, "Half Thickness": h / 2,
            "Bevel Radius": max(rb, 1e-3),
            "Edge Length": edge, "Wrap Width": wrap, "Tile Radius": tile_radius,
            "Grid Origin": Vector((lo.x - pad, lo.y - pad, 0.0)),
            "Grid Size": Vector((hi.x - lo.x + 2 * pad, hi.y - lo.y + 2 * pad, 0.0)),
            "Columns": int((hi.y - lo.y + 2 * pad) / w) + 2, "Rows": int((hi.x - lo.x + 2 * pad) / pitch) + 2,
            # the edge tiles start a little before the edge starts curving (one bevel radius in)
            "Edge Tile Radius": edge_tile_radius, "Edge Band Start": -(rb + 0.6 * edge_tile_radius),
            "Edge Columns": int((hi.y - lo.y + 2 * pad) / (edge_tile_radius * math.sqrt(3.0))) + 2,
            "Edge Rows": int((hi.x - lo.x + 2 * pad) / (edge_tile_radius * 1.5)) + 2}


def _flap_object(name, group, coll, flap, values):
    o = _object(name, group, coll, {"Flap": flap, **{k: v for k, v in values.items() if isinstance(v, bpy.types.Object)}})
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
        tiles = _flap_object(f"Heat shield tiles ({nm})", tg, coll, flap, vals)
        made.append(tiles)
        made.append(_flap_object(f"Heat shield coating ({nm})", cg, coll, flap, dict(vals, Tiles=tiles)))
    return made


# ---------------------------------------------------------------------------------------------------
# Superseded for the game by heat_shield_bake.py (tiles and mortar baked onto a light shell); kept
# for a full-geometry export. The heat shield as subparts of the nose, body and flaps.
#
# The tiles and under-seal are evaluated, the tiles' bottom faces (never seen) dropped, and the rest
# split by part: a tile goes with the part its centre is in (nose forward of BODY_TOP_X), the
# under-seal by face. Every vertex gets a UV into the "HeatShield" texture set: a 16 x 16 atlas of
# baked tiles (bake_atlas), a column per shade ("tile_random") and a row per smear level ("smear"),
# each tile's top mapped into its cell by "tile_local"; the under-seal maps into the bottom row, a
# strip from black under-seal to brown mortar ("mortar"). Tile tops are smooth with sharp rims.

HS_MAT = "KSAStarship_HeatShield"
HS_SET = "HeatShield"
CELLS = 16
SMEAR_ROWS = 14            # rows 0..13 for the tiles; row 15 is the under-seal strip
BODY_TOP_X = 16.5          # ship X of the body/nose joint


def hs_material():
    m = bpy.data.materials.get(HS_MAT) or bpy.data.materials.new(HS_MAT)
    m["ksa_texture_set"] = HS_SET
    m["ksa_texture_size"] = 2048
    return m


def _arrays(me, names):
    import numpy as np
    n = len(me.vertices)
    co = np.empty(n * 3, np.float32); me.vertices.foreach_get("co", co)
    out = {"co": co.reshape(n, 3)}
    for nm in names:
        a = me.attributes.get(nm)
        if a is None:
            out[nm] = None
            continue
        if a.data_type == 'FLOAT_VECTOR':
            v = np.empty(n * 3, np.float32); a.data.foreach_get("vector", v); out[nm] = v.reshape(n, 3)
        elif a.data_type == 'BOOLEAN':
            v = np.empty(n, bool); a.data.foreach_get("value", v); out[nm] = v.astype(np.float32)
        else:
            v = np.empty(n, np.float32); a.data.foreach_get("value", v); out[nm] = v
    fl = len(me.polygons)
    ls = np.empty(fl, np.int32); me.polygons.foreach_get("loop_start", ls)
    lt = np.empty(fl, np.int32); me.polygons.foreach_get("loop_total", lt)
    lv = np.empty(len(me.loops), np.int32); me.loops.foreach_get("vertex_index", lv)
    out.update(ls=ls, lt=lt, lv=lv)
    return out


def _tile_uv(d):
    import numpy as np
    col = np.clip((d["tile_random"] * CELLS).astype(int), 0, CELLS - 1)
    sm = d["smear"] if d["smear"] is not None else np.zeros(len(d["co"]), np.float32)
    row = np.clip(np.round(sm * (SMEAR_ROWS - 1)).astype(int), 0, SMEAR_ROWS - 1)
    loc = d["tile_local"]
    u = (col + 0.5 + loc[:, 0] * 0.48) / CELLS
    v = (row + 0.5 + loc[:, 1] * 0.48) / CELLS
    return np.stack([u, v], 1)


def _coat_uv(d):
    import numpy as np
    m = d["mortar"] if d["mortar"] is not None else np.zeros(len(d["co"]), np.float32)
    u = 0.03 + 0.94 * np.clip(m, 0.0, 1.0)
    return np.stack([u, np.full_like(u, (15 + 0.5) / CELLS)], 1)


class _Piece:
    """Faces picked from one source mesh, with per-vertex UVs and flags."""
    def __init__(self, d, faces, uv, top, rim):
        self.d, self.faces, self.uv, self.top, self.rim = d, faces, uv, top, rim


def _build(name, pieces):
    """One mesh from several pieces: vertices re-indexed, UVs per loop, smooth faces with sharp rims."""
    import numpy as np
    cos, lvs, starts, uvs, sharp_face, vtop, vrim = [], [], [], [], [], [], []
    v_off = l_off = 0
    for pc in pieces:
        d = pc.d
        ls, lt, lv = d["ls"][pc.faces], d["lt"][pc.faces], d["lv"]
        if len(ls) == 0:
            continue
        rel = np.cumsum(np.concatenate([[0], lt[:-1]]))           # each face's first loop, in the new list
        idx = np.repeat(ls - rel, lt) + np.arange(lt.sum())       # old loop index for every new loop
        used, inv = np.unique(lv[idx], return_inverse=True)
        cos.append(d["co"][used]); uvs.append(pc.uv[used]); vtop.append(pc.top[used]); vrim.append(pc.rim[used])
        lvs.append(inv + v_off)
        starts.append(rel + l_off)
        ft = np.add.reduceat(pc.top[lv[idx]].astype(int), rel)  # top corners per face
        sharp_face.append(~((ft == 0) | (ft == lt)))              # a tile side: some corners top, some not
        v_off += len(used); l_off += len(idx)
    co = np.concatenate(cos); lv = np.concatenate(lvs); st = np.concatenate(starts)
    me = bpy.data.meshes.new(name)
    me.vertices.add(len(co)); me.vertices.foreach_set("co", co.astype(np.float32).ravel())
    me.loops.add(len(lv)); me.loops.foreach_set("vertex_index", lv.astype(np.int32))
    me.polygons.add(len(st)); me.polygons.foreach_set("loop_start", st.astype(np.int32))
    me.update(calc_edges=True)
    uv_all = np.concatenate(uvs)
    uv = me.uv_layers.new(name="UVMap")
    uv.data.foreach_set("uv", uv_all[lv].astype(np.float32).ravel())
    sf = me.attributes.new("sharp_face", 'BOOLEAN', 'FACE'); sf.data.foreach_set("value", np.concatenate(sharp_face))
    top = np.concatenate(vtop).astype(bool); rim = np.concatenate(vrim).astype(bool)
    ev = np.empty(len(me.edges) * 2, np.int32); me.edges.foreach_get("vertices", ev); ev = ev.reshape(-1, 2)
    se = me.attributes.new("sharp_edge", 'BOOLEAN', 'EDGE')
    se.data.foreach_set("value", top[ev[:, 0]] & top[ev[:, 1]] & rim[ev[:, 0]] & rim[ev[:, 1]])
    me.materials.append(hs_material())
    me.update()
    return me


def _evaluated(obj, without_mirror=False):
    mirrors = [m for m in obj.modifiers if m.type == 'MIRROR'] if without_mirror else []
    for m in mirrors:
        m.show_viewport = False
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
    for m in mirrors:
        m.show_viewport = True
    return me


def _tile_piece(d, select_tiles=None):
    import numpy as np
    top = d["tile_top"] > 0.5
    rim = d["tile_edge"] > 0.99
    ls, lv = d["ls"], d["lv"]
    ftop = np.add.reduceat(top[lv].astype(int), ls)
    keep = ftop > 0                                            # drop the bottom caps
    if select_tiles is not None:
        keep &= select_tiles[d["tile_id"][lv[ls]].astype(int)]
    return _Piece(d, np.nonzero(keep)[0], _tile_uv(d), top, rim)


def _coat_piece(d, face_select=None):
    import numpy as np
    n = len(d["co"])
    keep = np.ones(len(d["ls"]), bool) if face_select is None else face_select
    return _Piece(d, np.nonzero(keep)[0], _coat_uv(d), np.zeros(n, bool), np.zeros(n, bool))


TILE_ATTRS = ("tile_top", "tile_edge", "tile_local", "tile_random", "smear", "tile_id")


def export_meshes():
    """{"Body": mesh, "Nose": mesh} in ship (world) coordinates, and {"Flap aft": mesh, ...} in each
    flap's own coordinates (Mirror off: the port flap's shield)."""
    import numpy as np
    out = {}
    tiles = bpy.data.objects.get("Heat shield tiles")
    coat = bpy.data.objects.get("Heat shield coating")
    if tiles is not None and coat is not None:
        tm = _evaluated(tiles); cm = _evaluated(coat)
        td = _arrays(tm, TILE_ATTRS); cd = _arrays(cm, ("mortar",))
        tid = td["tile_id"].astype(int)
        nt = tid.max() + 1
        cx = np.bincount(tid, td["co"][:, 0], nt) / np.maximum(np.bincount(tid, None, nt), 1)
        fc = np.add.reduceat(cd["co"][cd["lv"]][:, 0], cd["ls"]) / cd["lt"]          # coating face centre x
        for part, tsel, csel in (("Body", cx < BODY_TOP_X, fc < BODY_TOP_X), ("Nose", cx >= BODY_TOP_X, fc >= BODY_TOP_X)):
            out[part] = _build(f"HeatShield{part}", [_tile_piece(td, tsel), _coat_piece(cd, csel)])
        bpy.data.meshes.remove(tm); bpy.data.meshes.remove(cm)
    for flap_name in FLAP_OBJECTS:
        t = bpy.data.objects.get(f"Heat shield tiles ({flap_name})")
        c = bpy.data.objects.get(f"Heat shield coating ({flap_name})")
        if t is None or c is None:
            continue
        tm = _evaluated(t, True); cm = _evaluated(c, True)
        out[flap_name] = _build(f"HeatShield{flap_name}", [_tile_piece(_arrays(tm, TILE_ATTRS)),
                                                            _coat_piece(_arrays(cm, ("mortar",)))])
        bpy.data.meshes.remove(tm); bpy.data.meshes.remove(cm)
    return out


def bake_atlas(samples=8):
    """model/textures/KSAStarship_HeatShield_*.png: 16 x 16 cells, a baked tile in each of rows 0..13
    (column = shade, row = smear level, the tile material as it shades), row 15 the under-seal strip."""
    import os
    import numpy as np
    size = 2048
    a = 0.135
    verts, faces, uv, rnd, smear, edge = [], [], [], [], [], []
    for row in range(SMEAR_ROWS):
        for col in range(CELLS):
            cx, cy = col * 1.0, row * 1.0                        # spread out: the smear noise is positional
            c0 = len(verts)
            verts.append((cx, cy, 0.0)); uv.append(((col + 0.5) / CELLS, (row + 0.5) / CELLS)); edge.append(0.0)
            for k in range(6):
                ang = math.radians(60 * k)
                lx, ly = math.cos(ang), math.sin(ang)
                verts.append((cx + a * lx, cy + a * ly, 0.0))
                uv.append(((col + 0.5 + lx * 0.48) / CELLS, (row + 0.5 + ly * 0.48) / CELLS)); edge.append(1.0)
            for k in range(6):
                faces.append((c0, c0 + 1 + k, c0 + 1 + (k + 1) % 6))
            rnd += [(col + 0.5) / CELLS] * 7
            smear += [row / (SMEAR_ROWS - 1)] * 7
    me = bpy.data.meshes.new("_hs_atlas_bake")
    me.from_pydata(verts, [], faces)
    uvl = me.uv_layers.new(name="UVMap")
    for li, l in enumerate(me.loops):
        uvl.data[li].uv = uv[l.vertex_index]
    for nm, vals in (("tile_random", rnd), ("smear", smear), ("tile_edge", edge)):
        at = me.attributes.new(nm, 'FLOAT', 'POINT'); at.data.foreach_set("value", vals)
    mat = bpy.data.materials["KSAStarship_HeatTile"]
    me.materials.append(mat)
    obj = bpy.data.objects.new("_hs_atlas_bake", me)
    bpy.context.scene.collection.objects.link(obj)
    sc = bpy.context.scene
    keep = (sc.render.engine, sc.cycles.samples, sc.cycles.device)
    sc.render.engine = 'CYCLES'; sc.cycles.samples = samples
    try:
        prefs = bpy.context.preferences.addons['cycles'].preferences
        prefs.compute_device_type = 'OPTIX'; prefs.get_devices(); sc.cycles.device = 'GPU'
    except Exception:
        sc.cycles.device = 'CPU'
    nt = mat.node_tree
    bs = next(n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED')
    out = next(n for n in nt.nodes if n.type == 'OUTPUT_MATERIAL')
    surf = out.inputs['Surface'].links[0].from_socket
    base = bs.inputs['Base Color'].links[0].from_socket
    rough = bs.inputs['Roughness'].links[0].from_socket
    textures = bpy.path.abspath("//textures")
    results = {}
    try:
        for kind, cs, sock in (("Diffuse", 'sRGB', base), ("PBR", 'Non-Color', rough)):
            img = bpy.data.images.new(f"_hs_{kind}", size, size, alpha=False)
            img.colorspace_settings.name = cs
            emit = nt.nodes.new('ShaderNodeEmission')
            extra = None
            if kind == "PBR":                                   # AO 1, roughness, metal 0
                extra = nt.nodes.new('ShaderNodeCombineColor'); extra.inputs[0].default_value = 1.0
                nt.links.new(sock, extra.inputs[1]); extra.inputs[2].default_value = 0.0
                sock = extra.outputs[0]
            nt.links.new(sock, emit.inputs['Color']); nt.links.new(emit.outputs[0], out.inputs['Surface'])
            tex = nt.nodes.new('ShaderNodeTexImage'); tex.image = img
            for n in nt.nodes:
                n.select = False
            tex.select = True; nt.nodes.active = tex
            bpy.ops.object.select_all(action='DESELECT'); obj.select_set(True); bpy.context.view_layer.objects.active = obj
            sc.render.bake.margin = 8; sc.render.bake.use_clear = True
            bpy.ops.object.bake(type='EMIT')
            for n in (emit, tex) + ((extra,) if extra else ()):
                nt.nodes.remove(n)
            nt.links.new(surf, out.inputs['Surface'])
            # the under-seal strip in row 15: black under-seal (u 0.03) to brown mortar (u 0.97)
            px = np.array(img.pixels[:], np.float32).reshape(size, size, 4)
            y0, y1 = int(15 / CELLS * size), int(16 / CELLS * size)
            t = np.clip((np.arange(size) / size - 0.03) / 0.94, 0, 1)[None, :, None]
            if kind == "Diffuse":
                lin0, lin1 = np.array([0.012, 0.012, 0.012]), np.array([0.16, 0.09, 0.045])
                col = lin0 + (lin1 - lin0) * t
                col = np.where(col <= 0.0031308, col * 12.92, 1.055 * np.power(col, 1 / 2.4) - 0.055)   # to sRGB
            else:
                col = np.broadcast_to(np.array([1.0, 0.9, 0.0]), (1, size, 3))
            px[y0:y1, :, :3] = col
            img.pixels.foreach_set(px.ravel())
            path = os.path.join(textures, f"KSAStarship_{HS_SET}_{kind}.png")
            img.filepath_raw = path; img.file_format = 'PNG'; img.save()
            bpy.data.images.remove(img)
            results[kind] = path
        img = bpy.data.images.new("_hs_Normal", size, size, alpha=False)
        img.colorspace_settings.name = 'Non-Color'
        img.pixels.foreach_set(np.tile(np.array([0.5, 0.5, 1.0, 1.0], np.float32), size * size))
        path = os.path.join(textures, f"KSAStarship_{HS_SET}_Normal.png")
        img.filepath_raw = path; img.file_format = 'PNG'; img.save(); bpy.data.images.remove(img)
        results["Normal"] = path
    finally:
        sc.render.engine, sc.cycles.samples, sc.cycles.device = keep
        bpy.data.objects.remove(obj); bpy.data.meshes.remove(me)
    return results
