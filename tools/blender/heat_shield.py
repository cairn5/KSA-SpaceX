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
  * "Heat shield tiles": hexagonal tiles laid snugly against their neighbours. Rows are spaced 1.5 a
    apart measured along the hull surface; each row starts at the belly centreline and adds tiles
    exactly one tile width (sqrt(3) a) apart round the hull, alternate rows offset half a tile so they
    nest. On the barrel that packs with no gaps; on the tapering nose a hex pattern can't fit
    everywhere, so seams open towards the sides. Every tile vertex is then pushed onto the hull
    (bottom on the coating, top one tile thickness out), so the tile faces sit flush with the curve.
  * "Heat shield coating": the paint zone's under-seal area lifted a few mm, matte black; near the
    nose tip, where tiles must be glued on rather than clipped, it turns to brown mortar and rises to
    fill the gaps.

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
        n = self.node('GeometryNodeSampleIndex', data_type=data_type, domain='POINT')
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
        ("Tile Radius", FLT, 0.135, "Hexagon corner radius, m (flat to flat = 1.732 x this)"),
        ("Tile Thickness", FLT, 0.035, "m"),
        ("Coating Thickness", FLT, 0.004, "Tiles sit on the coating, m"),
        ("Missing Tiles", FLT, 0.002, "Fraction of tiles left off (the coating shows)"),
        ("Start X", FLT, -16.45, "Aft end of the tiled hull (ship X, m)"),
        ("End X", FLT, 34.28, "Nose tip (ship X, m)"),
        ("Profile Samples", INT, 2500, "Samples of the hull profile, for distances along the surface"),
        ("Rows", INT, 260, "Enough rows to reach the tip"),
        ("Columns", INT, 140, "Enough tiles to go right round the widest row"),
    ])
    b = B(ng)
    G = gi.outputs
    hull = b.hull(gi)
    a = G["Tile Radius"]
    w = b.math('MULTIPLY', a, math.sqrt(3.0))       # flat to flat: neighbours in a row this far apart
    pitch = b.math('MULTIPLY', a, 1.5)               # rows this far apart along the surface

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
    dl = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.link(g, dl.inputs['Geometry']); b.link(b.boolean('NOT', b.named("phit", 'BOOLEAN')), dl.inputs['Selection'])
    spp = b.node('GeometryNodeSetPosition')                     # lay the profile out along X by distance
    b.link(dl.outputs[0], spp.inputs['Geometry']); b.link(b.xyz(b.named("ps"), 0.0, 0.0), spp.inputs['Position'])
    profile = spp.outputs[0]
    stat = b.node('GeometryNodeAttributeStatistic', data_type='FLOAT', domain='POINT')
    b.link(profile, stat.inputs['Geometry']); b.link(b.named("ps"), stat.inputs['Attribute'])
    s_max = stat.outputs['Max']

    # --- tile centres: rows along the surface, snug neighbours from the belly line outward ---------
    pts = b.node('GeometryNodePoints'); b.link(b.math('MULTIPLY', G["Rows"], G["Columns"]), pts.inputs['Count'])
    idx = b.node('GeometryNodeInputIndex').outputs[0]
    i = b.math('FLOOR', b.math('DIVIDE', idx, G["Columns"]))
    j = b.math('FLOORED_MODULO', idx, G["Columns"])
    s_row = b.math('MULTIPLY', b.math('ADD', i, 0.5), pitch)
    near = b.node('GeometryNodeSampleNearest', domain='POINT')
    b.link(profile, near.inputs['Geometry']); b.link(b.xyz(s_row, 0.0, 0.0), near.inputs['Sample Position'])
    x_row = b.sample_index(profile, b.named("px"), near.outputs['Index'])
    r_row = b.sample_index(profile, b.named("pr"), near.outputs['Index'])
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
                   b.cmp('LESS_THAN', s_row, b.math('SUBTRACT', s_max, b.math('MULTIPLY', a, 0.5))))
    ok = b.boolean('AND', ok, rc.outputs['Is Hit'])
    ok = b.boolean('AND', ok, b.cmp('GREATER_THAN', sz.outputs['Value'], 0.5))
    ok = b.boolean('AND', ok, b.cmp('GREATER_EQUAL', rnd.outputs[0], G["Missing Tiles"]))
    g = b.store(pts.outputs[0], "keep", ok, data_type='BOOLEAN')     # store before anything moves or goes
    g = b.store(g, "tile_normal", normal, data_type='FLOAT_VECTOR')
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
    rnd2 = b.node('FunctionNodeRandomValue', data_type='FLOAT')
    g = b.store(inst.outputs[0], "tile_random", rnd2.outputs[0], domain='INSTANCE')
    real = b.node('GeometryNodeRealizeInstances'); b.link(g, real.inputs['Geometry'])

    # --- flush: every vertex onto the hull, bottom on the coating, top one tile thickness out ------
    p = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    rv, out_v, _ = b.ray_in(hull, p[0], b.math('ARCTAN2', p[2], p[1]))
    lift = b.math('MULTIPLY_ADD', b.named("tile_top"), G["Tile Thickness"], G["Coating Thickness"])
    flush = b.vmath('ADD', rv.outputs['Hit Position'], b.vmath('SCALE', b.outward(rv, out_v), lift))
    spv = b.node('GeometryNodeSetPosition')
    b.link(real.outputs[0], spv.inputs['Geometry']); b.link(flush, spv.inputs['Position']); b.link(rv.outputs['Is Hit'], spv.inputs['Selection'])
    b.link(spv.outputs[0], go.inputs[0])
    return ng


def build_coating(coat_mat):
    ng, gi, go = _group("KSA Heat Shield Coating", [
        ("Zone", OBJ, None, "Paint zone"),
        ("Coating Thickness", FLT, 0.004, "How far the coating sits off the steel, m"),
        ("Mortar Fill", FLT, 0.03, "Where it turns to mortar, how far it rises to fill the tile gaps, m"),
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
    lift = b.math('MULTIPLY_ADD', mr.outputs[0], G["Mortar Fill"], G["Coating Thickness"])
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
