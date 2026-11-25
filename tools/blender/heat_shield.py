"""Procedural heat shield for KSAStarship.blend: real 3D hexagonal tiles over a coating.

Run inside Blender (Text editor or the MCP):
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/heat_shield.py").read(), ns)
    ns["build"]()

Two objects in a top-level collection "Heat shield (not exported)", outside the part collections so
tools/Bundle's export never picks them up:

  * "Heat shield coating": the hull's belly (-Y) lifted a few mm, matte black under-seal. Where the
    hull radius drops (the nose) it turns to brown mortar.
  * "Heat shield tiles": hexagonal prisms on a hex grid, placed by casting rays out from the hull
    axis (ship X) so they sit on the body and nose surfaces. Rows are 1.5 a apart along the ship and
    sqrt(3) a apart round it, each row as many tiles as its own radius takes, so on the barrel they
    touch with no gaps; on the nose the rows stop meeting and the mortar shows between them.

Both read the hull from the "Body shell" and "Nose shell" objects (their evaluated KSA Revolve
shapes), in world space; the ship is assembled in place with its axis on world X.
"""
import math

import bpy

COLL = "Heat shield (not exported)"
HULL_OBJECTS = ("Body shell", "Nose shell")


class B:
    """Tiny node-tree builder: B(tree).math('ADD', a, b) etc.; numbers become default values."""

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
        if isinstance(a, (int, float, tuple, bool)):
            sock.default_value = a
        elif isinstance(a, bpy.types.Material) or isinstance(a, bpy.types.Object):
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
            self.link(b, n.inputs[1 if op != 'SCALE' else 3])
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

    def bor(self, a, b):
        n = self.node('FunctionNodeBooleanMath', operation='OR')
        self.link(a, n.inputs[0]); self.link(b, n.inputs[1])
        return n.outputs[0]

    def bnot(self, a):
        n = self.node('FunctionNodeBooleanMath', operation='NOT')
        self.link(a, n.inputs[0])
        return n.outputs[0]


def _group(name, inputs):
    ng = bpy.data.node_groups.get(name) or bpy.data.node_groups.new(name, 'GeometryNodeTree')
    ng.nodes.clear()
    ng.interface.clear()
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for nm, typ, default, desc in inputs:
        s = ng.interface.new_socket(nm, in_out='INPUT', socket_type=typ, description=desc)
        if default is not None:
            s.default_value = default
    gi = ng.nodes.new('NodeGroupInput'); go = ng.nodes.new('NodeGroupOutput')
    return ng, gi, go


def _hull(b, gi):
    """The hull meshes joined, in world space."""
    join = b.node('GeometryNodeJoinGeometry')
    for nm in ("Body", "Nose"):
        oi = b.node('GeometryNodeObjectInfo', transform_space='RELATIVE')
        b.link(gi.outputs[nm], oi.inputs['Object'])
        b.L.new(oi.outputs['Geometry'], join.inputs[0])
    return join.outputs[0]


COMMON = [
    ("Body", 'NodeSocketObject', None, "Body shell object"),
    ("Nose", 'NodeSocketObject', None, "Nose shell object"),
    ("Belly Angle", 'NodeSocketFloat', 180.0, "Direction of the belly round the X axis, degrees (180 = -Y)"),
    ("Coverage", 'NodeSocketFloat', 100.0, "Half-angle of the tiled side either side of the belly, degrees"),
    ("Start X", 'NodeSocketFloat', -16.3, "Aft end of the tiles (m, ship X)"),
    ("End X", 'NodeSocketFloat', 34.0, "Forward end of the tiles (m, ship X)"),
    ("Min Radius", 'NodeSocketFloat', 0.6, "No tiles where the hull is thinner than this (nose tip), m"),
]


def build_tiles(tile_mat):
    ng, gi, go = _group("KSA Heat Shield Tiles", COMMON + [
        ("Tile Radius", 'NodeSocketFloat', 0.18, "Hexagon corner radius, m (flat-to-flat = 1.732 x this)"),
        ("Tile Thickness", 'NodeSocketFloat', 0.035, "m"),
        ("Coating Thickness", 'NodeSocketFloat', 0.004, "Tiles sit on the coating, m"),
        ("Rows", 'NodeSocketInt', 200, "Rows of the point grid (enough to reach End X)"),
        ("Columns", 'NodeSocketInt', 60, "Columns of the point grid (enough for the widest row)"),
    ])
    b = B(ng)
    hull = _hull(b, gi)
    G = gi.outputs
    a = G["Tile Radius"]
    w = b.math('MULTIPLY', a, math.sqrt(3.0))          # tile spacing round the hull
    pitch = b.math('MULTIPLY', a, 1.5)                  # row spacing along the hull
    belly = b.math('RADIANS', G["Belly Angle"])
    cov = b.math('RADIANS', G["Coverage"])
    count = b.math('MULTIPLY', G["Rows"], G["Columns"])
    pts = b.node('GeometryNodePoints')
    b.link(count, pts.inputs['Count'])
    idx = b.node('GeometryNodeInputIndex').outputs[0]
    i = b.math('FLOOR', b.math('DIVIDE', idx, G["Columns"]))
    j = b.math('FLOORED_MODULO', idx, G["Columns"])
    x = b.math('MULTIPLY_ADD', i, pitch, G["Start X"])
    axis = b.xyz(x, 0.0, 0.0)

    FAR = 30.0

    def ray(theta):
        """Cast inward from outside the hull, so internal parts (thrust puck, engine mounts) can't
        catch the ray first. Returns the raycast node and the outward direction."""
        out_dir = b.xyz(0.0, b.math('COSINE', theta), b.math('SINE', theta))
        rc = b.node('GeometryNodeRaycast')
        b.L.new(hull, rc.inputs['Target Geometry'])
        b.L.new(b.vmath('ADD', axis, b.vmath('SCALE', out_dir, FAR)), rc.inputs['Source Position'])
        b.L.new(b.vmath('SCALE', out_dir, -1.0), rc.inputs['Ray Direction'])
        rc.inputs['Ray Length'].default_value = FAR
        return rc, out_dir

    r0, _ = ray(belly)                                  # this row's hull radius, at the belly
    R = b.math('SUBTRACT', FAR, r0.outputs['Hit Distance'])
    odd = b.math('FLOORED_MODULO', i, 2.0)
    n_row = b.math('FLOOR', b.math('DIVIDE', b.math('MULTIPLY', R, b.math('MULTIPLY', cov, 2.0)), w))
    jj = b.math('ADD', b.math('SUBTRACT', j, b.math('MULTIPLY', b.math('SUBTRACT', G["Columns"], 1.0), 0.5)),
                b.math('MULTIPLY', odd, 0.5))
    theta = b.math('MULTIPLY_ADD', jj, b.math('DIVIDE', w, R), belly)
    r1, out_dir = ray(theta)
    keep = b.bnot(b.bor(b.bor(b.cmp('GREATER_THAN', b.math('ABSOLUTE', jj), b.math('MULTIPLY', n_row, 0.5)),
                                b.cmp('LESS_THAN', R, G["Min Radius"])),
                          b.bor(b.cmp('GREATER_THAN', x, G["End X"]),
                                b.bor(b.bnot(r1.outputs['Is Hit']), b.bnot(r0.outputs['Is Hit'])))))
    # the outward surface normal, whichever way the mesh's faces wind
    side = b.math('SIGN', b.vmath('DOT_PRODUCT', r1.outputs['Hit Normal'], out_dir, out=1))
    normal = b.vmath('SCALE', r1.outputs['Hit Normal'], side)
    # place each point on the hull, lifted by the coating plus half a tile
    lift = b.math('ADD', G["Coating Thickness"], b.math('MULTIPLY', G["Tile Thickness"], 0.5))
    pos = b.vmath('ADD', r1.outputs['Hit Position'], b.vmath('SCALE', normal, lift))
    st = b.node('GeometryNodeStoreNamedAttribute', data_type='FLOAT_VECTOR', domain='POINT')
    b.L.new(pts.outputs[0], st.inputs['Geometry']); st.inputs['Name'].default_value = "tile_normal"
    b.L.new(normal, st.inputs['Value'])
    sp = b.node('GeometryNodeSetPosition')
    b.L.new(st.outputs[0], sp.inputs['Geometry']); b.L.new(pos, sp.inputs['Position'])
    dl = b.node('GeometryNodeDeleteGeometry', domain='POINT')
    b.L.new(sp.outputs[0], dl.inputs['Geometry']); b.L.new(b.bnot(keep), dl.inputs['Selection'])
    # the keep test is evaluated before Set Position moves the points: capture it first
    cap = b.node('GeometryNodeCaptureAttribute')
    cap.capture_items.new('BOOLEAN', "keep")
    b.L.new(pts.outputs[0], cap.inputs['Geometry']); b.L.new(keep, cap.inputs['keep'])
    b.L.new(cap.outputs['Geometry'], st.inputs['Geometry'])
    b.L.new(b.bnot(cap.outputs['keep']), dl.inputs['Selection'])
    # a hexagonal prism, corners along the ship axis
    cyl = b.node('GeometryNodeMeshCylinder', fill_type='NGON')
    cyl.inputs['Vertices'].default_value = 6
    b.L.new(a, cyl.inputs['Radius']); b.L.new(G["Tile Thickness"], cyl.inputs['Depth'])
    mat = b.node('GeometryNodeSetMaterial'); mat.inputs['Material'].default_value = tile_mat
    b.L.new(cyl.outputs['Mesh'], mat.inputs['Geometry'])
    nrm = b.node('GeometryNodeInputNamedAttribute', data_type='FLOAT_VECTOR'); nrm.inputs['Name'].default_value = "tile_normal"
    al1 = b.node('FunctionNodeAlignRotationToVector', axis='Z')
    b.L.new(nrm.outputs[0], al1.inputs['Vector'])
    al2 = b.node('FunctionNodeAlignRotationToVector', axis='X', pivot_axis='Z')
    b.L.new(al1.outputs[0], al2.inputs['Rotation']); al2.inputs['Vector'].default_value = (1.0, 0.0, 0.0)
    inst = b.node('GeometryNodeInstanceOnPoints')
    b.L.new(dl.outputs[0], inst.inputs['Points']); b.L.new(mat.outputs[0], inst.inputs['Instance'])
    b.L.new(al2.outputs[0], inst.inputs['Rotation'])
    rnd = b.node('FunctionNodeRandomValue', data_type='FLOAT')
    rs = b.node('GeometryNodeStoreNamedAttribute', data_type='FLOAT', domain='INSTANCE')
    b.L.new(inst.outputs[0], rs.inputs['Geometry']); rs.inputs['Name'].default_value = "tile_random"
    b.L.new(rnd.outputs['Value'], rs.inputs['Value'])
    b.L.new(rs.outputs[0], go.inputs[0])
    return ng


def build_coating(coat_mat):
    ng, gi, go = _group("KSA Heat Shield Coating", COMMON + [
        ("Coating Thickness", 'NodeSocketFloat', 0.004, "How far the coating sits off the steel, m"),
        ("Margin", 'NodeSocketFloat', 0.12, "Coating border beyond the outermost tiles, m"),
        ("Mortar Fill", 'NodeSocketFloat', 0.028, "Where it turns to mortar, how far it fills up the tile gaps, m"),
        ("Mortar From Radius", 'NodeSocketFloat', 4.4, "Full black above this hull radius, m"),
        ("Mortar To Radius", 'NodeSocketFloat', 4.1, "Full mortar below this hull radius, m"),
    ])
    b = B(ng)
    hull = _hull(b, gi)
    G = gi.outputs
    p = b.sep(b.node('GeometryNodeInputPosition').outputs[0])
    R = b.math('SQRT', b.math('ADD', b.math('MULTIPLY', p[1], p[1]), b.math('MULTIPLY', p[2], p[2])))
    th = b.math('ARCTAN2', p[2], p[1])
    d = b.math('SUBTRACT', b.math('FLOORED_MODULO', b.math('ADD', b.math('SUBTRACT', th, b.math('RADIANS', G["Belly Angle"])),
                                                         math.pi), 2 * math.pi), math.pi)
    lim = b.math('ADD', b.math('RADIANS', G["Coverage"]), b.math('DIVIDE', G["Margin"], b.math('MAXIMUM', R, 0.1)))
    off = b.bor(b.bor(b.cmp('GREATER_THAN', b.math('ABSOLUTE', d), lim), b.cmp('LESS_THAN', R, G["Min Radius"])),
                b.bor(b.cmp('LESS_THAN', p[0], b.math('SUBTRACT', G["Start X"], 0.2)), b.cmp('GREATER_THAN', p[0], G["End X"])))
    dl = b.node('GeometryNodeDeleteGeometry', domain='FACE')
    b.L.new(hull, dl.inputs['Geometry']); b.L.new(off, dl.inputs['Selection'])
    st = b.node('GeometryNodeStoreNamedAttribute', data_type='FLOAT', domain='POINT')
    b.L.new(dl.outputs[0], st.inputs['Geometry']); st.inputs['Name'].default_value = "hull_radius"
    b.L.new(R, st.inputs['Value'])
    mr = b.node('ShaderNodeMapRange', interpolation_type='SMOOTHSTEP')
    b.link(R, mr.inputs[0]); b.link(G["Mortar From Radius"], mr.inputs[1]); b.link(G["Mortar To Radius"], mr.inputs[2])
    st2 = b.node('GeometryNodeStoreNamedAttribute', data_type='FLOAT', domain='POINT')
    b.L.new(st.outputs[0], st2.inputs['Geometry']); st2.inputs['Name'].default_value = "mortar"
    b.L.new(mr.outputs[0], st2.inputs['Value'])
    sp = b.node('GeometryNodeSetPosition')
    b.L.new(st2.outputs[0], sp.inputs['Geometry'])
    lift = b.math('MULTIPLY_ADD', mr.outputs[0], G["Mortar Fill"], G["Coating Thickness"])  # mortar fills the gaps
    b.L.new(b.vmath('SCALE', b.node('GeometryNodeInputNormal').outputs[0], lift), sp.inputs['Offset'])
    sm = b.node('GeometryNodeSetMaterial'); sm.inputs['Material'].default_value = coat_mat
    b.L.new(sp.outputs[0], sm.inputs['Geometry'])
    sh = b.node('GeometryNodeSetShadeSmooth')
    b.L.new(sm.outputs[0], sh.inputs['Geometry'])
    b.L.new(sh.outputs[0], go.inputs[0])
    return ng


def _tile_material():
    m = bpy.data.materials.get("KSAStarship_HeatTile") or bpy.data.materials.new("KSAStarship_HeatTile")
    m.use_nodes = True
    nt = m.node_tree; nt.nodes.clear()
    at = nt.nodes.new('ShaderNodeAttribute'); at.attribute_type = 'INSTANCER'; at.attribute_name = "tile_random"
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
    for k, n in enumerate((at, ramp, rough, bs, out)):
        n.location = (-900 + 250 * k, 0)
    return m


def _coat_material():
    m = bpy.data.materials.get("KSAStarship_TileCoating") or bpy.data.materials.new("KSAStarship_TileCoating")
    m.use_nodes = True
    nt = m.node_tree; nt.nodes.clear()
    at = nt.nodes.new('ShaderNodeAttribute'); at.attribute_type = 'GEOMETRY'; at.attribute_name = "mortar"
    mr = nt.nodes.new('ShaderNodeMapRange')  # 0 = matte black under-seal (full radius), 1 = mortar (narrowing)
    nt.links.new(at.outputs['Fac'], mr.inputs[0])
    mix = nt.nodes.new('ShaderNodeMix'); mix.data_type = 'RGBA'
    mix.inputs[6].default_value = (0.012, 0.012, 0.012, 1)    # matte black under-seal
    mix.inputs[7].default_value = (0.16, 0.09, 0.045, 1)      # brown mortar
    nt.links.new(mr.outputs[0], mix.inputs[0])
    bs = nt.nodes.new('ShaderNodeBsdfPrincipled'); bs.inputs['Roughness'].default_value = 0.9
    nt.links.new(mix.outputs[2], bs.inputs['Base Color'])
    out = nt.nodes.new('ShaderNodeOutputMaterial'); nt.links.new(bs.outputs[0], out.inputs['Surface'])
    for k, n in enumerate((at, mr, mix, bs, out)):
        n.location = (-900 + 250 * k, 0)
    return m


def _object(name, group, coll):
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
        if it.item_type == 'SOCKET' and it.in_out == 'INPUT' and hasattr(it, "default_value"):
            getattr(mod.properties.inputs, it.identifier).value = it.default_value
    for key, nm in (("Body", HULL_OBJECTS[0]), ("Nose", HULL_OBJECTS[1])):
        ident = next(it.identifier for it in group.interface.items_tree
                     if it.item_type == 'SOCKET' and it.in_out == 'INPUT' and it.name == key)
        getattr(mod.properties.inputs, ident).value = bpy.data.objects[nm]  # Blender 5.x modifier inputs
    return o


def build():
    coll = bpy.data.collections.get(COLL)
    if coll is None:
        coll = bpy.data.collections.new(COLL)
        bpy.context.scene.collection.children.link(coll)
    tiles = _object("Heat shield tiles", build_tiles(_tile_material()), coll)
    coat = _object("Heat shield coating", build_coating(_coat_material()), coll)
    return tiles, coat
