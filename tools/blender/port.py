"""A port on the hull, placed by hand: move the "Port" object (or duplicates of it, Alt+D) anywhere on
the body and it wraps itself onto the hull there. Sized from photos (as the steel's old procedural port):
a cover plate, a dark gasket ring round it, a ring of bolts on the cover, and a hexagon of bolt pairs
outside the gasket.

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/port.py").read(), ns)
    ns["setup"]()          # (re)builds "KSA Port"; makes "Port" if there's none (where the old one was)

  * Only the object's location counts (its centre is put on the hull straight out from the axis); its
    rotation and scale are ignored. The sizes are the modifier's inputs.
  * Built flat round the centre (arc metres round, metres along) and wrapped onto the Body shell's real
    surface: every vertex put on the skin by a ray from outside, lifted along the skin's normal, 2 mm sunk.
  * The cover wears the hull's own UVs (plain steel there); the gasket and bolts are black (ksa_port),
    their UVs on the "port" colour swatch greebles.py's swatches bake into the Body set.
  * ksa_join = "Body shell" (in the body's mesh in the game); ksa_no_bake (it shares the hull's texels).
"""
import math

import bpy

GROUP = "KSA Port"
NAME = "Port"
ROOT = "Body"
HULL = "Body shell"
MATERIAL = "KSAStarship_Body"
DEFAULT_AT = (13.72, 14.7)       # ship x, degrees round from +Y: where the steel's procedural port was
FLOATS = [  # name, default
    ("Cover Radius", 0.36), ("Gasket Radius", 0.47), ("Gasket Width", 0.11), ("Bolt Circle Radius", 0.31),
    ("Bolts", 20.0), ("Hexagon Apothem", 0.77), ("Pair Spacing", 0.056), ("Pair Pitch", 0.09),
    ("Bolt Radius", 0.013), ("Cover Thickness", 0.0008), ("Bolt Height", 0.0015), ("Gasket Height", 0.0015),
    ("Height Scale", 2.0), ("Embed", 0.002), ("Hull Radius", 4.495),
]


def build_group():
    gr = {}
    exec(open(bpy.path.abspath("//../tools/blender/greebles.py"), encoding="utf-8").read(), gr)
    swatch = gr["SWATCHES"]["port"]
    ng = bpy.data.node_groups.get(GROUP) or bpy.data.node_groups.new(GROUP, 'GeometryNodeTree')
    ng.nodes.clear(); ng.interface.clear()
    ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    ng.interface.new_socket("Hull", in_out='INPUT', socket_type='NodeSocketObject')
    ng.interface.new_socket("Material", in_out='INPUT', socket_type='NodeSocketMaterial')
    for nm, v in FLOATS:
        sk = ng.interface.new_socket(nm, in_out='INPUT', socket_type='NodeSocketFloat'); sk.default_value = v
    N, L = ng.nodes, ng.links
    gi = N.new('NodeGroupInput'); go = N.new('NodeGroupOutput')
    G = gi.outputs

    def link(a, sock):
        if isinstance(a, (int, float, tuple)):
            sock.default_value = a
        else:
            L.new(a, sock)

    def M(op, a, b=None, c=None):
        n = N.new('ShaderNodeMath'); n.operation = op
        for k, x in enumerate((a, b, c)):
            if x is not None:
                link(x, n.inputs[k])
        return n.outputs[0]

    def add(a, b): return M('ADD', a, b)
    def sub(a, b): return M('SUBTRACT', a, b)
    def mul(a, b): return M('MULTIPLY', a, b)
    def div(a, b): return M('DIVIDE', a, b)
    def floor(a): return M('FLOOR', a)
    def lt(a, b): return M('LESS_THAN', a, b)
    def gt(a, b): return M('GREATER_THAN', a, b)

    def V(op, a, b=None, scale=None):
        n = N.new('ShaderNodeVectorMath'); n.operation = op
        link(a, n.inputs[0])
        if b is not None:
            link(b, n.inputs[1])
        if scale is not None:
            link(scale, n.inputs[3])
        return n.outputs['Vector'] if op not in ('DOT_PRODUCT', 'LENGTH') else n.outputs['Value']

    def xyz(a, b, c):
        n = N.new('ShaderNodeCombineXYZ')
        for i, v in enumerate((a, b, c)):
            link(v, n.inputs[i])
        return n.outputs[0]

    def sep(v):
        n = N.new('ShaderNodeSeparateXYZ'); L.new(v, n.inputs[0])
        return n.outputs

    def named(name, dtype='FLOAT_VECTOR'):
        n = N.new('GeometryNodeInputNamedAttribute'); n.data_type = dtype; n.inputs['Name'].default_value = name
        return n.outputs[0]

    def store(geo, name, val, dtype='FLOAT', domain='POINT'):
        n = N.new('GeometryNodeStoreNamedAttribute'); n.data_type = dtype; n.domain = domain
        n.inputs['Name'].default_value = name; L.new(geo, n.inputs['Geometry']); link(val, n.inputs['Value'])
        return n.outputs[0]

    idx = N.new('GeometryNodeInputIndex').outputs[0]
    hs = G["Height Scale"]; emb = G["Embed"]

    def raised(top):
        return mul(sub(top, emb), 0.5), add(top, emb)

    def stud(sides):
        n = N.new('GeometryNodeMeshCylinder'); n.fill_type = 'NGON'
        n.inputs['Vertices'].default_value = sides; n.inputs['Radius'].default_value = 1.0
        n.inputs['Depth'].default_value = 1.0
        return n.outputs['Mesh']

    parts = []

    def put(count, pos, shape, scale, rot=None, black=True):
        p = N.new('GeometryNodePoints'); link(count, p.inputs['Count']); L.new(pos, p.inputs['Position'])
        geo = store(p.outputs[0], "ksa_port", 1.0 if black else 0.0)
        n = N.new('GeometryNodeInstanceOnPoints'); L.new(geo, n.inputs['Points']); L.new(shape, n.inputs['Instance'])
        link(scale, n.inputs['Scale'])
        if rot is not None:
            link(rot, n.inputs['Rotation'])
        parts.append(n.outputs[0])

    # (du round, dv along, h up) about the port's centre
    tC = mul(G["Cover Thickness"], hs); zc, hc = raised(tC)
    cov = N.new('GeometryNodeMeshCylinder'); cov.fill_type = 'TRIANGLE_FAN'
    cov.inputs['Vertices'].default_value = 48; cov.inputs['Radius'].default_value = 1.0; cov.inputs['Depth'].default_value = 1.0
    cov.inputs['Fill Segments'].default_value = 3
    put(1, xyz(0.0, 0.0, zc), cov.outputs['Mesh'], xyz(G["Cover Radius"], G["Cover Radius"], hc), black=False)
    tB = mul(G["Bolt Height"], hs)
    # bolts round the cover, on it
    zb, hb = raised(add(tC, tB))
    ph = mul(idx, div(2 * math.pi, G["Bolts"]))
    put(G["Bolts"], xyz(mul(G["Bolt Circle Radius"], M('COSINE', ph)), mul(G["Bolt Circle Radius"], M('SINE', ph)), zb),
        stud(6), xyz(G["Bolt Radius"], G["Bolt Radius"], hb))
    # hexagon of bolt pairs: 6 edges, pairs half a pitch either side of each edge's middle
    zp, hp = raised(tB)
    e = floor(div(idx, 40.0)); rest = M('FLOORED_MODULO', idx, 40.0)
    m = sub(floor(div(rest, 2.0)), 10.0)
    row = mul(sub(M('FLOORED_MODULO', rest, 2.0), 0.5), G["Pair Spacing"])
    phe = M('MULTIPLY_ADD', e, math.pi / 3, math.pi / 6)
    t = mul(add(m, 0.5), G["Pair Pitch"])
    keep = lt(M('ABSOLUTE', t), sub(mul(G["Hexagon Apothem"], math.tan(math.pi / 6)), 0.03))
    rr = add(G["Hexagon Apothem"], row)
    pts = N.new('GeometryNodePoints'); pts.inputs['Count'].default_value = 240
    L.new(xyz(sub(mul(rr, M('COSINE', phe)), mul(t, M('SINE', phe))), add(mul(rr, M('SINE', phe)), mul(t, M('COSINE', phe))), zp),
          pts.inputs['Position'])
    dp = N.new('GeometryNodeDeleteGeometry'); dp.domain = 'POINT'
    L.new(pts.outputs[0], dp.inputs['Geometry']); L.new(M('SUBTRACT', 1.0, keep), dp.inputs['Selection'])
    hexg = store(dp.outputs[0], "ksa_port", 1.0)
    ihex = N.new('GeometryNodeInstanceOnPoints'); L.new(hexg, ihex.inputs['Points']); L.new(stud(6), ihex.inputs['Instance'])
    link(xyz(G["Bolt Radius"], G["Bolt Radius"], hp), ihex.inputs['Scale'])
    parts.append(ihex.outputs[0])
    # the gasket: a ring just outside the cover
    tG = mul(G["Gasket Height"], hs); zg, hg = raised(tG)
    rmid = sub(G["Gasket Radius"], mul(G["Gasket Width"], 0.5))
    circ = N.new('GeometryNodeCurvePrimitiveCircle'); circ.inputs['Resolution'].default_value = 64
    L.new(rmid, circ.inputs['Radius'])
    tr = N.new('GeometryNodeTransform'); L.new(circ.outputs['Curve'], tr.inputs['Geometry']); L.new(xyz(0.0, 0.0, zg), tr.inputs['Translation'])
    prof = N.new('GeometryNodeCurvePrimitiveQuadrilateral'); prof.mode = 'RECTANGLE'
    L.new(G["Gasket Width"], prof.inputs['Width']); L.new(hg, prof.inputs['Height'])
    c2m = N.new('GeometryNodeCurveToMesh'); L.new(tr.outputs[0], c2m.inputs['Curve']); L.new(prof.outputs[0], c2m.inputs['Profile Curve'])
    parts.append(store(c2m.outputs[0], "ksa_port", 1.0))

    join = N.new('GeometryNodeJoinGeometry')
    for p in reversed(parts):
        L.new(p, join.inputs[0])
    real = N.new('GeometryNodeRealizeInstances'); L.new(join.outputs[0], real.inputs[0])
    geo = real.outputs[0]

    # ---- wrap onto the hull, in the hull's own frame, then back into this object's ----
    hull_rel = N.new('GeometryNodeObjectInfo'); hull_rel.transform_space = 'RELATIVE'; L.new(G["Hull"], hull_rel.inputs['Object'])
    hull_own = N.new('GeometryNodeObjectInfo'); hull_own.transform_space = 'ORIGINAL'; L.new(G["Hull"], hull_own.inputs['Object'])
    to_self = hull_rel.outputs['Transform']                                     # hull frame -> this object
    inv = N.new('FunctionNodeInvertMatrix'); L.new(to_self, inv.inputs['Matrix'])
    ctr = N.new('FunctionNodeTransformPoint'); ctr.inputs['Vector'].default_value = (0.0, 0.0, 0.0)
    L.new(inv.outputs['Matrix'], ctr.inputs['Transform'])
    c = sep(ctr.outputs[0])
    th_c = M('ARCTAN2', c[2], c[1])                                             # round from +Y
    pos = sep(N.new('GeometryNodeInputPosition').outputs[0])
    th = add(th_c, div(pos[0], G["Hull Radius"]))
    out_d = xyz(0.0, M('COSINE', th), M('SINE', th))
    ray = N.new('GeometryNodeRaycast'); L.new(hull_own.outputs['Geometry'], ray.inputs['Target Geometry'])
    L.new(V('ADD', xyz(add(c[0], pos[1]), 0.0, 0.0), V('SCALE', out_d, scale=30.0)), ray.inputs['Source Position'])
    L.new(V('SCALE', out_d, scale=-1.0), ray.inputs['Ray Direction']); ray.inputs['Ray Length'].default_value = 60.0
    geo = store(geo, "ksa_base", ray.outputs['Hit Position'], 'FLOAT_VECTOR')
    geo = store(geo, "ksa_out", out_d, 'FLOAT_VECTOR')
    sp = N.new('GeometryNodeSetPosition'); L.new(geo, sp.inputs['Geometry'])
    L.new(V('ADD', ray.outputs['Hit Position'], V('SCALE', V('NORMALIZE', ray.outputs['Hit Normal']), scale=pos[2])), sp.inputs['Position'])
    geo = sp.outputs[0]
    # faces looking into the hull are never seen
    inward = lt(V('DOT_PRODUCT', N.new('GeometryNodeInputNormal').outputs[0], named("ksa_out")), -0.7)
    dfi = N.new('GeometryNodeDeleteGeometry'); dfi.domain = 'FACE'; dfi.mode = 'ONLY_FACE'
    L.new(geo, dfi.inputs['Geometry']); L.new(inward, dfi.inputs['Selection'])
    geo = dfi.outputs[0]
    # UVs: black parts on the port swatch, the cover on the hull's own beneath
    snu = N.new('GeometryNodeSampleNearestSurface'); snu.data_type = 'FLOAT_VECTOR'
    L.new(hull_own.outputs['Geometry'], snu.inputs['Mesh']); L.new(named("UVMap"), snu.inputs['Value'])
    L.new(named("ksa_base"), snu.inputs['Sample Position'])
    swu = N.new('GeometryNodeSwitch'); swu.input_type = 'VECTOR'
    L.new(gt(named("ksa_port", 'FLOAT'), 0.5), swu.inputs['Switch']); L.new(snu.outputs['Value'], swu.inputs['False'])
    swu.inputs['True'].default_value = tuple(swatch) + (0.0,)
    geo = store(geo, "UVMap", swu.outputs[0], 'FLOAT2', 'CORNER')
    # outward faces smooth (bent over the hull's facets), sides crisp
    up = gt(V('DOT_PRODUCT', N.new('GeometryNodeInputNormal').outputs[0], named("ksa_out")), 0.3)
    for nm in ("ksa_base",):
        rm = N.new('GeometryNodeRemoveAttribute'); L.new(geo, rm.inputs['Geometry']); rm.inputs['Name'].default_value = nm
        geo = rm.outputs[0]
    ss = N.new('GeometryNodeSetShadeSmooth'); L.new(geo, ss.inputs['Geometry']); link(up, ss.inputs['Shade Smooth'])
    rm2 = N.new('GeometryNodeRemoveAttribute'); L.new(ss.outputs[0], rm2.inputs['Geometry']); rm2.inputs['Name'].default_value = "ksa_out"
    # back into this object's frame
    back = N.new('GeometryNodeTransform'); back.inputs['Mode'].default_value = 'Matrix'; L.new(rm2.outputs[0], back.inputs['Geometry'])
    L.new(to_self, back.inputs['Transform'])
    sm = N.new('GeometryNodeSetMaterial'); L.new(back.outputs[0], sm.inputs['Geometry']); L.new(G["Material"], sm.inputs['Material'])
    L.new(sm.outputs[0], go.inputs[0])
    for n_, node in enumerate(N):
        node.location = ((n_ % 12) * 200, -(n_ // 12) * 220)
    return ng


def setup():
    ng = build_group()
    root = bpy.data.objects[ROOT]
    o = bpy.data.objects.get(NAME)
    if o is None:
        o = bpy.data.objects.new(NAME, bpy.data.meshes.new(NAME))
        root.users_collection[0].objects.link(o)
        o.parent = root; o.matrix_parent_inverse.identity()
        x, deg = DEFAULT_AT
        t = math.radians(deg)
        o.location = (x, 4.495 * math.cos(t), 4.495 * math.sin(t))
    ports = [ob for ob in bpy.data.objects if ob.modifiers and any(m.type == 'NODES' and m.node_group is ng for m in ob.modifiers)] or [o]
    for ob in set(ports) | {o}:
        ob["ksa_join"] = HULL
        ob["ksa_no_bake"] = True
        ob["ksa_game_height"] = 2.0     # twice as tall in the game (export_glb / bake_textures GameHeights)
        ob.data.materials.clear(); ob.data.materials.append(bpy.data.materials[MATERIAL])
        mod = next((m for m in ob.modifiers if m.type == 'NODES' and m.node_group is ng), None) or ob.modifiers.new(GROUP, 'NODES')
        mod.node_group = ng
        for it in ng.interface.items_tree:
            if getattr(it, 'in_out', '') != 'INPUT' or it.socket_type == 'NodeSocketGeometry':
                continue
            tgt = getattr(mod.properties.inputs, it.identifier)
            tgt.value = {"Hull": bpy.data.objects[HULL], "Material": bpy.data.materials[MATERIAL]}.get(it.name, it.default_value)
    return o
