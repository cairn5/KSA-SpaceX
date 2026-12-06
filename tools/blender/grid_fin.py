# The "KSA Grid Fin" geometry-nodes group: a procedural grid fin, for the Super Heavy grid fin's visual.
#
#   * an outer frame (Width x Height, Depth deep, Frame Thickness thick), its corners cut off straight
#     by Corner Bevel (each leg, on the frame's centre line; 0 = square);
#   * a lattice of thin blades (Blade Thickness) at 45 degrees to the frame, square (diamond) cells of
#     side Cell Size, each blade clipped at the frame's centre line so its end sits inside the frame;
#   * on the -Z face (the leading face) every blade's edge rises to a point where the blades cross,
#     a hyperbola between the points (valleys Point Height deep), like the Super Heavy fins' sharpened
#     leading edges; the +Z face is flat. Segments is the samples per cell edge along that profile.
# The group builds in its own frame (face in XY, depth along Z), then moves it by Translation/Rotation
# and joins it to the modifier's input geometry (so a mesh can keep its own parts, e.g. the root arm).
#
# super_heavy.py calls apply(); run on its own in an open session (exec this file), it builds the group
# and puts it on "Grid fin lattice" if there is one, else on a demo object "KSA Grid Fin demo".
import math

import bpy
from mathutils import Matrix

GROUP = "KSA Grid Fin"
INPUTS = (  # name, socket type, default, min; defaults: the user's tuned fin (gridfin.blend, 2026-12-06), Segments 20 (was 175: 490k triangles)
    ("Width", 'NodeSocketFloat', 3.8, 0.1),
    ("Corner Bevel", 'NodeSocketFloat', 0.5, 0.0),
    ("Height", 'NodeSocketFloat', 2.809, 0.1),
    ("Depth", 'NodeSocketFloat', 0.549, 0.01),
    ("Frame Thickness", 'NodeSocketFloat', 0.047, 0.001),
    ("Blade Thickness", 'NodeSocketFloat', 0.014, 0.001),
    ("Cell Size", 'NodeSocketFloat', 0.48, 0.05),
    ("Point Height", 'NodeSocketFloat', 0.246, 0.0),
    ("Segments", 'NodeSocketInt', 20, 1),
    ("Hyperbola Shape", 'NodeSocketFloat', 1.16, 0.05),
    ("Tip Radius", 'NodeSocketFloat', 0.085, 0.0),
    ("Point Fillet", 'NodeSocketFloat', 0.04, 0.0),
    ("Edge Bevel", 'NodeSocketFloat', 0.016, 0.0),
    ("Translation", 'NodeSocketVector', None, None),
    ("Rotation", 'NodeSocketRotation', None, None),
    ("Material", 'NodeSocketMaterial', None, None),
)
DEFAULTS = {name: default for name, _, default, _ in INPUTS if default is not None}
SHARPNESS = 0.1      # the hyperbola's a (in cells): smaller is a straighter V into a sharper point
BEVEL_STEPS = 2      # points on each bevel's arc (blades and frame)
FILLET_STEPS = 4     # points on each crossing fillet's arc


def _mode(node, prop, value, menu):
    """Set an enum that is a node property in older Blenders and a menu input socket in newer ones."""
    if hasattr(node, prop):
        setattr(node, prop, value)
    elif "Mode" in node.inputs:
        node.inputs["Mode"].default_value = menu


def build():
    ng = bpy.data.node_groups.get(GROUP)
    if ng is None:
        ng = bpy.data.node_groups.new(GROUP, 'GeometryNodeTree')
    ng.nodes.clear()
    ng.interface.clear()
    ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    for name, kind, default, lo in INPUTS:
        s = ng.interface.new_socket(name, in_out='INPUT', socket_type=kind)
        if default is not None:
            s.default_value = default
        if lo is not None:
            s.min_value = lo
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    N, L = ng.nodes, ng.links
    gi, go = N.new('NodeGroupInput'), N.new('NodeGroupOutput')
    g = {name: gi.outputs[name] for name, *_ in INPUTS}

    def link(sock, v):
        if isinstance(v, bpy.types.NodeSocket):
            L.new(v, sock)
        elif v is not None:
            sock.default_value = v

    def m(op, a, b=None, c=None):
        n = N.new('ShaderNodeMath')
        n.operation = op
        for i, v in enumerate((a, b, c)):
            link(n.inputs[i], v)
        return n.outputs[0]

    def xyz(x=0.0, y=0.0, z=0.0):
        n = N.new('ShaderNodeCombineXYZ')
        for i, v in enumerate((x, y, z)):
            link(n.inputs[i], v)
        return n.outputs[0]

    def node(kind, **ins):
        n = N.new(kind)
        for k, v in ins.items():
            link(n.inputs[k.replace("_", " ")], v)
        return n

    W, H, D, tf, tb, d, P = (g[k] for k in ("Width", "Height", "Depth", "Frame Thickness", "Blade Thickness",
                                            "Cell Size", "Point Height"))
    halfD = m('MULTIPLY', D, 0.5)

    def fillet(curve, radius, steps, limit=True):
        n = node('GeometryNodeFilletCurve', Radius=radius, Count=steps)
        _mode(n, 'mode', 'POLY', 'Poly')
        if "Limit Radius" in n.inputs:
            n.inputs["Limit Radius"].default_value = limit
        L.new(curve, n.inputs["Curve"])
        return n.outputs[0]

    def sweep(path, width, caps):
        """A path in XY swept by a width x Depth section, its edges rounded by Edge Bevel."""
        q = node('GeometryNodeCurvePrimitiveQuadrilateral', Width=width, Height=D)
        q.mode = 'RECTANGLE'
        nrm = N.new('GeometryNodeSetCurveNormal')
        _mode(nrm, 'mode', 'Z_UP', 'Z Up')
        L.new(path, nrm.inputs["Curve"])
        c2m = node('GeometryNodeCurveToMesh', Fill_Caps=caps)
        L.new(nrm.outputs[0], c2m.inputs["Curve"])
        L.new(fillet(q.outputs[0], g["Edge Bevel"], BEVEL_STEPS), c2m.inputs["Profile Curve"])
        return c2m

    # ---- frame: a rectangle on the frame's centre line, corners rounded, swept by the frame section ----
    # The outline on the frame's centre line: eight corners, counter-clockwise from the bottom edge,
    # each corner of the rectangle cut by Corner Bevel (at least 0.1 mm, so no side has zero length).
    a = m('MULTIPLY', m('SUBTRACT', W, tf), 0.5)
    b = m('MULTIPLY', m('SUBTRACT', H, tf), 0.5)
    c = m('MINIMUM', m('MAXIMUM', g["Corner Bevel"], 1e-4), m('MULTIPLY', m('MINIMUM', a, b), 0.95))
    ac, bc = m('SUBTRACT', a, c), m('SUBTRACT', b, c)
    na, nb, nac, nbc = (m('MULTIPLY', v, -1.0) for v in (a, b, ac, bc))
    OUT = [(ac, nb), (a, nbc), (a, bc), (ac, b), (nac, b), (na, bc), (na, nbc), (nac, nb)]
    ixs = N.new('GeometryNodeIndexSwitch')
    ixs.data_type = 'VECTOR'
    while len(ixs.index_switch_items) < len(OUT):
        ixs.index_switch_items.new()
    L.new(N.new('GeometryNodeInputIndex').outputs[0], ixs.inputs["Index"])
    for i, (px_, py_) in enumerate(OUT):
        L.new(xyz(px_, py_), ixs.inputs[i + 1])
    opts = node('GeometryNodePoints', Count=len(OUT), Position=ixs.outputs[0])
    opath = node('GeometryNodePointsToCurves', Weight=N.new('GeometryNodeInputIndex').outputs[0])
    L.new(opts.outputs[0], opath.inputs["Points"])
    ocyc = node('GeometryNodeSetSplineCyclic', Cyclic=True)
    L.new(opath.outputs[0], ocyc.inputs["Geometry"])
    frame = sweep(fillet(ocyc.outputs[0], m('MULTIPLY', tf, 0.5), 2), tf, False)   # corners eased, not pinched
    edges_ = []                                                       # (corner, outward unit normal)
    for i in range(len(OUT)):
        (x0, y0), (x1, y1) = OUT[i], OUT[(i + 1) % len(OUT)]
        dx, dy = m('SUBTRACT', x1, x0), m('SUBTRACT', y1, y0)
        ln = m('SQRT', m('ADD', m('MULTIPLY', dx, dx), m('MULTIPLY', dy, dy)))
        edges_.append(((x0, y0), (m('DIVIDE', dy, ln), m('DIVIDE', m('MULTIPLY', dx, -1.0), ln))))

    def outside(px_, py_, margin=0.0):
        """How far a point is outside the outline (max over the sides; negative inside), less margin."""
        worst = None
        for (x0, y0), (nx, ny) in edges_:
            dd = m('ADD', m('MULTIPLY', nx, m('SUBTRACT', px_, x0)), m('MULTIPLY', ny, m('SUBTRACT', py_, y0)))
            worst = dd if worst is None else m('MAXIMUM', worst, dd)
        return m('ADD', worst, margin)

    # ---- lattice lines: a 45-degree grid (lines at whole multiples of the cell size) cut to the frame ----
    span = m('ADD', m('DIVIDE', m('ADD', W, H), math.sqrt(2.0)), m('MULTIPLY', d, 2.0))
    count = m('ADD', m('MULTIPLY', m('CEIL', m('DIVIDE', span, m('MULTIPLY', d, 2.0))), 2.0), 1.0)   # odd
    size = m('MULTIPLY', m('SUBTRACT', count, 1.0), d)
    grid = node('GeometryNodeMeshGrid', Size_X=size, Size_Y=size, Vertices_X=count, Vertices_Y=count)
    rot = node('GeometryNodeTransform')
    rot.inputs["Rotation"].default_value = (0.0, 0.0, math.pi / 4)
    L.new(grid.outputs[0], rot.inputs["Geometry"])
    edges = node('GeometryNodeDeleteGeometry')
    edges.domain, edges.mode = 'FACE', 'ONLY_FACE'
    L.new(rot.outputs[0], edges.inputs["Geometry"])
    curves = node('GeometryNodeMeshToCurve')                 # a two-point curve per cell edge
    L.new(edges.outputs[0], curves.inputs["Mesh"])

    # Each point slides along its own line to the outline: t in [lo, hi] keeps it inside every side.
    pos = N.new('GeometryNodeInputPosition').outputs[0]
    tan = N.new('GeometryNodeInputTangent').outputs[0]
    sp, st = N.new('ShaderNodeSeparateXYZ'), N.new('ShaderNodeSeparateXYZ')
    L.new(pos, sp.inputs[0])
    L.new(tan, st.inputs[0])
    lo = hi = None
    for (x0, y0), (nx, ny) in edges_:
        dist = m('ADD', m('MULTIPLY', nx, m('SUBTRACT', sp.outputs[0], x0)), m('MULTIPLY', ny, m('SUBTRACT', sp.outputs[1], y0)))
        den = m('ADD', m('MULTIPLY', nx, st.outputs[0]), m('MULTIPLY', ny, st.outputs[1]))
        den = m('ADD', den, m('MULTIPLY', 1e-6, m('SUBTRACT', m('MULTIPLY', m('GREATER_THAN', den, 0.0), 2.0), 1.0)))
        v = m('DIVIDE', m('MULTIPLY', dist, -1.0), den)
        pos_ = m('GREATER_THAN', den, 0.0)
        e_hi = m('ADD', m('MULTIPLY', v, pos_), m('MULTIPLY', 1e6, m('SUBTRACT', 1.0, pos_)))
        e_lo = m('ADD', m('MULTIPLY', v, m('SUBTRACT', 1.0, pos_)), m('MULTIPLY', -1e6, pos_))
        lo = e_lo if lo is None else m('MAXIMUM', lo, e_lo)
        hi = e_hi if hi is None else m('MINIMUM', hi, e_hi)
    miss = node('GeometryNodeDeleteGeometry', Selection=m('GREATER_THAN', lo, hi))
    miss.domain = 'POINT'
    L.new(curves.outputs[0], miss.inputs["Geometry"])
    tc = m('MINIMUM', m('MAXIMUM', 0.0, lo), hi)
    off = N.new('ShaderNodeVectorMath')
    off.operation = 'SCALE'
    L.new(tan, off.inputs[0])
    L.new(tc, off.inputs["Scale"])
    clip = node('GeometryNodeSetPosition', Offset=off.outputs[0])
    L.new(miss.outputs[0], clip.inputs["Geometry"])
    slen = N.new('GeometryNodeSplineLength')
    short = node('GeometryNodeDeleteGeometry', Selection=m('LESS_THAN', slen.outputs["Length"], 1e-4))
    short.domain = 'CURVE'
    L.new(clip.outputs[0], short.inputs["Geometry"])
    res = node('GeometryNodeResampleCurve', Count=m('ADD', g["Segments"], 1.0))
    _mode(res, 'mode', 'COUNT', 'Count')
    L.new(short.outputs[0], res.inputs["Curve"])

    # ---- the points: on the leading (-Z) face every blade's edge rises to a point at each crossing, a
    # hyperbola between them. disp() is how far the edge is set back from the point, from x, the distance
    # (in cells, 0 .. 0.5) to the nearest crossing. Tip Radius rounds the point (x -> sqrt(x^2 + c^2));
    # Hyperbola Shape is an exponent on the normalised hyperbola (1 plain; higher: sharper points and a
    # flatter valley; lower: blunter points and a sharper valley). ----
    cr = m('MINIMUM', m('DIVIDE', g["Tip Radius"], d), 0.5)
    h0 = math.sqrt(SHARPNESS ** 2 + 0.25) - SHARPNESS

    def hyp(x):                                              # 1 at a crossing, 0 mid-way
        f = m('SUBTRACT', 0.5, x)
        return m('DIVIDE', m('SUBTRACT', m('SQRT', m('ADD', m('MULTIPLY', f, f), SHARPNESS ** 2)), SHARPNESS), h0)

    def disp():
        sp2 = N.new('ShaderNodeSeparateXYZ')
        L.new(N.new('GeometryNodeInputPosition').outputs[0], sp2.inputs[0])
        px, py = sp2.outputs[0], sp2.outputs[1]
        k = m('MULTIPLY', d, math.sqrt(2.0))
        A = m('DIVIDE', m('ADD', px, py), k)                 # the two lattice coordinates, in cells
        B = m('DIVIDE', m('SUBTRACT', px, py), k)
        dA = m('ABSOLUTE', m('SUBTRACT', A, m('ROUND', A)))
        dB = m('ABSOLUTE', m('SUBTRACT', B, m('ROUND', B)))
        x = m('MAXIMUM', dA, dB)        # on a blade's centre line its own coordinate is whole: x runs along it
        xr = m('MINIMUM', m('SQRT', m('ADD', m('MULTIPLY', x, x), m('MULTIPLY', cr, cr))), 0.5)
        v = m('MINIMUM', m('DIVIDE', hyp(xr), m('MAXIMUM', hyp(cr), 1e-6)), 1.0)
        return m('MULTIPLY', P, m('SUBTRACT', 1.0, m('POWER', v, g["Hyperbola Shape"])))

    def lead_offset(geo):
        """Set the lower (-Z) half back by the stored disp: the whole leading edge, bevels and all."""
        sz = N.new('ShaderNodeSeparateXYZ')
        L.new(N.new('GeometryNodeInputPosition').outputs[0], sz.inputs[0])
        hn = N.new('GeometryNodeInputNamedAttribute')
        hn.data_type = 'FLOAT'
        hn.inputs["Name"].default_value = "ksa_grid_fin_h"
        sp_ = node('GeometryNodeSetPosition', Selection=m('LESS_THAN', sz.outputs[2], 0.0),
                   Offset=xyz(0.0, 0.0, hn.outputs["Attribute"]))
        L.new(geo, sp_.inputs["Geometry"])
        drop = node('GeometryNodeRemoveAttribute', Name="ksa_grid_fin_h")
        L.new(sp_.outputs[0], drop.inputs["Geometry"])
        return drop.outputs[0]

    # Blades: worked out on the centre line (curve points), where the phase along it is exact.
    store = node('GeometryNodeStoreNamedAttribute', Name="ksa_grid_fin_h", Value=disp())
    store.data_type, store.domain = 'FLOAT', 'POINT'
    L.new(res.outputs[0], store.inputs["Geometry"])
    blades = sweep(store.outputs[0], tb, True)
    pts_out = lead_offset(blades.outputs[0])

    # ---- crossing fillets: a plus of the blade's width, its four inside corners rounded (Point Fillet),
    # at every crossing clear of the frame, set back on the leading face by the lower of the two blades'
    # edges there. Its trailing face sits 0.5 mm under the blades' so the two don't fight. ----
    r = g["Point Fillet"]
    t = m('MULTIPLY', tb, 0.5)
    arm = m('ADD', t, m('MULTIPLY', r, 1.25))
    idx = N.new('GeometryNodeInputIndex').outputs[0]
    j = m('FLOORED_MODULO', idx, 3.0)
    q = m('FLOOR', m('DIVIDE', idx, 3.0))
    bx = m('ADD', m('MULTIPLY', arm, m('LESS_THAN', j, 1.5)), m('MULTIPLY', t, m('GREATER_THAN', j, 1.5)))
    by = m('MULTIPLY', t, m('SUBTRACT', m('MULTIPLY', m('GREATER_THAN', j, 0.5), 2.0), 1.0))
    ang = m('MULTIPLY', q, math.pi / 2)
    cs, sn = m('COSINE', ang), m('SINE', ang)
    ptsn = node('GeometryNodePoints', Count=12,
                Position=xyz(m('SUBTRACT', m('MULTIPLY', bx, cs), m('MULTIPLY', by, sn)),
                             m('ADD', m('MULTIPLY', bx, sn), m('MULTIPLY', by, cs))))
    p2c = node('GeometryNodePointsToCurves', Weight=idx)
    L.new(ptsn.outputs[0], p2c.inputs["Points"])
    cyc = node('GeometryNodeSetSplineCyclic', Cyclic=True)
    L.new(p2c.outputs[0], cyc.inputs["Geometry"])
    j2 = m('FLOORED_MODULO', N.new('GeometryNodeInputIndex').outputs[0], 3.0)
    plus = fillet(cyc.outputs[0], m('MULTIPLY', r, m('GREATER_THAN', j2, 1.5)), FILLET_STEPS)
    fill = N.new('GeometryNodeFillCurve')
    _mode(fill, 'mode', 'NGONS', 'N-gons')
    L.new(plus, fill.inputs["Curve"])
    lift = node('GeometryNodeTransform', Translation=xyz(0.0, 0.0, m('SUBTRACT', halfD, 0.0005)))
    L.new(fill.outputs[0], lift.inputs["Geometry"])
    ext = node('GeometryNodeExtrudeMesh', Offset=xyz(0.0, 0.0, -1.0), Offset_Scale=m('SUBTRACT', D, 0.001))
    ext.mode = 'FACES'
    L.new(lift.outputs[0], ext.inputs["Mesh"])
    flip = N.new('GeometryNodeFlipFaces')                  # extruded down from an up-facing fill: inside out
    L.new(ext.outputs[0], flip.inputs["Mesh"])
    sp3 = N.new('ShaderNodeSeparateXYZ')
    L.new(N.new('GeometryNodeInputPosition').outputs[0], sp3.inputs[0])
    inside = m('LESS_THAN', outside(sp3.outputs[0], sp3.outputs[1], arm), 0.0)
    inst = node('GeometryNodeInstanceOnPoints', Selection=m('MULTIPLY', inside, m('GREATER_THAN', r, 1e-4)))
    inst.inputs["Rotation"].default_value = (0.0, 0.0, math.pi / 4)
    L.new(rot.outputs[0], inst.inputs["Points"])
    L.new(flip.outputs[0], inst.inputs["Instance"])
    real = N.new('GeometryNodeRealizeInstances')
    L.new(inst.outputs[0], real.inputs[0])
    store2 = node('GeometryNodeStoreNamedAttribute', Name="ksa_grid_fin_h", Value=disp())
    store2.data_type, store2.domain = 'FLOAT', 'POINT'
    L.new(real.outputs[0], store2.inputs["Geometry"])
    tri = N.new('GeometryNodeTriangulate')
    L.new(lead_offset(store2.outputs[0]), tri.inputs["Mesh"])

    # ---- finish: join, flat steel, a UV map, placed, joined to the input ----
    fin = N.new('GeometryNodeJoinGeometry')
    L.new(pts_out, fin.inputs[0])
    L.new(tri.outputs[0], fin.inputs[0])
    L.new(frame.outputs[0], fin.inputs[0])
    smooth = node('GeometryNodeSetShadeSmooth', Shade_Smooth=True)   # smooth, but sharp past 35 degrees
    L.new(fin.outputs[0], smooth.inputs["Geometry"])
    ea = N.new('GeometryNodeInputMeshEdgeAngle')
    flat = node('GeometryNodeSetShadeSmooth', Shade_Smooth=False,
                Selection=m('GREATER_THAN', ea.outputs["Unsigned Angle"], math.radians(35)))
    flat.domain = 'EDGE'
    L.new(smooth.outputs[0], flat.inputs["Geometry"])
    mat = node('GeometryNodeSetMaterial', Material=g["Material"])
    L.new(flat.outputs[0], mat.inputs["Geometry"])
    uv = node('GeometryNodeStoreNamedAttribute', Name="UVMap")
    uv.data_type, uv.domain = 'FLOAT2', 'CORNER'
    L.new(N.new('GeometryNodeInputPosition').outputs[0], uv.inputs["Value"])
    L.new(mat.outputs[0], uv.inputs["Geometry"])
    place = node('GeometryNodeTransform', Translation=g["Translation"], Rotation=g["Rotation"])
    L.new(uv.outputs[0], place.inputs["Geometry"])
    out = N.new('GeometryNodeJoinGeometry')
    L.new(gi.outputs["Geometry"], out.inputs[0])
    L.new(place.outputs[0], out.inputs[0])
    L.new(out.outputs[0], go.inputs["Geometry"])
    for i, n in enumerate(N):
        n.location = ((i % 12) * 220.0, -(i // 12) * 260.0)
    return ng


def apply(o, material=None, **values):
    """Put the group on object o as a "KSA Grid Fin" modifier; values by input name (e.g. Translation)."""
    ng = build() if bpy.data.node_groups.get(GROUP) is None else bpy.data.node_groups[GROUP]
    old = o.modifiers.get(GROUP)
    if old is not None:              # a rebuilt group has new sockets: start from its defaults
        o.modifiers.remove(old)
    mod = o.modifiers.new(GROUP, 'NODES')
    mod.node_group = ng
    ids = {it.name: it.identifier for it in ng.interface.items_tree if getattr(it, 'in_out', '') == 'INPUT'}
    if material is not None:
        values["Material"] = material
    for name, v in values.items():
        props = getattr(mod, "properties", None)          # Blender 5: mod.properties.inputs.<id>.value
        if props is not None:
            getattr(props.inputs, ids[name]).value = v
        else:
            mod[ids[name]] = v
    return mod


# Super Heavy fin: the lattice's frame -> the part frame (span out along -X from the root, width along Z,
# depth along Y up the stack): face X -> Z, face Y -> X, depth Z -> Y, so the points (-Z) face -Y: aft,
# down towards the engines, into the flow when the booster falls engines-first.
FIN_ROTATION = tuple(Matrix(((0, 1, 0), (0, 0, 1), (1, 0, 0))).to_euler())


if __name__ == "__main__":
    build()
    fin = bpy.data.objects.get("Grid fin lattice")
    if fin is None:
        fin = bpy.data.objects.get("KSA Grid Fin demo")
        if fin is None:
            c = bpy.data.collections.get("KSA Grid Fin") or bpy.data.collections.new("KSA Grid Fin")
            if c.name not in bpy.context.scene.collection.children:
                bpy.context.scene.collection.children.link(c)
            fin = bpy.data.objects.new("KSA Grid Fin demo", bpy.data.meshes.new("KSA Grid Fin demo"))
            c.objects.link(fin)
            fin.location = (-14.0, 0.0, 2.0)
            fin.rotation_euler = (math.pi, 0.0, 0.0)          # points up, to see them from above
        apply(fin)
    else:
        apply(fin, Translation=(-1.85, 0.0, 0.0), Rotation=FIN_ROTATION)
    print("[grid_fin] on " + fin.name)
