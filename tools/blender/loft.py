"""Lofts: a surface through a series of editable profile curves, its cross-section changing along it.
Used for the flap hinge shrouds on the windward side; a starting set of profiles is made per flap pair
for you to reshape.

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/loft.py").read(), ns)
    ns["setup_shrouds"]()        # the loft node group, starter profiles, the loft objects (re-run: profiles kept)

Editing: the profiles are closed Bezier curves in the collections under "Loft profiles (edit me)". Move,
rotate or reshape them (edit mode), add one (duplicate a neighbour) or delete one: the loft follows. The
loft goes through them in NAME order, so keep the numbering in order along the loft. Every profile is
resampled to the same number of points starting at its first control point, so keep the profiles'
point order and direction alike (duplicating a profile keeps them so).

"KSA Loft" (geometry nodes): Profiles (collection), Around (points round each section), Between
(sections between neighbouring profiles; a Catmull-Rom blend through them, so the surface flows
smoothly through every profile), Caps, Flip (if the normals face in), Material, and UVs into a strip of
a texture set (U Start/U Width round, V along: Loft Length metres over V Length).

The shroud lofts sit under the hull roots (aft: Body, forward: Nose) with ksa_join, so the export joins
them into the hull's mesh (export_glb.py) and the steel bake bakes them into its set (bake_textures.py);
a Mirror modifier makes the starboard ones, their UVs in the next strip.
"""
import math

import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

GROUP = "KSA Loft"
EDIT_COLL = "Loft profiles (edit me)"
SHROUDS = {  # flap: settings of its shroud loft
    "Flap aft": dict(name="Flap shroud aft", root="Body", join="Body shell", material="KSAStarship_Body",
                     radius=0.6, end=0.35, u0=0.845, width=0.016, pitch=0.018, v_length=33.0),
    "Flap forward": dict(name="Flap shroud forward", root="Nose", join="Nose shell", material="KSAStarship_Nose",
                         radius=0.45, end=0.35, u0=0.963, width=0.016, pitch=0.018, v_length=17.8),
}
PROFILES = 5
HULL = ("Body shell", "Nose shell")


# --------------------------------------------------------------------------------------------------
# The node group

def build_group():
    ng = bpy.data.node_groups.get(GROUP) or bpy.data.node_groups.new(GROUP, 'GeometryNodeTree')
    ng.nodes.clear(); ng.interface.clear()
    I = ng.interface
    I.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    I.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for name, typ, default in (("Profiles", 'NodeSocketCollection', None), ("Around", 'NodeSocketInt', 32),
                               ("Between", 'NodeSocketInt', 8), ("Caps", 'NodeSocketBool', True),
                               ("Flip", 'NodeSocketBool', False), ("Material", 'NodeSocketMaterial', None),
                               ("U Start", 'NodeSocketFloat', 0.0), ("U Width", 'NodeSocketFloat', 1.0),
                               ("Loft Length", 'NodeSocketFloat', 1.0), ("V Length", 'NodeSocketFloat', 1.0)):
        s = I.new_socket(name, in_out='INPUT', socket_type=typ)
        if default is not None:
            s.default_value = default
    N, L = ng.nodes, ng.links
    gi, go = N.new('NodeGroupInput'), N.new('NodeGroupOutput')

    def link(a, sock):
        if isinstance(a, (int, float, bool)):
            sock.default_value = a
        else:
            L.new(a, sock)

    def math_(op, a, b=None, c=None):
        n = N.new('ShaderNodeMath'); n.operation = op
        for k, x in enumerate((a, b, c)):
            if x is not None:
                link(x, n.inputs[k])
        return n.outputs[0]

    def vmath(op, a, b=None, scale=None):
        n = N.new('ShaderNodeVectorMath'); n.operation = op
        L.new(a, n.inputs[0])
        if b is not None:
            L.new(b, n.inputs[1])
        if scale is not None:
            link(scale, n.inputs[3])
        return n.outputs[0]

    G = gi.outputs
    ci = N.new('GeometryNodeCollectionInfo'); ci.transform_space = 'RELATIVE'
    L.new(G["Profiles"], ci.inputs['Collection']); ci.inputs['Separate Children'].default_value = True
    ci.inputs['Reset Children'].default_value = False
    real = N.new('GeometryNodeRealizeInstances'); L.new(ci.outputs[0], real.inputs[0])
    rs = N.new('GeometryNodeResampleCurve')
    if hasattr(rs, "mode"):
        rs.mode = 'COUNT'
    elif "Mode" in rs.inputs:
        rs.inputs["Mode"].default_value = 'Count'
    L.new(real.outputs[0], rs.inputs['Curve']); L.new(G["Around"], rs.inputs['Count'])
    prof = rs.outputs[0]
    ds = N.new('GeometryNodeAttributeDomainSize'); ds.component = 'CURVE'; L.new(prof, ds.inputs[0])
    K = ds.outputs['Spline Count']
    segs = math_('MAXIMUM', math_('MULTIPLY', math_('SUBTRACT', K, 1.0), G["Between"]), 1.0)

    def cylinder(fill):
        c = N.new('GeometryNodeMeshCylinder'); c.fill_type = fill
        L.new(G["Around"], c.inputs['Vertices']); L.new(segs, c.inputs['Side Segments'])
        if 'Fill Segments' in c.inputs:
            c.inputs['Fill Segments'].default_value = 1
        return c.outputs['Mesh']

    sw = N.new('GeometryNodeSwitch'); sw.input_type = 'GEOMETRY'
    L.new(G["Caps"], sw.inputs['Switch']); L.new(cylinder('NONE'), sw.inputs['False']); L.new(cylinder('NGON'), sw.inputs['True'])
    mesh = sw.outputs[0]

    idx = N.new('GeometryNodeInputIndex').outputs[0]
    ring = math_('FLOOR', math_('DIVIDE', idx, G["Around"]))
    i = math_('FLOORED_MODULO', idx, G["Around"])
    t = math_('DIVIDE', ring, G["Between"])
    k1 = math_('MINIMUM', math_('FLOOR', t), math_('MAXIMUM', math_('SUBTRACT', K, 2.0), 0.0))
    f = math_('MINIMUM', math_('SUBTRACT', t, k1), 1.0)
    last = math_('SUBTRACT', K, 1.0)
    ks = (math_('MAXIMUM', math_('SUBTRACT', k1, 1.0), 0.0), k1,
          math_('MINIMUM', math_('ADD', k1, 1.0), last), math_('MINIMUM', math_('ADD', k1, 2.0), last))
    pos_in = N.new('GeometryNodeInputPosition').outputs[0]
    P = []
    for k in ks:
        si = N.new('GeometryNodeSampleIndex'); si.data_type = 'FLOAT_VECTOR'; si.domain = 'POINT'
        L.new(prof, si.inputs['Geometry']); L.new(pos_in, si.inputs['Value'])
        L.new(math_('MULTIPLY_ADD', k, G["Around"], i), si.inputs['Index'])
        P.append(si.outputs[0])
    # Catmull-Rom through the profiles: 0.5 * (2 P1 + (P2 - P0) f + (2 P0 - 5 P1 + 4 P2 - P3) f^2 + (3 P1 - P0 - 3 P2 + P3) f^3)
    f2, f3 = math_('MULTIPLY', f, f), math_('MULTIPLY', math_('MULTIPLY', f, f), f)
    P0, P1, P2, P3 = P
    a = vmath('SCALE', P1, scale=2.0)
    b = vmath('SCALE', vmath('SUBTRACT', P2, P0), scale=f)
    c = vmath('SCALE', vmath('ADD', vmath('SUBTRACT', vmath('SCALE', P0, scale=2.0), vmath('SCALE', P1, scale=5.0)),
                             vmath('SUBTRACT', vmath('SCALE', P2, scale=4.0), P3)), scale=f2)
    d = vmath('SCALE', vmath('ADD', vmath('SUBTRACT', vmath('SCALE', P1, scale=3.0), P0),
                             vmath('SUBTRACT', P3, vmath('SCALE', P2, scale=3.0))), scale=f3)
    pos = vmath('SCALE', vmath('ADD', vmath('ADD', a, b), vmath('ADD', c, d)), scale=0.5)
    sp = N.new('GeometryNodeSetPosition'); L.new(mesh, sp.inputs['Geometry']); L.new(pos, sp.inputs['Position'])
    fl = N.new('GeometryNodeFlipFaces'); L.new(sp.outputs[0], fl.inputs['Mesh']); L.new(G["Flip"], fl.inputs['Selection'])
    sm = N.new('GeometryNodeSetMaterial'); L.new(fl.outputs[0], sm.inputs['Geometry']); L.new(G["Material"], sm.inputs['Material'])
    ss = N.new('GeometryNodeSetShadeSmooth'); L.new(sm.outputs[0], ss.inputs[0])
    # UVs: U round the section (its seam's faces brought round to their own side), V along
    u = math_('DIVIDE', i, G["Around"])
    onf = N.new('GeometryNodeFieldOnDomain'); onf.data_type = 'FLOAT'; onf.domain = 'FACE'; L.new(u, onf.inputs[0])
    u = math_('ADD', u, math_('GREATER_THAN', math_('SUBTRACT', onf.outputs[0], u), 0.5))
    v = math_('DIVIDE', math_('MULTIPLY', math_('DIVIDE', ring, segs), G["Loft Length"]), G["V Length"])
    uv = N.new('ShaderNodeCombineXYZ'); L.new(math_('MULTIPLY_ADD', u, G["U Width"], G["U Start"]), uv.inputs[0]); L.new(v, uv.inputs[1])
    st = N.new('GeometryNodeStoreNamedAttribute'); st.data_type = 'FLOAT2'; st.domain = 'CORNER'
    st.inputs['Name'].default_value = "UVMap"; L.new(ss.outputs[0], st.inputs['Geometry']); L.new(uv.outputs[0], st.inputs['Value'])
    L.new(st.outputs[0], go.inputs[0])
    for n_, node in enumerate(N):
        node.location = ((n_ % 10) * 200, -(n_ // 10) * 220)
    return ng


# --------------------------------------------------------------------------------------------------
# The starter shroud profiles

def _hull_bvh():
    dg = bpy.context.evaluated_depsgraph_get()
    verts, polys = [], []
    for n in HULL:
        o = bpy.data.objects[n]
        me = o.evaluated_get(dg).to_mesh()
        base = len(verts)
        verts += [o.matrix_world @ v.co for v in me.vertices]
        polys += [tuple(base + j for j in p.vertices) for p in me.polygons]
        o.evaluated_get(dg).to_mesh_clear()
    return BVHTree.FromPolygons(verts, polys)


def _inside_hull(bvh, p):
    r = math.hypot(p.y, p.z)
    if r < 1e-6:
        return True
    d = Vector((0.0, p.y / r, p.z / r))
    hit = bvh.ray_cast(Vector((p.x, 0, 0)) + d * 30.0, -d, 30.0)[0]
    return hit is None or r < math.hypot(hit.y, hit.z)


# profile plane -> the flap's frame: profile X = flap Y (out along the span), Y = flap Z (leeward),
# Z = flap X (along the hinge)
TO_FLAP = Matrix(((0, 0, 1, 0), (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def _profile_points(flap, x, R, bvh, z_bottom):
    """A rounded section on the flap's windward side (its local -Z) between the plate's underside and the
    hull, in the profile's plane: from the plate, out round the bulge, onto the hull, and back inside."""
    M = flap.matrix_world
    phi_hull = -math.radians(150)
    for k in range(5, 181):                          # round from the plate's underside to the hull
        a = -math.radians(k)
        if _inside_hull(bvh, M @ Vector((x, R * math.cos(a), R * math.sin(a)))):
            phi_hull = a
            break
    mid = phi_hull * 0.5
    pts = [(0.85 * R, z_bottom + 0.02),                                         # in the plate's underside
           (R * math.cos(mid * 0.55), R * math.sin(mid * 0.55)),               # the bulge, plate side
           (R * math.cos(mid * 1.35), R * math.sin(mid * 1.35)),               # the bulge, hull side
           (0.95 * R * math.cos(phi_hull - 0.12), 0.95 * R * math.sin(phi_hull - 0.12)),   # into the hull
           (0.15 * R * math.cos(mid + math.pi), 0.15 * R * math.sin(mid + math.pi))]       # inside, by the hinge
    return pts


def _make_profiles(flap, cfg, coll, bvh):
    co = np.array([v.co[:] for v in flap.data.vertices])
    root = co[np.abs(co[:, 1]) < 0.35]
    x0, x1 = float(root[:, 0].min()), float(root[:, 0].max())
    z_bottom = float(co[:, 2].min())
    hull_root = bpy.data.objects[cfg["root"]]
    made = []
    for k in range(PROFILES):
        s = k / (PROFILES - 1)
        x = x0 + (x1 - x0) * s
        taper = math.sin(math.pi * s) ** 0.5                       # full in the middle, small at the ends
        R = cfg["radius"] * (cfg["end"] + (1 - cfg["end"]) * taper)
        name = f"{cfg['name']} profile {k + 1:02d}"
        cu = bpy.data.curves.get(name) or bpy.data.curves.new(name, 'CURVE')
        cu.splines.clear(); cu.dimensions = '3D'
        sp = cu.splines.new('BEZIER')
        pts = _profile_points(flap, x, R, bvh, z_bottom)
        sp.bezier_points.add(len(pts) - 1)
        for bp, (px, py) in zip(sp.bezier_points, pts):
            bp.co = (px, py, 0.0)
            bp.handle_left_type = bp.handle_right_type = 'AUTO'
        sp.use_cyclic_u = True
        o = bpy.data.objects.get(name)
        if o is None:
            o = bpy.data.objects.new(name, cu)
            coll.objects.link(o)
        o.parent = hull_root
        o.matrix_parent_inverse.identity()
        o.matrix_world = flap.matrix_world @ Matrix.Translation((x, 0, 0)) @ TO_FLAP
        o.hide_render = True
        made.append(o)
    return made, x1 - x0


def setup_shrouds(keep_profiles=True):
    ng = build_group()
    bvh = _hull_bvh()
    body = bpy.data.objects["Body"]
    top = bpy.data.collections.get(EDIT_COLL) or bpy.data.collections.new(EDIT_COLL)
    if top.name not in bpy.context.scene.collection.children:
        bpy.context.scene.collection.children.link(top)
    out = []
    for flap_name, cfg in SHROUDS.items():
        flap = bpy.data.objects[flap_name]
        cname = f"{cfg['name']} profiles"
        coll = bpy.data.collections.get(cname) or bpy.data.collections.new(cname)
        if coll.name not in top.children:
            top.children.link(coll)
        if keep_profiles and len(coll.objects):
            co = np.array([v.co[:] for v in flap.data.vertices])
            root = co[np.abs(co[:, 1]) < 0.35]
            length = float(root[:, 0].max() - root[:, 0].min())
        else:
            _, length = _make_profiles(flap, cfg, coll, bvh)
        root_obj = bpy.data.objects[cfg["root"]]
        o = bpy.data.objects.get(cfg["name"])
        if o is None:
            o = bpy.data.objects.new(cfg["name"], bpy.data.meshes.new(cfg["name"]))
            root_obj.users_collection[0].objects.link(o)
        o.parent = root_obj
        o.matrix_parent_inverse.identity(); o.matrix_basis.identity()
        o["ksa_join"] = cfg["join"]
        mod = next((m for m in o.modifiers if m.type == 'NODES' and m.node_group is ng), None) or o.modifiers.new("KSA Loft", 'NODES')
        mod.node_group = ng
        vals = {"Profiles": coll, "Material": bpy.data.materials[cfg["material"]], "U Start": cfg["u0"],
                "U Width": cfg["width"], "Loft Length": length, "V Length": cfg["v_length"]}
        for it in ng.interface.items_tree:
            if getattr(it, 'in_out', '') == 'INPUT' and it.socket_type != 'NodeSocketGeometry':
                target = getattr(mod.properties.inputs, it.identifier)
                target.value = vals.get(it.name, getattr(it, "default_value", None)) if (it.name in vals or hasattr(it, "default_value")) else target.value
        mir = next((m for m in o.modifiers if m.type == 'MIRROR'), None) or o.modifiers.new("Mirror (starboard)", 'MIRROR')
        mir.use_axis = (False, False, True); mir.mirror_object = body; mir.use_mirror_merge = False
        mir.offset_u = cfg["pitch"]
        o.modifiers.move(o.modifiers.find(mir.name), len(o.modifiers) - 1)
        out.append(o.name)
    return out
