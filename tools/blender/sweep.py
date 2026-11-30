"""KSA Sweep: the bendable twin of KSA Revolve, for pipes and ducts that follow a 3D curve.

KSA Revolve turns a profile about its object's local X axis, so everything it makes is straight. KSA Sweep
runs a circle along a Spine curve instead (Curve to Mesh), with the radius read off a profile drawn the same
way as a Revolve profile:

  * Spine: a curve object (3D Bezier). Read RELATIVE, so where the spine object sits relative to the swept
    object is where the pipe is: move, rotate or edit the spine's points in 3D and the pipe follows. The
    spine's Bezier resolution sets the rings along it (Resample: Evaluated).
  * Profile: a curve like a Revolve profile (local X along, local Y the radius), read in its own local frame
    (ORIGINAL), so the profile object can sit anywhere. Each point a fraction f of the way along a spine
    spline gets the profile's radius at the fraction f of the profile's X span (from its lowest X to its
    highest; nearest of 256 samples). A straight two-point profile at y = r is a plain r pipe; a taper or a
    flange is drawn in.
  * Steps: segments round the circle (as KSA Revolve).
  * Mode, UV Offset, UV Scale, Material: as KSA Revolve, through "KSA Part UV". KSA Part UV's modes 1 and 2
    unwrap round the object's X axis, which a bent pipe doesn't follow, so for modes 0-2 the sweep makes its
    own unwrap (U round the pipe, V = "ksa_v" along the spine) and hands it on as mode 0, with the region
    Mode 2 asks for (2 engine; modes 0 and 1 steel). Modes 3 and 4 (box projection) go straight through.

"ksa_v" runs 0 to 1 along the spine's length, with the same gap between splines as KSA Revolve leaves between
profile strips. Ends where the profile's radius is 0 close up (welded, as KSA Revolve welds its axis).

Into the game: a swept object is a plain mesh object with this modifier; give it ksa_join = "<engine object>"
(and parent it to the engine) and tools/blender/export_glb.py joins its evaluated mesh into the engine's.

Run in Blender (Text editor or the MCP), in a file that already has "KSA Part UV":
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/sweep.py").read(), ns)
    ns["build"]()                                  # (re)builds the "KSA Sweep" group
    ns["add_sweep"]("My pipe", spine, profile, parent=engine, join=engine.name, material=..., mode=2)
"""
import math

import bpy

NAME = "KSA Sweep"
UV_GROUP = "KSA Part UV"
STRIP_GAP = 0.15          # as KSA Revolve (tools/blender/legacy/build_procedural.py)
PROFILE_SAMPLES = 256


class _Graph:
    """A small node-graph builder (the same shape as build_procedural.py's Graph, which can't be imported
    without running that whole build)."""

    def __init__(self, ng):
        self.ng = ng
        self.gi = ng.nodes.new('NodeGroupInput')
        self.go = ng.nodes.new('NodeGroupOutput')

    def inp(self, name):
        return self.gi.outputs[name]

    def node(self, kind, inputs=None, **props):
        nd = self.ng.nodes.new(kind)
        for k, v in props.items():
            setattr(nd, k, v)
        for key, v in (inputs or {}).items():
            self.feed(nd.inputs[key], v)
        return nd

    def feed(self, sock, v):
        if isinstance(v, bpy.types.NodeSocket):
            self.ng.links.new(v, sock)
        elif v is not None:
            sock.default_value = v

    def math(self, op, a, b=None, c=None):
        nd = self.node('ShaderNodeMath', operation=op)
        for i, v in enumerate((a, b, c)):
            if v is not None:
                self.feed(nd.inputs[i], v)
        return nd.outputs[0]

    def vec(self, x, y, z):
        return self.node('ShaderNodeCombineXYZ', {0: x, 1: y, 2: z}).outputs[0]

    def xyz(self, v):
        nd = self.node('ShaderNodeSeparateXYZ', {0: v})
        return nd.outputs[0], nd.outputs[1], nd.outputs[2]

    def compare(self, op, a, b):
        return self.node('FunctionNodeCompare', {0: a, 1: b}, data_type='FLOAT', operation=op).outputs[0]

    def switch(self, cond, if_false, if_true, kind='FLOAT'):
        return self.node('GeometryNodeSwitch', {0: cond, 1: if_false, 2: if_true}, input_type=kind).outputs[0]

    def named(self, name, kind):
        return self.node('GeometryNodeInputNamedAttribute', {"Name": name}, data_type=kind).outputs[0]

    def store(self, geometry, name, value, kind, domain):
        return self.node('GeometryNodeStoreNamedAttribute', {0: geometry, "Name": name, "Value": value},
                         data_type=kind, domain=domain).outputs[0]

    def on_face(self, field, kind='FLOAT_VECTOR'):
        return self.node('GeometryNodeFieldOnDomain', {0: field}, data_type=kind, domain='FACE').outputs[0]


def _tidy(ng):
    """Lay the nodes out left to right by depth, so the group can be read in the editor."""
    depth = {n: 0 for n in ng.nodes}
    for _ in range(len(ng.nodes)):
        changed = False
        for link in ng.links:
            d = depth[link.from_node] + 1
            if d > depth[link.to_node]:
                depth[link.to_node] = d
                changed = True
        if not changed:
            break
    rows = {}
    for n in ng.nodes:
        r = rows.setdefault(depth[n], 0)
        n.location = (depth[n] * 220.0, -r * 180.0)
        rows[depth[n]] = r + 1


def build():
    """(Re)build the "KSA Sweep" node group in the open file; objects already using it keep using it."""
    uv = bpy.data.node_groups.get(UV_GROUP)
    if uv is None:
        raise RuntimeError(f'"{UV_GROUP}" is not in this file (KSA Sweep hands its UVs to it)')
    ng = bpy.data.node_groups.get(NAME)
    if ng is None:
        ng = bpy.data.node_groups.new(NAME, 'GeometryNodeTree')
    else:                                   # rebuilt in place, so modifiers keep their group and values
        ng.nodes.clear()
    ng.is_modifier = True
    want = [("Geometry", 'NodeSocketGeometry', None, None),
            ("Spine", 'NodeSocketObject', None, None),
            ("Profile", 'NodeSocketObject', None, None),
            ("Steps", 'NodeSocketInt', 24, (3, 512)),
            ("Mode", 'NodeSocketInt', 2, (0, 4)),
            ("UV Offset", 'NodeSocketVector', (0.0, 0.0, 0.0), None),
            ("UV Scale", 'NodeSocketVector', (1.0, 1.0, 0.0), None),
            ("Material", 'NodeSocketMaterial', None, None)]
    have = {(i.name, i.in_out): i for i in ng.interface.items_tree if i.item_type == 'SOCKET'}
    for name, kind, default, limits in want:
        s = have.get((name, 'INPUT'))
        if s is None or s.socket_type != kind:
            if s is not None:
                ng.interface.remove(s)
            s = ng.interface.new_socket(name, in_out='INPUT', socket_type=kind)
            if default is not None:
                s.default_value = default
        if limits:
            s.min_value, s.max_value = limits
    if ("Geometry", 'OUTPUT') not in have:
        ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for i, (name, *_rest) in enumerate(want):        # keep the inputs in this order
        s = next(it for it in ng.interface.items_tree if it.item_type == 'SOCKET' and it.in_out == 'INPUT' and it.name == name)
        ng.interface.move(s, i + 1)
    g = _Graph(ng)

    # ---- the profile as r(x): dense points, and the same points flattened onto X to look up by x ----
    prof = g.node('GeometryNodeObjectInfo', {0: g.inp("Profile")}, transform_space='ORIGINAL').outputs["Geometry"]
    prof = g.node('GeometryNodeResampleCurve', {0: prof, "Mode": "Count", "Count": PROFILE_SAMPLES}).outputs[0]
    pts = g.node('GeometryNodeCurveToPoints', {0: prof}, mode='EVALUATED').outputs["Points"]
    px, _, _ = g.xyz(g.node('GeometryNodeInputPosition').outputs[0])
    flat = g.node('GeometryNodeSetPosition', {0: pts, "Position": g.vec(px, 0.0, 0.0)}).outputs[0]
    # (Not Bounding Box: that counts the points' radius, 1 m off a curve.)
    stat = g.node('GeometryNodeAttributeStatistic', {0: pts, "Attribute": px}, data_type='FLOAT', domain='POINT')
    x_lo, x_hi = stat.outputs["Min"], stat.outputs["Max"]

    # ---- the spine: its rings, each one's fraction along its spline -> the profile's radius there ----
    spine = g.node('GeometryNodeObjectInfo', {0: g.inp("Spine")}, transform_space='RELATIVE').outputs["Geometry"]
    spine = g.node('GeometryNodeResampleCurve', {0: spine, "Mode": "Evaluated"}).outputs[0]
    f = g.node('GeometryNodeSplineParameter').outputs["Factor"]
    at_x = g.math('MULTIPLY_ADD', f, g.math('SUBTRACT', x_hi, x_lo), x_lo)
    nearest = g.node('GeometryNodeSampleNearest', {0: flat, "Sample Position": g.vec(at_x, 0.0, 0.0)},
                     domain='POINT').outputs["Index"]
    _, py, _ = g.xyz(g.node('GeometryNodeInputPosition').outputs[0])
    radius = g.node('GeometryNodeSampleIndex', {"Geometry": pts, "Value": py, "Index": nearest},
                    data_type='FLOAT', domain='POINT').outputs[0]
    spine = g.node('GeometryNodeSetCurveRadius', {"Curve": spine, "Radius": radius}).outputs[0]
    # ksa_v: as KSA Revolve, 0 to 1 over all the splines' length, a gap between them
    length = g.math('ADD', g.node('GeometryNodeSplineLength').outputs["Length"], STRIP_GAP)
    acc = g.node('GeometryNodeAccumulateField', {0: length}, data_type='FLOAT', domain='CURVE')
    along = g.math('ADD', acc.outputs["Trailing"], g.node('GeometryNodeSplineParameter').outputs["Length"])
    spine = g.store(spine, "ksa_v", g.math('DIVIDE', along, acc.outputs["Total"]), 'FLOAT', 'POINT')

    # ---- the circle, each point carrying where it is round it (Curve to Mesh passes it on) ----
    circle = g.node('GeometryNodeCurvePrimitiveCircle', {"Resolution": g.inp("Steps"), "Radius": 1.0},
                    mode='RADIUS').outputs["Curve"]
    circle = g.store(circle, "ksa_ring", g.node('GeometryNodeInputPosition').outputs[0], 'FLOAT_VECTOR', 'POINT')
    radius_in = g.node('GeometryNodeInputRadius').outputs[0]
    # (Spine as the curve, circle as the profile, Curve to Mesh winds the faces outward: no flip, unlike KSA
    # Revolve, where the roles are the other way round.)
    mesh = g.node('GeometryNodeCurveToMesh', {"Curve": spine, "Profile Curve": circle, "Scale": radius_in}).outputs[0]

    # ---- UVs round the pipe (each corner unwrapped to its face's own angle, so the seam doesn't stretch) ----
    rx, ry, _ = g.xyz(g.named("ksa_ring", 'FLOAT_VECTOR'))
    fx, fy, _ = g.xyz(g.on_face(g.named("ksa_ring", 'FLOAT_VECTOR')))
    two_pi = 2.0 * math.pi
    theta = g.math('ARCTAN2', ry, rx)
    theta_face = g.math('FLOORED_MODULO', g.math('ARCTAN2', fy, fx), two_pi)
    d = g.math('SUBTRACT', theta, theta_face)
    d = g.math('SUBTRACT', d, g.math('MULTIPLY', g.math('ROUND', g.math('DIVIDE', d, two_pi)), two_pi))
    u = g.math('DIVIDE', g.math('ADD', theta_face, d), two_pi)
    mesh = g.store(mesh, "UVMap", g.vec(u, g.named("ksa_v", 'FLOAT'), 0.0), 'FLOAT2', 'CORNER')
    mode = g.inp("Mode")
    mesh = g.store(mesh, "ksa_region", g.switch(g.compare('EQUAL', mode, 2.0), 0, 2, kind='INT'), 'INT', 'FACE')
    mesh = g.node('GeometryNodeRemoveAttribute', {0: mesh, "Name": "ksa_ring"}).outputs[0]
    mesh = g.node('GeometryNodeMergeByDistance', {0: mesh, "Mode": "Connected", "Distance": 1e-5}).outputs[0]
    mesh = g.node('GeometryNodeSetShadeSmooth', {0: mesh, "Shade Smooth": True}).outputs[0]
    part_mode = g.switch(g.compare('GREATER_THAN', mode, 2.5), 0, mode, kind='INT')
    out = g.node('GeometryNodeGroup', {}, node_tree=uv)
    for name, v in ((0, mesh), ("Mode", part_mode), ("UV Offset", g.inp("UV Offset")),
                    ("UV Scale", g.inp("UV Scale")), ("Material", g.inp("Material"))):
        g.feed(out.inputs[name], v)
    ng.links.new(out.outputs[0], g.go.inputs[0])
    _tidy(ng)
    return ng


def _socket(group, name):
    return next(i.identifier for i in group.interface.items_tree
                if i.item_type == 'SOCKET' and i.in_out == 'INPUT' and i.name == name)


def set_input(mod, name, value):
    getattr(mod.properties.inputs, _socket(mod.node_group, name)).value = value


def add_sweep(name, spine, profile, parent=None, join=None, steps=24, mode=2, material=None,
              uv_offset=(0.0, 0.0, 0.0), uv_scale=(1.0, 1.0, 0.0), collection=None):
    """A swept object (an empty mesh with the KSA Sweep modifier) at its parent's origin: the spine's own
    placement then says where the pipe goes. join: the ksa_join property (the object export_glb.py merges it into)."""
    group = bpy.data.node_groups.get(NAME) or build()
    obj = bpy.data.objects.get(name)
    if obj is None:
        obj = bpy.data.objects.new(name, bpy.data.meshes.new(name))
        (collection or (parent.users_collection[0] if parent else bpy.context.scene.collection)).objects.link(obj)
    if parent is not None:
        obj.parent = parent
        obj.matrix_parent_inverse.identity()
        obj.matrix_basis.identity()
    mod = next((m for m in obj.modifiers if m.type == 'NODES' and m.node_group == group), None) \
        or obj.modifiers.new(NAME, 'NODES')
    mod.node_group = group
    for key, value in (("Spine", spine), ("Profile", profile), ("Steps", steps), ("Mode", mode),
                       ("UV Offset", uv_offset), ("UV Scale", uv_scale), ("Material", material)):
        set_input(mod, key, value)
    if join:
        obj["ksa_join"] = join
    return obj


def bezier_curve(name, points, resolution=12, parent=None, collection=None, handle='AUTO'):
    """A 3D Bezier curve object through points (handles AUTO), in its parent's frame."""
    cu = bpy.data.curves.get(name) or bpy.data.curves.new(name, 'CURVE')
    cu.splines.clear()
    cu.dimensions = '3D'
    sp = cu.splines.new('BEZIER')
    sp.bezier_points.add(len(points) - 1)
    for bp, co in zip(sp.bezier_points, points):
        bp.co = co
        bp.handle_left_type = bp.handle_right_type = handle
    sp.resolution_u = resolution
    obj = bpy.data.objects.get(name)
    if obj is None:
        obj = bpy.data.objects.new(name, cu)
        (collection or (parent.users_collection[0] if parent else bpy.context.scene.collection)).objects.link(obj)
    obj.data = cu
    if parent is not None:
        obj.parent = parent
        obj.matrix_parent_inverse.identity()
        obj.matrix_basis.identity()
    return obj


def example_pipe(engine="Raptor SL engine", name="Example pipe", collection="Pipes"):
    """One pipe on the Raptor SL workbench: from the powerhead round and down to the chamber, 40 mm bore,
    with a 60 mm flange at the top end. Kept apart from the engine: in its own collection, not parented
    (the workbench engine sits at the origin, so the pipe's frame is the engine's). It carries
    ksa_join = <engine> for when it's joined in. Its spine and profile curves are children of the pipe
    object, so the whole pipe moves as one; edit the spine's points (Tab on "<name> spine") to route it."""
    eng = bpy.data.objects[engine]
    build()
    coll = bpy.data.collections.get(collection) or bpy.data.collections.new(collection)
    if coll.name not in bpy.context.scene.collection.children:
        bpy.context.scene.collection.children.link(coll)
    rev = next(m for m in eng.modifiers if m.type == 'NODES')     # the engine's KSA Revolve: wear its material
    material = getattr(rev.properties.inputs, _socket(rev.node_group, "Material")).value
    pipe = add_sweep(name, None, None, join=eng.name, material=material, collection=coll)
    spine = bezier_curve(f"{name} spine", [(0.05, 0.10, 0.33), (-0.35, 0.30, 0.34), (-0.80, 0.38, 0.10),
                                           (-1.20, 0.33, -0.12)], resolution=16, parent=pipe)
    # profile: X along (0 at the spine's start .. 1 at its end), Y the radius
    prof = bpy.data.curves.get(f"{name} profile") or bpy.data.curves.new(f"{name} profile", 'CURVE')
    prof.splines.clear()
    sp = prof.splines.new('POLY')
    pts = [(0.0, 0.03), (0.03, 0.03), (0.032, 0.02), (1.0, 0.02)]
    sp.points.add(len(pts) - 1)
    for p, (x, r) in zip(sp.points, pts):
        p.co = (x, r, 0.0, 1.0)
    pobj = bpy.data.objects.get(f"{name} profile") or bpy.data.objects.new(f"{name} profile", prof)
    if not pobj.users_collection:
        pipe.users_collection[0].objects.link(pobj)
    pobj.parent = pipe
    pobj.matrix_parent_inverse.identity()
    pobj.matrix_basis.identity()
    pobj.location = (0.0, 0.0, 0.9)      # out of the way: only its shape counts (read in its own frame)
    for o in (spine, pobj):
        o.hide_render = True
    set_input(pipe.modifiers[NAME], "Spine", spine)
    set_input(pipe.modifiers[NAME], "Profile", pobj)
    return pipe
