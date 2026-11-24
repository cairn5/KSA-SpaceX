# Remodels model/KSAStarship.blend non-destructively, in place: run it on a .blend that
# setup_blend.py made from model/source (the game's glb files).
#
#   blender -b model/KSAStarship.blend --python tools/blender/build_procedural.py
#
# What it builds:
#   * Revolved subparts (nose, body, stretch tank, Raptors, RCS port) are 2D profile curves (Bezier
#     where the shape is curved) in "Profiles (not exported)", each turned about X by a Screw
#     modifier. The atlas object only shows that ("KSA Revolve" geometry nodes), so edit the curve.
#   * Flaps are "KSA Flap" geometry nodes: span, root and tip chord, thickness and hinge fairing are
#     modifier inputs. Their collider boxes follow by drivers, and so do the aft hard points (the aft
#     flaps' trailing edges stay at the base).
#   * RCS housings are a box with a bevelled top (Bevel modifier on bevel weights).
#   * "KSA Atlas UV" gives every subpart its texture: steel, tiles (the belly half of the hull) or
#     engine, from the texture atlas's three columns.
#   * The nose's convex-hull collider is the nose profile's hull ("KSA Hull From Profile").
#   * Prefab subpart objects show their atlas subpart live ("KSA Show Subpart").
# Shapes follow model/make_model.py except where the photo of the real ship says otherwise: a
# blunter nose and longer flaps.
import math
import re

import bpy
from mathutils import Matrix, Quaternion, Vector

STEM = "KSAStarship"
ATLAS = STEM + "_MeshAtlas"
P = STEM + "_Prefab_"
PREVIEW = "Ship preview (not exported)"
PROFILES = "Profiles (not exported)"


def sub(name):
    return f"{STEM}_Subpart_{name}"


def base(name):
    return re.sub(r"\.\d{3}$", "", name)


# ---- Dimensions (metres; part frame = glTF: X up the stack, belly +Z) ----------------------------
R_HULL = 4.5
NOSE_LEN = 17.0
# Blunt nose, one cubic from the tip to full radius 12 m down, then straight to the base. In (x, r):
NOSE_TIP = (17.0, 0.0)
NOSE_TIP_HANDLE = (17.0, 2.6)        # radial: a round tip
NOSE_SHOULDER_HANDLE = (11.5, 4.5)
NOSE_SHOULDER = (5.0, 4.5)
TANK_SHORT = 10.0
BODY_LEN = 33.0
BODY_BASE = -BODY_LEN / 2
SKIRT_INNER = 4.35
SEA_EXIT_R, SEA_LEN = 0.65, 3.1
VAC_EXIT_R, VAC_LEN = 1.15, 4.6
MOUNT_X = BODY_BASE + 0.05 + VAC_LEN
RCS_POD_ANGLES = (270, 150, 30)
RCS_NOSE_H = 9.0
RCS_HOUSING = (1.0, 1.0, 0.4, 0.05)  # across, along, height above the skin, sunk below it
RCS_PORT_R = 0.175
FLAP_REST_FOLD = 60.0
FLAPS = {
    # name: (span, root chord, tip chord, root thickness, tip thickness), from the photo
    "FlapAft": (4.8, 13.0, 10.0, 0.45, 0.20),
    "FlapForward": (3.8, 7.8, 4.4, 0.35, 0.15),
}
FLAP_SIDES = {"Port": -1.0, "Starboard": 1.0}
FLAP_ROOT_GAP = 0.15
FLAP_HINGE_R = 0.3
FLAP_HARDPOINT_SCALE = 0.5
AFT_FLAP_TE_ABOVE_BASE = 0.05
FWD_FLAP_H = 7.0                      # forward flap hinge point above the nose's base

# glTF <-> Blender: Blender (x, y, z) = glTF (x, -z, y), a quarter turn about X.
C = Matrix.Rotation(math.pi / 2, 4, 'X')


def to_blender(position, quat_xyzw, scale=(1, 1, 1)):
    x, y, z, w = quat_xyzw
    m = Matrix.LocRotScale(Vector(position), Quaternion((w, x, y, z)), Vector(scale))
    return C @ m @ C.inverted()


scene = bpy.data.scenes[0]
view_layer = scene.view_layers[0]
atlas = bpy.data.collections[ATLAS]
material = bpy.data.materials[STEM + "_Preview"]


def atlas_object(name):
    return next(o for o in atlas.objects if o.name == name)


# ---- Node helpers --------------------------------------------------------------------------------
class Graph:
    def __init__(self, name, inputs, outputs=(("Geometry", "NodeSocketGeometry"),)):
        old = bpy.data.node_groups.get(name)
        if old:
            bpy.data.node_groups.remove(old)
        self.ng = bpy.data.node_groups.new(name, 'GeometryNodeTree')
        self.ng.is_modifier = True
        self.sockets = {}
        for spec in inputs:
            n, t = spec[0], spec[1]
            s = self.ng.interface.new_socket(n, in_out='INPUT', socket_type=t)
            if len(spec) > 2:
                s.default_value = spec[2]
            if len(spec) > 3:
                s.min_value, s.max_value = spec[3]
            self.sockets[n] = s
        for n, t in outputs:
            self.ng.interface.new_socket(n, in_out='OUTPUT', socket_type=t)
        self.gi = self.ng.nodes.new('NodeGroupInput')
        self.go = self.ng.nodes.new('NodeGroupOutput')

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

    def vmath(self, op, a, b=None, scale=None):
        nd = self.node('ShaderNodeVectorMath', operation=op)
        self.feed(nd.inputs[0], a)
        if b is not None:
            self.feed(nd.inputs[1], b)
        if scale is not None:
            self.feed(nd.inputs[3], scale)
        return nd.outputs[1] if op in ('DOT_PRODUCT', 'LENGTH', 'DISTANCE') else nd.outputs[0]

    def compare(self, op, a, b):
        return self.node('FunctionNodeCompare', {0: a, 1: b}, data_type='FLOAT', operation=op).outputs[0]

    def boolean(self, op, a, b):
        return self.node('FunctionNodeBooleanMath', {0: a, 1: b}, operation=op).outputs[0]

    def switch(self, cond, if_false, if_true, kind='FLOAT'):
        return self.node('GeometryNodeSwitch', {0: cond, 1: if_false, 2: if_true}, input_type=kind).outputs[0]

    def index_switch(self, index, values):
        nd = self.node('GeometryNodeIndexSwitch', data_type='FLOAT')
        while len(nd.index_switch_items) < len(values):
            nd.index_switch_items.new()
        self.feed(nd.inputs[0], index)
        for i, v in enumerate(values):
            self.feed(nd.inputs[i + 1], v)
        return nd.outputs[0]

    def on_face(self, field, kind='FLOAT_VECTOR'):
        return self.node('GeometryNodeFieldOnDomain', {0: field}, data_type=kind, domain='FACE').outputs[0]

    def group(self, tree, inputs):
        nd = self.node('GeometryNodeGroup')
        nd.node_tree = tree
        for key, v in inputs.items():
            self.feed(nd.inputs[key], v)
        return nd.outputs[0]

    def out(self, geometry):
        self.ng.links.new(geometry, self.go.inputs[0])
        return self.ng


# ---- KSA Atlas UV: the texture atlas's columns, and the one material ------------------------------
# Mode: 0 by the face attribute "ksa_region" (0 steel, 1 tile, 2 engine), 1 hull (tiles on the belly half of the
# outside, steel elsewhere), 2 steel, 3 tile, 4 engine. Hull and engine run U round the X axis;
# the others project it. V runs up the ship, one atlas height per 50 m, so tiles come out square.
def build_atlas_uv():
    g = Graph("KSA Atlas UV", [("Geometry", "NodeSocketGeometry"), ("Mode", "NodeSocketInt", 1, (0, 4)),
                               ("Material", "NodeSocketMaterial")])
    pos = g.node('GeometryNodeInputPosition').outputs[0]
    nrm = g.node('GeometryNodeInputNormal').outputs[0]
    x, y, z = g.xyz(pos)
    fx, fy, fz = g.xyz(g.on_face(pos))
    nx, ny, nz = g.xyz(g.on_face(nrm))
    r_face = g.math('MAXIMUM', g.math('SQRT', g.math('ADD', g.math('MULTIPLY', fy, fy), g.math('MULTIPLY', fz, fz))), 1e-6)
    radial = g.math('DIVIDE', g.math('ADD', g.math('MULTIPLY', ny, fy), g.math('MULTIPLY', nz, fz)), r_face)
    outside = g.boolean('OR', g.compare('GREATER_THAN', radial, 0.3), g.compare('GREATER_THAN', nx, 0.9))
    belly = g.compare('LESS_THAN', fy, 0.0)          # glTF +Z is Blender -Y
    hull_region = g.switch(g.boolean('AND', outside, belly), 0.0, 1.0)
    # (A face attribute, not the material index: Join Geometry resets that on meshes without materials.)
    marked = g.node('GeometryNodeInputNamedAttribute', {"Name": "ksa_region"}, data_type='INT').outputs[0]
    region = g.index_switch(g.inp("Mode"), [marked, hull_region, 0.0, 1.0, 2.0])

    # Angle round X in glTF terms (atan2(gz, gy) = atan2(-y, z)), unwrapped to the face's own.
    theta = g.math('ARCTAN2', g.math('MULTIPLY', y, -1.0), z)
    theta_face = g.math('ARCTAN2', g.math('MULTIPLY', fy, -1.0), fz)
    d = g.math('SUBTRACT', theta, theta_face)
    d = g.math('SUBTRACT', d, g.math('MULTIPLY', g.math('ROUND', g.math('DIVIDE', d, 2 * math.pi)), 2 * math.pi))
    t = g.math('ADD', theta_face, d)
    u_hull = g.switch(belly, g.math('DIVIDE', g.math('ADD', t, math.pi), math.pi), g.math('DIVIDE', t, math.pi))
    u_round = g.math('DIVIDE', g.math('ADD', t, math.pi), 2 * math.pi)
    u_flat = g.math('MULTIPLY_ADD', g.math('ADD', y, z), 0.08, 0.5)
    u_flat = g.node('ShaderNodeClamp', {0: u_flat, 1: 0.0, 2: 1.0}).outputs[0]
    u_in = g.index_switch(g.inp("Mode"), [u_flat, u_hull, u_flat, u_flat, u_round])
    u = g.math('ADD', g.math('MULTIPLY_ADD', region, 0.335, 0.02), g.math('MULTIPLY', u_in, 0.28))
    r = g.math('SQRT', g.math('ADD', g.math('MULTIPLY', y, y), g.math('MULTIPLY', z, z)))
    v = g.math('MULTIPLY_ADD', g.math('ADD', x, r), 1 / 50, 0.5)
    # Faces of more than four corners stop Blender working out tangents, and the glTF exporter then
    # leaves them out (the game's normal map needs them): triangulate just those.
    corners = g.node('GeometryNodeInputMeshFaceNeighbors').outputs["Vertex Count"]
    tris = g.node('GeometryNodeTriangulate', {0: g.inp("Geometry"), 1: g.compare('GREATER_THAN', corners, 4.5)})
    store = g.node('GeometryNodeStoreNamedAttribute', {0: tris.outputs[0], "Name": "UVMap", "Value": g.vec(u, v, 0.0)},
                   data_type='FLOAT2', domain='CORNER')
    setmat = g.node('GeometryNodeSetMaterial', {0: store.outputs[0], "Material": g.inp("Material")})
    g.sockets["Material"].default_value = material
    return g.out(setmat.outputs[0])


# ---- KSA Revolve: a profile curve (with its Screw) as a textured subpart ---------------------------
def build_revolve(uv):
    g = Graph("KSA Revolve", [("Geometry", "NodeSocketGeometry"), ("Profile", "NodeSocketObject"),
                              ("Mode", "NodeSocketInt", 1, (0, 4)), ("Material", "NodeSocketMaterial")])
    info = g.node('GeometryNodeObjectInfo', {0: g.inp("Profile")}, transform_space='ORIGINAL')
    # Points on the axis come out of the Screw once a step: weld them (only where connected, so the
    # rings where two profile strips meet stay apart and their edge stays hard).
    weld = g.node('GeometryNodeMergeByDistance', {0: info.outputs["Geometry"], "Mode": "Connected", "Distance": 1e-5})
    g.sockets["Material"].default_value = material
    return g.out(g.group(uv, {0: weld.outputs[0], "Mode": g.inp("Mode"), "Material": g.inp("Material")}))


# ---- KSA Show Subpart: a prefab's placement object shows its atlas subpart ------------------------
def build_show():
    g = Graph("KSA Show Subpart", [("Geometry", "NodeSocketGeometry"), ("Subpart", "NodeSocketObject")])
    info = g.node('GeometryNodeObjectInfo', {0: g.inp("Subpart")}, transform_space='ORIGINAL')
    return g.out(info.outputs["Geometry"])


# ---- KSA Hull From Profile: a convex hull collider from a profile's revolved shape -----------------
def build_hull():
    g = Graph("KSA Hull From Profile", [("Geometry", "NodeSocketGeometry"), ("Profile", "NodeSocketObject"),
                                        ("Point Spacing", "NodeSocketFloat", 0.8, (0.05, 5.0))])
    info = g.node('GeometryNodeObjectInfo', {0: g.inp("Profile")}, transform_space='ORIGINAL')
    points = g.node('GeometryNodeMeshToPoints', {0: info.outputs["Geometry"]})
    thin = g.node('GeometryNodeMergeByDistance', {0: points.outputs[0], "Distance": g.inp("Point Spacing")})
    hull = g.node('GeometryNodeConvexHull', {0: thin.outputs[0]})
    smooth = g.node('GeometryNodeSetShadeSmooth', {0: hull.outputs[0], "Shade Smooth": True})
    return g.out(smooth.outputs[0])


def region(g, geometry, value):
    """Mark every face of geometry with a texture region for KSA Atlas UV's mode 0."""
    return g.node('GeometryNodeStoreNamedAttribute', {0: geometry, "Name": "ksa_region", "Value": value},
                  data_type='INT', domain='FACE').outputs[0]


# ---- KSA Flap: the flap at rest, from its planform numbers ----------------------------------------
# Built in the part frame: hinge on part Z through the origin, the plate FoldDeg out from tucked,
# leaning to +Y; trailing edge square to the hull, leading edge swept; windward face tiled. The
# chordwise centroid of the planform sits on the origin, as KSAero's box does.
def build_flap(uv):
    g = Graph("KSA Flap", [
        ("Geometry", "NodeSocketGeometry"),
        ("Span", "NodeSocketFloat", 4.8, (0.5, 20.0)),
        ("Root Chord", "NodeSocketFloat", 13.0, (0.5, 30.0)),
        ("Tip Chord", "NodeSocketFloat", 10.0, (0.1, 30.0)),
        ("Root Thickness", "NodeSocketFloat", 0.45, (0.01, 2.0)),
        ("Tip Thickness", "NodeSocketFloat", 0.2, (0.01, 2.0)),
        ("Side", "NodeSocketFloat", 1.0, (-1.0, 1.0)),
        ("Root Gap", "NodeSocketFloat", FLAP_ROOT_GAP, (0.0, 2.0)),
        ("Hinge Radius", "NodeSocketFloat", FLAP_HINGE_R, (0.0, 2.0)),
        ("Fold Deg", "NodeSocketFloat", FLAP_REST_FOLD, (0.0, 90.0)),
        ("Material", "NodeSocketMaterial"),
    ])
    span, root, tip = g.inp("Span"), g.inp("Root Chord"), g.inp("Tip Chord")
    t_root, t_tip, side, gap = g.inp("Root Thickness"), g.inp("Tip Thickness"), g.inp("Side"), g.inp("Root Gap")
    fold = g.math('RADIANS', g.inp("Fold Deg"))
    sin_f, cos_f = g.math('SINE', fold), g.math('COSINE', fold)
    u = g.vec(g.math('MULTIPLY', sin_f, -1.0), cos_f, 0.0)          # root to tip
    n = g.vec(cos_f, sin_f, 0.0)                                      # through the plate, leeward
    zaxis = (0.0, 0.0, 1.0)
    # c_te: the trailing edge behind the hinge point, so the planform's centroid is at 0.
    rr, rt, tt = g.math('MULTIPLY', root, root), g.math('MULTIPLY', root, tip), g.math('MULTIPLY', tip, tip)
    c_te = g.math('DIVIDE', g.math('ADD', g.math('ADD', rr, rt), tt), g.math('MULTIPLY', g.math('ADD', root, tip), -3.0))

    grid = g.node('GeometryNodeMeshGrid', {0: 1.0, 1: 1.0, 2: 2, 3: 2})
    gx, gy, _ = g.xyz(g.node('GeometryNodeInputPosition').outputs[0])
    a = g.math('ADD', gx, 0.5)                                        # 0 at the root, 1 at the tip
    b = g.math('ADD', gy, 0.5)                                        # 0 at the trailing edge, 1 at the leading
    s = g.math('MULTIPLY_ADD', a, g.math('SUBTRACT', span, gap), gap)
    chord = g.math('ADD', root, g.math('MULTIPLY', g.math('SUBTRACT', tip, root), g.math('DIVIDE', s, span)))
    along = g.math('MULTIPLY', side, g.math('ADD', c_te, g.math('MULTIPLY', b, chord)))
    thick = g.math('MULTIPLY_ADD', a, g.math('SUBTRACT', t_tip, t_root), t_root)
    p = g.vmath('ADD', g.vmath('SCALE', u, scale=s), g.vmath('SCALE', zaxis, scale=along))
    p = g.vmath('ADD', p, g.vmath('SCALE', n, scale=g.math('MULTIPLY', thick, -0.5)))
    placed = g.node('GeometryNodeSetPosition', {0: grid.outputs[0], "Position": p})
    facing_in = g.compare('LESS_THAN', g.vmath('DOT_PRODUCT', g.node('GeometryNodeInputNormal').outputs[0], n), 0.0)
    plate = g.node('GeometryNodeFlipFaces', {0: placed.outputs[0], 1: facing_in}).outputs[0]   # now faces +n
    # Thickness from where a point is along the span.
    s_here = g.vmath('DOT_PRODUCT', g.node('GeometryNodeInputPosition').outputs[0], u)
    a_here = g.math('DIVIDE', g.math('SUBTRACT', s_here, gap), g.math('SUBTRACT', span, gap))
    thick_here = g.math('MULTIPLY_ADD', a_here, g.math('SUBTRACT', t_tip, t_root), t_root)
    extruded = g.node('GeometryNodeExtrudeMesh', {0: plate, "Offset": g.vmath('SCALE', n, scale=thick_here), "Offset Scale": 1.0}, mode='FACES')
    leeward = region(g, extruded.outputs[0], 0)
    windward = g.node('GeometryNodeFlipFaces', {0: plate}).outputs[0]
    windward = region(g, windward, 1)
    plate_all = g.node('GeometryNodeJoinGeometry')
    g.feed(plate_all.inputs[0], windward)
    g.feed(plate_all.inputs[0], leeward)
    plate_flat = g.node('GeometryNodeSetShadeSmooth', {0: plate_all.outputs[0], "Shade Smooth": False}).outputs[0]
    # The hinge fairing along the root, the root chord long.
    cyl = g.node('GeometryNodeMeshCylinder', {"Vertices": 24, "Radius": g.inp("Hinge Radius"), "Depth": root}, fill_type='NGON')
    cyl_smooth = g.node('GeometryNodeSetShadeSmooth', {0: cyl.outputs["Mesh"], 1: cyl.outputs["Side"], "Shade Smooth": True}).outputs[0]
    cyl_flat = g.node('GeometryNodeSetShadeSmooth', {0: cyl_smooth, 1: g.boolean('OR', cyl.outputs["Top"], cyl.outputs["Bottom"]), "Shade Smooth": False}).outputs[0]
    mid = g.math('MULTIPLY', side, g.math('MULTIPLY_ADD', root, 0.5, c_te))
    fairing = g.node('GeometryNodeTransform', {0: cyl_flat, "Translation": g.vec(0.0, 0.0, mid)}).outputs[0]
    fairing = region(g, fairing, 0)
    whole = g.node('GeometryNodeJoinGeometry')
    g.feed(whole.inputs[0], fairing)
    g.feed(whole.inputs[0], plate_flat)
    to_blender_frame = g.node('GeometryNodeTransform', {0: whole.outputs[0]})
    to_blender_frame.inputs["Rotation"].default_value = (math.pi / 2, 0.0, 0.0)
    g.sockets["Material"].default_value = material
    return g.out(g.group(uv, {0: to_blender_frame.outputs[0], "Mode": 0, "Material": g.inp("Material")}))


def socket_id(tree, name):
    return next(i.identifier for i in tree.interface.items_tree if i.item_type == 'SOCKET' and i.in_out == 'INPUT' and i.name == name)


def add_gn(obj, tree, **values):
    for m in list(obj.modifiers):
        obj.modifiers.remove(m)
    mod = obj.modifiers.new(tree.name, 'NODES')
    mod.node_group = tree
    for k, v in values.items():
        set_input(mod, k.replace("_", " "), v)
    return mod


def set_input(mod, name, value):
    """Blender 5: a nodes modifier's input values are modifier.properties.inputs.<identifier>.value."""
    getattr(mod.properties.inputs, socket_id(mod.node_group, name)).value = value


def input_path(mod, name):
    return f'modifiers["{mod.name}"].properties.inputs.{socket_id(mod.node_group, name)}.value'


# ---- Profiles ------------------------------------------------------------------------------------
profiles = bpy.data.collections.get(PROFILES) or bpy.data.collections.new(PROFILES)
if PROFILES not in scene.collection.children:
    scene.collection.children.link(profiles)
for o in list(profiles.objects):
    bpy.data.objects.remove(o)


def poly(*pts):
    return ("poly", list(pts))


def bezier(points, resolution):
    """points: (co, left handle, right handle) in (x, r)."""
    return ("bezier", points, resolution)


def profile(name, strips, steps):
    cu = bpy.data.curves.get(name) or bpy.data.curves.new(name, 'CURVE')
    cu.splines.clear()
    cu.dimensions = '3D'
    for strip in strips:
        if strip[0] == "poly":
            sp = cu.splines.new('POLY')
            sp.points.add(len(strip[1]) - 1)
            for pt, (x, r) in zip(sp.points, strip[1]):
                pt.co = (x, r, 0.0, 1.0)
        else:
            sp = cu.splines.new('BEZIER')
            sp.bezier_points.add(len(strip[1]) - 1)
            sp.resolution_u = strip[2]
            for bp, (co, hl, hr) in zip(sp.bezier_points, strip[1]):
                bp.handle_left_type = bp.handle_right_type = 'FREE'
                bp.co = (*co, 0.0)
                bp.handle_left = (*hl, 0.0)
                bp.handle_right = (*hr, 0.0)
                bp.handle_left_type = bp.handle_right_type = 'ALIGNED'
    ob = bpy.data.objects.new(name, cu)
    profiles.objects.link(ob)
    screw = ob.modifiers.new("Screw", 'SCREW')
    screw.axis = 'X'
    screw.steps = screw.render_steps = steps
    screw.use_merge_vertices = True
    screw.use_smooth_shade = True
    return ob


def mirror(p, about):
    return (2 * about[0] - p[0], 2 * about[1] - p[1])


def nose_profile():
    shoulder_out = mirror(NOSE_SHOULDER_HANDLE, NOSE_SHOULDER)
    ogive = bezier([
        (NOSE_TIP, mirror(NOSE_TIP_HANDLE, NOSE_TIP), NOSE_TIP_HANDLE),
        (NOSE_SHOULDER, NOSE_SHOULDER_HANDLE, shoulder_out),
        ((0.0, R_HULL), (NOSE_SHOULDER[0] / 3, R_HULL), (-NOSE_SHOULDER[0] / 3, R_HULL)),
    ], 24)
    return profile("Profile Nose", [ogive, poly((0.0, R_HULL), (0.0, 0.0))], 64)


def tank_profile(length):
    h = length / 2
    return profile("Profile TankShort", [poly((h, 0.0), (h, R_HULL)), poly((h, R_HULL), (-h, R_HULL)),
                                         poly((-h, R_HULL), (-h, 0.0))], 64)


def body_profile():
    h = BODY_LEN / 2
    return profile("Profile Body", [
        poly((h, 0.0), (h, R_HULL)),                                   # top (under the nose)
        poly((h, R_HULL), (BODY_BASE, R_HULL)),                        # the barrel, to the base
        poly((BODY_BASE, R_HULL), (BODY_BASE, SKIRT_INNER)),           # base lip
        poly((BODY_BASE, SKIRT_INNER), (MOUNT_X, SKIRT_INNER)),        # skirt inside, upwards
        poly((MOUNT_X, SKIRT_INNER), (MOUNT_X, 0.0)),                  # thrust puck underside
    ], 64)


def bell(x_throat, r_throat, x_exit, r_exit, wall=0.0, reverse=False, resolution=24):
    """The parabolic bell (a quadratic, so one cubic exactly), throat to exit."""
    L = x_throat - x_exit
    p0 = Vector((x_throat, r_throat - wall))
    p2 = Vector((x_exit, r_exit - wall))
    p1 = Vector((x_throat - 0.25 * L, r_throat + 0.75 * (r_exit - r_throat) - wall))
    c1, c2 = p0 + (p1 - p0) * (2 / 3), p2 + (p1 - p2) * (2 / 3)
    a, b = (p0, c1), (p2, c2)
    if reverse:
        a, b = b, a
    start, start_out = a
    end, end_in = b
    return bezier([(tuple(start), tuple(2 * start - start_out), tuple(start_out)),
                   (tuple(end), tuple(end_in), tuple(2 * end - end_in))], resolution)


def engine_profile(name, exit_r, length):
    ph_r, ph_len = 0.45, 0.9
    x_ch_top, r_ch = -ph_len, 0.32
    x_throat, r_throat = x_ch_top - 0.35, 0.15
    x_exit, wall = -length, 0.02
    return profile(name, [
        poly((0.0, 0.0), (0.0, ph_r)),                                          # top
        poly((0.0, ph_r), (x_ch_top, ph_r)),                                    # powerhead
        poly((x_ch_top, r_ch), (x_ch_top, ph_r)),                               # powerhead underside
        poly((x_ch_top, r_ch), (x_ch_top - 0.2, r_ch), (x_throat, r_throat)),   # chamber to throat
        bell(x_throat, r_throat, x_exit, exit_r),                               # bell outside
        poly((x_exit, exit_r), (x_exit, exit_r - wall)),                        # lip
        bell(x_throat, r_throat, x_exit, exit_r, wall=wall, reverse=True),      # bell inside
        poly((x_throat, r_throat - wall), (x_throat + 0.01, 0.0)),              # throat plug
    ], 48)


def rcs_port_profile():
    r = RCS_PORT_R + 0.03
    return profile("Profile RcsThruster", [poly((0.01, r), (-0.004, r)), poly((-0.004, r), (-0.004, 0.0))], 16)


# ---- The nose surface, from the profile -----------------------------------------------------------
def nose_point(t):
    p0, p1, p2, p3 = (Vector(v) for v in (NOSE_TIP, NOSE_TIP_HANDLE, NOSE_SHOULDER_HANDLE, NOSE_SHOULDER))
    return (1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t * t * p2 + t ** 3 * p3


def nose_radius(x):
    """Radius and dr/dx of the nose at height x above its base."""
    if x <= NOSE_SHOULDER[0]:
        return R_HULL, 0.0
    lo, hi = 0.0, 1.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if nose_point(mid).x > x:
            lo = mid
        else:
            hi = mid
    t = (lo + hi) / 2
    a, b = nose_point(t - 1e-5), nose_point(t + 1e-5)
    return nose_point(t).y, (b.y - a.y) / (b.x - a.x)


def nose_surface(th, h):
    r, drdx = nose_radius(h)
    n = Vector((-drdx, math.cos(th), math.sin(th))).normalized()
    return Vector((h, r * math.cos(th), r * math.sin(th))), n


def quat_from_axes(ex, ey, ez):
    m = Matrix((ex, ey, ez)).transposed()
    q = m.to_quaternion()
    return (q.x, q.y, q.z, q.w)


def rcs_clusters(surface_at, axial_exhaust):
    across, along, height, _ = RCS_HOUSING
    housings, ports = [], []
    for deg in RCS_POD_ANGLES:
        th = math.radians(deg)
        p, n = surface_at(th)
        t = Vector((0.0, -math.sin(th), math.cos(th)))
        a = n.cross(t)
        region = "Tile" if math.sin(th) > 0 else "Steel"
        housings.append((sub("RcsHousing" + region), p, quat_from_axes(n, t, a)))
        mid = p + n * (height / 2)
        axial = a * axial_exhaust
        for exhaust, at in ((n, p + n * height), (t, mid + t * (across / 2)), (-t, mid - t * (across / 2)),
                            (axial, mid + axial * (along / 2))):
            ex = -exhaust
            ey = (a if abs(ex.dot(a)) < 0.9 else n).cross(ex).normalized()
            ports.append((at, quat_from_axes(ex, ey, ex.cross(ey))))
    return housings, ports


def forward_hardpoints():
    out = []
    for side_name in ("Port", "Starboard"):
        th = math.pi if side_name == "Port" else 0.0
        p, n = nose_surface(th, FWD_FLAP_H)
        along = n.cross(Vector((0.0, 0.0, 1.0)))
        if along.x < 0:
            along = -along
        z = -along if side_name == "Port" else along
        y = z.cross(n)
        out.append((f"_connectorFlapForward{side_name}", p, quat_from_axes(n, y, z)))
    return out


# ---- Build ---------------------------------------------------------------------------------------
uv = build_atlas_uv()
revolve = build_revolve(uv)
show = build_show()
hull = build_hull()
flap = build_flap(uv)

revolved = {
    "Nose": (nose_profile(), 1),
    "Body": (body_profile(), 1),
    "TankShort": (tank_profile(TANK_SHORT), 1),
    "RaptorSea": (engine_profile("Profile RaptorSea", SEA_EXIT_R, SEA_LEN), 4),
    "RaptorVac": (engine_profile("Profile RaptorVac", VAC_EXIT_R, VAC_LEN), 4),
    "RcsThruster": (rcs_port_profile(), 4),
}
for name, (prof, mode) in revolved.items():
    obj = atlas_object(sub(name))
    obj.data.clear_geometry()
    add_gn(obj, revolve, Profile=prof, Mode=mode)

# RCS housings: a box from `sunk` below the skin to `height` above, the top edges bevelled.
across, along_, height, sunk = RCS_HOUSING
for region, mode in (("Steel", 2), ("Tile", 3)):
    obj = atlas_object(sub("RcsHousing" + region))
    me = obj.data
    me.clear_geometry()
    hy, hz = across / 2, along_ / 2
    # glTF (x, y, z) -> Blender (x, -z, y)
    verts = [(x, -z, y) for x in (-sunk, height) for (y, z) in ((-hy, -hz), (hy, -hz), (hy, hz), (-hy, hz))]
    faces = [(4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    me.from_pydata(verts, [], faces)
    me.update()
    me.validate()
    weights = me.attributes.get("bevel_weight_edge") or me.attributes.new("bevel_weight_edge", 'FLOAT', 'EDGE')
    for e in me.edges:
        top = all(me.vertices[i].co.x > 0 for i in e.vertices)
        weights.data[e.index].value = 1.0 if top else 0.0
    if not any(f.normal.x > 0.5 for f in me.polygons):
        me.flip_normals()
    for m in list(obj.modifiers):
        obj.modifiers.remove(m)
    bevel = obj.modifiers.new("Bevel", 'BEVEL')
    bevel.limit_method = 'WEIGHT'
    bevel.width = 0.06
    bevel.segments = 1
    gn = obj.modifiers.new(uv.name, 'NODES')
    gn.node_group = uv
    set_input(gn, "Mode", mode)

# Flaps, and their collider boxes driven from the same numbers.
for flap_name, (span, root, tip, t_root, t_tip) in FLAPS.items():
    for side_name, side in FLAP_SIDES.items():
        obj = atlas_object(sub(flap_name + side_name))
        obj.data.clear_geometry()
        add_gn(obj, flap, Span=span, Root_Chord=root, Tip_Chord=tip, Root_Thickness=t_root,
               Tip_Thickness=t_tip, Side=side)
        box = next(c for c in obj.children if c.name.startswith("_ColPrim_Box"))
        for path, index, expr in (("location", 0, "-sin(radians(fold))*span/2"),
                                  ("location", 2, "cos(radians(fold))*span/2"),
                                  ("scale", 0, "span"),
                                  ("scale", 2, "(root+tip)/2")):
            box.driver_remove(path, index)
            drv = box.driver_add(path, index).driver
            drv.type = 'SCRIPTED'
            drv.expression = expr
            for var_name, socket in (("span", "Span"), ("root", "Root Chord"), ("tip", "Tip Chord"), ("fold", "Fold Deg")):
                var = drv.variables.new()
                var.name = var_name
                var.targets[0].id = obj
                var.targets[0].data_path = input_path(obj.modifiers[flap.name], socket)

# Prefabs: subpart objects show their atlas subpart; the nose's hull collider is the nose's hull.
for coll in bpy.data.collections:
    if not coll.name.startswith(P):
        continue
    for o in coll.objects:
        if o.type == 'MESH' and not o.name.startswith("_"):
            add_gn(o, show, Subpart=atlas_object(base(o.data.name)))
nose_prefab = bpy.data.collections[P + "NoseA"]
hull_obj = next(o for o in nose_prefab.objects if base(o.name) == "_ColPrim_Hull")
hull_obj.data.clear_geometry()
add_gn(hull_obj, hull, Profile=revolved["Nose"][0])

# The nose's RCS clusters and forward hard points, on the new nose.
for o in list(nose_prefab.objects):
    if base(o.name) in (sub("RcsHousingSteel"), sub("RcsHousingTile"), sub("RcsThruster")):
        bpy.data.objects.remove(o)
housings, ports = rcs_clusters(lambda th: nose_surface(th, RCS_NOSE_H), +1.0)
for name, pos, rot in housings + [(sub("RcsThruster"), p, q) for p, q in ports]:
    shape = atlas_object(name)
    o = bpy.data.objects.new(name, shape.data)
    o.matrix_world = to_blender(pos, rot)
    nose_prefab.objects.link(o)
    add_gn(o, show, Subpart=shape)
for name, pos, rot in forward_hardpoints():
    o = next(o for o in nose_prefab.objects if base(o.name) == name)
    o.matrix_world = to_blender(pos, rot, (FLAP_HARDPOINT_SCALE,) * 3)

# Aft hard points: the trailing edge stays AFT_FLAP_TE_ABOVE_BASE above the base, whatever the chords.
body_prefab = bpy.data.collections[P + "BodyA"]
for side_name in FLAP_SIDES:
    hp = next(o for o in body_prefab.objects if base(o.name) == f"_connectorFlapAft{side_name}")
    flap_obj = atlas_object(sub("FlapAft" + side_name))
    hp.driver_remove("location", 0)
    drv = hp.driver_add("location", 0).driver
    drv.type = 'SCRIPTED'
    drv.expression = f"{BODY_BASE + AFT_FLAP_TE_ABOVE_BASE}+(root*root+root*tip+tip*tip)/(3*(root+tip))"
    for var_name, socket in (("root", "Root Chord"), ("tip", "Tip Chord")):
        var = drv.variables.new()
        var.name = var_name
        var.targets[0].id = flap_obj
        var.targets[0].data_path = input_path(flap_obj.modifiers[flap.name], socket)

view_layer.update()


# ---- The assembled preview, re-placed on the moved connectors --------------------------------------
def connector(stem, name):
    for o in bpy.data.collections[stem].objects:
        if base(o.name) == name:
            loc, rot, _ = o.matrix_world.decompose()
            return Matrix.LocRotScale(loc, rot, None)
    raise KeyError(f"{stem} has no {name}")


preview = bpy.data.collections[PREVIEW]
for o in list(preview.objects):
    bpy.data.objects.remove(o)


def place(stem, at, parent_world=Matrix.Identity(4), parent=None, parent_connector=None, own_connector=None):
    world = parent_world
    if parent is not None:
        mated = parent_world @ connector(parent, parent_connector) @ Matrix.Rotation(math.pi, 4, 'Y')
        world = mated @ connector(stem, own_connector).inverted()
    inst = bpy.data.objects.new(at, None)
    inst.instance_type = 'COLLECTION'
    inst.instance_collection = bpy.data.collections[stem]
    inst.matrix_world = world
    preview.objects.link(inst)
    return world


body = place(P + "BodyA", "Body")
nose = place(P + "NoseA", "Nose", body, P + "BodyA", "_connectorTop", "_connectorBottom")
for side in ("Port", "Starboard"):
    place(P + f"FlapAft{side}A", f"Flap aft {side.lower()}", body, P + "BodyA", f"_connectorFlapAft{side}", "_connectorRoot")
    place(P + f"FlapForward{side}A", f"Flap forward {side.lower()}", nose, P + "NoseA", f"_connectorFlapForward{side}", "_connectorRoot")
for kind in ("Sea", "Vac"):
    for mount in "ABC":
        place(P + f"Raptor{kind}A", f"Raptor {kind} {mount}", body, P + "BodyA", f"_connector{kind}{mount}", "_connectorTop")

for lc in view_layer.layer_collection.children:
    lc.hide_viewport = lc.name != PREVIEW

notes = bpy.data.texts.get("README") or bpy.data.texts.new("README")
notes.clear()
notes.write(
    "KSAStarship source. Each collection named KSAStarship_* is one .glb in model/source:\n"
    "  KSAStarship_MeshAtlas         the subparts' shapes, one object each at the origin\n"
    "  KSAStarship_Prefab_<Part>A    one part: subparts placed, connectors, colliders\n"
    "Shapes are non-destructive:\n"
    "  Profiles (not exported)       2D profile curves turned by a Screw modifier: nose, body, tank,\n"
    "                                Raptors, RCS port. Edit the curve; the atlas object follows.\n"
    "  Flaps                         'KSA Flap' modifier inputs (span, chords, thickness); the\n"
    "                                collider box and aft hard points follow by drivers.\n"
    "  RCS housings                  a box with a Bevel modifier.\n"
    "  'KSA Atlas UV'                texture columns: steel, tiles on the belly half, engine.\n"
    "Prefab subpart objects show their atlas subpart ('KSA Show Subpart').\n"
    "Names are what the game reads; Blender's .001 suffixes are dropped on export.\n"
    "'Ship preview' is the ship assembled from the parts and is not exported.\n"
    "Build: dotnet run --project tools/Bundle   (exports this file first; save it before)\n")

bpy.ops.wm.save_mainfile()
print("[procedural] built and saved")
