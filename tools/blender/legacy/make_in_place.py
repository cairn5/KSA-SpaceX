# One-off: turns model/KSAStarship.blend from KSA's layout (a mesh atlas collection, one collection per
# prefab, a ship preview made of collection instances, flap shapes in their own scene) into the ship
# assembled in place, edited where it sits:
#
#   Ship
#     Body              root empty "Body" (the part's origin), its shell, profile, connectors, colliders,
#                       RCS pods (linked duplicates)
#     Nose              root on the body's _connectorTop
#     Raptor sea level  root on _connectorSeaA; Raptor vacuum on _connectorVacA
#     Flaps aft         "Flap aft mount": the port hinge, kept on the hull by a Shrinkwrap constraint;
#     Flaps forward     the port flap parented to it, local axes flat (X hinge, Y span, Z leeward),
#                       a Mirror modifier showing starboard
#     Copies (not exported)  the other engines on their mounts, linked to the first
#   Stretch tank        not on the stack: beside the ship
#
# export_glb.py compiles this back into KSA's layout. Run once:
#   blender -b model/KSAStarship.blend --python tools/blender/make_in_place.py
import math
import re

import bpy
from mathutils import Matrix, Vector

STEM = "KSAStarship"
P = STEM + "_Prefab_"
ATLAS = STEM + "_MeshAtlas"
PREVIEW = "Ship preview (not exported)"
PROFILES = "Profiles (not exported)"
SHAPES = "Flap shapes (edit these)"
FOLD = 60.0          # KSAeroSurfaces.xml RestFoldDeg

scene = bpy.data.scenes[STEM]
for mat in bpy.data.materials:      # texture-set materials: the starboard flaps' have no object of their own now
    if mat.get("ksa_texture_set"):
        mat.use_fake_user = True
for o in bpy.data.objects:          # hidden objects' matrices aren't kept up to date
    o.hide_viewport = False
atlas = bpy.data.collections[ATLAS]
preview = {o.name: o for o in bpy.data.collections[PREVIEW].objects}


def base(name):
    return re.sub(r"\.\d{3}$", "", name)


def atlas_object(name):
    return next(o for o in atlas.objects if base(o.name) == name)


def move_to(obj, coll):
    for c in list(obj.users_collection):
        c.objects.unlink(obj)
    coll.objects.link(obj)


def parent_keep(child, parent):
    world = child.matrix_world.copy()
    child.parent = parent
    child.matrix_parent_inverse = parent.matrix_world.inverted()
    child.matrix_world = world


def unit(m):
    loc, rot, _ = m.decompose()
    return Matrix.LocRotScale(loc, rot, None)


HUMAN = {
    "Body": "Body shell", "Nose": "Nose shell", "TankShort": "Stretch tank shell",
    "RaptorSea": "Raptor SL engine", "RaptorVac": "Raptor Vac engine",
    "RcsHousingSteel": "RCS pod (steel)", "RcsHousingTile": "RCS pod (tile)", "RcsThruster": "RCS port",
}
PROFILE_NAMES = {"Body": "Body profile", "Nose": "Nose profile", "TankShort": "Stretch tank profile",
                 "RaptorSea": "Raptor SL profile", "RaptorVac": "Raptor Vac profile", "RcsThruster": "RCS port profile"}

ship = bpy.data.collections.new("Ship")
scene.collection.children.link(ship)
copies = bpy.data.collections.new("Copies (not exported)")
ship.children.link(copies)
copies["ksa_not_exported"] = True

PARTS = [
    # prefab, root name, collection, parent collection, world (preview instance or a matrix)
    ("BodyA", "Body", "Body", ship, preview["Body"].matrix_world),
    ("NoseA", "Nose", "Nose", ship, preview["Nose"].matrix_world),
    ("RaptorSeaA", "Raptor SL", "Raptor sea level", ship, preview["Raptor Sea A"].matrix_world),
    ("RaptorVacA", "Raptor Vac", "Raptor vacuum", ship, preview["Raptor Vac A"].matrix_world),
    ("TankShortA", "Stretch tank", "Stretch tank", scene.collection, Matrix.Translation((0.0, 14.0, 0.0))),
]
roots, markers, reals, colls = {}, {}, {}, {}

# Flap subparts and their boxes go: the flaps are rebuilt from their shapes below.
flap_atlas = [o for o in atlas.objects if base(o.name).startswith(STEM + "_Subpart_Flap")]
for o in flap_atlas:
    for child in list(o.children):
        bpy.data.objects.remove(child)
    me = o.data
    bpy.data.objects.remove(o)
    if me.users == 0:
        bpy.data.meshes.remove(me)

for prefab, root_name, coll_name, parent_coll, world in PARTS:
    pc = bpy.data.collections[P + prefab]
    coll = bpy.data.collections.new(coll_name)
    parent_coll.children.link(coll)
    colls[prefab] = coll
    root = bpy.data.objects.new(root_name, None)
    root.empty_display_type = 'ARROWS'
    root.empty_display_size = 2.0
    root["ksa_part"] = P + prefab
    root.matrix_world = world.copy()
    coll.objects.link(root)
    roots[prefab] = root
    markers[prefab] = {}
    placements = [o for o in pc.objects if o.type == 'MESH' and base(o.data.name).startswith(STEM + "_Subpart_")]
    for o in list(pc.objects):
        if o in placements or o.parent in placements:      # placed subparts and their children: below
            continue
        if base(o.name).startswith("_connectorFlap"):
            bpy.data.objects.remove(o)          # flap hard points come from the flap mounts
            continue
        if o.parent is None:
            o.matrix_world = world @ o.matrix_world
        move_to(o, coll)
        markers[prefab][base(o.name)] = o
    for o in placements:
        sid = base(o.data.name)
        short = sid[len(STEM + "_Subpart_"):]
        placed = world @ o.matrix_world
        if sid not in reals:
            real = atlas_object(sid)
            move_to(real, coll)
        else:
            real = reals[sid].copy()             # a linked duplicate: same mesh, same modifiers
            coll.objects.link(real)
        real.name = HUMAN.get(short, short)
        real.matrix_world = placed
        reals.setdefault(sid, real)
        for child in list(o.children):          # _pivot on an engine
            child.matrix_world = world @ child.matrix_world
            move_to(child, coll)
            parent_keep(child, real)
            markers[prefab][base(child.name)] = child
        bpy.data.objects.remove(o)
    for o in coll.objects:
        if o is not root and o.parent is None:
            parent_keep(o, root)

bpy.context.view_layer.update()

# Parts hang off the connectors they mate.
for prefab, (on, key) in {"NoseA": ("BodyA", "_connectorTop"), "RaptorSeaA": ("BodyA", "_connectorSeaA"),
                          "RaptorVacA": ("BodyA", "_connectorVacA")}.items():
    parent_keep(roots[prefab], markers[on][key])

# The other engines on their mounts: linked copies, not exported.
for kind, prefab, label in (("Sea", "RaptorSeaA", "Raptor SL"), ("Vac", "RaptorVacA", "Raptor Vac")):
    engine = reals[f"{STEM}_Subpart_Raptor{kind}"]
    for mount in "BC":
        inst = preview[f"Raptor {kind} {mount}"]
        copy = engine.copy()
        copy.name = f"{label} engine {mount} (copy)"
        copy["ksa_copy"] = True
        copies.objects.link(copy)
        copy.matrix_world = inst.matrix_world @ roots[prefab].matrix_world.inverted() @ engine.matrix_world
        parent_keep(copy, markers["BodyA"][f"_connector{kind}{mount}"])

# Profiles sit on what they shape.
profile_parent = {"Body": roots["BodyA"], "Nose": roots["NoseA"], "TankShort": roots["TankShortA"],
                  "RaptorSea": reals[f"{STEM}_Subpart_RaptorSea"], "RaptorVac": reals[f"{STEM}_Subpart_RaptorVac"],
                  "RcsThruster": reals[f"{STEM}_Subpart_RcsThruster"]}
for short, owner in profile_parent.items():
    prof = bpy.data.objects[f"Profile {short}"]
    prof.matrix_world = owner.matrix_world @ prof.matrix_world
    move_to(prof, owner.users_collection[0])
    parent_keep(prof, owner)
    prof.name = PROFILE_NAMES[short]

# ---- Flaps: a mount on the hull, the port flap on it (flat local axes), mirrored ---------------------
def flap_uv_group():
    """UVs and tiles for a hand-modelled flap: its down-facing (windward, -Z) side tiled; UVs
    unwrapped with a seam where the up- and down-facing halves meet, packed."""
    name = "KSA Flap UV"
    if name in bpy.data.node_groups:
        bpy.data.node_groups.remove(bpy.data.node_groups[name])
    ng = bpy.data.node_groups.new(name, 'GeometryNodeTree')
    ng.is_modifier = True
    ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    N, L = ng.nodes, ng.links
    gi, go = N.new('NodeGroupInput'), N.new('NodeGroupOutput')

    def node(kind, inputs=None, **props):
        n = N.new(kind)
        for k, v in props.items():
            setattr(n, k, v)
        for k, v in (inputs or {}).items():
            if isinstance(v, bpy.types.NodeSocket):
                L.new(v, n.inputs[k])
            else:
                n.inputs[k].default_value = v
        return n

    def math_(op, a, b):
        return node('ShaderNodeMath', {0: a, 1: b}, operation=op).outputs[0]

    nrm = node('GeometryNodeInputNormal').outputs[0]
    on_face = node('GeometryNodeFieldOnDomain', {0: nrm}, data_type='FLOAT_VECTOR', domain='FACE').outputs[0]
    nz = node('ShaderNodeSeparateXYZ', {0: on_face}).outputs[2]
    tile = node('FunctionNodeCompare', {0: nz, 1: -0.3}, data_type='FLOAT', operation='LESS_THAN').outputs[0]
    geo = node('GeometryNodeStoreNamedAttribute', {0: gi.outputs[0], "Name": "ksa_region", "Value": tile},
               data_type='INT', domain='FACE').outputs[0]
    top = node('FunctionNodeCompare', {0: nz, 1: 1e-3}, data_type='FLOAT', operation='GREATER_THAN').outputs[0]
    geo = node('GeometryNodeStoreNamedAttribute', {0: geo, "Name": "ksa_top", "Value": top},
               data_type='FLOAT', domain='FACE').outputs[0]
    top_edge = node('GeometryNodeInputNamedAttribute', {"Name": "ksa_top"}, data_type='FLOAT').outputs[0]
    seam = node('FunctionNodeCompare', {0: node('ShaderNodeMath', {0: math_('SUBTRACT', top_edge, 0.5)}, operation='ABSOLUTE').outputs[0],
                                        1: 0.25}, data_type='FLOAT', operation='LESS_THAN').outputs[0]
    unwrap = node('GeometryNodeUVUnwrap', {"Seam": seam, "Margin": 0.01, "Fill Holes": True}).outputs[0]
    packed = node('GeometryNodeUVPackIslands', {"UV": unwrap, "Margin": 0.01, "Rotate": True}).outputs[0]
    geo = node('GeometryNodeStoreNamedAttribute', {0: geo, "Name": "UVMap", "Value": packed},
               data_type='FLOAT2', domain='CORNER').outputs[0]
    L.new(geo, go.inputs[0])
    return ng


def socket_id(tree, name):
    return next(i.identifier for i in tree.interface.items_tree if i.item_type == 'SOCKET' and i.in_out == 'INPUT' and i.name == name)


flap_uv = flap_uv_group()
part_uv = bpy.data.node_groups["KSA Part UV"]
s, c = math.sin(math.radians(FOLD)), math.cos(math.radians(FOLD))
# The hinge-flat frame in the port flap part's (Blender) frame: X along the hinge (leading edge),
# Y out along the folded span, Z through the plate, leeward.
FLAT = Matrix(((0.0, -s, c, 0.0), (1.0, 0.0, 0.0, 0.0), (0.0, c, s, 0.0), (0.0, 0.0, 0.0, 1.0)))
for kind, hull, coll_name in (("Aft", "BodyA", "Flaps aft"), ("Forward", "NoseA", "Flaps forward")):
    coll = bpy.data.collections.new(coll_name)
    ship.children.link(coll)
    part_world = unit(preview[f"Flap {kind.lower()} port"].matrix_world)
    # The editor's mating: the flap's _connectorRoot (at its origin) on the hard point, half a turn about Y.
    hardpoint = part_world @ Matrix.Rotation(math.pi, 4, 'Y').inverted()
    mount = bpy.data.objects.new(f"Flap {kind.lower()} mount", None)
    mount.empty_display_type = 'ARROWS'
    mount.empty_display_size = 0.75
    mount["ksa_flap"] = kind
    mount["ksa_hull"] = P + hull
    coll.objects.link(mount)
    mount.matrix_world = hardpoint
    parent_keep(mount, roots[hull])
    shell = reals[f"{STEM}_Subpart_{'Body' if hull == 'BodyA' else 'Nose'}"]
    con = mount.constraints.new('SHRINKWRAP')
    con.name = "On the hull"
    con.target = shell
    con.shrinkwrap_type = 'NEAREST_SURFACE'
    con.use_track_normal = True
    con.track_axis = 'TRACK_X'

    shape = bpy.data.objects[f"Flap {kind} shape"]
    offset = shape.matrix_basis.copy()
    offset.translation.x = 0.0
    flap = shape
    flap.name = f"Flap {kind.lower()}"
    flap.data.name = f"{STEM}_Subpart_Flap{kind}Port"
    move_to(flap, coll)
    flap.parent = mount
    flap.matrix_parent_inverse = Matrix.Identity(4)
    flap.matrix_basis = Matrix.Rotation(math.pi, 4, 'Y') @ FLAT @ offset
    flap["ksa_flap"] = kind
    gn = flap.modifiers.new("KSA Flap UV", 'NODES')
    gn.node_group = flap_uv
    uv = flap.modifiers.new("KSA Part UV", 'NODES')
    uv.node_group = part_uv
    getattr(uv.properties.inputs, socket_id(part_uv, "Mode")).value = 0
    getattr(uv.properties.inputs, socket_id(part_uv, "Material")).value = bpy.data.materials[f"{STEM}_Flap{kind}Port"]
    mirror = flap.modifiers.new("Mirror (starboard)", 'MIRROR')
    mirror.use_axis = (False, False, True)
    mirror.mirror_object = roots["BodyA"]

# ---- Clear the old layout ------------------------------------------------------------------------
for name in [c.name for c in bpy.data.collections if c.name.startswith(P) or c.name in (ATLAS, PREVIEW, PROFILES, SHAPES)]:
    coll = bpy.data.collections[name]
    for o in list(coll.objects):
        bpy.data.objects.remove(o)
    bpy.data.collections.remove(coll)
if SHAPES in bpy.data.scenes:
    bpy.data.scenes.remove(bpy.data.scenes[SHAPES])
for name in ("KSA Show Subpart", "KSA Flap From Shape"):
    if name in bpy.data.node_groups:
        bpy.data.node_groups.remove(bpy.data.node_groups[name])
for me in [m for m in bpy.data.meshes if m.users == 0]:
    bpy.data.meshes.remove(me)

for prefab, root_name, *_ in PARTS:       # the old preview's empties had these names
    roots[prefab].name = root_name
    roots[prefab].lock_location = roots[prefab].lock_rotation = (True, True, True)   # a part's origin: move connectors instead

# Colliders hidden (they are boxes and hulls round everything); connectors and mounts shown.
for o in scene.objects:
    if base(o.name).startswith("_Col"):
        o.hide_set(True)
        o.hide_viewport = base(o.name) == "_ColPrim_Hull"
for lc in scene.view_layers[0].layer_collection.children:
    lc.exclude = False
    lc.hide_viewport = False

notes = bpy.data.texts.get("README") or bpy.data.texts.new("README")
notes.clear()
notes.write(
    "KSAStarship, assembled in place. Edit what you see; tools/Bundle exports it.\n"
    "  Each part is a collection with a root empty (the part's origin): its shell, profile curve,\n"
    "  connectors (_connector..., KSA's names) and colliders (_ColPrim..., hidden: H / Alt+H).\n"
    "  Parts hang off the connectors they attach to: move a connector, the part follows.\n"
    "  Shapes: edit the profile curves (nose, body, tank, engines, RCS port); RCS pods are linked\n"
    "  duplicates (Alt+D), so editing one mesh edits them all.\n"
    "  Flaps: move the mount (it slides on the hull, Shrinkwrap); edit the port flap in place, its\n"
    "  local axes are flat (Transform Orientation: Local: X hinge, Y span, Z leeward); the Mirror\n"
    "  modifier shows starboard, which the export makes from it, mount and all.\n"
    "  'Copies (not exported)': the other engines, linked to the first.\n")

bpy.ops.wm.save_mainfile()
print("[in place] done:", [c.name for c in ship.children])
