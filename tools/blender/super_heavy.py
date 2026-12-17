# Adds the Super Heavy booster placeholder to model/KSAStarship.blend, stacked in place under the ship:
#
#   blender -b model/KSAStarship.blend --python tools/blender/super_heavy.py
#
# Four parts, each a collection under "Super Heavy" with a root empty (ksa_part), as the ship's parts are:
#   * Hot stage ring (KSAStarship_Prefab_HotStageA): an open ring, a thin ring and a V truss of struts down onto
#     the tank (nothing behind them), the decoupler the ship sits on;
#   * Booster tank (KSAStarship_Prefab_BoosterTankA): 70 m methalox barrel, three grid fin hard points (A/B the
#     lateral pair at +-Z, C on +Y) and the catch pins under A and B (sphere colliders: the fins rest on the arms);
#   * Booster engines (KSAStarship_Prefab_BoosterEnginesA): 4 m aft skirt and 33 Raptors in one part, a
#     bottom connector at the skirt's foot (a decoupler: the launch mount's clamps hold it there)
#     (3 centre + 10 inner, which gimbal, and 20 outer, fixed); tools/Bundle (ClusterWiring.cs) gives each
#     its own engine controller and the inner 13 their gimbals;
#   * Grid fin (KSAStarship_Prefab_GridFinA): the "KSA Grid Fin" geometry-nodes lattice (grid_fin.py); it flies (KSAero) as a flat plate
#     collider declared in KSAStarshipGameData.xml.
# The cluster's engines are a light Raptor: the sea-level Raptor's own profile curve, copied at Bezier
# resolution 1 and revolved at 16 steps (about 2k triangles against the full engine's 36k), linked
# duplicates of one subpart. Everything else is plain bmesh (lathed or boxes) in the flat "Booster" set.
# Run again to rebuild: it removes what it made before (the "Super Heavy" collections) and touches
# nothing else. Saves the .blend.
import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

STEM = "KSAStarship"
SUB = STEM + "_Subpart_"
TOP = "Super Heavy"

# Ship X: the body's _connectorBottom (the ship's base) is at -16.5.
SHIP_BASE = -16.5
RING_H, TANK_L, SKIRT_L = 1.8, 70.0, 4.0          # 70 m barrel: 68 m of methalox, about 3,400 t
R = 4.5
RING_X = SHIP_BASE - RING_H / 2                     # roots at each part's centre (the cluster's at its top)
TANK_X = SHIP_BASE - RING_H - TANK_L / 2
ENGINES_X = SHIP_BASE - RING_H - TANK_L
PIVOT_X = -1.0                                      # engine gimbal pivot below the cluster top; bells end at -4
FIN_X = TANK_L / 2 - 3.9277                         # grid fin hard points, below the tank's top (as placed 2026-12-06)
FIN_ANGLES = (90.0, 270.0, 0.0)                     # A starboard (+Z), B port (-Z): the pair the arms catch; C on +Y
PIN_R, PIN_REACH = 0.15, 4.9359                     # catch pins as the ship's (same arms), at the lateral fins' bottom
FIN_BOTTOM = 0.3                                    # the fin's bottom under its hinge (half its 0.6 m depth): the fins are the pins (2026-12-12)

BOOSTER_SET, BOOSTER_SIZE = "Booster", 256
BOOSTER_SRGB, BOOSTER_PBR = (168, 170, 174), (1.0, 0.45, 1.0)   # bare stainless, as stock metal (rough ~0.5)


def log(msg):
    print("[super_heavy] " + msg)


# ---------- clean up a previous run ----------
def remove_collection(c):
    for ch in list(c.children):
        remove_collection(ch)
    for o in list(c.objects):
        data = o.data
        bpy.data.objects.remove(o, do_unlink=True)
        if data is not None and data.users == 0:
            if isinstance(data, bpy.types.Mesh):
                bpy.data.meshes.remove(data)
            elif isinstance(data, bpy.types.Curve):
                bpy.data.curves.remove(data)
    bpy.data.collections.remove(c)


old = bpy.data.collections.get(TOP)
if old is not None:
    remove_collection(old)
    log("removed the previous Super Heavy")
for me in [m for m in bpy.data.meshes if m.users == 0 and m.name.startswith((SUB + "Booster", SUB + "HotStage", SUB + "GridFin", SUB + "RaptorCluster"))]:
    bpy.data.meshes.remove(me)

scene = bpy.context.scene
top = bpy.data.collections.new(TOP)
scene.collection.children.link(top)


def coll(name):
    c = bpy.data.collections.new(name)
    top.children.link(c)
    return c


# ---------- materials ----------
def booster_material():
    mat = bpy.data.materials.get(STEM + "_" + BOOSTER_SET)
    if mat is None:
        mat = bpy.data.materials["KSAStarship_Rcs"].copy()     # a plain texture-set material: images -> BSDF
        mat.name = STEM + "_" + BOOSTER_SET
    for k in [k for k in mat.keys() if k.startswith("ksa_")]:
        del mat[k]
    mat["ksa_texture_set"] = BOOSTER_SET
    mat["ksa_texture_size"] = BOOSTER_SIZE
    mat["ksa_tile_grid"] = "none"
    mat["ksa_flat_diffuse"] = list(BOOSTER_SRGB)
    mat["ksa_flat_pbr"] = list(BOOSTER_PBR)
    mat.diffuse_color = (*(((c / 255 + 0.055) / 1.055) ** 2.4 for c in BOOSTER_SRGB), 1.0)
    mat.roughness, mat.metallic = BOOSTER_PBR[1], BOOSTER_PBR[2]
    for kind in ("Diffuse", "Normal", "PBR"):
        node = mat.node_tree.nodes.get(kind)
        if node is None:
            continue
        name = f"{STEM}_{BOOSTER_SET}_{kind}.png"
        img = bpy.data.images.get(name)
        if img is None:
            img = bpy.data.images.new(name, 4, 4)
            img.source = 'FILE'
            img.filepath = f"//textures\\{name}"
        img.colorspace_settings.name = 'sRGB' if kind == "Diffuse" else 'Non-Color'
        node.image = img
    return mat


STEEL = booster_material()
DARK = bpy.data.materials["KSAStarship_SkirtLiner"]     # the flat matte black set the ship's skirt liner uses


# ---------- geometry helpers (Blender local: X the axis, radius in YZ) ----------
class Builder:
    def __init__(self):
        self.bm = bmesh.new()
        self.uv = self.bm.loops.layers.uv.new("UVMap")

    def face(self, verts, uvs, smooth):
        f = self.bm.faces.new(verts)
        f.smooth = smooth
        for loop, uv in zip(f.loops, uvs):
            loop[self.uv].uv = uv
        return f

    def lathe(self, profile, segs, phase=0.0):
        """profile: [(x, r), ...], straight segments, either closed (last point = first) or running from
        the axis to the axis, so the result is one closed solid. Smooth round, hard at every profile corner."""
        closed = math.dist(profile[0], profile[-1]) < 1e-9
        pts = profile[:-1] if closed else profile
        rings = []
        for x, r in pts:
            if r < 1e-9:
                rings.append(self.bm.verts.new((x, 0.0, 0.0)))
            else:
                rings.append([self.bm.verts.new((x, r * math.cos(phase + 2 * math.pi * i / segs),
                                                 r * math.sin(phase + 2 * math.pi * i / segs))) for i in range(segs)])
        pairs = list(zip(range(len(pts)), range(1, len(pts)))) + ([(len(pts) - 1, 0)] if closed else [])
        total = sum(math.dist(pts[a], pts[b]) for a, b in pairs) or 1.0
        v0 = 0.0
        for a, b in pairs:
            v1 = v0 + math.dist(pts[a], pts[b]) / total
            ra, rb = rings[a], rings[b]
            for i in range(segs):
                j = (i + 1) % segs
                u0, u1 = i / segs, (i + 1) / segs
                if not isinstance(ra, list):
                    self.face([ra, rb[j], rb[i]], [((u0 + u1) / 2, v0), (u1, v1), (u0, v1)], True)
                elif not isinstance(rb, list):
                    self.face([ra[i], ra[j], rb], [(u0, v0), (u1, v0), ((u0 + u1) / 2, v1)], True)
                else:
                    self.face([ra[i], ra[j], rb[j], rb[i]], [(u0, v0), (u1, v0), (u1, v1), (u0, v1)], True)
            v0 = v1
        for ring in rings:                                   # hard edges at the profile's corners
            if isinstance(ring, list):
                for i in range(segs):
                    e = self.bm.edges.get((ring[i], ring[(i + 1) % segs]))
                    if e is not None:
                        e.smooth = False

    def box(self, matrix, size):
        """A box of size (sx, sy, sz) about its centre, placed by matrix; flat shaded."""
        sx, sy, sz = (s / 2 for s in size)
        c = [self.bm.verts.new(matrix @ Vector((x, y, z))) for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)]
        quads = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
        for q in quads:
            self.face([c[i] for i in q], [(0, 0), (1, 0), (1, 1), (0, 1)], False)

    def mesh(self, name, material):
        bmesh.ops.recalc_face_normals(self.bm, faces=self.bm.faces)
        me = bpy.data.meshes.new(name)
        self.bm.to_mesh(me)
        self.bm.free()
        me.materials.append(material)
        return me


def obj(name, data, c, matrix, parent=None):
    o = bpy.data.objects.new(name, data)
    c.objects.link(o)
    if parent is not None:
        o.parent = parent
    o.matrix_world = matrix
    return o


def empty(name, c, matrix, display='ARROWS', size=0.12, parent=None):
    o = obj(name, None, c, matrix, parent)
    o.empty_display_type = display
    o.empty_display_size = size
    return o


def at(x, y=0.0, z=0.0):
    return Matrix.Translation((x, y, z))


UP = Matrix.Identity(4)                                  # a connector facing +X (up the stack)
DOWN = Matrix.Rotation(math.pi, 4, 'Y')                  # facing -X


def stack_connector(name, c, x, root, size=9.0):
    m = at(x) @ (UP if "Top" in name else DOWN) @ Matrix.Diagonal((size, size, size, 1.0))
    return empty(name, c, m, parent=root)


def cylinder_collider(c, x_centre, length, diameter, root):
    # as the ship's: a unit cube marker turned so its Z runs along the axis
    m = at(x_centre) @ Matrix.Rotation(math.pi / 2, 4, 'Y') @ Matrix.Diagonal((diameter, diameter, length, 1.0))
    o = empty("_ColPrim_Cylinder", c, m, display='CUBE', size=0.5, parent=root)
    o.hide_set(True)
    return o


def root_empty(name, c, x, part):
    o = empty(name, c, at(x), size=2.0)
    o["ksa_part"] = part
    o.lock_location = o.lock_rotation = (True, True, True)
    return o


# ---------- hot stage ring ----------
c = coll("Hot stage ring")
root = root_empty("Hot stage ring", c, RING_X, STEM + "_Prefab_HotStageA")
h = RING_H / 2
# An open part, as modelled in the .blend (2026-12-06): a thin ring under the ship and struts from it down onto
# the tank barrel (no bottom band), nothing behind them, so the booster's forward dome shows through. The stack
# connectors and collider stay at +-RING_H/2.
b = Builder()
TOP_RING = (0.384, 0.886)                                             # x0, x1; 0.35 m deep
b.lathe([(TOP_RING[1], R - 0.347), (TOP_RING[1], R), (TOP_RING[0], R), (TOP_RING[0], R - 0.347), (TOP_RING[1], R - 0.347)], 32)
n_struts = 36                                                         # a V truss, each strut a closed box
x_lo, x_hi = -3.228, TOP_RING[0] + 0.03                               # feet on the tank barrel (its top edge at -2.945), tops in the ring
for i in range(n_struts):
    a0 = 2 * math.pi * (i // 2) / (n_struts / 2)
    a1 = a0 + (1 if i % 2 else -1) * math.radians(10.0)
    p0 = Vector((x_lo, R * math.cos(a0), R * math.sin(a0)))
    p1 = Vector((x_hi, R * math.cos(a1), R * math.sin(a1)))
    d = p1 - p0
    u = d.normalized()
    radial = Vector((0.0, math.cos((a0 + a1) / 2), math.sin((a0 + a1) / 2)))
    w = u.cross(radial).normalized()
    v = w.cross(u)
    m = Matrix((u, v, w)).transposed().to_4x4()
    m.translation = (p0 + p1) / 2
    b.box(m, (d.length, 0.1, 0.1))
obj("Hot stage ring shell", b.mesh(SUB + "HotStage", STEEL), c, at(RING_X), root)
stack_connector("_connectorTop", c, RING_X + h, root)
stack_connector("_connectorBottom", c, RING_X - h, root)
cylinder_collider(c, RING_X, RING_H, 2 * R, root)

# ---------- booster tank ----------
c = coll("Booster tank")
root = root_empty("Booster tank", c, TANK_X, STEM + "_Prefab_BoosterTankA")
L = TANK_L / 2
b = Builder()
b.lathe([(L, 0.0), (L, R), (-L, R), (-L, 0.0)], 64)
for side in (-1, 1):                                                  # the two chines / raceways
    b.box(at(0.0, 0.0, side * (R + 0.12)), (TANK_L - 4.0, 0.7, 0.24))
obj("Booster tank shell", b.mesh(SUB + "BoosterTank", STEEL), c, at(TANK_X), root)
stack_connector("_connectorTop", c, TANK_X + L, root)
stack_connector("_connectorBottom", c, TANK_X - L, root)
cylinder_collider(c, TANK_X, TANK_L, 2 * R, root)
hard_points = []
for k, deg in enumerate(FIN_ANGLES):
    a = math.radians(deg)
    n = Vector((0.0, math.cos(a), math.sin(a)))
    # X out of the hull, Y up the stack, Z round it: a grid fin's root mates here half a turn about Y
    rot = Matrix((n, (1.0, 0.0, 0.0), n.cross(Vector((1.0, 0.0, 0.0))))).transposed().to_4x4()
    m = at(TANK_X + FIN_X) @ Matrix.Translation(n * R) @ rot
    hard_points.append(m)
    empty(f"_connectorGridFin{'ABC'[k]}", c, m @ Matrix.Diagonal((0.5, 0.5, 0.5, 1.0)), parent=root)
for tag, sign in (("Port", -1.0), ("Starboard", 1.0)):              # their underside at the bottom of fins B and A at zero deflection
    pin = empty(f"_ColPrim_SphereCatchPin{tag}", c, at(TANK_X + FIN_X - FIN_BOTTOM + PIN_R, 0.0, sign * (PIN_REACH - PIN_R))
                @ Matrix.Diagonal((2 * PIN_R, 2 * PIN_R, 2 * PIN_R, 1.0)), display='SPHERE', size=0.5, parent=root)
    pin.hide_render = True

# ---------- grid fin ----------
# Part frame (Blender local): span out along -X from the root at the hull, the lattice's face across
# the flow (X span by Z width), its depth along Y (up the stack). KSAero turns it about X.
SPAN0, SPAN1, WIDTH, DEPTH = 0.45, 3.25, 3.8, 0.6
c = coll("Grid fin")
fin_frame = hard_points[0] @ Matrix.Rotation(math.pi, 4, 'Y')
root = obj("Grid fin", None, c, fin_frame)
root.empty_display_type, root.empty_display_size = 'ARROWS', 2.0
root["ksa_part"] = STEM + "_Prefab_GridFinA"
b = Builder()
b.box(at(-SPAN0 / 2), (SPAN0, 0.35, 0.5))                             # the root arm and actuator housing
fin = obj("Grid fin lattice", b.mesh(SUB + "GridFin", STEEL), c, fin_frame, root)
# The lattice is the "KSA Grid Fin" geometry-nodes group (grid_fin.py): frame, 45-degree blades, the
# pointed leading edges on the part's -Y face (aft, into the flow when the booster falls engines-first).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import grid_fin  # noqa: E402
grid_fin.build()
FIN_INPUTS = dict(Translation=(-(SPAN0 + grid_fin.DEFAULTS["Height"] / 2), 0.0, 0.0), Rotation=grid_fin.FIN_ROTATION)
grid_fin.apply(fin, STEEL, **FIN_INPUTS)
empty("_connectorRoot", c, fin_frame @ Matrix.Diagonal((0.5, 0.5, 0.5, 1.0)), parent=root)
copies = bpy.data.collections.new("Grid fin copies (not exported)")
top.children.link(copies)
for hp in hard_points[1:]:
    o = obj("Grid fin copy", fin.data, copies, hp @ Matrix.Rotation(math.pi, 4, 'Y'))
    o["ksa_copy"] = True
    grid_fin.apply(o, STEEL, **FIN_INPUTS)

# ---------- engine cluster ----------
c = coll("Booster engines")
root = root_empty("Booster engines", c, ENGINES_X, STEM + "_Prefab_BoosterEnginesA")
b = Builder()
b.lathe([(0.0, R), (-SKIRT_L, R), (-SKIRT_L, R - 0.06), (0.0, R - 0.06), (0.0, R)], 64)
obj("Booster skirt", b.mesh(SUB + "BoosterSkirt", STEEL), c, at(ENGINES_X), root)
b = Builder()
b.lathe([(-0.3, 0.0), (-0.3, R - 0.07), (-0.6, R - 0.07), (-0.6, 0.0)], 48)   # dark bay ceiling (the thrust puck)
obj("Booster engine bay", b.mesh(SUB + "BoosterBay", DARK), c, at(ENGINES_X), root)
stack_connector("_connectorTop", c, ENGINES_X, root)
stack_connector("_connectorBottom", c, ENGINES_X - SKIRT_L, root)   # the skirt's foot: on the launch mount
cylinder_collider(c, ENGINES_X - SKIRT_L / 2, SKIRT_L, 2 * R, root)

src_engine = bpy.data.objects["Raptor SL engine"]
src_profile = bpy.data.objects["Raptor SL profile"]
src_mod = next(m for m in src_engine.modifiers if m.type == 'NODES' and m.node_group.name == "KSA Revolve")


def inputs(mod):
    return {it.name: it.identifier for it in mod.node_group.interface.items_tree if getattr(it, 'in_out', '') == 'INPUT'}


def get_in(mod, name):
    return getattr(mod.properties.inputs, inputs(mod)[name]).value


def set_in(mod, name, value):
    getattr(mod.properties.inputs, inputs(mod)[name]).value = value


cluster_mesh = bpy.data.meshes.new(SUB + "RaptorCluster")
profile_data = src_profile.data.copy()
profile_data.name = "Profile RaptorCluster"
profile_data.resolution_u = 1
for s in profile_data.splines:
    s.resolution_u = 1
layout = ([(0.85, 90.0 + 120.0 * i) for i in range(3)]               # centre three
          + [(2.45, 36.0 * i) for i in range(10)]                     # inner ten
          + [(4.199, 90.0 + 18.0 * i) for i in range(20)])            # outer twenty, fixed (in the .blend: an Array on 14)
profile_obj = None
for k, (r, deg) in enumerate(layout):
    a = math.radians(deg)
    m = at(ENGINES_X + PIVOT_X, r * math.cos(a), r * math.sin(a))
    e = obj(f"Booster Raptor {k + 1:02d}", cluster_mesh, c, m, root)
    e["ksa_cluster_ring"] = "centre" if k < 3 else "inner" if k < 13 else "outer"
    mod = e.modifiers.new("KSA Revolve", 'NODES')
    mod.node_group = src_mod.node_group
    if profile_obj is None:
        profile_obj = obj("Booster Raptor profile", profile_data, c, m, e)
        profile_obj["ksa_steps"] = 16
    for name in ("Mode", "UV Offset", "UV Scale", "Material", "V Length"):
        set_in(mod, name, get_in(src_mod, name))
    set_in(mod, "Profile", profile_obj)
    set_in(mod, "Steps", 16)

bpy.context.view_layer.update()
dg = bpy.context.evaluated_depsgraph_get()
counts = {}
for o in top.all_objects:
    if o.type == 'MESH':
        ev = o.evaluated_get(dg)
        me = ev.to_mesh()
        me.calc_loop_triangles()
        counts[o.data.name] = (counts.get(o.data.name, (0, 0))[0] + 1, len(me.loop_triangles))
        ev.to_mesh_clear()
for name, (n, tris) in sorted(counts.items()):
    log(f"{name}: {tris} triangles x {n}")
log(f"total placed: {sum(n * t for n, t in counts.values() if True)} triangles (grid fin copies included)")
bpy.ops.wm.save_mainfile()
log("saved " + bpy.data.filepath)
