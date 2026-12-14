"""Shared spec and helpers for the Starbase launch tower (KSAStarbase): Pad A's tower (OLIT-1) with its
chopsticks, the ship quick-disconnect arm and the orbital launch mount, at real scale.

Every component script (tower.py, chopsticks.py, mount.py, qd_arm.py) builds from the numbers in SPEC and
with the helpers here, so the pieces meet: the carriage rides the tower's rails, the arms hinge on the
carriage, the booster sits on the mount.

World frame (Blender): metres, +Z up, origin = the launch mount's centre at grade (KSA's stock landmark
"Starbase OLM A" sits there). The tower stands 32 m to -X of it, turned 45 deg so a CORNER faces the mount
(the real tower does: the carriage wraps that corner). +Y is the arms' port side... see SPEC["frame"].

Materials: give faces a palette material with mat("<swatch>"); the exporter maps each swatch onto one
small palette texture, so no UVs are needed here.

Colliders: collider("Box", ...) etc. make KSA collider markers (_ColPrim_*), parented to the object they
belong to: parented to a moving subpart they move with it.

Moving subparts carry their actuator in custom properties (actuator(...)); the exporter writes them out
for the mod's KSAStarbase.dll (src/KSAStarbase), which poses them in flight.
"""
import math

import bmesh
import bpy
from mathutils import Matrix, Vector

STEM = "KSAStarbase"                     # the vehicle parts: the tower and the launch mount
PAD_STEM = "KSAStarbasePad"              # the floodlights: a static object (launch pad prefab), its own glb set
SUB = STEM + "_Subpart_"

# --------------------------------------------------------------------------------------------------------
# The numbers. Sources and confidence: tools/blender/starbase/SPEC.md (from the 2026-11-27 research).
# --------------------------------------------------------------------------------------------------------
SPEC = {
    "frame": "origin = OLM centre at grade, +Z up, tower centre at -X; a tower corner points at +X (the mount)",

    # Tower (OLIT-1, Starbase Pad A)
    "tower_centre": (-32.0, 0.0),        # 32 m from the mount, due west on the real site
    "tower_side": 12.2,                  # outer faces of the corner columns, square plan
    "tower_column": 1.7,                 # corner column box section
    "tower_steel_top": 143.0,            # roof steel
    "tower_roof_base": 137.0,            # the crown/roof section 137..143 (cantilevers over the front corner)
    "tower_mast_top": 151.0,             # lightning mast tip (2023-24 photos: 7-12 m above the roof)
    "tower_module_height": 18.0,         # prefabricated modules
    "tower_base_height": 32.0,           # concrete base + first steel (two sections) up to here
    "tower_bay": 6.0,                    # bracing bay (3 per module)
    "tower_sections": 9,

    # Carriage and chopsticks (the original Pad A arms, Flights 1-11)
    "hinge_x": -21.5,                    # both arm hinges: 1.9 m outboard of the front corner
    "hinge_y": 0.35,                     # hinges at y = +/-0.35 (0.7 m apart), vertical axes
    "hinge_to_booster": 21.5,            # hinge -> booster axis
    "arm_length": 35.0,                  # hinge to tip (36 m tip to tower); tips 13.5 m past the booster axis
    "arm_root_splay": 9.5,               # triangular root frame: hinge -> start of the straight catch beam (along x)
    "arm_beam_width": 3.9,               # straight catch beam, plan width
                                         # (no "arm_gap_parked": chopsticks.py's rail_face_closed builds the beams
                                         #   parallel and snug on the 9 m ship at yaw 0, a 9.2 m inner gap)
    "arm_depth_root": 7.0,               # truss depth at the root
    "carriage_rest_z": 120.0,            # park (modelled) datum, the top of the catch rails: above the ship QD arm
                                         #   (~83-96 m) as in fullstack.jpg, so it can stay out while the arms park
    "carriage_min_z": 35.0,              # travel of the datum: below 35 the stabilizers meet the mount table
    "carriage_max_z": 129.0,             # above ~130 the carriage meets the crown overhang
    "carriage_height": 24.6,             # carriage structure, datum -17.0 .. +7.6 (chopsticks.py)
    "arm_yaw_min": -2.0,                 # deg, closing (+ opens): SPEC's guess for the old wide beams; the model's
                                         #   limits are chopsticks.py's (ARM_YAW_MIN and the DLL's pair rule)
    "arm_yaw_max": 60.0,

    # Ship quick-disconnect arm
    "qd_arm_z": 91.0,                    # ~ the booster top on the mount (20 + 71)
    "qd_arm_length": 29.8,               # hinge to plate face (qd_arm.py)
    "qd_arm_swing": 80.0,                # deg: below 75 retracted, the starboard arm can hit it

    # Orbital launch mount (Pad A)
    "olm_deck_z": 20.0,                  # top of the ring (FAA "65 ft")
    "olm_ring_outer_d": 17.0,
    "olm_opening_d": 10.0,
    "olm_table_depth": 5.0,              # deck 20 -> underside 15
    "olm_ring_band": 2.6,                # clad outer band
    "olm_legs": 6,
    "olm_leg_feet_d": 19.5,              # circle through the feet
    "olm_clamps": 20,
    "booster_seat_z": 20.0,              # booster aft end on the clamps

    # Where the mount and the tower join (the joined vehicle: mount part = root, tower part on it). The two
    # connectors meet at grade just off the tower's front corner (corner column face at x -23.37), facing
    # each other along the tower-mount axis (build_starbase._connect).
    "tower_joint": (-22.5, 0.0, 0.0),

    # The base (a static object at "Starbase OLM A", base.py): no slab any more. The vehicle and the masts stand
    # on the ground itself (EarthStream levels the real Pad A to one height), so the static's top is grade.
    "base_top": 0.0,                     # = the static's SurfaceHeight

    # Floodlight masts (base.py). A static object has no lights of its own: KSAStarbase.dll lights them from
    # mod/KSAStarbaseLights.toml, which holds the same lens positions and aim. Mast foot (x east, y north), m from
    # the mount axis: the old slab's corners, 1.5 m in. Where they stand on the real pad is still to be decided
    # (the SE one is off the levelled pad, on ground about 2 m lower).
    "flood_masts": {"NE": (53.5, 38.5), "NW": (-63.5, 38.5), "SE": (53.5, -38.5), "SW": (-63.5, -38.5)},
    "flood_footing": 3.0,                # footings and mast colliders run this far below grade
    "flood_lens_z": 25.0,                # the lamp bank's centre above grade
    "flood_lens_out": 0.9,               # and out from the mast's axis, toward the tower
    "flood_tilt": 17.0,                  # deg up: between the west (22) and east (12) masts' lines to the aim point

    # Super Heavy (reference only, not exported)
    "booster_d": 9.0,
    "booster_h": 71.0,
    "booster_pin_above_base": 63.0,      # catch pins under the grid fins (photo estimate)
}

# Palette: name -> (base colour sRGB 0..1, roughness, metallic). The exporter turns each into a swatch of
# one palette texture (diffuse + roughness/metal), so a swatch is all a face needs.
PALETTE = {
    "steel_grey":   ((0.55, 0.56, 0.57), 0.55, 1.0),    # tower lattice (light galvanised grey in photos)
    "steel_dark":   ((0.16, 0.17, 0.18), 0.55, 1.0),    # chopsticks, carriage, QD arm (near-black)
    "stainless":    ((0.72, 0.72, 0.71), 0.35, 1.0),    # OLM cladding, BQD, tower base cladding
    "concrete":     ((0.62, 0.60, 0.56), 0.90, 0.0),
    "black":        ((0.04, 0.04, 0.04), 0.70, 0.0),    # rubber pads, cables, shadows in grating
    "white":        ((0.85, 0.85, 0.83), 0.60, 0.0),
    "yellow":       ((0.85, 0.65, 0.10), 0.55, 0.0),    # safety rails, hydraulic ram covers
    "grating":      ((0.30, 0.31, 0.32), 0.70, 1.0),    # floor grating / walkways
    "ref":          ((0.80, 0.30, 0.20), 0.50, 0.0),    # reference-only objects
    "lamp":         ((0.95, 0.95, 0.93), 0.40, 0.0),    # floodlight lenses (white: their glow light shows on them)
}


def mat(name):
    """The palette material for a swatch (created on first use)."""
    if name not in PALETTE:
        raise KeyError(f"no palette swatch {name!r}; have {sorted(PALETTE)}")
    mname = STEM + "_" + name
    m = bpy.data.materials.get(mname)
    if m is None:
        rgb, rough, metal = PALETTE[name]
        m = bpy.data.materials.new(mname)
        m.use_nodes = True
        bsdf = m.node_tree.nodes.get("Principled BSDF")
        lin = tuple(c ** 2.2 for c in rgb)
        bsdf.inputs["Base Color"].default_value = (*lin, 1.0)
        bsdf.inputs["Roughness"].default_value = rough
        bsdf.inputs["Metallic"].default_value = metal
        m.diffuse_color = (*lin, 1.0)                      # workbench/solid view
        m["ksa_swatch"] = name
    return m


# --------------------------------------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------------------------------------
def v(*a):
    return Vector(a[0] if len(a) == 1 else a)


def frame_from(axis, up_hint=(0, 0, 1)):
    """A rotation whose local Z is `axis` and local Y is as close to `up_hint` as possible (for beams)."""
    z = Vector(axis).normalized()
    up = Vector(up_hint)
    if abs(z.dot(up.normalized())) > 0.999:
        up = Vector((1, 0, 0)) if abs(z.x) < 0.9 else Vector((0, 1, 0))
    x = up.cross(z).normalized()
    y = z.cross(x).normalized()
    return Matrix((x, y, z)).transposed()


class MeshBuilder:
    """Accumulates primitives into one bmesh, with per-face palette materials, then makes an object.

        mb = MeshBuilder()
        mb.beam((0,0,0), (0,0,10), 0.4, 0.4, mat="steel_grey")
        obj = mb.to_object("KSAStarbase_Subpart_TowerModule", "Tower module", coll, parent=root)
    """

    def __init__(self):
        self.bm = bmesh.new()
        self.mats = []

    def _mi(self, name):
        if name not in self.mats:
            self.mats.append(name)
        return self.mats.index(name)

    def _faces(self, verts, faces, mat_name, smooth=False):
        bv = [self.bm.verts.new(p) for p in verts]
        mi = self._mi(mat_name)
        out = []
        for f in faces:
            try:
                face = self.bm.faces.new([bv[i] for i in f])
            except ValueError:
                continue
            face.material_index = mi
            face.smooth = smooth
            out.append(face)
        return out

    # -- boxes -------------------------------------------------------------------------------------------
    def box(self, center, size, rot=None, mat="steel_grey"):
        """Axis box `size` (sx, sy, sz) at `center`, turned by `rot` (3x3 Matrix or None)."""
        c = Vector(center)
        sx, sy, sz = (s * 0.5 for s in size)
        r = rot if rot is not None else Matrix.Identity(3)
        corners = [Vector((x, y, z)) for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)]
        pts = [c + r @ p for p in corners]
        faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
        return self._faces(pts, faces, mat)

    def beam(self, p0, p1, w, h, up=(0, 0, 1), mat="steel_grey", extend=0.0):
        """A rectangular member from p0 to p1: w across (local X), h deep (local Y, toward `up`)."""
        a, b = Vector(p0), Vector(p1)
        d = b - a
        L = d.length
        if L < 1e-6:
            return []
        r = frame_from(d, up)
        mid = (a + b) * 0.5
        return self.box(mid, (w, h, L + 2 * extend), r, mat)

    def ibeam(self, p0, p1, w, h, tf=None, tw=None, up=(0, 0, 1), mat="steel_grey"):
        """An I-section member: flanges w wide at +/-h/2 (toward `up`), web between."""
        a, b = Vector(p0), Vector(p1)
        d = b - a
        L = d.length
        if L < 1e-6:
            return []
        tf = tf or max(0.04, h * 0.08)
        tw = tw or max(0.03, w * 0.08)
        r = frame_from(d, up)
        mid = (a + b) * 0.5
        out = []
        for s in (-1, 1):
            out += self.box(mid + r @ Vector((0, s * (h - tf) * 0.5, 0)), (w, tf, L), r, mat)
        out += self.box(mid, (tw, h - 2 * tf, L), r, mat)
        return out

    # -- round things ------------------------------------------------------------------------------------
    def tube(self, p0, p1, r0, r1=None, seg=12, mat="steel_grey", caps=True, smooth=True):
        """A cylinder (or frustum r0 -> r1) from p0 to p1."""
        r1 = r0 if r1 is None else r1
        a, b = Vector(p0), Vector(p1)
        d = b - a
        if d.length < 1e-6:
            return []
        R = frame_from(d)
        pts = []
        for k, (c, r) in enumerate(((a, r0), (b, r1))):
            for i in range(seg):
                t = 2 * math.pi * i / seg
                pts.append(c + R @ Vector((r * math.cos(t), r * math.sin(t), 0)))
        faces = [(i, (i + 1) % seg, seg + (i + 1) % seg, seg + i) for i in range(seg)]
        if caps:
            faces.append(tuple(reversed(range(seg))))
            faces.append(tuple(range(seg, 2 * seg)))
        return self._faces(pts, faces, mat, smooth=smooth)

    def annulus(self, center, r_in, r_out, z0, z1, seg=48, mat="stainless", a0=0.0, a1=2 * math.pi, smooth=True):
        """A thick ring (or a sector of one, a0..a1 radians) about the vertical axis through `center`."""
        cx, cy = center[0], center[1]
        full = abs((a1 - a0) - 2 * math.pi) < 1e-9
        n = seg if full else seg + 1
        pts = []
        for z in (z0, z1):
            for r in (r_in, r_out):
                for i in range(n):
                    t = a0 + (a1 - a0) * i / seg
                    pts.append(Vector((cx + r * math.cos(t), cy + r * math.sin(t), z)))
        # index: layer (z) * 2n + radius * n + i
        def ix(zl, rl, i):
            return zl * 2 * n + rl * n + (i % n)
        faces = []
        m = seg
        for i in range(m):
            j = i + 1
            faces.append((ix(0, 1, i), ix(0, 1, j), ix(1, 1, j), ix(1, 1, i)))     # outer wall
            faces.append((ix(0, 0, j), ix(0, 0, i), ix(1, 0, i), ix(1, 0, j)))     # inner wall
            faces.append((ix(1, 0, i), ix(1, 1, i), ix(1, 1, j), ix(1, 0, j)))     # top
            faces.append((ix(0, 0, j), ix(0, 1, j), ix(0, 1, i), ix(0, 0, i)))     # bottom
        if not full:
            for i, flip in ((0, False), (seg, True)):
                f = (ix(0, 0, i), ix(0, 1, i), ix(1, 1, i), ix(1, 0, i))
                faces.append(tuple(reversed(f)) if flip else f)
        return self._faces(pts, faces, mat, smooth=smooth)

    def prism(self, outline, z0, z1, mat="concrete"):
        """A vertical prism over a convex/simple 2-D outline (list of (x, y), counter-clockwise)."""
        n = len(outline)
        pts = [Vector((x, y, z0)) for x, y in outline] + [Vector((x, y, z1)) for x, y in outline]
        faces = [tuple(reversed(range(n))), tuple(range(n, 2 * n))]
        faces += [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
        return self._faces(pts, faces, mat)

    def loft(self, sections, mat="stainless", closed=True, caps=True, smooth=False):
        """Faces between successive equal-length point loops (lists of 3-D points)."""
        n = len(sections[0])
        pts = [Vector(p) for s in sections for p in s]
        faces = []
        span = n if closed else n - 1
        for k in range(len(sections) - 1):
            for i in range(span):
                j = (i + 1) % n
                faces.append((k * n + i, k * n + j, (k + 1) * n + j, (k + 1) * n + i))
        if caps and closed:
            faces.append(tuple(reversed(range(n))))
            last = (len(sections) - 1) * n
            faces.append(tuple(range(last, last + n)))
        return self._faces(pts, faces, mat, smooth=smooth)

    # -- output ------------------------------------------------------------------------------------------
    def transform(self, matrix4):
        bmesh.ops.transform(self.bm, matrix=matrix4, verts=self.bm.verts)

    def to_object(self, mesh_name, obj_name, collection, parent=None, origin=None):
        """Make the object. `mesh_name` is the KSA subpart id for exported meshes (SUB + "<Id>").
        `origin` (world point): the object's origin (a moving subpart's pivot); geometry stays put."""
        bmesh.ops.recalc_face_normals(self.bm, faces=self.bm.faces)
        me = bpy.data.meshes.new(mesh_name)
        self.bm.to_mesh(me)
        self.bm.free()
        for name in self.mats:
            me.materials.append(mat(name))
        ob = bpy.data.objects.new(obj_name, me)
        collection.objects.link(ob)
        if origin is not None:
            o = Vector(origin)
            me.transform(Matrix.Translation(-o))
            ob.location = o
        if parent is not None:
            # ob.matrix_world is stale until a depsgraph update, so parent through the basis: with the inverse
            # set to the parent's world matrix, world = basis (origin at `origin`, or the world origin).
            ob.parent = parent
            ob.matrix_parent_inverse = parent.matrix_world.inverted()
        return ob


# --------------------------------------------------------------------------------------------------------
# Parts, colliders, actuators
# --------------------------------------------------------------------------------------------------------
# KSA's part frame has +X up (the stack axis). A part root's local +X is world +Z here.
PART_ROT = Matrix.Rotation(math.radians(-90.0), 4, 'Y')
# The scene's +X is east and +Y north (the real site: tower west of the mount). A launched vehicle's frame is
# +X up, +Y east, +Z north, and a static object's the same. The glTF export (export_yup) maps a part-frame point
# (x, y, z) to (x, z, -y), so a part root of PART_ROT alone would put Blender +X at KSA -Y (west). Yawing the
# root 180 deg about up puts Blender (x, y, z) at KSA (z, x, y): east stays east, north stays north.
ROOT_ROT = Matrix.Rotation(math.pi, 4, 'Z') @ PART_ROT


def collection(name, parent=None):
    c = bpy.data.collections.get(name) or bpy.data.collections.new(name)
    p = parent or bpy.context.scene.collection
    if c.name not in [x.name for x in p.children]:
        p.children.link(c)
    return c


def part_root(part_id, name, coll, location=(0, 0, 0)):
    """The part's root empty: custom property ksa_part = prefab id (KSAStarbase_Prefab_<Name>A).
    Its world matrix (local +X up) is the KSA part frame."""
    e = bpy.data.objects.new(name, None)
    e.empty_display_type = 'ARROWS'
    e.empty_display_size = 4.0
    e.matrix_world = Matrix.Translation(Vector(location)) @ ROOT_ROT
    e["ksa_part"] = part_id
    e.lock_location = e.lock_rotation = (True, True, True)
    coll.objects.link(e)
    return e


def static_root(object_id, name, coll, location=(0, 0, 0)):
    """A static object's root empty (a launch pad prefab, KSAStarbasePad_Prefab_<Name>A): custom property
    ksa_static = prefab id. Same frame as a part root (+X up, +Y east, +Z north); its origin is the landmark."""
    e = part_root(object_id, name, coll, location)
    del e["ksa_part"]
    e["ksa_static"] = object_id
    return e


def collider(kind, name, parent, center, size, rot=None):
    """A KSA collider marker: kind Box | Cylinder | Sphere | Capsule. size = full (x, y, z) lengths;
    a Cylinder's axis is its local Y (KSA/Bepu), radius = size[0]/2 (keep size[0] == size[2]).
    Parent it to the subpart it belongs to (it moves with it) or to the part root."""
    e = bpy.data.objects.new(f"_ColPrim_{kind}{name}", None)
    e.empty_display_type = 'CUBE' if kind == 'Box' else 'SPHERE' if kind == 'Sphere' else 'CUBE'
    e.empty_display_size = 0.5
    r = rot.to_4x4() if rot is not None else Matrix.Identity(4)
    size = tuple(size)
    if kind in ("Cylinder", "Capsule"):
        # The glTF export (export_yup) swaps every node's local Y and Z, scale included, so the empty itself
        # carries the axis on its local Z: the converter then reads (d, length, d) about local Y, as Bepu
        # wants (it skips a cylinder whose X and Z scales differ).
        r = r @ Matrix.Rotation(math.radians(-90.0), 4, 'X')
        size = (size[0], size[2], size[1])
    e.matrix_world = Matrix.Translation(Vector(center)) @ r @ Matrix.Diagonal((*size, 1.0))
    (parent.users_collection[0] if parent else bpy.context.scene.collection).objects.link(e)
    if parent is not None:
        w = e.matrix_world.copy()
        e.parent = parent
        e.matrix_parent_inverse = parent.matrix_world.inverted()
        e.matrix_world = w
    e.hide_render = True
    e.display_type = 'WIRE'
    return e


# The glTF export (export_yup) turns every node's frame by A: (x, y, z) -> (x, z, -y), its local axes too, and
# a part root's frame is ROOT_ROT; so a marker whose world rotation is R shows in KSA as
# A @ ROOT_ROT^-1 @ R @ A^-1. Its inverse below gives the world rotation for a wanted KSA rotation.
GLTF_A = Matrix(((1, 0, 0), (0, 0, 1), (0, -1, 0)))


def ksa_axes(x, y, z):
    """A 3x3 rotation whose columns are the KSA part-frame axes x, y, z (KSA +X up, +Y east, +Z north)."""
    return Matrix((x, y, z)).transposed()


def connector(name, root, at, ksa_rot, size=1.0):
    """A KSA connector marker (_connector<name>) on a part root, at world point `at`, whose KSA rotation in the
    part frame is `ksa_rot` (3x3, columns = the connector's X, Y, Z in KSA part axes; the editor mates two
    connectors with their X axes opposed and their Z axes equal, VehicleEditor.ComputeMatedConnectorRotation).
    `size` is its Scale (the editor's node size). The part root's world rotation must be ROOT_ROT."""
    e = bpy.data.objects.new("_connector" + name, None)
    e.empty_display_type = 'ARROWS'
    e.empty_display_size = 2.0
    rot = ROOT_ROT.to_3x3() @ GLTF_A.inverted() @ ksa_rot @ GLTF_A
    e.matrix_world = Matrix.Translation(Vector(at)) @ rot.to_4x4() @ Matrix.Diagonal((size, size, size, 1.0))
    root.users_collection[0].objects.link(e)
    w = e.matrix_world.copy()
    e.parent = root
    e.matrix_parent_inverse = root.matrix_world.inverted()
    e.matrix_world = w
    e.hide_render = True
    return e


def beam_collider(name, parent, p0, p1, w, h, up=(0, 0, 1)):
    """A box collider along a member from p0 to p1 (w x h cross-section)."""
    a, b = Vector(p0), Vector(p1)
    r = frame_from(b - a, up)
    return collider("Box", name, parent, (a + b) * 0.5, (w, h, (b - a).length), r)


def actuator(obj, kind, axis, lo, hi, rate, pivot=None, rides=None, rest=0.0, returns=False):
    """Mark a moving subpart. kind 'translate' (metres along `axis`) or 'hinge' (degrees about `axis`,
    right-handed, through `pivot` = the object's origin by default). `rides` = the object it moves with
    (the arms ride the carriage). lo/hi: travel relative to the modelled pose; rate per second. `returns`: it goes
    back to rest by itself whenever nothing drives it (the arms' rail caps, which the catch poses under the pins)."""
    obj["ksa_actuator"] = kind
    obj["ksa_axis"] = list(Vector(axis).normalized())
    obj["ksa_min"] = float(lo)
    obj["ksa_max"] = float(hi)
    obj["ksa_rate"] = float(rate)
    obj["ksa_rest"] = float(rest)
    obj["ksa_pivot"] = list(Vector(pivot) if pivot is not None else obj.matrix_world.translation)
    if rides is not None:
        obj["ksa_rides"] = rides.name
    if returns:
        obj["ksa_returns"] = True


def reference(name, coll, builder_fn):
    """A reference-only object (not exported): builder_fn(MeshBuilder)."""
    mb = MeshBuilder()
    builder_fn(mb)
    ob = mb.to_object(name, name, coll)
    ob["ksa_reference"] = True
    return ob


def tower_xf():
    """Tower-local -> world: tower-local axes run along the square's faces (u, w), origin at the tower
    centre at grade. The tower is turned 45 deg so the corner (+u, +w) points at +X, the mount."""
    cx, cy = SPEC["tower_centre"]
    return Matrix.Translation((cx, cy, 0)) @ Matrix.Rotation(math.radians(-45.0), 4, 'Z')


def to_world_tower(p):
    return tower_xf() @ Vector(p)
