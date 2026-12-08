"""The payload-bay nose: the Starship nose with Shuttle-style payload doors on the lee side.

Run inside Blender with model/KSAStarship.blend open (the MCP or the Text editor):
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/payload_bay.py").read(), ns); ns["build"]()
or headless (saves the .blend):
    blender -b model/KSAStarship.blend --python tools/blender/payload_bay.py -- --save

It builds the part KSAStarship_Prefab_NoseBayA in its own collection, "Nose bay", beside the ship (as the stretch
tank is), from the nose as it stands. Re-run it after editing the nose (its profile, RCS ports, catch pin): it
rebuilds everything it made and touches nothing else.

  * Identical to the nose outside: the shell is the Nose shell's own evaluated surface (its UVs, so the baked Nose
    texture set), with the doors cut out of it. The RCS ports, the catch pin and its pin colliders, the bottom
    connector are copies of the nose's; the export also gives the part the nose's heat shield and forward flap hard
    points (ksa_variant_of on the root).
  * Doors: two a side, Shuttle style, from the nose's base up to DOOR_TOP, just below the forward RCS ports. Each
    side's doors hinge on the line HINGE_DEG off the lee centreline (just above the heat shield, whose edge reaches
    about 23 deg above the beam round the catch pin) and meet the other side's on the centreline. The split at
    DOOR_SPLIT, a ring weld, puts the aft pair on the barrel (hinge axis along the ship) and the forward pair on the
    taper (hinge axis along its hinge edge's chord), as the Shuttle's doors were in segments. A door is two subparts:
    its outer skin (Nose texture set) and its inside (skin, rims, stringers, frames; NoseBayInterior), both in the part
    frame, closed. "Bay hinge ..." empties hold each door's hinge (X along the axis) and its subparts, for a door
    actuator; nothing moves them in game yet.
  * Inside, one subpart (NoseBayInterior, a flat steel set: init_textures.py fills it): the skin's inside, the rims
    round the opening, the floor, the frames on the ring welds and the stringers on the procedural steel's stringer
    lines (72 round, every 5 deg), a sill longeron along each hinge, and the header.
  * The header: a HEADER_R sphere at HEADER_X, where the nose's HeaderTank is (KSAStarshipGameData.xml): all the
    part's propellant, methalox, is in it. Six struts to the skin.
  * Colliders: a convex hull over the bay (the nose above DOOR_TOP) and convex slabs round the bay's wall and doors,
    hollow inside, so a payload let go in the bay is clear of the ship. Hidden in the viewport (monitor icon).
  * Payload mounts: _connectorPayloadBase on the floor, up the axis, and _connectorPayloadLee on the windward wall at
    mid-bay, facing the lee side, so a payload on it deploys straight out through the doors. Both are decouplers.
"""
import math
import sys

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

STEM = "KSAStarship"
PART_ID = STEM + "_Prefab_NoseBayA"
NOSE_PID = STEM + "_Prefab_NoseA"
SUB = STEM + "_Subpart_"

COLL = "Nose bay"
ROOT = "Nose bay"
FRAME = "Nose bay hull frame"          # the Body's place for the bay, so the procedural steel preview lines up
NOSE_ROOT = "Nose"
NOSE_SHELL = "Nose shell"
AT = Vector((16.5, 0.0, 30.0))         # the root, beside the ship's nose

HINGE_DEG = 65.0       # the hinge line, degrees off the lee centreline (a stringer line)
DOOR_SPLIT = 5.43      # nose x of the ring weld between the aft and forward doors
DOOR_TOP = 10.75       # nose x of the doors' top edge: the tall ring's top weld, 0.95 m under the forward RCS ports
SKIN = 0.04            # skin thickness drawn at the opening's edges (m)
WELDS = (1.77, 3.60, 5.43, 10.75)      # nose x of the ring welds in the bay (the steel's rings: 16.44 + 1.83 k, then the tall ring)
STRINGER_STEP = 5.0    # deg: the steel's 72 stringers
STRINGER = (0.03, 0.06)                # width, depth (m)
FRAME_SEC = (0.05, 0.12)               # width along the hull, depth (m)
LONGERON = (0.08, 0.10)
HEADER_X, HEADER_R = 15.0, 1.6
WALL_SLABS, WALL_THICK = 10, 0.30
DOOR_SLABS, DOOR_THICK = 3, 0.25     # box colliders round each door: slabs across it ...
DOOR_ROWS = {"Aft": 1, "Forward": 2}  # ... and rows along it (the forward doors follow the taper)
PAYLOAD_SIZE = 4.0     # the mounts' size (m)
OPEN_DEG = 120.0       # how far the doors open: the forward pair reach the stowed forward flaps past about 130 deg
DOOR_RATE = 6.0        # deg/s, so a door takes 20 s to open (KSAStarbase.dll's door window moves them)

SHELL_MAT = STEM + "_NoseBay"          # a copy of KSAStarship_Nose (texture set Nose): its preview reads the bay's frame
INT_MAT = STEM + "_NoseBayInterior"
INT_SET, INT_SIZE = "NoseBayInterior", 512
INT_DIFFUSE_SRGB = (150, 152, 156)     # bare steel
INT_PBR = (1.0, 0.45, 1.0)             # AO, roughness, metal

SIDES = {"Port": -1.0, "Starboard": 1.0}   # sign of Blender z (port -Z, starboard +Z); the lee side is +Y
SEGMENTS = {"Aft": (0.0, DOOR_SPLIT), "Forward": (DOOR_SPLIT, DOOR_TOP)}


def log(msg):
    print("[bay] " + msg)


# ---------------------------------------------------------------------------------------------- the nose's shape

def nose_shell_mesh():
    """The Nose shell as it evaluates, in the nose's frame (the shell sits on the nose's root)."""
    shell = bpy.data.objects[NOSE_SHELL]
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(shell.evaluated_get(dg))
    me.transform(bpy.data.objects[NOSE_ROOT].matrix_world.inverted() @ shell.matrix_world)
    return me


class Profile:
    """The nose's radius along its axis, from the shell's vertices."""
    def __init__(self, me):
        best = {}
        for v in me.vertices:
            x = round(v.co.x, 4)
            best[x] = max(best.get(x, 0.0), math.hypot(v.co.y, v.co.z))
        self.x = np.array(sorted(best))
        self.r = np.array([best[x] for x in self.x])
        full = self.r.max()
        self.taper_x = float(next(x for x, r in zip(self.x, self.r) if x > 0.01 and r < full - 1e-3))
        self.taper_x = float(self.x[np.searchsorted(self.x, self.taper_x) - 1])

    def __call__(self, x):
        return float(np.interp(x, self.x, self.r))

    def slope(self, x, h=0.02):
        return (self(x + h) - self(x - h)) / (2 * h)

    def point(self, x, phi, inset=0.0):
        """The skin at nose x, phi degrees off the lee centreline (+Z starboard), inset along the inward normal."""
        p = math.radians(phi)
        out = self.normal(x, phi)
        r = self(x)
        return Vector((x, r * math.cos(p), r * math.sin(p))) - out * inset

    def normal(self, x, phi):
        p = math.radians(phi)
        n = Vector((-self.slope(x), math.cos(p), math.sin(p)))
        return n.normalized()

    def along(self, x):
        """Unit tangent up the hull in the plane phi = 0 (its y, z scale with cos, sin phi)."""
        return Vector((1.0, self.slope(x), 0.0)).normalized()

    def xs(self, x0, x1, step=0.4):
        """Samples from x0 to x1: the ends, the taper's start, and every step along the taper."""
        pts = {round(x0, 5), round(x1, 5)}
        if x0 < self.taper_x < x1:
            pts.add(round(self.taper_x, 5))
        x = max(x0, self.taper_x) + step
        while x < x1:
            pts.add(round(x, 5))
            x += step
        return sorted(pts)


def phi_of(c):
    return math.degrees(math.atan2(c.z, c.y))


def door_of(face):
    """Which door a face of the shell belongs to, or None (the shell). A face's centre decides."""
    c = face.calc_center_median()
    if abs(face.normal.x) > 0.9 and c.x < 0.01:          # the base cap
        return None
    phi = phi_of(c)
    if not (0.0 < c.x < DOOR_TOP and abs(phi) < HINGE_DEG):
        return None
    return ("Aft" if c.x < DOOR_SPLIT else "Forward") + ("Starboard" if phi > 0 else "Port")


def cut_shell(me):
    """The shell with edges on every door boundary: the centreline, both hinge lines, the split and the top."""
    bm = bmesh.new()
    bm.from_mesh(me)
    planes = [((0, 0, 0), (0, 0, 1))]
    for phi in (HINGE_DEG, -HINGE_DEG):
        p = math.radians(phi)
        planes.append(((0, 0, 0), (0, -math.sin(p), math.cos(p))))
    planes += [((DOOR_SPLIT, 0, 0), (1, 0, 0)), ((DOOR_TOP, 0, 0), (1, 0, 0))]
    for co, no in planes:
        geom = bm.verts[:] + bm.edges[:] + bm.faces[:]
        bmesh.ops.bisect_plane(bm, geom=geom, dist=1e-6, plane_co=co, plane_no=no)
    out = me.copy()
    bm.to_mesh(out)
    bm.free()
    return out


def keep_faces(me, keep, name):
    """A copy of me with only the faces keep(face) says, as a mesh named name."""
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.normal_update()
    bmesh.ops.delete(bm, geom=[f for f in bm.faces if not keep(f)], context='FACES')
    out = new_mesh(name)
    bm.to_mesh(out)
    bm.free()
    for m in me.materials:
        out.materials.append(m)
    return out


def new_mesh(name):
    old = bpy.data.meshes.get(name)
    if old is not None:
        old.name = name + "~old"
    return bpy.data.meshes.new(name)


# ---------------------------------------------------------------------------------------------- inside geometry

def inner_skin(bm, me, thickness):
    """Into bm: me's inside, thickness in from it and facing in, and a rim round each of its open edges."""
    src = bmesh.new()
    src.from_mesh(me)
    bmesh.ops.remove_doubles(src, verts=src.verts[:], dist=5e-4)
    src.normal_update()
    outer, inner = {}, {}
    for v in src.verts:
        outer[v] = bm.verts.new(v.co)
        inner[v] = bm.verts.new(v.co - v.normal * thickness)
    for f in src.faces:
        bm.faces.new([inner[l.vert] for l in reversed(f.loops)])
    rims = 0
    for e in src.edges:
        if not e.is_boundary:
            continue
        f = e.link_faces[0]
        lp = next(l for l in f.loops if l.edge == e)
        a, b = lp.vert, lp.link_loop_next.vert
        bm.faces.new([outer[b], outer[a], inner[a], inner[b]])
        rims += 1
    for v in [v for v in outer.values() if not v.link_faces]:
        bm.verts.remove(v)
    src.free()
    return rims


def box_sweep(bm, path, side, inward, w, h):
    """A closed box of width w (along side) and depth h (along inward) down the path, its outer face on the path."""
    rings = []
    for p, s, n in zip(path, side, inward):
        a, b = p - s * (w / 2), p + s * (w / 2)
        rings.append([bm.verts.new(a), bm.verts.new(b), bm.verts.new(b + n * h), bm.verts.new(a + n * h)])
    faces = []
    for r0, r1 in zip(rings, rings[1:]):
        for k in range(4):
            faces.append(bm.faces.new([r0[k], r0[(k + 1) % 4], r1[(k + 1) % 4], r1[k]]))
    faces.append(bm.faces.new(rings[0][::-1]))
    faces.append(bm.faces.new(rings[-1]))
    bmesh.ops.recalc_face_normals(bm, faces=faces)


def stringer(bm, prof, phi, x0, x1, size=STRINGER):
    p = math.radians(phi)
    side = Vector((0.0, -math.sin(p), math.cos(p)))
    xs = prof.xs(x0, x1)
    box_sweep(bm, [prof.point(x, phi, SKIN) for x in xs], [side] * len(xs),
              [-prof.normal(x, phi) for x in xs], *size)


def frame(bm, prof, x, phi0, phi1, size=FRAME_SEC, step=2.5):
    n = max(2, int(math.ceil(abs(phi1 - phi0) / step)) + 1)
    phis = [phi0 + (phi1 - phi0) * k / (n - 1) for k in range(n)]
    t = prof.along(x)
    sides = [Vector((t.x, t.y * math.cos(math.radians(f)), t.y * math.sin(math.radians(f)))) for f in phis]
    box_sweep(bm, [prof.point(x, f, SKIN) for f in phis], sides, [-prof.normal(x, f) for f in phis], *size)


def header(bm, prof):
    m = Matrix.Translation((HEADER_X, 0.0, 0.0)) @ Matrix.Rotation(math.radians(90), 4, 'Y')
    bmesh.ops.create_uvsphere(bm, u_segments=32, v_segments=16, radius=HEADER_R, matrix=m)
    wall = prof(HEADER_X) - SKIN
    for k in range(6):
        p = math.radians(30 + 60 * k)
        d = Vector((0.0, math.cos(p), math.sin(p)))
        side = Vector((0.0, -math.sin(p), math.cos(p)))
        up = Vector((1.0, 0.0, 0.0))
        path = [Vector((HEADER_X, 0, 0)) + d * (HEADER_R - 0.05) - up * 0.06,
                Vector((HEADER_X, 0, 0)) + d * (wall + 0.01) - up * 0.06]
        box_sweep(bm, path, [side, side], [up, up], 0.12, 0.12)


def box_uvs(bm):
    """A plain projection: the inside's texture set is one flat colour, but glTF tangents want real UVs."""
    bm.normal_update()
    uv = bm.loops.layers.uv.get("UVMap") or bm.loops.layers.uv.new("UVMap")
    for f in bm.faces:
        ax = max(range(3), key=lambda i: abs(f.normal[i]))
        for lp in f.loops:
            c = lp.vert.co
            u, v = ((c.y, c.z), (c.x, c.z), (c.x, c.y))[ax]
            lp[uv].uv = (u * 0.2, v * 0.2)
    bmesh.ops.triangulate(bm, faces=[f for f in bm.faces if len(f.verts) > 4])


def finish(bm, name, mat):
    box_uvs(bm)
    me = new_mesh(name)
    bm.to_mesh(me)
    bm.free()
    me.materials.append(mat)
    for p in me.polygons:
        p.use_smooth = False
    return me


# ---------------------------------------------------------------------------------------------- colliders

def hull_mesh(name, pts):
    bm = bmesh.new()
    for p in pts:
        bm.verts.new(p)
    bmesh.ops.remove_doubles(bm, verts=bm.verts[:], dist=1e-4)
    res = bmesh.ops.convex_hull(bm, input=bm.verts[:], use_existing_faces=False)
    loose = {g for g in res["geom_interior"] + res["geom_unused"] if isinstance(g, bmesh.types.BMVert)}
    bmesh.ops.delete(bm, geom=list(loose), context='VERTS')
    me = new_mesh(name)
    bm.to_mesh(me)
    bm.free()
    for p in me.polygons:
        p.use_smooth = True
    return me


def slab_points(prof, x0, x1, phi0, phi1, thick):
    pts = []
    for x in prof.xs(x0, x1, 0.5):
        r = prof(x)
        for f in (phi0, 0.5 * (phi0 + phi1), phi1):
            p = math.radians(f)
            for rr in (r, r - thick):
                pts.append(Vector((x, rr * math.cos(p), rr * math.sin(p))))
    return pts


def slab_box(prof, x0, x1, phi0, phi1, thick):
    """The box round a slab of the hull, as a box collider empty's matrix (scale = the box's full lengths): along the
    hull line at mid-slab, across the chord, and through the skin. A door's colliders are boxes, not hulls, because
    they ride the door's subpart (export_glb.py puts them under it), and only box colliders are known to work there."""
    pm, xm = 0.5 * (phi0 + phi1), 0.5 * (x0 + x1)
    u = (prof.point(x1, pm) - prof.point(x0, pm)).normalized()
    v = prof.point(xm, phi1) - prof.point(xm, phi0)
    v = (v - u * v.dot(u)).normalized()
    w = u.cross(v)
    pts = slab_points(prof, x0, x1, phi0, phi1, thick)
    lo = [min(p.dot(a) for p in pts) for a in (u, v, w)]
    hi = [max(p.dot(a) for p in pts) for a in (u, v, w)]
    centre = sum((0.5 * (lo[i] + hi[i]) * a for i, a in enumerate((u, v, w))), Vector())
    rot = Matrix((u, v, w)).transposed().to_4x4()
    return Matrix.Translation(centre) @ rot @ Matrix.Diagonal((hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2], 1.0))


# ---------------------------------------------------------------------------------------------- materials

def shell_material(frame_obj, logo):
    mat = bpy.data.materials.get(SHELL_MAT)
    if mat is None:
        mat = bpy.data.materials[STEM + "_Nose"].copy()
        mat.name = SHELL_MAT
    nt = mat.node_tree
    if "SS coords" in nt.nodes:
        nt.nodes["SS coords"].object = frame_obj
    if "SS decal 0 coords" in nt.nodes and logo is not None:
        nt.nodes["SS decal 0 coords"].object = logo
    return mat


def interior_material():
    mat = bpy.data.materials.get(INT_MAT)
    if mat is None:
        mat = bpy.data.materials[STEM + "_SkirtLiner"].copy()        # a plain texture-set material: images -> BSDF
        mat.name = INT_MAT
    for k in [k for k in mat.keys() if k.startswith("ksa_")]:
        del mat[k]
    mat["ksa_texture_set"] = INT_SET
    mat["ksa_texture_size"] = INT_SIZE
    mat["ksa_tile_grid"] = "none"
    mat["ksa_flat_diffuse"] = list(INT_DIFFUSE_SRGB)
    mat["ksa_flat_pbr"] = list(INT_PBR)
    mat.diffuse_color = (*(((c / 255 + 0.055) / 1.055) ** 2.4 for c in INT_DIFFUSE_SRGB), 1.0)
    mat.roughness, mat.metallic = INT_PBR[1], INT_PBR[2]
    for kind in ("Diffuse", "Normal", "PBR"):
        node = mat.node_tree.nodes.get(kind)
        if node is None:
            continue
        name = f"{STEM}_{INT_SET}_{kind}.png"
        img = bpy.data.images.get(name)
        if img is None:
            img = bpy.data.images.new(name, 4, 4)          # file-backed once init_textures.py has written it
            img.source = 'FILE'
            img.filepath = f"//textures\\{name}"
        img.colorspace_settings.name = 'sRGB' if kind == "Diffuse" else 'Non-Color'
        node.image = img
    return mat


# ---------------------------------------------------------------------------------------------- objects

def clear():
    coll = bpy.data.collections.get(COLL)
    if coll is not None:
        for o in list(coll.all_objects):
            data = o.data
            bpy.data.objects.remove(o)
            if isinstance(data, bpy.types.Mesh) and data.users == 0:
                bpy.data.meshes.remove(data)
    for me in [m for m in bpy.data.meshes if m.name.endswith("~old") and m.users == 0]:
        bpy.data.meshes.remove(me)
    return coll


def collection():
    coll = clear()
    if coll is None:
        coll = bpy.data.collections.new(COLL)
        parent = next((c for c in bpy.data.collections if "Stretch tank" in c.children), None)
        (parent.children if parent else bpy.context.scene.collection.children).link(coll)
    return coll


def link(coll, obj, parent):
    coll.objects.link(obj)
    if parent is not None:
        w = obj.matrix_world.copy()
        obj.parent = parent
        obj.matrix_parent_inverse = parent.matrix_world.inverted()
        obj.matrix_world = w
    return obj


def mesh_object(coll, root, name, me):
    o = bpy.data.objects.new(name, me)
    o.matrix_world = root.matrix_world.copy()
    return link(coll, o, root)


def empty(coll, root, name, matrix, display='ARROWS', size=1.0):
    o = bpy.data.objects.new(name, None)
    o.empty_display_type = display
    o.empty_display_size = size
    o.matrix_world = root.matrix_world @ matrix
    return link(coll, o, root)


def copy_from_nose(coll, root, frame_obj, name, **props):
    """A copy of one of the nose's objects (sharing its data), where it sits on the nose. A Mirror across the Body
    (the catch pin's) mirrors across the bay's frame instead."""
    src = bpy.data.objects[name]
    o = src.copy()
    for k, v in props.items():
        o[k] = v
    for m in o.modifiers:
        if m.type == 'MIRROR' and m.mirror_object is not None and m.mirror_object.name == "Body":
            m.mirror_object = frame_obj
    o.parent = None
    o.matrix_world = root.matrix_world @ bpy.data.objects[NOSE_ROOT].matrix_world.inverted() @ src.matrix_world
    link(coll, o, root)
    o.hide_viewport = src.hide_viewport
    return o


def hinge(prof, seg, side):
    """A door's hinge in the nose frame: a point, the axis (unit, up the hull) and the opening sense (+1/-1 about it)."""
    x0, x1 = SEGMENTS[seg]
    phi = HINGE_DEG * SIDES[side]
    a, b = prof.point(x0, phi), prof.point(x1, phi)
    axis = (b - a).normalized()
    # the free edge (centreline) has to swing out over the hinge, away from the axis
    return a, axis, SIDES[side]


def door_pose(prof, seg, side, deg):
    a, axis, sense = hinge(prof, seg, side)
    return Matrix.Translation(a) @ Matrix.Rotation(math.radians(deg * sense), 4, axis) @ Matrix.Translation(-a)


# ---------------------------------------------------------------------------------------------- build

def build():
    if bpy.context.view_layer.objects.active is not None and bpy.context.view_layer.objects.active.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')
    coll = collection()
    nose_root = bpy.data.objects[NOSE_ROOT]

    root = bpy.data.objects.new(ROOT, None)
    root.empty_display_type = nose_root.empty_display_type
    root.empty_display_size = nose_root.empty_display_size
    root.matrix_world = Matrix.Translation(AT)
    root["ksa_part"] = PART_ID
    root["ksa_variant_of"] = NOSE_PID      # export_glb: the nose's heat shield and flap hard points go on this part too
    coll.objects.link(root)
    root.lock_location = root.lock_rotation = root.lock_scale = (True, True, True)

    frame_obj = bpy.data.objects.new(FRAME, None)
    frame_obj.empty_display_size = 0.5
    frame_obj.matrix_world = Matrix.Translation(AT) @ nose_root.matrix_world.inverted()
    link(coll, frame_obj, root)
    logo = None
    if "Logo nose" in bpy.data.objects:
        src = bpy.data.objects["Logo nose"]
        logo = src.copy()
        logo.name = "Logo nose (bay)"
        logo.parent = None
        logo.matrix_world = frame_obj.matrix_world @ src.matrix_world
        link(coll, logo, frame_obj)
    shell_mat = shell_material(frame_obj, logo)
    int_mat = interior_material()

    src = nose_shell_mesh()
    prof = Profile(src)
    log(f"nose: {len(src.polygons)} faces, radius {prof(0):.3f} m, taper from x {prof.taper_x:.3f}, "
        f"radius {prof(DOOR_TOP):.3f} m at the door top, {prof(HEADER_X):.3f} m at the header")
    cut = cut_shell(src)
    bpy.data.meshes.remove(src)
    cut.materials.clear()
    cut.materials.append(shell_mat)

    shell_me = keep_faces(cut, lambda f: door_of(f) is None, SUB + "NoseBay")
    shell = mesh_object(coll, root, "Bay shell", shell_me)
    doors, door_objs = {}, {}
    for seg in SEGMENTS:
        for side in SIDES:
            key = seg + side
            me = keep_faces(cut, lambda f, key=key: door_of(f) == key, SUB + "BayDoor" + key)
            doors[key] = me
            door_objs[key] = mesh_object(coll, root, f"Bay door {seg.lower()} {side.lower()}", me)
    log("shell " + str(len(shell_me.polygons)) + " faces; doors " +
        ", ".join(f"{k} {len(m.polygons)}" for k, m in doors.items()))

    # the inside: skin, rims, floor (the base cap's inside), frames, stringers, sills, header
    bm = bmesh.new()
    rims = inner_skin(bm, shell_me, SKIN)
    wall0, wall1 = HINGE_DEG, 360.0 - HINGE_DEG
    for x in (0.03,) + WELDS:
        frame(bm, prof, x, wall0, wall1)
    for k in range(int(round(360 / STRINGER_STEP))):
        phi = k * STRINGER_STEP
        if wall0 < phi < wall1:
            stringer(bm, prof, phi, 0.0, DOOR_TOP)
    for s in SIDES.values():
        stringer(bm, prof, s * (HINGE_DEG + 0.8), 0.0, DOOR_TOP, LONGERON)
    header(bm, prof)
    interior = finish(bm, SUB + "NoseBayInterior", int_mat)
    mesh_object(coll, root, "Bay interior", interior)
    log(f"interior: {len(interior.polygons)} faces ({rims} rim faces round the opening)")

    for seg, (x0, x1) in SEGMENTS.items():
        for side, s in SIDES.items():
            key = seg + side
            bm = bmesh.new()
            inner_skin(bm, doors[key], SKIN)
            for x in [x for x in (x0 + 0.03,) + WELDS + (x1 - 0.03,) if x0 + 0.02 < x < x1 - 0.02]:
                frame(bm, prof, x, s * 0.6, s * (HINGE_DEG - 0.6))
            for k in range(1, int(HINGE_DEG // STRINGER_STEP) + 1):
                phi = k * STRINGER_STEP
                if phi < HINGE_DEG - 1.0:
                    stringer(bm, prof, s * phi, x0 + 0.03, x1 - 0.03)
            for edge in (0.8, HINGE_DEG - 0.8):
                stringer(bm, prof, s * edge, x0 + 0.03, x1 - 0.03, LONGERON)
            me = finish(bm, SUB + "BayDoor" + key + "Inner", int_mat)
            mesh_object(coll, root, f"Bay door {seg.lower()} {side.lower()} inside", me)
            a, axis, sense = hinge(prof, seg, side)
            rot = Vector((1, 0, 0)).rotation_difference(axis).to_matrix().to_4x4()
            h = empty(coll, root, f"Bay hinge {seg.lower()} {side.lower()}", Matrix.Translation(a) @ rot, 'SINGLE_ARROW',
                      x1 - x0)
            h["ksa_door"] = key
            h["ksa_door_subparts"] = f"{SUB}BayDoor{key},{SUB}BayDoor{key}Inner"
            h["ksa_door_sense"] = sense          # opening is this sign about the axis (X of this empty)
            h["ksa_door_open_deg"] = OPEN_DEG
            h["ksa_door_rate_dps"] = DOOR_RATE
            h["ksa_door_group"] = "Payload bay"

    # colliders, hidden: the nose above the bay, and slabs round the wall and the doors
    cols = []
    top = [Vector(v.co) for v in cut.vertices if v.co.x >= DOOR_TOP - 1e-5]
    cols.append(mesh_object(coll, root, "_ColPrim_HullBayTop", hull_mesh("_ColPrim_HullBayTop", top)))
    sections = [(0.0, prof.taper_x), (prof.taper_x, DOOR_TOP)]
    n = 0
    for k in range(WALL_SLABS):
        f0 = wall0 + (wall1 - wall0) * k / WALL_SLABS
        f1 = wall0 + (wall1 - wall0) * (k + 1) / WALL_SLABS
        for x0, x1 in sections:
            n += 1
            name = f"_ColPrim_HullBayWall{n:02d}"
            cols.append(mesh_object(coll, root, name, hull_mesh(name, slab_points(prof, x0, x1, f0, f1, WALL_THICK))))
    # the doors' own: boxes that ride the door's subpart (ksa_on_subpart: export_glb.py puts them under it in the atlas)
    for seg, (x0, x1) in SEGMENTS.items():
        rows = DOOR_ROWS[seg]
        for side, s in SIDES.items():
            n = 0
            for j in range(rows):
                xa, xb = x0 + (x1 - x0) * j / rows, x0 + (x1 - x0) * (j + 1) / rows
                for k in range(DOOR_SLABS):
                    f0, f1 = s * HINGE_DEG * k / DOOR_SLABS, s * HINGE_DEG * (k + 1) / DOOR_SLABS
                    n += 1
                    box = bpy.data.objects.new(f"_ColPrim_BoxBayDoor{seg}{side}{n}", None)
                    box.empty_display_type, box.empty_display_size = 'CUBE', 0.5     # 0.5: the cube drawn is the box
                    box.matrix_world = root.matrix_world @ slab_box(prof, xa, xb, f0, f1, DOOR_THICK)
                    box["ksa_on_subpart"] = True
                    cols.append(link(coll, box, door_objs[seg + side]))
    for o in cols:
        o.hide_viewport = o.hide_render = True
    bpy.data.meshes.remove(cut)

    # what the nose carries: ports, catch pin and its pin colliders, the bottom connector
    for name in [o.name for o in bpy.data.collections[NOSE_ROOT].objects
                 if o.name.startswith("RCS thruster") or o.name.startswith("_ColPrim_Sphere")]:
        copy_from_nose(coll, root, frame_obj, name)
    copy_from_nose(coll, root, frame_obj, "Catch pin", ksa_join=shell.name)
    bottom = next(o.name for o in bpy.data.collections[NOSE_ROOT].objects if o.name.startswith("_connectorBottom"))
    copy_from_nose(coll, root, frame_obj, bottom)

    # the payload mounts: on the floor up the axis, and on the windward wall at mid-bay facing the lee side
    size = Matrix.Diagonal((PAYLOAD_SIZE,) * 3 + (1.0,))
    empty(coll, root, "_connectorPayloadBase", Matrix.Translation((SKIN + 0.01, 0, 0)) @ size)
    lee_x = 0.5 * DOOR_TOP
    wall_in = prof(lee_x) - WALL_THICK - 0.1
    empty(coll, root, "_connectorPayloadLee",
          Matrix.Translation((lee_x, -wall_in, 0)) @ Matrix.Rotation(math.radians(90), 4, 'Z') @ size)
    log(f"mounts: base at x {SKIN + 0.01:.2f}, lee at x {lee_x:.2f} on the windward wall ({wall_in:.2f} m off the axis)")
    log(f"built {PART_ID} in '{COLL}' at {tuple(AT)}: {len(coll.all_objects)} objects")
    return coll


def pose_doors(deg):
    """Swings every door (outer skin and inside) deg open about its hinge, to look at; 0 closes them.
    Close them before saving: the export takes the doors as they stand."""
    root = bpy.data.objects[ROOT]
    for h in [o for o in bpy.data.collections[COLL].objects if o.get("ksa_door")]:
        local = root.matrix_world.inverted() @ h.matrix_world
        a, axis = local.translation, (local.to_3x3() @ Vector((1, 0, 0))).normalized()
        m = Matrix.Translation(a) @ Matrix.Rotation(math.radians(deg * h["ksa_door_sense"]), 4, axis) @ Matrix.Translation(-a)
        for sid in h["ksa_door_subparts"].split(","):
            for o in bpy.data.collections[COLL].objects:
                if o.type == 'MESH' and o.data.name == sid:
                    o.matrix_world = root.matrix_world @ m
    return deg


if __name__ == "__main__" and bpy.app.background:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    build()
    if "--save" in argv:
        bpy.ops.wm.save_mainfile()
