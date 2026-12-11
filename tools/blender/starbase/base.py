"""The concrete base at "Starbase OLM A": a plain flat apron that stands in for the stock launch pad, for the
launch mount and tower (one vehicle) to stand on. A static object (KSAStarbasePad_Prefab_BaseA, the launch pad
prefab of the landmark, mod/KSAStarbaseLaunchSite.xml), not a part.

Subparts (mesh data names, KSA subpart ids once the pad stem renames them):
    BaseTileA, BaseTileB   one 40 m square of slab top each, six objects in a 3 x 2 grid (A, B alternate, turned
                           in 90 deg steps so the two baked textures do not read as a repeat)
    BaseEdge               the perimeter: a 0.15 m flat kerb, then a slope down into the ground. It has no
                           collider of its own: above grade it is a 0.3 m rise over 0.41 m (a 49 deg slope),
                           and the slab box's vertical 0.3 m edge stands for it; a collider along the slope would
                           be the same 0.3 m obstacle to a wheel or a kitten
    Floodlight             a 26 m lamp mast, four objects: one in each corner, its lamp bank turned to the tower. The mesh
                           is only the fitting; KSAStarbase.dll makes the light (mod/KSAStarbaseLights.toml)

Frame: the base's root sits at -SPEC["base_top"], so its own frame (the static object's: origin = the landmark at
grade, +X up) has grade at 0 and the slab top at base_top, while the scene keeps the slab top at z 0, where the
mount and the tower stand (their lowest colliders are at z 0).

Why this extent (x -65 .. +55 east, y -40 .. +40 north of the mount axis):
  * A launch puts the joined vehicle's centre of mass over the landmark (Vehicle.GetInitialKinematicStateForLocation).
    The tower (8,400 t) stands 32 m west of the mount (4,400 t, KSAStarbaseGameData.xml), so with nothing on the
    mount its axis spawns 32 x 8400 / 12800 = 21 m east of the landmark, and the tower centre 11 m west of it; a
    stack on the mount moves the centre of mass east, so the mount axis lands 0..21 m east. SEAT TOWER then moves
    the vehicle so the mount axis is on the landmark and the tower 32 m west.
  * What must stand on the slab in either place: the mount's deluge plate and its feed lines reach 13 m east and
    18 m north of its axis, so 21 + 13 = 34 m east at most; the tower's base, annex and dead spool reach about
    12 m west and 13 m south of its centre, so 32 + 12 = 44 m west.
  * Margins of 21 m (west, east) and 22 m (north, south) beyond that leave room to drive or park craft beside it.
  * The farthest corner is 76 m from the landmark, inside the stock terrain decal's flat core
    (LaunchSite_Starbase-OLM-A: radius 300 m x (1 - SmoothFactor 0.69) = 93 m), so the ground under the whole slab
    is level (if the decal's Grass/Beach biome filter covers it there, which was not checked in game).
"""
import math

from mathutils import Matrix, Vector


def _tile(sb, half, top):
    """One slab top square, centred on its object's origin (its local z = the slab top, world 0)."""
    mb = sb.MeshBuilder()
    pts = [Vector((-half, -half, top)), Vector((half, -half, top)), Vector((half, half, top)), Vector((-half, half, top))]
    mb._faces(pts, [(0, 1, 2, 3)], "concrete")
    return mb


def _edge(sb, S):
    """The perimeter band, in the scene frame: a flat kerb 0.15 m wide at the slab top, then a slope to
    base_skirt out and (base_top + 0.9) down, below grade."""
    mb = sb.MeshBuilder()
    (x0, x1), (y0, y1) = S["base_x"], S["base_y"]
    top = 0.0
    kerb = 0.15
    out = S["base_skirt"]
    down = -(S["base_top"] + 0.9)
    rings = [(0.0, top), (kerb, top), (out, down)]
    loops = []
    for d, z in rings:
        loops.append([Vector((x0 - d, y0 - d, z)), Vector((x1 + d, y0 - d, z)),
                      Vector((x1 + d, y1 + d, z)), Vector((x0 - d, y1 + d, z))])
    pts = [p for loop in loops for p in loop]
    faces = []
    for k in range(len(loops) - 1):
        for i in range(4):
            j = (i + 1) % 4
            faces.append((k * 4 + i, k * 4 + j, (k + 1) * 4 + j, (k + 1) * 4 + i))
    mb._faces(pts, faces, "concrete")
    return mb


def _face_up(ob):
    """recalc_face_normals cannot tell up from down on an open sheet: make every face of `ob` face up."""
    me = ob.data
    me.update()
    if sum(p.normal.z * p.area for p in me.polygons) < 0.0:
        me.flip_normals()
        me.update()
    return ob


def _floodlight(sb, S):
    """One lamp mast about the world origin, its foot on the slab (z 0) and its lamps facing +X, tilted up."""
    import bmesh
    mb = sb.MeshBuilder()
    h, t = S["flood_lens_z"], math.radians(S["flood_tilt"])
    f, u, s = Vector((math.cos(t), 0, math.sin(t))), Vector((-math.sin(t), 0, math.cos(t))), Vector((0, 1, 0))
    R = Matrix((f, s, u)).transposed()                       # local x out of the lenses, y across, z up the bank
    lens = Vector((S["flood_lens_out"], 0, h))               # the bank's centre, on the lenses' face

    def at(a, b, c):
        return lens + f * a + s * b + u * c

    # footing (through the slab, so it shows no gap), flange, tapered pole, cabinet at the foot
    mb.box((0, 0, -0.1), (1.6, 1.6, 1.2), mat="concrete")
    mb.tube((0, 0, 0.5), (0, 0, 0.56), 0.6, seg=8, mat="steel_grey", smooth=False)
    mb.tube((0, 0, 0.56), (0, 0, h + 1.2), 0.36, 0.17, seg=8, mat="steel_grey", smooth=False)
    mb.box((-0.55, 0, 1.3), (0.4, 0.8, 1.2), mat="stainless")
    # ladder up the back of the pole, to a small railed platform behind the bank
    zp = h - 1.5
    for y in (-0.22, 0.22):
        mb.beam((-0.5, y, 2.2), (-0.5, y, zp + 1.0), 0.05, 0.05, mat="steel_grey")
    for k in range(int((zp - 2.2) / 0.6) + 1):
        mb.beam((-0.5, -0.22, 2.4 + 0.6 * k), (-0.5, 0.22, 2.4 + 0.6 * k), 0.035, 0.035, mat="steel_grey")
    mb.box((-0.15, 0, zp), (1.1, 2.6, 0.08), mat="grating")
    for y in (-1.3, 1.3):
        mb.beam((-0.7, y, zp), (-0.7, y, zp + 1.1), 0.05, 0.05, mat="yellow")
        mb.beam((0.4, y, zp), (0.4, y, zp + 1.1), 0.05, 0.05, mat="yellow")
        mb.beam((-0.7, y, zp + 1.1), (0.4, y, zp + 1.1), 0.05, 0.05, mat="yellow")
    for y0, y1 in ((-1.3, -0.35), (0.35, 1.3)):              # open at the ladder
        mb.beam((-0.7, y0, zp + 1.1), (-0.7, y1, zp + 1.1), 0.05, 0.05, mat="yellow")
    # lamp bank: 4 x 3 square floodlights on a frame, held off the pole by two arms
    for c in (-0.72, 0.0, 0.72):
        mb.beam(at(-0.42, -1.5, c), at(-0.42, 1.5, c), 0.1, 0.1, mat="steel_grey")
        for b in (-1.14, -0.38, 0.38, 1.14):
            mb.box(at(-0.2, b, c), (0.34, 0.62, 0.58), R, mat="steel_dark")
            mb.box(at(-0.02, b, c), (0.04, 0.52, 0.48), R, mat="lamp")
    for b in (-0.76, 0.76):
        mb.beam(at(-0.5, b, -1.0), at(-0.5, b, 1.0), 0.1, 0.1, mat="steel_grey")
        mb.beam((0, 0, h), at(-0.5, b, 0.0), 0.12, 0.12, mat="steel_grey")
    # no n-gons: Blender computes no tangents for them and the glTF exporter would drop the whole mesh's
    bmesh.ops.triangulate(mb.bm, faces=[p for p in mb.bm.faces if len(p.verts) > 4])
    return mb


def floodlight_places(S):
    """The four masts: (corner name, foot (x, y), turn about +Z that faces the lamps at the tower's axis)."""
    (x0, x1), (y0, y1), d = S["base_x"], S["base_y"], S["flood_inset"]
    tx, ty = S["tower_centre"]
    out = []
    for name, x, y in (("NE", x1 - d, y1 - d), ("NW", x0 + d, y1 - d), ("SE", x1 - d, y0 + d), ("SW", x0 + d, y0 + d)):
        out.append((name, (x, y), math.atan2(ty - y, tx - x)))
    return out


def build_floodlights(sb, root, coll):
    """The masts on the base's root, each with one slim box collider (the static object's)."""
    import bpy
    S = sb.SPEC
    made = {}
    mesh = None
    for name, (x, y), turn in floodlight_places(S):
        label = f"Floodlight {name}"
        if mesh is None:
            ob = _floodlight(sb, S).to_object(sb.SUB + "Floodlight", label, coll)
            mesh = ob.data
        else:
            ob = bpy.data.objects.new(label, mesh)
            coll.objects.link(ob)
        ob.parent = root
        ob.matrix_parent_inverse = root.matrix_world.inverted()
        ob.matrix_world = Matrix.Translation((x, y, 0.0)) @ Matrix.Rotation(turn, 4, 'Z')
        made["floodlight_" + name.lower()] = ob
        top = S["flood_lens_z"] + 1.2
        made["floodlight_collider_" + name.lower()] = sb.collider("Box", "Floodlight" + name, root, (x, y, 0.5 * top),
                                                                  (0.8, 0.8, top))
    return made


# (column, row) -> (variant, quarter turns); the first object of each variant by name is unturned: it is the one
# the textures are baked from (sb_uv.bake_source).
LAYOUT = [((0, 0), "A", 0), ((1, 0), "B", 0), ((2, 0), "A", 1), ((0, 1), "B", 2), ((1, 1), "A", 3), ((2, 1), "B", 1)]


def build(sb, ctx):
    S = sb.SPEC
    root = ctx["base_root"]
    coll = ctx["coll_base"]
    made = {}
    (x0, x1), (y0, y1) = S["base_x"], S["base_y"]
    t = S["base_tile"]
    nx, ny = round((x1 - x0) / t), round((y1 - y0) / t)
    assert abs(nx * t - (x1 - x0)) < 1e-6 and abs(ny * t - (y1 - y0)) < 1e-6, "the base must be whole tiles"
    assert {c for c, _, _ in LAYOUT} == {(i, j) for i in range(nx) for j in range(ny)}, "LAYOUT must fill the grid"

    meshes = {}
    count = {}
    for (i, j), variant, quarter in LAYOUT:
        centre = Vector((x0 + (i + 0.5) * t, y0 + (j + 0.5) * t, 0.0))
        mw = Matrix.Translation(centre) @ Matrix.Rotation(quarter * math.pi / 2, 4, 'Z')
        count[variant] = count.get(variant, 0) + 1
        name = f"Base tile {variant} {count[variant]}"
        if variant not in meshes:
            ob = _face_up(_tile(sb, t / 2, 0.0).to_object(sb.SUB + "BaseTile" + variant, name, coll))
            meshes[variant] = ob.data
        else:
            import bpy
            ob = bpy.data.objects.new(name, meshes[variant])
            coll.objects.link(ob)
        ob.parent = root
        ob.matrix_parent_inverse = root.matrix_world.inverted()
        ob.matrix_world = mw
        made[f"base_tile_{i}_{j}"] = ob
    made["base_edge"] = _face_up(_edge(sb, S).to_object(sb.SUB + "BaseEdge", "Base edge", coll, parent=root))

    # One flat box: the slab's top is the base's SurfaceHeight. 1.5 m deep below grade so a vehicle that sinks
    # into it is pushed back up, not through.
    depth = 1.5
    c = Vector((0.5 * (x0 + x1), 0.5 * (y0 + y1), -0.5 * (S["base_top"] + depth) + 0.0))
    made["base_collider"] = sb.collider("Box", "BaseSlab", root, c, (x1 - x0, y1 - y0, S["base_top"] + depth))
    made.update(build_floodlights(sb, root, coll))
    return made
