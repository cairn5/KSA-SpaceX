"""The floodlights at "Starbase OLM A": a static object (KSAStarbasePad_Prefab_BaseA, the launch pad prefab of the
landmark, mod/KSAStarbaseLaunchSite.xml), not a part. It used to be a 120 x 80 m concrete slab as well; the launch
mount and tower (one vehicle) now stand on the ground itself, which EarthStream levels at the real Pad A. The object
keeps its id so the stock pad stays replaced and the lights (mod/KSAStarbaseLights.toml) keep their host.

Subparts (mesh data names, KSA subpart ids once the pad stem renames them):
    Floodlight             a 26 m lamp mast, four objects (SPEC flood_masts), each lamp bank turned to the tower. The
                           mesh is only the fitting; KSAStarbase.dll makes the light (mod/KSAStarbaseLights.toml).
                           Its footing and collider run SPEC flood_footing below grade, so a mast on ground a little
                           lower or higher than the levelled pad shows no gap.

Frame: the base's root sits at grade (SPEC base_top is 0): its own frame (the static object's: origin = the landmark
at grade, +X up) and the scene agree, and the mount and the tower stand at z 0 (their lowest colliders are at z 0).
"""
import math

from mathutils import Matrix, Vector


def _floodlight(sb, S):
    """One lamp mast about the world origin, its foot at grade (z 0) and its lamps facing +X, tilted up."""
    import bmesh
    mb = sb.MeshBuilder()
    h, t = S["flood_lens_z"], math.radians(S["flood_tilt"])
    f, u, s = Vector((math.cos(t), 0, math.sin(t))), Vector((-math.sin(t), 0, math.cos(t))), Vector((0, 1, 0))
    R = Matrix((f, s, u)).transposed()                       # local x out of the lenses, y across, z up the bank
    lens = Vector((S["flood_lens_out"], 0, h))               # the bank's centre, on the lenses' face

    def at(a, b, c):
        return lens + f * a + s * b + u * c

    # footing (down into the ground, so it shows no gap), flange, tapered pole, cabinet at the foot
    fd = S["flood_footing"]
    mb.box((0, 0, 0.5 * (0.5 - fd)), (1.6, 1.6, 0.5 + fd), mat="concrete")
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
    tx, ty = S["tower_centre"]
    out = []
    for name in ("NE", "NW", "SE", "SW"):
        x, y = S["flood_masts"][name]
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
        top, fd = S["flood_lens_z"] + 1.2, S["flood_footing"]
        made["floodlight_collider_" + name.lower()] = sb.collider("Box", "Floodlight" + name, root,
                                                                  (x, y, 0.5 * (top - fd)), (0.8, 0.8, top + fd))
    return made


def build(sb, ctx):
    return build_floodlights(sb, ctx["base_root"], ctx["coll_base"])
