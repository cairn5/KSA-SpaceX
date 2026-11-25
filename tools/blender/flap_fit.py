# Flaps from their hand-modelled shapes: measures each shape and puts what depends on it where it
# belongs. Used by build_procedural.py and, every export, export_glb.py, so editing a shape carries
# through to the game without rebuilding.
#
# A flap shape ("Flap Aft shape", "Flap Forward shape", in the "Flap shapes (edit these)" scene) is
# the port flap laid flat, in hinge-local coordinates: origin on the hinge, X along it (leading edge
# +X), Y out along the span, Z leeward. The four flap subparts show it through "KSA Flap From Shape",
# folded FLAP_REST_FOLD out from tucked onto the hinge (part Z through the origin, where KSAero turns
# it) and mirrored for starboard. The shape object's X location is where that pair is mounted: the
# hinge point's X along the ship (body base -16.5, nose base +16.5); both sides' hard points go there,
# on the hull's surface, mirror images.
import json
import math
import re

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector

STEM = "KSAStarship"
ATLAS = STEM + "_MeshAtlas"
P = STEM + "_Prefab_"
SHAPES = "Flap shapes (edit these)"         # a scene and a collection
HULL_OF = {"Aft": "Body", "Forward": "Nose"}   # the subpart each pair is mounted on
HARDPOINT_SCALE = 0.5
# glTF <-> Blender: Blender (x, y, z) = glTF (x, -z, y), a quarter turn about X.
C = Matrix.Rotation(math.pi / 2, 4, 'X')
KINDS = ("Aft", "Forward")
SIDES = ("Port", "Starboard")
FLAP_REST_FOLD = 60.0
BODY_BASE = -16.5
KG_PER_M2 = 52.0                    # the first flaps' mass per m^2 of planform


def base(name):
    return re.sub(r"\.\d{3}$", "", name)


def shape_object(kind):
    return bpy.data.objects.get(f"Flap {kind} shape")


def shape_points(obj):
    """The shape as evaluated (Bevel and all), in its own (hinge-local) coordinates."""
    dg = bpy.context.evaluated_depsgraph_get()
    ev = obj.evaluated_get(dg)
    me = ev.to_mesh()
    me.calc_loop_triangles()
    v = np.array([x.co[:] for x in me.vertices])
    tris = np.array([[me.loops[i].vertex_index for i in t.loops] for t in me.loop_triangles])
    ev.to_mesh_clear()
    return v, tris


def measure(kind):
    """Planform (the up-facing surface seen from above): area, centroid, span from the hinge,
    trailing edge behind it; and the mass that goes with it."""
    v, tris = shape_points(shape_object(kind))
    a, b, c = v[tris[:, 0]], v[tris[:, 1]], v[tris[:, 2]]
    cross = np.cross(b - a, c - a)
    up = cross[:, 2] > 0
    area2d = 0.5 * cross[up, 2]
    centres = (a[up] + b[up] + c[up]) / 3
    area = float(area2d.sum())
    cx, cy = (centres[:, :2] * area2d[:, None]).sum(axis=0) / area
    span = float(v[:, 1].max())
    obj = shape_object(kind)
    return {
        "hinge_ship_x": round(float(obj.location.x), 4),
        "area_m2": round(area, 4),
        "span_m": round(span, 4),                       # hinge to tip
        "mean_chord_m": round(area / span, 4),
        "centroid_hinge_local_m": [round(float(cx), 4), round(float(cy), 4), round(float((v[:, 2].min() + v[:, 2].max()) / 2), 4)],
        "trailing_edge_behind_hinge_m": round(float(-v[:, 0].min()), 4),
        "leading_edge_ahead_of_hinge_m": round(float(v[:, 0].max()), 4),
        "mass_kg": round(KG_PER_M2 * area),
    }


def hinge_to_part(h, side, fold_deg=FLAP_REST_FOLD):
    """Hinge-local point -> the flap part's frame (glTF: hinge on Z, folding towards +Y)."""
    f = math.radians(fold_deg)
    s, c = math.sin(f), math.cos(f)
    x, y, z = h
    return (-s * y + c * z, c * y + s * z, -x if side == "Port" else x)


def atlas_object(name):
    return next(o for o in bpy.data.collections[ATLAS].objects if base(o.name) == name)


def hull_envelope(subpart):
    """The outside of a revolved subpart (as evaluated): its mesh edges, as (x, r) segments."""
    dg = bpy.context.evaluated_depsgraph_get()
    obj = atlas_object(f"{STEM}_Subpart_{subpart}")
    ev = obj.evaluated_get(dg)
    me = ev.to_mesh()
    v = np.array([x.co[:] for x in me.vertices])
    e = np.array([x.vertices[:] for x in me.edges])
    ev.to_mesh_clear()
    xr = np.column_stack([v[:, 0], np.hypot(v[:, 1], v[:, 2])])
    return xr[e[:, 0]], xr[e[:, 1]]


def radius_at(env, x):
    """The hull's outside radius at x: the widest point where any edge crosses that height."""
    a, b = env
    lo, hi = np.minimum(a[:, 0], b[:, 0]), np.maximum(a[:, 0], b[:, 0])
    cross = (lo <= x) & (x <= hi) & (hi > lo)
    t = (x - a[cross, 0]) / (b[cross, 0] - a[cross, 0])
    return float((a[cross, 1] + t * (b[cross, 1] - a[cross, 1])).max())


def hardpoint(side, x, env):
    """A flap hard point on a surface of revolution at height x (the part's frame, glTF): on the
    surface on its own side (port -Y, starboard +Y), X out of the hull, Z along the hinge (the
    surface's slope), as the editor mates a flap's _connectorRoot. Returns the Blender matrix."""
    d = 0.1
    r = radius_at(env, x)
    drdx = (radius_at(env, x + d) - radius_at(env, x - d)) / (2 * d)
    th = math.pi if side == "Port" else 0.0
    p = Vector((x, r * math.cos(th), r * math.sin(th)))
    n = Vector((-drdx, math.cos(th), math.sin(th))).normalized()
    along = n.cross(Vector((0.0, 0.0, 1.0)))
    if along.x < 0:
        along = -along
    z = -along if side == "Port" else along
    y = z.cross(n)
    q = Matrix((n, y, z)).transposed().to_quaternion()
    m = Matrix.LocRotScale(p, Quaternion(q), Vector((HARDPOINT_SCALE,) * 3))
    return C @ m @ C.inverted()


def hull_offset(kind):
    """Ship X of the hull part's origin: the body sits at 0, the nose on the body's top connector."""
    if HULL_OF[kind] == "Body":
        return 0.0
    body = bpy.data.collections[P + "BodyA"]
    return next(o for o in body.objects if base(o.name) == "_connectorTop").matrix_world.translation.x


def place(kind, m, fold_deg=FLAP_REST_FOLD):
    """The KSAero box of each flap of this kind (span from the hinge by mean chord, on the planform's
    chordwise centroid, in the hinge plane), and both hard points: where the shape object sits
    along the ship, on the hull's surface, mirror images."""
    f = math.radians(fold_deg)
    s, c = math.sin(f), math.cos(f)
    span, chord = m["span_m"], m["mean_chord_m"]
    cx = m["centroid_hinge_local_m"][0]
    for side in SIDES:
        flap = atlas_object(f"{STEM}_Subpart_Flap{kind}{side}")
        box = next(o for o in flap.children if o.name.startswith("_ColPrim_Box"))
        if box.animation_data:
            box.animation_data_clear()
        # Blender frame of the part: hinge along Y (port's leading edge +Y, starboard's -Y).
        box.location = (-s * span / 2, cx if side == "Port" else -cx, c * span / 2)
        box.scale = (span, box.scale[1], chord)
    hull = HULL_OF[kind]
    env = hull_envelope(hull)
    x = m["hinge_ship_x"] - hull_offset(kind)
    x_lo, x_hi = min(env[0][:, 0].min(), env[1][:, 0].min()), max(env[0][:, 0].max(), env[1][:, 0].max())
    if not x_lo + 0.1 <= x <= x_hi - 0.1:
        raise ValueError(f"Flap {kind} shape sits at ship x {m['hinge_ship_x']}, off the {hull} ({x_lo:.2f} to {x_hi:.2f} in its frame)")
    prefab = bpy.data.collections[P + hull + "A"]
    for side in SIDES:
        hp = next(o for o in prefab.objects if base(o.name) == f"_connectorFlap{kind}{side}")
        if hp.animation_data:
            hp.animation_data_clear()
        hp.matrix_world = hardpoint(side, x, env)


def fit_all():
    out = {}
    for kind in KINDS:
        if shape_object(kind) is None:
            continue
        m = measure(kind)
        place(kind, m)
        m["inert_mass_part_frame"] = {
            side: {"location_asmb": [round(v, 5) for v in hinge_to_part(m["centroid_hinge_local_m"], side)],
                   "lengths_m": [round(m["span_m"] * math.sin(math.radians(FLAP_REST_FOLD)), 5),
                                 round(m["span_m"] * math.cos(math.radians(FLAP_REST_FOLD)), 5),
                                 m["mean_chord_m"]]}
            for side in SIDES}
        out[kind] = m
    bpy.context.view_layer.update()
    return out


def shapes_to_json(path):
    """The flap shapes as text (vertices, faces, bevel), so git shows how they changed and
    build_procedural.py can rebuild them."""
    data = {}
    for kind in KINDS:
        o = shape_object(kind)
        if o is None:
            continue
        me = o.data
        bevel = next(({k: getattr(mod, k) for k in ("width", "segments", "angle_limit", "profile")}
                      for mod in o.modifiers if mod.type == 'BEVEL'), None)
        data[kind] = {
            "note": "hinge-local: origin on the hinge, X along it (leading edge +X), Y out along the span (port), Z leeward; hinge_x: where it is mounted along the ship",
            "hinge_x": round(o.location.x, 5),
            "verts": [[round(c, 5) for c in v.co] for v in me.vertices],
            "faces": [list(p.vertices) for p in me.polygons],
            "smooth": [p.use_smooth for p in me.polygons],
            "bevel": bevel,
        }
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=1)
        fh.write("\n")
