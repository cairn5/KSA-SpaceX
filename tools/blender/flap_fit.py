# Flaps from their hand-modelled shapes: measures each shape and puts what depends on it where it
# belongs. Used by build_procedural.py and, every export, export_glb.py, so editing a shape carries
# through to the game without rebuilding.
#
# A flap shape ("Flap Aft shape", "Flap Forward shape" in "Flap shapes (edit these)") is the port
# flap laid flat, in hinge-local coordinates: origin on the hinge, X along it (leading edge +X), Y
# out along the span, Z leeward. The four flap subparts show it through "KSA Flap From Shape", folded
# FLAP_REST_FOLD out from tucked onto the hinge (part Z through the origin, where KSAero turns it) and
# mirrored for starboard.
import json
import math
import re

import bpy
import numpy as np

STEM = "KSAStarship"
ATLAS = STEM + "_MeshAtlas"
P = STEM + "_Prefab_"
SHAPES = "Flap shapes (edit these)"
KINDS = ("Aft", "Forward")
SIDES = ("Port", "Starboard")
FLAP_REST_FOLD = 60.0
BODY_BASE = -16.5
AFT_TE_ABOVE_BASE = 0.05            # the aft flaps' trailing edges sit this far above the base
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
    return {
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


def place(kind, m, fold_deg=FLAP_REST_FOLD):
    """The KSAero box of each flap of this kind (span from the hinge by mean chord, on the planform's
    chordwise centroid, in the hinge plane), and for the aft pair the body's hard points (trailing
    edges AFT_TE_ABOVE_BASE above the base)."""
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
    if kind == "Aft":
        body = bpy.data.collections[P + "BodyA"]
        for side in SIDES:
            hp = next(o for o in body.objects if base(o.name) == f"_connectorFlapAft{side}")
            if hp.animation_data:
                hp.animation_data_clear()
            hp.location.x = BODY_BASE + AFT_TE_ABOVE_BASE + m["trailing_edge_behind_hinge_m"]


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
            "note": "hinge-local: origin on the hinge, X along it (leading edge +X), Y out along the span (port), Z leeward",
            "verts": [[round(c, 5) for c in v.co] for v in me.vertices],
            "faces": [list(p.vertices) for p in me.polygons],
            "smooth": [p.use_smooth for p in me.polygons],
            "bevel": bevel,
        }
    with open(path, "w", encoding="utf-8") as fh:
        json.dump(data, fh, indent=1)
        fh.write("\n")
