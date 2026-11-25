# Flap measurements, for export_glb.py: a flap's planform (area, centroid, span, mean chord), its
# KSAero box and its mass, from the flap as modelled.
#
# Frames: "hinge-flat" is the flap's own editing frame (its mesh object's local axes in the .blend):
# origin on the hinge, X along it (leading edge +X), Y out along the span, Z leeward. The flap part's
# frame (Blender axes) is KSA's: the hinge on part Z through the origin (Blender -Y), the plate folded
# FLAP_REST_FOLD from tucked towards part +Y.
import math

import numpy as np
from mathutils import Matrix

FLAP_REST_FOLD = 60.0               # KSAeroSurfaces.xml RestFoldDeg
KG_PER_M2 = 52.0                    # the first flaps' mass per m^2 of planform
HARDPOINT_SCALE = 0.5               # a flap hard point's connector size

_s, _c = math.sin(math.radians(FLAP_REST_FOLD)), math.cos(math.radians(FLAP_REST_FOLD))
# The hinge-flat frame in the PORT flap part's Blender frame: X along the hinge (+Y), Y along the
# folded span (-sin, 0, cos), Z through the plate, leeward (cos, 0, sin).
FLAT = Matrix(((0.0, -_s, _c, 0.0), (1.0, 0.0, 0.0, 0.0), (0.0, _c, _s, 0.0), (0.0, 0.0, 0.0, 1.0)))
# The starboard part is the port one mirrored in its own frame: the hinge (Blender Y) flips.
MIRROR_PART = Matrix.Diagonal((1.0, -1.0, 1.0, 1.0))
# The editor mates a flap's _connectorRoot (at its origin) on its hard point half a turn about Y.
MATE = Matrix.Rotation(math.pi, 4, 'Y')


def measure(v, tris):
    """v: hinge-flat vertices (n x 3), tris: (m x 3) indices. The planform is the up-facing surface
    seen from above."""
    a, b, c = v[tris[:, 0]], v[tris[:, 1]], v[tris[:, 2]]
    cross = np.cross(b - a, c - a)
    up = cross[:, 2] > 0
    area2d = 0.5 * cross[up, 2]
    centres = (a[up] + b[up] + c[up]) / 3
    area = float(area2d.sum())
    cx, cy = (centres[:, :2] * area2d[:, None]).sum(axis=0) / area
    span = float(v[:, 1].max())
    m = {
        "area_m2": round(area, 4),
        "span_m": round(span, 4),                       # hinge to tip
        "mean_chord_m": round(area / span, 4),
        "centroid_hinge_local_m": [round(float(cx), 4), round(float(cy), 4), round(float((v[:, 2].min() + v[:, 2].max()) / 2), 4)],
        "trailing_edge_behind_hinge_m": round(float(-v[:, 0].min()), 4),
        "leading_edge_ahead_of_hinge_m": round(float(v[:, 0].max()), 4),
        "mass_kg": round(KG_PER_M2 * area),
    }
    m["inert_mass_part_frame"] = {
        side: {"location_asmb": [round(x, 5) for x in hinge_to_part(m["centroid_hinge_local_m"], side)],
               "lengths_m": [round(span * _s, 5), round(span * _c, 5), m["mean_chord_m"]]}
        for side in ("Port", "Starboard")}
    return m


def hinge_to_part(h, side):
    """Hinge-flat point -> the flap part's frame in glTF axes (as the game data gives it)."""
    x, y, z = h
    return (-_s * y + _c * z, _c * y + _s * z, -x if side == "Port" else x)


def box_matrix(m, side):
    """The flap's KSAero box in its part's Blender frame: span from the hinge by mean chord, on the
    planform's chordwise centroid, in the hinge plane (thin through it)."""
    span, chord = m["span_m"], m["mean_chord_m"]
    cx = m["centroid_hinge_local_m"][0]
    x_axis = (_s, 0.0, -_c)            # along the span (KSAero only needs the line)
    z_axis = (0.0, -1.0, 0.0)          # along the hinge
    y_axis = (_c, 0.0, _s)             # through the plate
    rot = Matrix((x_axis, y_axis, z_axis)).transposed().to_4x4()
    loc = (-_s * span / 2, cx if side == "Port" else -cx, _c * span / 2)
    return Matrix.Translation(loc) @ rot @ Matrix.Diagonal((span, 0.01, chord, 1.0))
