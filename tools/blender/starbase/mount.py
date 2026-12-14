"""Pad A orbital launch mount (OLM), 2023-2025 configuration (Flights 2-11): the ring table with its 20
hold-down clamps, six clad splayed legs on low concrete collars, the booster quick-disconnect (BQD) hood with its
stair tower, and the water-cooled steel deluge plate at grade.

A vehicle part (KSAStarbase_Prefab_MountA, no actuators): the root of the site vehicle, with the tower part on its
_connectorTower and a booster stack on its _connectorBooster (build_starbase._connect). Every collider's lowest point
is at z 0, as the tower's are, so the joined vehicle stands level on the concrete base. Subparts (mesh data names,
KSA subpart ids):
    MountTable    ring/table, clamps and their seats, deck railing, BQD carrier   (1 object)
    MountLeg      one clad leg with its concrete collar, shared by 6 objects       (6 objects)
    Bqd           BQD hood, stair tower, its concrete plinth                      (1 object)
    MountDeluge   steel deluge plate, its concrete base, water manifold           (1 object)

Plan layout (world, from the 16 Apr 2023 NW photo "Full Stack starship.jpg", camera bearing ~326 deg from the
mount, see the notes at LEG_ANGLES / BQD_THETA): legs at 30 + 60k deg (none on the tower axis), BQD on the
tower side, 25 deg north (+Y, port) of the tower-mount axis. These clock positions rest on that one photo's
estimated bearing (the Commons GPS puts the camera nearer bearing ~316 deg); change LEG_ANGLES / BQD_THETA if a
plan-view source settles it.
"""
import math

from mathutils import Matrix, Vector

# --------------------------------------------------------------------------------------------------------
# Local numbers. SPEC gives deck, ring, opening, band, table depth, leg count, feet circle, clamp count;
# the rest are measured here from dl/img/olm_crop.jpg + recon/fs_base_grid.png (~32.5 px/m at the mount,
# camera ~NW at bearing 326 deg) unless noted.
# --------------------------------------------------------------------------------------------------------
TABLE_BOTTOM_Z = 15.0        # = deck - table depth, reset from SPEC in build()
BAND_BOTTOM_PAD = 0.15       # deck box underside plate thickness

# Legs: top centres at r 6.1 under the table, foot centres at r 7.8 at grade; the clad feet's outer faces then
# sit on a ~19.2 m circle, ~19.5 m with the collar (SPEC olm_leg_feet_d 19.5). Photo fit: leg-top projections
# match a hexagon at 30 + 60k deg seen from bearing 326 deg (a hexagon at 0 + 60k does not fit). The photo legs
# are flat-faced dark trapezoid columns that taper only a little (front faces ~3.5 m), with a sky wedge between
# the two left-hand legs; the inner top edge stays at r 4.95, outside the 10 m opening.
LEG_ANGLES = [30.0 + 60.0 * k for k in range(6)]
LEG_R_TOP = 6.1
LEG_R_GRADE = 7.8
LEG_RADIAL_TOP, LEG_RADIAL_FOOT = 2.3, 3.6      # clad section, radial depth
LEG_TANG_TOP, LEG_TANG_FOOT = 2.4, 3.0          # clad section, tangential width (trapezoid face in the photo)
COLLAR_Z = 1.0                                  # flush concrete collar at the foot (the clad legs run to grade)
FOUNDATION_Z = -3.0                             # concrete runs this far below grade (mesh only; colliders stop at z 0)
COLLAR_OUT = 0.15                               # collar margin round the clad foot

# BQD hood: in the NW photo it spans 1.8 .. 7.6 m right of the ring centre, in front of the band, 12.8 .. 24.1 m
# high. A 5.3 m wide x 2.9 m deep hood centred at r 9.4, theta 155 deg reproduces that span.
BQD_THETA = 155.0
BQD_R = 9.4
# Stair tower + plinth (in the hood frame: radial out, tangential toward larger theta). Photo: plinth 4.8 m wide
# at the foot with a step at ~2.7 m, ~3.4 m wide at its top (9.8 m), tapering mostly on the outer side; the
# open stair tower climbs from the plinth to ~16.5 m and stops under the ring band.
STAIR_A, STAIR_B = 1.9, 1.9
PLINTH_TOP = 9.8
STAIR_TOP = 17.3             # stair posts end under the band (band bottom 17.4)

# Clamps: 20 on the inner lip, 18 deg apart (one per outer Raptor gap); the BQD sits midway between two.
CLAMP_OFFSET = (BQD_THETA + 9.0) % 18.0
# Clamp seats: the pads the booster's aft skirt rests on (r 4.3 .. 4.85, top at SPEC booster_seat_z). 0.3 m
# wide, so they fit between two outer Raptor bells (20 bells of 1.3 m on r ~3.85, centred midway between two
# clamp angles) with ~2 cm to spare -- only if the booster model is clocked that way.
SEAT_R0, SEAT_R1, SEAT_W, SEAT_T = 4.3, 4.85, 0.3, 0.3

DELUGE_R = 11.5                  # steel plate radius (unpublished; research guess ~22 m across)


def _rad(d):
    return math.radians(d)


def er(theta_deg):
    t = _rad(theta_deg)
    return Vector((math.cos(t), math.sin(t), 0.0))


def et(theta_deg):
    t = _rad(theta_deg)
    return Vector((-math.sin(t), math.cos(t), 0.0))


def polar(r, theta_deg, z):
    return er(theta_deg) * r + Vector((0, 0, z))


def rot_z(theta_deg):
    return Matrix.Rotation(_rad(theta_deg), 3, 'Z')


def _octagon(centre, ea, eb, ha, hb, c, z, a_lo=None, b_lo=None):
    """Chamfered rectangle loop (8 points) around `centre` (x, y) at height z: half sizes ha along ea, hb along
    eb (or an off-centre rectangle -a_lo..ha, -b_lo..hb when a_lo / b_lo are given), corner chamfer c.
    Successive loops of a loft keep every side face planar (the chamfers stay parallel)."""
    a_lo = ha if a_lo is None else a_lo
    b_lo = hb if b_lo is None else b_lo
    c = min(c, ha * 0.95, hb * 0.95, a_lo * 0.95, b_lo * 0.95)
    pts2 = [(ha, -b_lo + c), (ha, hb - c), (ha - c, hb), (-a_lo + c, hb),
            (-a_lo, hb - c), (-a_lo, -b_lo + c), (-a_lo + c, -b_lo), (ha - c, -b_lo)]
    o = Vector((centre[0], centre[1], z))
    return [o + ea * a + eb * b for a, b in pts2]


def _instance(mesh, name, coll, parent, mw):
    """Another object sharing `mesh`, at world matrix `mw`, parented to `parent` keeping its world pose."""
    import bpy
    ob = bpy.data.objects.new(name, mesh)
    coll.objects.link(ob)
    ob.parent = parent
    ob.matrix_parent_inverse = parent.matrix_world.inverted()
    ob.matrix_world = mw
    return ob


def _leg_r(z):
    """Leg section centre radius at height z (linear lean from grade to the table underside)."""
    return LEG_R_GRADE + (LEG_R_TOP - LEG_R_GRADE) * z / TABLE_BOTTOM_Z


def _leg_half(z):
    """Leg clad section half sizes (radial, tangential) at height z."""
    t = z / TABLE_BOTTOM_Z
    return (0.5 * (LEG_RADIAL_FOOT + (LEG_RADIAL_TOP - LEG_RADIAL_FOOT) * t),
            0.5 * (LEG_TANG_FOOT + (LEG_TANG_TOP - LEG_TANG_FOOT) * t))


# --------------------------------------------------------------------------------------------------------
# Table: ring, clamps, railing
# --------------------------------------------------------------------------------------------------------
def _table(sb, S):
    mb = sb.MeshBuilder()
    deck = S["olm_deck_z"]
    ro = S["olm_ring_outer_d"] / 2
    ri = S["olm_opening_d"] / 2
    band_bot = deck - S["olm_ring_band"]
    tb = TABLE_BOTTOM_Z

    # Outer clad band: flat panels (32 facets ~1.7 m, like the panel seams in the photo), a lip on top.
    mb.annulus((0, 0), ro - 0.3, ro, band_bot, deck - 0.25, seg=32, mat="stainless", smooth=False)
    mb.annulus((0, 0), ro - 0.3, ro + 0.1, deck - 0.25, deck + 0.05, seg=32, mat="steel_grey", smooth=False)
    # Deck plate and the deck box underside
    mb.annulus((0, 0), ri, ro - 0.3, deck - 0.35, deck, seg=32, mat="grating", smooth=False)
    mb.annulus((0, 0), ri + 0.25, ro - 0.3, band_bot - BAND_BOTTOM_PAD, band_bot, seg=32, mat="steel_dark",
               smooth=False)
    # Inner skin of the opening: dark below the band (the photo's dark layer under the band, seen through the
    # truss), stainless above
    mb.annulus((0, 0), ri, ri + 0.25, tb, band_bot, seg=32, mat="steel_dark", smooth=False)
    mb.annulus((0, 0), ri, ri + 0.25, band_bot, deck - 0.35, seg=32, mat="stainless", smooth=False)

    # Truss under the deck box (dark, a few big V's on the outer face in the photo), 16 bays on r 7.9
    n = 16
    rt = ro - 0.6
    zt = band_bot - BAND_BOTTOM_PAD
    zb = tb + 0.25
    for i in range(n):
        a0, a1 = 360.0 * i / n, 360.0 * (i + 1) / n
        mb.beam(polar(rt, a0, zb), polar(rt, a1, zb), 0.5, 0.5, mat="steel_dark", extend=0.25)   # bottom chord
        mb.beam(polar(ri + 0.55, a0, zb), polar(ri + 0.55, a1, zb), 0.4, 0.5, mat="steel_dark", extend=0.2)
        mb.beam(polar(rt, a0, zb - 0.25), polar(rt, a0, zt), 0.35, 0.35, mat="steel_dark")       # post
        mid = polar(rt, 0.5 * (a0 + a1), zb)
        mb.beam(polar(rt, a0, zt), mid, 0.3, 0.3, mat="steel_dark")                              # V brace
        mb.beam(polar(rt, a1, zt), mid, 0.3, 0.3, mat="steel_dark")
    for k in range(12):                                                                         # radial girders
        a = 30.0 * k
        mb.ibeam(polar(ri + 0.25, a, tb + 0.6), polar(rt + 0.2, a, tb + 0.6), 0.6, 1.2, mat="steel_dark")

    # 20 hold-down clamps on the inner lip: body (r 4.6-5.5), jaw, hydraulic ram (grey, like the photo's row
    # of grey slats round the booster base), and the seat under the skirt (r 4.3-4.85, top at the seat height).
    seat_z = S["booster_seat_z"]
    for k in range(S["olm_clamps"]):
        a = CLAMP_OFFSET + 360.0 * k / S["olm_clamps"]
        R = rot_z(a)
        mb.box(polar(5.05, a, deck + 0.5), (0.9, 0.7, 1.0), R, mat="steel_dark")
        mb.box(polar(4.85, a, deck + 1.3), (0.5, 0.6, 0.6), R, mat="steel_grey")
        mb.tube(polar(5.6, a, deck + 0.1), polar(5.2, a, deck + 1.5), 0.17, seg=6, mat="steel_grey", smooth=False)
        mb.box(polar(0.5 * (SEAT_R0 + SEAT_R1), a, seat_z - 0.5 * SEAT_T), (SEAT_R1 - SEAT_R0, SEAT_W, SEAT_T), R,
               mat="steel_dark")

    # Deck railing at the outer edge (posts every 15 deg, thin grey), open where the BQD hood stands
    def railed(a):
        return not (BQD_THETA - 19.0 <= a % 360.0 <= BQD_THETA + 19.0)
    rr = ro - 0.15
    for i in range(24):
        a0, a1 = 15.0 * i, 15.0 * (i + 1)
        if railed(a0):
            mb.beam(polar(rr, a0, deck), polar(rr, a0, deck + 1.1), 0.08, 0.08, mat="steel_grey")
        if railed(a0) and railed(a1):
            for zr in (0.55, 1.1):
                mb.beam(polar(rr, a0, deck + zr), polar(rr, a1, deck + zr), 0.07, 0.07, mat="steel_grey")

    # BQD carrier: the arm the QD plate rides on, from the hood across the deck between two clamps, and the QD
    # plate itself, mated to the booster's aft skirt (face at r 4.6, the skirt is r 4.5)
    R = rot_z(BQD_THETA)
    mb.box(polar(6.5, BQD_THETA, deck + 0.8), (3.0, 0.8, 1.4), R, mat="steel_dark")
    mb.box(polar(4.8, BQD_THETA, deck + 0.85), (0.4, 0.8, 1.3), R, mat="steel_grey")
    return mb


# --------------------------------------------------------------------------------------------------------
# Leg with its concrete collar (built at theta = 0; the objects are turned to LEG_ANGLES)
# --------------------------------------------------------------------------------------------------------
def _leg(sb, S):
    mb = sb.MeshBuilder()
    ex, ey = Vector((1, 0, 0)), Vector((0, 1, 0))
    tb = TABLE_BOTTOM_Z
    # Clad leg: a flat-faced tapered box, crisp corners (small chamfer), dark matte grey like the photo
    z0, z1 = COLLAR_Z - 0.1, tb
    secs = []
    for z in (z0, z1):
        ha, hb = _leg_half(z)
        secs.append(_octagon((_leg_r(z), 0), ex, ey, ha, hb, 0.15, z))
    mb.loft(secs, mat="grating")
    # Flush concrete collar at grade
    ha0, hb0 = _leg_half(0.0)
    ha1, hb1 = _leg_half(COLLAR_Z)
    # (a plain wall below grade, to FOUNDATION_Z, so ground a little off the levelled pad shows no gap)
    deep = _octagon((_leg_r(0.0), 0), ex, ey, ha0 + COLLAR_OUT, hb0 + COLLAR_OUT, 0.2, FOUNDATION_Z)
    lo = _octagon((_leg_r(0.0), 0), ex, ey, ha0 + COLLAR_OUT, hb0 + COLLAR_OUT, 0.2, -0.1)
    hi = _octagon((_leg_r(COLLAR_Z), 0), ex, ey, ha1 + 0.05, hb1 + 0.05, 0.2, COLLAR_Z)
    mb.loft([deep, lo, hi], mat="concrete")
    # bearing cap at the leg top, set up into the table (the legs run straight up into the dark truss layer)
    rt = _leg_r(tb)
    cap_in = max(rt - 0.5 * LEG_RADIAL_TOP - 0.15, S["olm_opening_d"] / 2 - 0.1)    # keep it off the opening
    cap_out = rt + 0.5 * LEG_RADIAL_TOP + 0.15
    mb.box((0.5 * (cap_in + cap_out), 0, tb + 0.15), (cap_out - cap_in, LEG_TANG_TOP + 0.6, 0.5), mat="steel_dark")
    # gussets from the cap up into the table (the V's at the leg tops in the photos)
    for s in (-1, 1):
        mb.beam((rt, s * 1.1, tb - 0.5), (rt, s * 2.4, tb + 0.6), 0.5, 0.3, up=(1, 0, 0), mat="steel_dark")
    return mb


# --------------------------------------------------------------------------------------------------------
# BQD hood, stair tower, plinth
# --------------------------------------------------------------------------------------------------------
def _bqd(sb, S):
    mb = sb.MeshBuilder()
    deck = S["olm_deck_z"]
    up = Vector((0, 0, 1))
    e_r, e_t = er(BQD_THETA), et(BQD_THETA)
    C = polar(BQD_R, BQD_THETA, 0)
    R = rot_z(BQD_THETA)

    def at(a, b, z, o=C):
        return o + e_r * a + e_t * b + up * z

    # Hood: a faceted dark shell, full width and flat on top, its booster-side (-e_t, left in the NW photo) edge
    # near straight, the outer (+e_t) edge bulging out round 19.5 m and tapering in to a blunt bottom that sits
    # toward the -e_t side.
    prof = [  # z, half radial, half tangential, radial offset, tangential offset, chamfer
        (12.8, 0.8, 0.7, 0.55, -1.6, 0.3),
        (14.5, 1.2, 1.7, 0.35, -0.9, 0.4),
        (17.0, 1.45, 2.5, 0.15, -0.1, 0.4),
        (19.5, 1.45, 2.65, 0.0, 0.1, 0.4),
        (deck, 1.45, 2.63, 0.0, 0.08, 0.38),
        (22.0, 1.45, 2.6, 0.0, 0.0, 0.3),
        (23.7, 1.45, 2.55, 0.0, -0.05, 0.2),
    ]
    secs = [_octagon(C + e_r * off + e_t * bo, e_r, e_t, ha, hb, c, z) for z, ha, hb, off, bo, c in prof]
    faces = mb.loft(secs, mat="steel_dark")
    # Above the deck the hood's -e_t side (toward the camera's left in the photo) is open: a lighter framework
    # with the dark interior behind it. Face 6 of each octagon band is that side (b = -hb).
    k_deck = [p[0] for p in prof].index(deck)
    open_mi = mb._mi("grating")
    for k in range(k_deck, len(prof) - 1):
        faces[k * 8 + 6].material_index = open_mi
    zc = 23.9
    hbt = prof[-1][2]
    # Light steel cap frame on the flat top, over its outer part (photo: it starts ~0.5 m in from the open side
    # and overhangs the outer edge a little)
    for a in (-0.6, 1.45):
        mb.beam(at(a, -0.6, zc), at(a, hbt + 0.1, zc), 0.3, 0.4, mat="steel_grey", extend=0.15)
    for b in (-0.6, hbt + 0.1):
        mb.beam(at(-0.6, b, zc), at(1.45, b, zc), 0.3, 0.4, mat="steel_grey", extend=0.15)
    # The open side's framework: posts, a rail and a brace on the -e_t face, flush with the shell
    for a, b in ((-1.3, -2.58), (0.0, -2.63), (1.3, -2.58)):
        mb.beam(at(a, b, deck), at(a, b, 23.7), 0.25, 0.25, mat="stainless")
    mb.beam(at(-1.3, -2.63, 22.0), at(1.3, -2.63, 22.0), 0.25, 0.25, mat="stainless")
    mb.beam(at(-1.3, -2.63, deck + 0.2), at(0.0, -2.63, 21.9), 0.2, 0.2, mat="stainless")
    # Brow toward the booster and the door that closes over the QD at liftoff
    mb.box(at(-1.1, 0, 23.55), (1.6, 4.4, 0.4), R, mat="steel_dark")
    mb.box(at(-1.5, 0, 21.7), (0.15, 3.0, 3.0), R, mat="steel_grey")

    # Concrete plinth under the stair tower: a stepped block, the upper part tapering mostly on its outer side
    P = C + e_r * STAIR_A + e_t * STAIR_B
    mb.loft([_octagon(P, e_r, e_t, 1.85, 1.7, 0.1, 0.0), _octagon(P, e_r, e_t, 1.85, 1.7, 0.1, 2.7)],
            mat="concrete")
    mb.loft([_octagon(P, e_r, e_t, 1.75, 1.6, 0.1, 2.7),
             _octagon(P, e_r, e_t, 0.9, 1.05, 0.1, PLINTH_TOP, a_lo=1.0, b_lo=0.85)], mat="concrete")

    # Stair tower: four posts from the plinth top to just under the band, landings at alternating ends,
    # switchback flights as pairs of thin stringers with a handrail (the real rails look rust-brown: steel_dark)
    ha, hb = 1.1, 1.2
    zl = [PLINTH_TOP, 12.0, 14.2, 16.4]
    for sa in (-1, 1):
        for sbb in (-1, 1):
            mb.beam(at(sa * ha, sbb * hb, PLINTH_TOP, P), at(sa * ha, sbb * hb, STAIR_TOP, P), 0.16, 0.16,
                    mat="steel_grey")
    ends = []
    for i, z in enumerate(zl):
        b_end = hb - 0.5 if i % 2 == 0 else -hb + 0.5
        ends.append(b_end)
        mb.box(at(0, b_end, z - 0.05, P), (2 * ha, 1.0, 0.1), R, mat="grating")
    for i in range(len(zl) - 1):
        a_off = -0.5 if i % 2 == 0 else 0.5
        for s in (-1, 1):
            p0 = at(a_off + s * 0.42, ends[i], zl[i] - 0.1, P)
            p1 = at(a_off + s * 0.42, ends[i + 1], zl[i + 1] - 0.1, P)
            mb.beam(p0, p1, 0.1, 0.3, up=(0, 0, 1), mat="steel_dark")
        q = e_r * 0.5 * (1 if a_off > 0 else -1) + up * 1.0
        mb.beam(at(a_off, ends[i], zl[i], P) + q, at(a_off, ends[i + 1], zl[i + 1], P) + q, 0.05, 0.05,
                mat="steel_dark")
    for z in zl[1:]:                                    # outer handrails at each landing level
        for sa in (-1, 1):
            mb.beam(at(sa * ha, -hb, z + 1.0, P), at(sa * ha, hb, z + 1.0, P), 0.05, 0.05, mat="steel_dark")
    # (the top landing at 16.4 m meets the table underside behind the hood; no deck-level bridge, as in the photo)
    return mb


# --------------------------------------------------------------------------------------------------------
# Deluge plate at grade
# --------------------------------------------------------------------------------------------------------
def _deluge(sb, S):
    mb = sb.MeshBuilder()
    up_lo, up_hi = (0, 0, FOUNDATION_Z), (0, 0, 0.25)
    mb.tube(up_lo, up_hi, DELUGE_R + 1.5, seg=24, mat="concrete", smooth=False)                  # concrete base
    # the steel plate: a solid rim, the perforated top (water sprays up through it) inside
    mb.annulus((0, 0), 9.0, DELUGE_R, 0.25, 0.6, seg=24, mat="steel_dark", smooth=False)
    mb.tube((0, 0, 0.25), (0, 0, 0.55), 9.0, seg=24, mat="grating", smooth=False)
    # water feeds: two big lines from the north (+Y, the deluge tank farm side) between the legs, each into a
    # header at the plate edge; the lines run down into grade
    for a in (60.0, 120.0):
        mb.box(polar(DELUGE_R + 0.6, a, 0.8), (1.6, 2.4, 1.6), rot_z(a), mat="steel_grey")
        mb.tube(polar(DELUGE_R + 1.3, a, 0.8), polar(DELUGE_R + 8.0, a, -1.2), 0.6, seg=8, mat="steel_grey",
                smooth=False)
    return mb


# --------------------------------------------------------------------------------------------------------
def build(sb, ctx):
    global TABLE_BOTTOM_Z
    S = sb.SPEC
    TABLE_BOTTOM_Z = S["olm_deck_z"] - S["olm_table_depth"]
    root = ctx["mount_root"]
    coll = ctx["coll_mount"]
    made = {}

    made["mount_table"] = _table(sb, S).to_object(sb.SUB + "MountTable", "Mount table", coll, parent=root)

    leg_mesh = _leg(sb, S).to_object(sb.SUB + "MountLeg", "Mount leg 1", coll, parent=root)
    for k, a in enumerate(LEG_ANGLES):
        mw = Matrix.Rotation(_rad(a), 4, 'Z')
        if k == 0:
            leg = leg_mesh
            leg.matrix_world = mw
        else:
            leg = _instance(leg_mesh.data, f"Mount leg {k + 1}", coll, root, mw)
        made[f"mount_leg_{k + 1}"] = leg

    made["bqd"] = _bqd(sb, S).to_object(sb.SUB + "Bqd", "BQD hood and stair", coll, parent=root)
    made["mount_deluge"] = _deluge(sb, S).to_object(sb.SUB + "MountDeluge", "Mount deluge plate", coll,
                                                    parent=root)
    _colliders(sb, S, root)
    return made


def _leg_box(sb, name, root, a, z0, z1, m0=0.0):
    """Box collider over one leg between heights z0..z1: its inner face follows the leg's inner edge (so it
    never reaches further in than the clad leg), deep enough for the wider (lower) end. m0 = extra margin at
    z0 (the collar)."""
    def r_in(z, m):
        return _leg_r(z) - _leg_half(z)[0] - m

    def r_out(z, m):
        return _leg_r(z) + _leg_half(z)[0] + m

    i0, i1 = Vector((r_in(z0, m0), z0)), Vector((r_in(z1, 0.0), z1))      # (r, z)
    t = (i1 - i0).normalized()
    n = Vector((t.y, -t.x))                                                  # outward normal in (r, z)
    h = max((r_out(z0, m0) - r_in(z0, m0)) * n.x, (r_out(z1, 0.0) - r_in(z1, 0.0)) * n.x) + 0.1
    w = 2 * max(_leg_half(z0)[1] + m0, _leg_half(z1)[1]) + 0.2
    e = er(a)
    nw = e * n.x + Vector((0, 0, n.y))
    p0 = e * i0.x + Vector((0, 0, i0.y)) + nw * 0.5 * h
    p1 = e * i1.x + Vector((0, 0, i1.y)) + nw * 0.5 * h
    return sb.beam_collider(name, root, p0, p1, w, h, up=tuple(nw))


def _colliders(sb, S, root):
    deck = S["olm_deck_z"]
    tb = TABLE_BOTTOM_Z
    ro = S["olm_ring_outer_d"] / 2
    ri = S["olm_opening_d"] / 2          # every ring box's inner face is a tangent plane at ri = 5 m

    # Ring: 12 boxes, 30 deg each, z tb..deck. Nothing reaches inside r = ri, so the opening stays 10 m.
    n = 12
    length = 2 * ro * math.tan(math.pi / n)
    for k in range(n):
        a = 360.0 * k / n
        c = polar(0.5 * (ri + ro), a, 0.5 * (tb + deck))
        sb.collider("Box", f"MountRing{k:02d}", root, c, (ro - ri, length, deck - tb), rot_z(a))

    # Clamp seats: 10 pads (every other clamp) the booster's aft skirt rests on, top at the seat height. They
    # reach r 4.3, inside the 9.6 m opening rule, on purpose: without them a booster not held by its connector
    # falls through the ring. They sit between the outer Raptor bells (see SEAT_*). The clamp bodies, jaws and
    # rams above the deck get no colliders: they stand ~0.1 m off a seated booster and would only cause jitter.
    seat_z = S["booster_seat_z"]
    for k in range(0, S["olm_clamps"], 2):
        a = CLAMP_OFFSET + 360.0 * k / S["olm_clamps"]
        sb.collider("Box", f"MountSeat{k // 2:02d}", root, polar(0.5 * (SEAT_R0 + SEAT_R1), a, seat_z - 0.5 * SEAT_T),
                    (SEAT_R1 - SEAT_R0, SEAT_W, SEAT_T), rot_z(a))

    # Legs with their collars: two boxes each (lower and upper), inner faces on the leg's inner edge (r >= 4.95
    # at the top, outside the opening)
    zm = 0.5 * tb
    for k, a in enumerate(LEG_ANGLES):
        _leg_box(sb, f"MountLeg{k + 1}Lo", root, a, 0.0, zm, m0=COLLAR_OUT)
        _leg_box(sb, f"MountLeg{k + 1}Hi", root, a, zm, tb)

    # BQD hood (with its brow), the carrier on the deck, stair tower, plinth
    e_r, e_t = er(BQD_THETA), et(BQD_THETA)
    C = polar(BQD_R, BQD_THETA, 0)
    R = rot_z(BQD_THETA)
    a0, a1, z0, z1 = -1.9, 1.65, 12.8, 24.1
    sb.collider("Box", "Bqd", root, C + e_r * (0.5 * (a0 + a1)) + Vector((0, 0, 0.5 * (z0 + z1))),
                (a1 - a0, 5.9, z1 - z0), R)
    sb.collider("Box", "BqdCarrier", root, polar(0.5 * (ri + BQD_R + a0), BQD_THETA, deck + 0.75),
                (BQD_R + a0 - ri, 0.8, 1.5), R)
    P = C + e_r * STAIR_A + e_t * STAIR_B
    sb.collider("Box", "BqdPlinth", root, P + Vector((0, 0, PLINTH_TOP / 2)), (3.7, 3.4, PLINTH_TOP), R)
    sb.collider("Box", "BqdStair", root, P + Vector((0, 0, 0.5 * (PLINTH_TOP + STAIR_TOP))),
                (2.4, 2.6, STAIR_TOP - PLINTH_TOP), R)

    # Deluge plate: one flat cylinder sized to the steel plate, from grade (the vehicle's flat bottom, z 0, with
    # the leg and tower colliders) to its top (0.6 m). KSA cylinder axis = local Y, turned to world Z.
    rx = Matrix.Rotation(_rad(90.0), 3, 'X')
    dd = 2 * DELUGE_R
    sb.collider("Cylinder", "MountDeluge", root, (0, 0, 0.3), (dd, 0.6, dd), rx)
