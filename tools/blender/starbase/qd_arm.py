"""Ship quick-disconnect arm (SQD arm) of Starbase Pad A's tower (OLIT-1, 2021-2025), and its hinge mount.

Where it hangs (from the photos, see the notes at the end of this docstring):
  The arm hinges on a vertical axis just OUTSIDE the tower's starboard (south) neighbour column, the column at
  tower-local (+a, -a), off that column's outer corner. Extended, it reaches past the front of the starboard front
  face (u = +6.1) to the ship's aft skirt; this is why the carriage cannot pass it while it is deployed. It swings
  clockwise (seen from above) to retract, until it points out from the tower's starboard side, clear of the
  carriage's path along the front face and of the starboard chopstick opened to its full yaw (QD_SWING below).

  Evidence:
  - Commons "Tower-OLM.jpg" (14 Mar 2023, camera east of the tower) and "SpaceX Starbase integration tower quick
    disconnect arm.jpg" ("Q1", 22 Apr 2023, camera east): the arm is on the LEFT (south) side of the tower; end-on
    (extended, aimed at the mount, i.e. at the camera) in the first, near side-on (retracted) in the second.
  - NSF 2021-10 "tower-scaled.jpg" (camera ENE): retracted arm side-on, its hinge post just outside the tower's
    south silhouette, ~21 m projected reach.
  - Commons "Full Stack starship.jpg" (16 Apr 2023, camera NW): extended arm, its root hidden behind the tower and
    the arm emerging past the front corner, with the knee strut under it; the head bottom about level with the
    booster top, a ~2 m dark claw carrier hanging below the ship end, hose loops above it.
  Shape (Oct 2021 side profile, Q1 close-up, Tower-OLM end-on): a vertical hinge post (~9 m) under a "gooseneck"
  shoulder (a horizontal bottom chord and two heavy knee diagonals down to the post foot, meeting the head at ~45 %
  of its length), carrying a ~3.6 m deep, ~4 m wide box-truss head: dark machinery and white insulated lines on
  top (one line drops vertically into the root), railings, tan primer gusset plates under the knee junction and
  under the tip, a big X in the end bay. At the ship end: a wide, shallow end frame with inverted-V bracing, a
  narrow two-level railed cage standing on the deck, and the QD hood ("flower") on a boom at the very tip, with
  white hoses from it back along the deck; below the tip only a narrow claw carrier (modelled lowered, extended
  pose; the real one folds up when retracted).

Numbers not in SPEC are local (QD below), each with its source. SPEC's qd_arm_length (19 m) assumed a hinge at the
front corner; with the hinge at the starboard column the arm is ~29.8 m from hinge axis to the plate. SPEC's
qd_arm_swing (60 deg) is overridden by QD_SWING (see there).
"""
import math
import sys

import bpy
from mathutils import Matrix, Vector

# Local numbers (metres; z values relative to SPEC qd_arm_z, the booster top = ship base on the mount).
QD = {
    # Hinge axis in tower-local (u, w): off the starboard column's outer corner (column outer faces u=+6.1,
    # w=-6.1). The carriage (chopsticks.py) wraps that column out to u = 8.1, w = -6.65, up to 7.6 m above its
    # datum: at u = 9.6 the extended arm's inner edge (half width 2.0) passes that corner at u >= 8.5, so the
    # arm and the carriage parked at its rest height do not overlap, and the post (sweep radius 2.3 m) clears it
    # in every pose. Photo estimate (Tower-OLM.jpg, tower-scaled.jpg): post ~1-3 m outside the tower's south
    # silhouette.
    "hinge_tl": (9.6, -9.2),
    "half_width": 2.0,          # arm truss half width (t). Tower-OLM.jpg end-on: end frame ~4.3 m wide, ~3.3 tall
    "post_half_s": 1.2,         # hinge post half depth along the arm
    "post_bottom": -8.0,        # post foot (rel z0). tower-scaled.jpg: post ~9 m under the head
    "head_bottom": 0.3,         # head bottom chord. fullstack.jpg: about level with the booster top
    "head_top": 3.6,            # head top chord (deck). Tower-OLM end-on ~3.3 m; fullstack.jpg: shallow, rails above
    "head_start": 6.0,          # where the head reaches full depth (s from the axis). tower-scaled: ~6 m
    "knee_end": 14.0,           # knee diagonals meet the head bottom chord. Q1: ~45 % of the arm's length
    "end_len": 1.4,             # end frame length along s (wide, shallow box at the tip)
    "claw_bottom": -2.0,        # claw carrier foot. fullstack.jpg: ~2.3 m of dark mass below the head at the tip
    "skin_gap": 0.1,            # plate / claw pads to the ship skin (mesh); the collider stops 0.4 m short
    "bay": 3.0,                 # head truss bay
}
# Retract swing (deg). SPEC qd_arm_swing is 60, but at -60 the retracted arm sits inside the starboard chopstick's
# yaw range (it hits the starboard arm opened >= 48 deg with its datum at 84..111 m, catch and stacking heights).
# The real arm is retracted during catches with the chopsticks wide open, so it must clear them: -80 clears the
# starboard arm at its full SPEC arm_yaw_max (60) at every datum, and hits nothing else (tower, mount). To be
# reconciled into SPEC (qd_arm_swing) by its owner.
QD_SWING = 80.0
# Where tower.py's two propellant downcomers come out through the starboard column's -w face onto this module's
# feed lines (tower.py QD_PIPE_Z / QD_FEED: u 3.0 / 3.8, w -6.95 / -7.1). Read from tower.py when it is loaded,
# else these copies.
QD_PIPE_Z_DEFAULT = (89.5, 90.3)


def _rz(deg):
    return Matrix.Rotation(math.radians(deg), 4, 'Z')


def build(sb, ctx):
    S = sb.SPEC
    z0 = S["qd_arm_z"]
    coll = ctx["coll_tower"]
    root = ctx["tower_root"]

    # ---- frame: hinge in world, arm aimed at the ship axis ---------------------------------------------------
    hu, hw = QD["hinge_tl"]
    H = sb.tower_xf() @ Vector((hu, hw, 0.0))
    hx, hy = H.x, H.y
    phi = math.degrees(math.atan2(-hy, -hx))                  # extended heading: hinge -> booster axis (0, 0)
    reach = math.hypot(hx, hy)                                 # hinge axis -> booster axis
    L = reach - S["booster_d"] / 2 - QD["skin_gap"]            # hinge axis -> plate face
    M = Matrix.Translation((hx, hy, 0.0)) @ _rz(phi)           # arm-local (s along arm, t to port side, z) -> world
    R3 = _rz(phi).to_3x3()

    hwid = QD["half_width"]
    ps = QD["post_half_s"]
    zb = z0 + QD["post_bottom"]
    zh0 = z0 + QD["head_bottom"]
    zh1 = z0 + QD["head_top"]
    sH = QD["head_start"]
    sE = L - QD["end_len"]                                     # head ends, end frame begins
    sK = QD["knee_end"]
    DK = "steel_dark"
    PRIMER = "concrete"   # tan primer plates: the palette has no tan; "concrete" (pale beige) is the nearest swatch

    def P(s, t, z):
        return Vector((s, t, z))

    # ---- the arm (moving) -------------------------------------------------------------------------------------
    mb = sb.MeshBuilder()
    CH, WB, LT = 0.5, 0.3, 0.22                               # chord, web, light member sizes

    # Hinge post: square truss, corners at s = +/-ps, t = +/-hwid.
    corners = [(-ps, -hwid), (ps, -hwid), (ps, hwid), (-ps, hwid)]
    for s, t in corners:
        mb.beam(P(s, t, zb), P(s, t, zh0), CH, CH, mat=DK)
    levels = [zb, zb + 2.8, zb + 5.6, zh0]
    for k, z in enumerate(levels):
        for i in range(4):
            a, b = corners[i], corners[(i + 1) % 4]
            mb.beam(P(a[0], a[1], z), P(b[0], b[1], z), WB, WB, mat=DK)
        if k + 1 < len(levels):
            z1 = levels[k + 1]
            for i in range(4):                                 # one diagonal per face per bay, alternating
                a, b = corners[i], corners[(i + 1) % 4]
                if (i + k) % 2:
                    a, b = b, a
                mb.beam(P(a[0], a[1], z), P(b[0], b[1], z1), LT, LT, mat=DK)
    # hinge pins (top and bottom knuckles) on the axis
    mb.tube(P(0, 0, zh0), P(0, 0, zh0 + 0.55), 0.45, seg=8, mat=DK, smooth=False)
    mb.tube(P(0, 0, zb - 0.55), P(0, 0, zb), 0.45, seg=8, mat=DK, smooth=False)
    mb.box(P(0, 0, zh0 - 0.15), (2 * ps, 2 * hwid, 0.3), mat=DK)          # pin plates across the post
    mb.box(P(0, 0, zb + 0.15), (2 * ps, 2 * hwid, 0.3), mat=DK)

    # Shoulder: the bottom chord and two heavy, fairly open knee diagonals post-foot -> sK (Q1), sparse webs.
    def knee_z(s):
        return zb + (s - ps) / (sK - ps) * (zh0 - zb)

    knee_nodes = [ps, 5.4, 9.6, sK]
    for t in (-hwid, hwid):
        mb.beam(P(-ps, t, zh0), P(sE, t, zh0), CH, CH, mat=DK)              # bottom chord, post to end frame
        mb.beam(P(ps, t, zb), P(sK, t, zh0), 0.7, 0.7, mat=DK)              # knee diagonal (heaviest member)
        for k, s in enumerate(knee_nodes[1:-1]):
            mb.beam(P(s, t, knee_z(s)), P(s, t, zh0), WB, WB, mat=DK)       # verticals
            sn = knee_nodes[k]
            mb.beam(P(sn, t, zh0), P(s, t, knee_z(s)), LT, LT, mat=DK)      # N-truss diagonals
    for s in knee_nodes[1:-1]:
        mb.beam(P(s, -hwid, knee_z(s)), P(s, hwid, knee_z(s)), WB, WB, mat=DK)  # ties across the knee
    for k in range(len(knee_nodes) - 1):                                    # plan bracing of the knee
        s0, s1 = knee_nodes[k], knee_nodes[k + 1]
        ta, tb = (-hwid, hwid) if k % 2 else (hwid, -hwid)
        mb.beam(P(s0, ta, knee_z(s0)), P(s1, tb, knee_z(s1)), LT, LT, mat=DK)

    # Head: box truss sH..sE at full depth, with a sloped transition from the post top (ps, zh0) up to (sH, zh1).
    # Bays (Q1): two long bays at the root up to the knee junction, ~3 m bays outboard, a full X in the end bay.
    nb = max(2, round((sE - sK) / QD["bay"]))
    nodes = [sH, (sH + sK) / 2] + [sK + (sE - sK) * i / nb for i in range(nb + 1)]

    def top_z(s):
        if s >= sH:
            return zh1
        return zh0 + (s - ps) / (sH - ps) * (zh1 - zh0)

    for t in (-hwid, hwid):
        mb.beam(P(ps, t, zh0), P(sH, t, zh1), CH, CH, mat=DK)                # sloped top chord
        mb.beam(P(sH, t, zh1), P(sE, t, zh1), CH, CH, mat=DK)                # top chord
        sm = (ps + sH) / 2
        mb.beam(P(sm, t, zh0), P(sm, t, top_z(sm)), WB, WB, mat=DK)          # transition vertical
        mb.beam(P(sm, t, top_z(sm)), P(sH, t, zh0), LT, LT, mat=DK)
        for i, s in enumerate(nodes):
            mb.beam(P(s, t, zh0), P(s, t, zh1), WB, WB, mat=DK)              # verticals
            if i + 1 < len(nodes):
                s1 = nodes[i + 1]
                dw = LT + 0.1 if i < 2 else LT + 0.06
                if i == len(nodes) - 2:                                      # end bay: full X
                    mb.beam(P(s, t, zh1), P(s1, t, zh0), dw + 0.05, dw + 0.05, mat=DK)
                    mb.beam(P(s, t, zh0), P(s1, t, zh1), dw + 0.05, dw + 0.05, mat=DK)
                elif i % 2 == 0:                                             # Warren diagonals
                    mb.beam(P(s, t, zh1), P(s1, t, zh0), dw, dw, mat=DK)
                else:
                    mb.beam(P(s, t, zh0), P(s1, t, zh1), dw, dw, mat=DK)
    for i, s in enumerate(nodes):
        for z in (zh0, zh1):
            mb.beam(P(s, -hwid, z), P(s, hwid, z), WB, WB, mat=DK)           # cross ties
        if i + 1 < len(nodes):
            s1 = nodes[i + 1]
            ta, tb = (-hwid, hwid) if i % 2 else (hwid, -hwid)
            mb.beam(P(s, ta, zh0), P(s1, tb, zh0), LT, LT, mat=DK)          # bottom plan bracing
    # Tan primer gusset plates under the bottom chord (Q1, fullstack.jpg): a flat W of two diamonds either side
    # of the knee junction, and a small plate under the end bay.
    rot45 = Matrix.Rotation(math.radians(45.0), 3, 'Z')
    for ds in (-1.45, 1.45):
        mb.box(P(sK + ds, 0, zh0 - 0.3), (2.0, 2.0, 0.06), rot=rot45, mat=PRIMER)
    mb.box(P(sE - 1.2, 0, zh0 - 0.3), (1.5, 1.1, 0.06), mat=PRIMER)
    # deck grating on top, from the transition to the end frame; a walkway on the bottom chords that runs on
    # through the end frame as a low platform (Q1: the bottom platform sticks out at the tip)
    mb.box(P((sH + L - 0.6) / 2, 0, zh1 + 0.3), (L - 0.6 - sH, 2 * hwid + 0.3, 0.1), mat="grating")
    mb.box(P((ps + L - 0.3) / 2, 0, zh0 + 0.3), (L - 0.3 - ps, 2 * hwid - 0.5, 0.08), mat="grating")
    # railings along the deck edges and across the root end
    pz = zh1 + 0.35                                                         # deck walking level
    ztr = pz + 1.1
    npost = max(2, round((sE - sH) / 2.4))
    for t in (-hwid - 0.1, hwid + 0.1):
        for i in range(npost + 1):
            s = sH + (sE - sH) * i / npost
            mb.box(P(s, t, pz + 0.55), (0.07, 0.07, 1.1), mat=DK)
        mb.beam(P(sH, t, ztr), P(sE, t, ztr), 0.06, 0.06, mat=DK)
        mb.beam(P(sH, t, ztr - 0.55), P(sE, t, ztr - 0.55), 0.05, 0.05, mat=DK)
    mb.beam(P(sH, -hwid - 0.1, ztr), P(sH, hwid + 0.1, ztr), 0.06, 0.06, mat=DK)

    # Propellant / pressurant lines (white insulated pipes): from the swivel side of the post along the inside of
    # the transition, up VERTICALLY at the root of the full-depth head (Q1: a white elbow drops into the root),
    # then along the deck to the end frame and down inside it to the plate carrier.
    for t, r in ((-0.85, 0.3), (0.0, 0.24), (0.85, 0.2)):
        zc = pz + r + 0.1
        sv = sH + 0.9 + 0.3 * t
        a = P(ps + 0.5, t, zh0 + 0.35 + r)
        b = P(sv, t, zh0 + 0.35 + r)
        c = P(sv, t, zc)
        d = P(sE - 0.4, t, zc)
        e = P(sE - 0.4, t, z0 + 1.4 + 0.5 * t)
        f = P(L - 0.7, t * 0.6, z0 + 1.4 + 0.5 * t)
        for p0, p1 in ((a, b), (b, c), (c, d), (d, e), (e, f)):
            mb.tube(p0, p1, r, seg=8, mat="white", smooth=False)
        for p in (b, c, d, e):                                               # elbows
            mb.box(p, (2.3 * r, 2.3 * r, 2.3 * r), mat="white")
    for s in nodes[2:-1]:                                                   # pipe saddles
        mb.box(P(s, 0, pz + 0.12), (0.25, 2.6, 0.24), mat=DK)
    # a second deck level inside the head (walkway at mid depth, seen through the side trusses), lines under it
    mb.box(P((sH + sE) / 2, 0, (zh0 + zh1) / 2), (sE - sH, 2 * hwid - 0.4, 0.08), mat="grating")
    for t, r in ((-0.7, 0.2), (0.7, 0.15)):
        zl = (zh0 + zh1) / 2 - 0.35
        mb.tube(P(sH - 1.0, t, zl), P(sE - 0.3, t, zl), r, seg=6, mat="white", smooth=False)
    # Dark machinery on the deck near the tip (Q1: a black drum and valve blocks): two drums (axis across the arm)
    # and two dark valve boxes.
    for ds, td, rr in ((3.6, 0.6, 0.7), (6.8, -0.9, 0.55)):
        mb.tube(P(sE - ds, td - 1.0, pz + rr + 0.15), P(sE - ds, td + 1.0, pz + rr + 0.15), rr, seg=8,
                mat=DK, smooth=False)
    for ds, td, (w, h) in ((9.4, 0.5, (1.1, 1.0)), (11.0, -0.7, (0.9, 1.3))):
        mb.box(P(sE - ds, td, pz + 0.3 + h / 2), (w, 1.0, h), mat=DK)

    # End frame: a wide, shallow box at the tip, no deeper than the head (Tower-OLM.jpg end-on), inverted-V
    # bracing on the outer face; carries the claw carrier below and the cage and QD hood above.
    s_a, s_b = sE, L - 0.6
    ew = hwid + 0.2
    ze0 = zh0 - 0.3
    for s in (s_a, s_b):
        for t in (-ew, ew):
            mb.beam(P(s, t, ze0), P(s, t, zh1), 0.45, 0.45, mat=DK)
    for z in (ze0, zh1):
        for t in (-ew, ew):
            mb.beam(P(s_a, t, z), P(s_b, t, z), WB, WB, mat=DK)
        for s in (s_a, s_b):
            mb.beam(P(s, -ew, z), P(s, ew, z), WB, WB, mat=DK)
    for t in (-ew, ew):                                                     # inverted V on the outer face
        mb.beam(P(s_b, t, ze0), P(s_b, 0, zh1), LT + 0.06, LT + 0.06, mat=DK)
    for t in (-ew, ew):                                                     # side diagonals
        mb.beam(P(s_a, t, ze0), P(s_b, t, zh1), LT, LT, mat=DK)

    # Claw carrier: a narrow frame hanging below the tip to the claw (fullstack.jpg), the ship's QD plate face
    # (dark, small) and two rubber pads at the booster top.
    zc0 = z0 + QD["claw_bottom"]
    cw, c0, c1 = 0.75, L - 1.5, L - 0.45
    for s in (c0, c1):
        for t in (-cw, cw):
            mb.beam(P(s, t, zc0), P(s, t, ze0), 0.35, 0.35, mat=DK)
    for t in (-cw, cw):
        mb.beam(P(c0, t, zc0), P(c1, t, zc0), WB, WB, mat=DK)
        mb.beam(P(c0, t, zc0), P(c1, t, ze0), LT, LT, mat=DK)
    for s in (c0, c1):
        mb.beam(P(s, -cw, zc0), P(s, cw, zc0), WB, WB, mat=DK)
    mb.box(P(L - 0.2, 0, z0 + 1.6), (0.4, 1.5, 1.6), mat=DK)                  # QD plate on the ship's aft skirt
    for t in (-0.55, 0.55):                                                  # claw jaws and pads
        mb.beam(P(c1, t, zc0 + 0.25), P(L - 0.25, t, zc0 + 0.45), 0.35, 0.45, mat=DK)
        mb.box(P(L - 0.12, t, zc0 + 0.45), (0.24, 0.5, 0.7), mat="black")

    # Two-level railed cage standing on the deck over the end frame (Q1, retracted: a narrow ladder tower ~3 m
    # above the deck, a landing part way up; fullstack.jpg, extended, shows little above the railing line at the
    # tip, so it is kept at 2.4 m).
    gw, g0, g1 = 1.3, sE - 2.2, sE + 0.6
    zg1 = pz + 2.4
    for s in (g0, g1):
        for t in (-gw, gw):
            mb.box(P(s, t, (pz + zg1) / 2), (0.12, 0.12, zg1 - pz), mat=DK)
    mb.box(P((g0 + g1) / 2, 0, pz + 1.3), (g1 - g0, 2 * gw, 0.08), mat="grating")   # landing
    for z in (pz + 1.0, zg1 - 0.5, zg1):
        for t in (-gw, gw):
            mb.beam(P(g0, t, z), P(g1, t, z), 0.06, 0.06, mat=DK)
        for s in (g0, g1):
            mb.beam(P(s, -gw, z), P(s, gw, z), 0.06, 0.06, mat=DK)
    # QD hood ("flower") on a boom at the very tip, a little above the deck (Q1: folded up there when retracted;
    # modelled lowered onto the ship, extended), face just off the ship skin; the boom runs back over the cage.
    zq = pz + 1.0
    mb.beam(P(g0 - 0.5, 0, zq + 0.2), P(L - 1.4, 0, zq + 0.2), 0.45, 0.45, mat=DK)
    mb.box(P(L - 0.85, 0, zq), (1.3, 2.4, 1.9), mat=DK)
    mb.box(P(L - 0.12, 0, zq), (0.18, 1.6, 1.2), mat="black")              # seal face
    # White hoses: two from the hood back along the boom over the cage and down to the deck ~9 m inboard (Q1),
    # and two big loops outside the end frame rising above the railings (fullstack.jpg).
    for t, r in ((-0.45, 0.2), (0.45, 0.17)):
        run = [P(L - 1.5, t, zq + 0.55), P(g0 - 1.0, t, zq + 0.75), P(sE - 9.0, t, pz + r)]
        for p0, p1 in zip(run, run[1:]):
            mb.tube(p0, p1, r, seg=8, mat="white", smooth=False)
    for t, r in ((-(ew + 0.45), 0.24), (ew + 0.45, 0.2)):
        loop = [P(sE - 2.6, t * 0.75, pz + r), P(sE - 1.4, t, ztr + 1.0), P(sE + 0.4, t, ztr + 0.9),
                P(L - 0.9, t, zh0 + 0.8), P(L - 0.7, t * 0.5, z0 + 1.0)]
        for p0, p1 in zip(loop, loop[1:]):
            mb.tube(p0, p1, r, seg=8, mat="white", smooth=False)

    mb.transform(M)
    origin = Vector((hx, hy, z0))
    # Parented here, not through to_object(parent=..., origin=...): that reads ob.matrix_world right after setting
    # ob.location, before the depsgraph has evaluated it (identity), and so drops the origin offset.
    qd = mb.to_object(sb.SUB + "QdArm", "QdArm", coll, origin=origin)
    bpy.context.view_layer.update()
    qd.parent = root
    qd.matrix_parent_inverse = root.matrix_world.inverted()
    qd.matrix_world = Matrix.Translation(origin)
    bpy.context.view_layer.update()
    # negative = retract: clockwise seen from above, away from the starboard front face
    # pivot passed explicitly: matrix_world of a just-parented object is not evaluated yet (reads as the origin)
    sb.actuator(qd, "hinge", axis=(0, 0, 1), lo=-QD_SWING, hi=0.0, rate=4.0, pivot=origin)
    face_normal = -45.0                                      # world heading of the starboard front face's normal
    qd["ksa_note"] = (
        f"extended (modelled, 0) aims at the ship; -{QD_SWING:.0f} deg retracts it to heading "
        f"{phi - QD_SWING:.1f} deg ({phi - QD_SWING - face_normal:+.1f} deg off the starboard front face's normal), "
        "clear of the carriage and of the starboard chopstick at full yaw. INTERLOCK: at any pose from 0 to -70 "
        "deg the carriage or a chopstick (some yaw) hits the arm once the carriage datum is above ~86 m; at -75 "
        "and beyond nothing does: keep the carriage datum <= 85.5 m unless the arm is at <= -75 deg.")
    # BVH sweep (work/qd_arm/thresh.py): lowest hitting datum 86.0 at 0 deg, 86-87 to -50, 88-90 to -70, none at -75.
    qd["ksa_interlock"] = "carriage datum outside 85.5..110.5 m unless QdArm <= -75 deg (work/band.py sweep: hits 86.0..109.5)"

    # colliders on the arm (world coords; they ride with it)
    def W(s, t, z):
        return M @ Vector((s, t, z))

    sb.collider("Box", "QdArmPost", qd, W(0, 0, (zb + zh0) / 2), (2 * ps + 0.5, 2 * hwid + 0.5, zh0 - zb), R3)
    sb.beam_collider("QdArmKnee", qd, W(ps, 0, zb + 0.3), W(sK, 0, zh0 - 0.3), 2 * hwid + 0.6, 1.3,
                     up=R3 @ Vector((0, 0, 1)))
    zht = ztr + 0.1                                                         # head box: chords to railing tops
    sb.collider("Box", "QdArmHead", qd, W((ps + sE) / 2, 0, (zh0 - 0.35 + zht) / 2),
                (sE - ps, 2 * hwid + 0.6, zht - zh0 + 0.35), R3)
    s_far = L - 0.4                                                          # 0.5 m short of the ship skin
    sb.collider("Box", "QdArmEnd", qd, W((s_a + s_far) / 2, 0, (zc0 + zh1) / 2),
                (s_far - s_a, 2 * (ew + 0.7), zh1 - zc0 + 0.3), R3)
    sb.collider("Box", "QdArmCage", qd, W((g0 - 0.6 + s_far) / 2, 0, (zh1 + zg1 + 0.1) / 2),
                (s_far - g0 + 0.6, 2 * gw + 0.4, zg1 + 0.1 - zh1), R3)

    # ---- the hinge mount (static), built in tower-local (u, w, z) ----------------------------------------------
    mm = sb.MeshBuilder()
    T = sb.tower_xf()

    def Q(u, w, z):
        return Vector((u, w, z))

    # Attachment on the starboard column's OUTER (w = -6.1) face and one bay along that (side) face, never on the
    # front face u = +6.1 where the carriage rails run.
    wa = -6.1 - 0.3
    att = [(5.2, wa), (2.0, wa)]
    z_top = zh0 + 0.6 + 0.5                  # top housing centre (above the arm's top pin)
    z_bot = zb - 0.6 - 0.5                   # bottom housing centre (below the bottom pin)
    for zc in (z_top, z_bot):
        mm.tube(Q(hu, hw, zc - 0.5), Q(hu, hw, zc + 0.5), 0.85, seg=8, mat=DK, smooth=False)   # hinge housing
        for au, aw in att:
            mm.beam(Q(au, aw, zc), Q(hu, hw, zc), 0.8, 0.8, mat=DK)
        mm.beam(Q(att[0][0] + 0.5, wa, zc), Q(att[1][0] - 0.5, wa, zc), 0.6, 0.6, mat=DK)   # waler on the face
    for au, aw in att:
        mm.beam(Q(au, aw, z_bot - 0.4), Q(au, aw, z_top + 0.4), 0.55, 0.55, mat=DK)       # backbone on the column
    mm.beam(Q(att[0][0], wa, z_bot), Q(att[1][0], wa, z_top), 0.35, 0.35, mat=DK)
    # gussets under the top bracket and over the bottom one, from the backbone to a point on the bracket 3.2 m
    # from the axis (outside the 2.3 m circle the hinge post sweeps)
    dl = math.hypot(att[0][0] - hu, wa - hw)
    gu = hu + (att[0][0] - hu) * 3.2 / dl
    gw_ = hw + (wa - hw) * 3.2 / dl
    mm.beam(Q(att[0][0], wa, z_top - 3.0), Q(gu, gw_, z_top - 0.4), 0.35, 0.35, mat=DK)
    mm.beam(Q(att[0][0], wa, z_bot + 3.0), Q(gu, gw_, z_bot + 0.4), 0.35, 0.35, mat=DK)
    # Feed lines: from where tower.py's downcomers come out through the column's -w face (QD_PIPE_Z), up the
    # face and over the top bracket to the swivel on the hinge axis.
    tower_mod = sys.modules.get("tower")
    pipe_z = getattr(tower_mod, "QD_PIPE_Z", QD_PIPE_Z_DEFAULT)
    zp = z_top + 0.9
    for k, ((pu, r), zs) in enumerate(zip(((3.0, 0.26), (3.8, 0.22)), pipe_z)):
        pw = wa - 0.55 - 0.15 * k
        mm.tube(Q(pu, pw, zs - r), Q(pu, pw, zp + 0.3 * k), r, seg=8, mat="white", smooth=False)
        mm.tube(Q(pu, pw, zp + 0.3 * k), Q(hu, hw, zp + 0.3 * k), r, seg=8, mat="white", smooth=False)
    mm.tube(Q(hu, hw, z_top + 0.5), Q(hu, hw, zp + 0.6), 0.45, seg=8, mat="stainless", smooth=False)  # swivel
    # hydraulic ram housing on the top bracket (the single actuation point)
    mm.box(Q((hu + att[0][0]) / 2, (hw + wa) / 2, z_top + 0.65), (2.2, 0.6, 0.5), mat="yellow")

    mm.transform(T)
    mount = mm.to_object(sb.SUB + "QdArmMount", "QdArmMount", coll, parent=root)

    print(f"[qd_arm] hinge world ({hx:.2f}, {hy:.2f}), heading {phi:.1f} deg extended, "
          f"{phi - QD_SWING:.1f} deg retracted; hinge->plate {L:.2f} m; post z {zb:.1f}..{zh0:.1f}, "
          f"head z {zh0:.1f}..{zh1:.1f}")
    return {"qd_arm": qd, "qd_arm_mount": mount}
