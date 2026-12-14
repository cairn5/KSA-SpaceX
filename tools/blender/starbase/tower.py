"""The Pad A launch tower (OLIT-1) lattice: base, six identical prefabricated modules, roof/crown with the
lightning mast, carriage rails, QD propellant downcomers and the hoist machinery at its foot. Static: no
actuators.

Built in tower-local coordinates (sb.tower_xf(): u, w along the faces, origin at the tower centre at grade,
front corner column at (+a, +a) pointing at the mount), then turned into the world.

Section heights (reconciled against fullstack.jpg, Commons "Full Stack starship.jpg", 16 Apr 2023):
  I counted the floor beams on the wide (NW) face: 25 floor levels, from the clad base's deck to the roof,
  evenly spaced once the camera's perspective is fitted (5.3-5.7 m, mean 5.5 m), and column splices every
  third floor. With the steel top at 143 m (FAA) that gives
      grade .. 11.0      concrete base: piers, ground floor, clad mezzanine, deck slab   } sections 1-2
      11.0 .. 27.5       first steel: 3 bays                                             }
      27.5 .. 126.5      six prefabricated modules x 16.5 m (3 bays of 5.5 m each)         sections 3-8
      126.5 .. 143.0     roof section: 3 bays (top bay inverted chevron = the diamond),    section 9
                         crown overhang 137.5..143 over the front corner, crown block on top
      143 .. 151         lightning mast (MAST_TOP; see below)
  SPEC's 32 m base + 6 x 18 m modules + 3 m roof (Teslarati's 2021 eyeballed figures) does not fit the
  photo: 21 bays of 6 m would make the tower 158 m. The photo's 16.5 m modules are "~18 m" in round numbers.
  (SPEC tower_bay / tower_module_height / tower_base_height / tower_roof_base are therefore not used here.)
Bracing (photo): every bay on every face is a V (chevron pointing down) from knee gussets at the columns to
  the middle of the floor beam below; the top bay is inverted, so the top two bays read as a diamond.
Crown overhang: an L-shaped box truss CROWN_OUT = 3.2 m past both front faces (plus the corner square),
  137.5..143 m (OSM top building part 137..143 m). fullstack.jpg (NW) shows it ~5.8 m past the port column's
  silhouette, which this camera geometry reproduces with 3.2 m; Jurvetson's Flight 5 telephoto (from the S)
  gives ~3 m past the silhouette on the mount side. Its end faces carry one long diagonal each, from the
  outer bottom corner up to the face (ph_crown); nothing hangs below 137.5 m outside the front faces, where
  the carriage rides.
Tone: the lattice reads light, silvery galvanised grey in every sunlit photo (columns brightest), so the
  columns and the face members use the palette's light 'stainless' swatch; interior framing stays
  'steel_grey' (it reads darker, in shade, in the photos).
Lightning mast: fullstack.jpg (16 Apr 2023) shows ~7-9 m above the roof with a weather cross arm on top;
  Commons Tower_and_Booster.jpg (W, 13 Mar 2023) ~12 m with a second cross arm ~1.5 m above the roof. FAA's
  "10 ft rod" (SPEC tower_mast_top 147) does not match the 2023 imagery; modelled to 151 m.
Hoist machinery: the drawworks house is on the back-STARBOARD (SW, -Y) face and the dead spool on the
  back-port (NW, +Y) face near the back corner. NSF 2021-10 puts the winch at the south base and the spool at
  the west base; NSF 2025-08's "drawworks back left" reads the same when the tower is seen from the mount;
  fullstack.jpg shows the annex sticking out of the SW face and nothing big on the NW face. Flip with
  HOIST_SIDE = +1 to put the drawworks on the port side instead.
"""
import math

import bpy
from mathutils import Matrix, Vector

# ---------------------------------------------------------------------------------------------------------
# Local numbers (see the docstring for where they come from)
# ---------------------------------------------------------------------------------------------------------
DECK_Z = 11.0            # top of the clad base's deck slab = first floor of the lattice
BAY = 5.5                # floor-to-floor
BASE_STEEL_BAYS = 3      # 11 .. 27.5
MODULE_BAYS = 3
N_MODULES = 6
MODULE_H = BAY * MODULE_BAYS                       # 16.5
MODULE_Z0 = DECK_Z + BASE_STEEL_BAYS * BAY         # 27.5
ROOF_Z0 = MODULE_Z0 + N_MODULES * MODULE_H         # 126.5
ROOF_BAYS = 3                                      # top at 143.0 = SPEC tower_steel_top
CROWN_Z0 = ROOF_Z0 + 2 * BAY                       # 137.5, crown overhang underside
CROWN_OUT = 3.2          # crown overhang past the two front faces (m); see the docstring
# Crown block: matched to chopsticks.py's travelling block (centre world x = (cpost.x + hinge_x)/2 = -21.90
# with FRAME_N (6.62, 7.10); sheave radius 1.15), so the falls hang plumb at world x -23.05 / -20.75.
CROWN_SHEAVE_UW = 7.14   # crown sheaves' centre at tower-local (7.14, 7.14) = world x -21.90 on the tower axis
CROWN_SHEAVE_R = 1.15    # sheave radius; centre at 143 - 1.15 - 1.0 = 140.85
CROWN_SHEAVE_PITCH = 0.45
MAST_TOP = 151.0         # lightning mast tip (photo read, see the docstring; SPEC tower_mast_top says 147)

PIER_TOP = 7.0           # concrete corner piers
PIER = 2.4
MEZZ_Z = 5.5             # ground-floor ceiling / clad mezzanine floor

# carriage rails: on the front corner column's two outer faces (one each) and on the side columns' front-face
# sides (two each) = Teslarati's "six vertical rails ... three of four legs". From 1 m above the base deck
# (the carriage's foot is at datum - 17 = 13 m at SPEC carriage_min_z 30) to just under the crown overhang.
RAIL_Z0 = DECK_Z + 1.0                             # 12.0
RAIL_Z1 = CROWN_Z0 - 0.5                           # 137.0
RAIL_WEB = 0.25          # standoff from the column face (web n = a .. a+0.25, 0.16 thick)
RAIL_HEAD = 0.20         # head depth; head n = a+0.25 .. a+0.45 (chopsticks.py SKATE_N cheeks are built on this)
RAIL_HEAD_W = 0.36
RAIL_BRACKET_W = 0.36    # brackets no wider than the head, so the skate cheeks (n >= a+0.27) pass them
RAIL_SIDE_OFFSET = 0.5   # the side columns' rail pair, either side of the column face centre

# members
FACE_INSET = 0.45        # face member centre plane, inside the column's outer face
FACE_DEPTH = 0.45        # face member size normal to the face
FLOOR_BEAM_H = 0.8
DIAG_W = 0.55
SHAFT = 1.4              # elevator shaft half-width (posts at +/-SHAFT)

# The two propellant downcomers: (w of the vertical run, turn height, QD_FEED line it ends on). They turn at
# the white header across the NW face in fullstack.jpg (ph_mid: ~90-92 m; QD arm ~91 m), one level each so
# the runs cross clear; the levels also clear the face V-diagonals where they leave through the -w face and
# qd_arm.py's diagonal mount brace (z ~89.6 at u 3.0).
# where they leave the tower: qd_arm.py's two white feed lines on the starboard column's -w face
# (tower-local u 3.0 / 3.8, w -6.95 / -7.1, radii 0.26 / 0.22); the header ends on them
QD_FEED = ((3.0, -6.95, 0.26), (3.8, -7.1, 0.22))
DOWNCOMERS = ((3.4, 90.4, 1), (4.1, 91.6, 0))
CONDUIT_TOP = 98.1       # black conduit on the back column (ph_mid: ends at the floor ~99 m)
HOIST_SIDE = -1          # -1: drawworks on the back-starboard (SW, -Y) face, dead spool on the NW face
ANNEX_OUT = 5.6          # drawworks annex depth off the face (ph_base: canopy ~5-6 m past the back column)


def build(sb, ctx):
    S = sb.SPEC
    root = ctx["tower_root"]
    coll = ctx["coll_tower"]
    cx, cy = S["tower_centre"]
    a = S["tower_side"] / 2.0                       # 6.1, outer column faces
    col = S["tower_column"]                         # 1.7
    ci = a - col                                    # 4.4, column inner faces
    cc = a - col / 2.0                              # 5.25, column centres
    top = S["tower_steel_top"]
    assert abs(ROOF_Z0 + ROOF_BAYS * BAY - top) < 1e-6, "section heights must end at the steel top"

    XF = sb.tower_xf()
    R45 = XF.to_3x3()

    def to_world(mb, z0):
        mb.transform(XF @ Matrix.Translation((0, 0, z0)))

    def attach(ob, loc):
        """Parent to the root keeping the world position `loc`. (MeshBuilder.to_object(parent=...) reads
        ob.matrix_world right after setting ob.location, before the depsgraph has updated it, so the object
        snaps back to the world origin; this sets the parent inverse explicitly instead.)"""
        ob.location = loc
        ob.parent = root
        ob.matrix_parent_inverse = root.matrix_world.inverted()
        return ob

    def finish(mb, mesh_id, name, z0):
        to_world(mb, z0)
        ob = mb.to_object(sb.SUB + mesh_id, name, coll, origin=(cx, cy, z0))
        return attach(ob, (cx, cy, z0))

    # faces: (outward normal, tangent) in tower-local (u, w); +u = front-starboard, +w = front-port
    FACES = [((1, 0), (0, 1)), ((0, 1), (-1, 0)), ((-1, 0), (0, -1)), ((0, -1), (1, 0))]

    def fp(face, d, s, z):
        (nx, ny), (tx, ty) = face
        return Vector((nx * d + tx * s, ny * d + ty * s, z))

    def plate(mb, p0, p1, p2, normal, th, mat="steel_grey"):
        """Triangular plate (gusset) th thick about the plane of p0 p1 p2."""
        n = Vector(normal).normalized() * (th / 2)
        pts = [Vector(p) - n for p in (p0, p1, p2)] + [Vector(p) + n for p in (p0, p1, p2)]
        faces = [(0, 2, 1), (3, 4, 5), (0, 1, 4, 3), (1, 2, 5, 4), (2, 0, 3, 5)]
        mb._faces(pts, faces, mat)

    dface = a - FACE_INSET                           # face member centre plane

    # ---- lattice pieces -------------------------------------------------------------------------------
    FACE_MAT = "stainless"                           # light galvanised members (see the docstring)

    def columns(mb, z0, z1, mat=FACE_MAT, splices=()):
        for su in (-1, 1):
            for sw in (-1, 1):
                mb.box((su * cc, sw * cc, (z0 + z1) / 2), (col, col, z1 - z0), mat=mat)
                for zs in splices:                   # splice plates: a faint darker band (ph_mid)
                    mb.box((su * cc, sw * cc, zs), (col + 0.04, col + 0.04, 0.18), mat="steel_grey")

    def floor_beams(mb, z):
        """The four face floor beams with their top at z."""
        for f in FACES:
            mb.ibeam(fp(f, dface, -ci, z - FLOOR_BEAM_H / 2), fp(f, dface, ci, z - FLOOR_BEAM_H / 2),
                     FACE_DEPTH, FLOOR_BEAM_H, up=(0, 0, 1), mat=FACE_MAT)

    def bay(mb, zb, inverted=False):
        """Face bracing of one bay (floor beam at zb not included): V, or inverted V (the top bay)."""
        zt = zb + BAY
        for f in FACES:
            n = Vector((f[0][0], f[0][1], 0))
            # knee gussets under and over every floor beam end, both columns
            for s in (-1, 1):
                x0 = s * ci
                x1 = s * (ci - 1.3)
                plate(mb, fp(f, dface, x0, zt - FLOOR_BEAM_H), fp(f, dface, x0, zt - 2.3),
                      fp(f, dface, x1, zt - FLOOR_BEAM_H), n, 0.3, mat=FACE_MAT)
                plate(mb, fp(f, dface, x0, zb), fp(f, dface, x0, zb + 1.3),
                      fp(f, dface, s * (ci - 0.9), zb), n, 0.3, mat=FACE_MAT)
            if not inverted:
                apex = fp(f, dface, 0, zb + 0.1)
                for s in (-1, 1):
                    mb.beam(fp(f, dface, s * (ci - 0.15), zt - 1.5), apex, DIAG_W, FACE_DEPTH,
                            up=tuple(n), mat=FACE_MAT)
                plate(mb, fp(f, dface, -1.0, zb), fp(f, dface, 1.0, zb), fp(f, dface, 0, zb + 1.1), n, 0.3,
                      mat=FACE_MAT)
            else:
                apex = fp(f, dface, 0, zt - FLOOR_BEAM_H - 0.1)
                for s in (-1, 1):
                    mb.beam(fp(f, dface, s * (ci - 0.15), zb + 1.0), apex, DIAG_W, FACE_DEPTH,
                            up=tuple(n), mat=FACE_MAT)
                plate(mb, fp(f, dface, -1.0, zt - FLOOR_BEAM_H), fp(f, dface, 1.0, zt - FLOOR_BEAM_H),
                      fp(f, dface, 0, zt - FLOOR_BEAM_H - 1.1), n, 0.3, mat=FACE_MAT)

    def floor_plan(mb, z):
        """Internal floor framing at a floor level: face mid-points to the shaft, shaft girts."""
        zc = z - 0.25
        for f in FACES:
            mb.beam(fp(f, dface - FACE_DEPTH / 2, 0, zc), fp(f, SHAFT, 0, zc), 0.35, 0.5)
        for f in FACES:
            mb.beam(fp(f, SHAFT, -SHAFT, zc), fp(f, SHAFT, SHAFT, zc), 0.3, 0.4)

    def shaft(mb, z0, z1, braced=True):
        """Central elevator shaft: four posts, one diagonal per side per bay."""
        for su in (-1, 1):
            for sw in (-1, 1):
                mb.box((su * SHAFT, sw * SHAFT, (z0 + z1) / 2), (0.35, 0.35, z1 - z0))
        if braced:
            z = z0
            k = 0
            while z + BAY <= z1 + 1e-6:
                for i, f in enumerate(FACES):
                    sgn = 1 if (i + k) % 2 else -1
                    mb.beam(fp(f, SHAFT, -sgn * SHAFT, z + 0.3), fp(f, SHAFT, sgn * SHAFT, z + BAY - 0.3),
                            0.18, 0.18, mat="steel_dark")
                z += BAY
                k += 1

    def stairs(mb, zb):
        """Switch-back stair beside the shaft (back-port side): two flights and a mid landing per bay. Thin
        stringers only (the photos show light framing here, not solid flights)."""
        z1 = zb + 0.05
        zm = zb + BAY / 2
        ua, ub = -2.15, -3.2
        for u, w0, z0_, w1, z1_ in ((ua, -2.0, z1, 2.0, zm), (ub, 2.0, zm, -2.0, zb + BAY + 0.05)):
            for du in (-0.42, 0.42):
                mb.beam((u + du, w0, z0_), (u + du, w1, z1_), 0.12, 0.3, mat="steel_grey")
        mb.box(((ua + ub) / 2, 2.45, zm - 0.06), (2.1, 0.9, 0.12), mat="steel_grey")
        mb.box(((ua + ub) / 2, -2.45, z1 - 0.06), (2.1, 0.9, 0.12), mat="steel_grey")
        for w in (-2.9, 2.9):                         # stair posts (clear of the downcomers at u -3.95)
            mb.box((-3.45, w, zb + BAY / 2), (0.16, 0.16, BAY))

    made = {}

    # =========================================================================================================
    # TowerModule: one mesh shared by the six prefabricated modules (module-local z 0 .. 16.5)
    # =========================================================================================================
    mb = sb.MeshBuilder()
    columns(mb, 0.0, MODULE_H, splices=(1.2,))
    for k in range(MODULE_BAYS):
        zb = k * BAY
        floor_beams(mb, zb)
        bay(mb, zb)
        floor_plan(mb, zb)
        stairs(mb, zb)
    shaft(mb, 0.0, MODULE_H)
    first = finish(mb, "TowerModule", "Tower module 1", MODULE_Z0)
    made["tower_module_1"] = first
    for i in range(1, N_MODULES):
        ob = bpy.data.objects.new(f"Tower module {i + 1}", first.data)      # shares the mesh
        coll.objects.link(ob)
        made[f"tower_module_{i + 1}"] = attach(ob, (cx, cy, MODULE_Z0 + i * MODULE_H))

    # =========================================================================================================
    # TowerBase: grade .. 27.5 (concrete piers, ground floor, clad mezzanine, deck, three steel bays)
    # =========================================================================================================
    mb = sb.MeshBuilder()
    # plinth under the whole footprint, 3 m into the ground (mesh only; the colliders stop at grade)
    mb.box((0, 0, -1.45), (2 * a + 2.0, 2 * a + 2.0, 3.1), mat="concrete")
    # concrete corner piers, then clad column stubs up to the deck
    for su in (-1, 1):
        for sw in (-1, 1):
            mb.box((su * cc, sw * cc, PIER_TOP / 2), (PIER, PIER, PIER_TOP), mat="concrete")
            mb.box((su * cc, sw * cc, (PIER_TOP + DECK_Z) / 2), (col + 0.4, col + 0.4, DECK_Z - PIER_TOP),
                   mat="stainless")
    # ground floor: blast walls flush on the two front faces, recessed rooms behind the back faces
    wall = 0.6
    mb.box((a - 0.2 - wall / 2, 0.0, MEZZ_Z / 2), (wall, 2 * ci, MEZZ_Z), mat="concrete")       # +u face
    mb.box((0.0, a - 0.2 - wall / 2, MEZZ_Z / 2), (2 * ci, wall, MEZZ_Z), mat="concrete")       # +w face
    rb = -ci + 1.2                                                                             # back walls
    mb.box(((rb + a - 0.2) / 2, rb + 0.25, MEZZ_Z / 2), (a - 0.2 - rb, 0.5, MEZZ_Z), mat="steel_dark")
    mb.box((rb + 0.25, (rb + a - 0.2) / 2, MEZZ_Z / 2), (0.5, a - 0.2 - rb, MEZZ_Z), mat="steel_dark")
    for (du, dw) in ((0.0, rb - 0.02), (rb - 0.02, 0.0)):                                      # roll-up doors
        if du == 0.0:
            mb.box((1.2, dw, 2.4), (3.6, 0.1, 4.6), mat="black")
        else:
            mb.box((dw, 1.2, 2.4), (0.1, 3.6, 4.6), mat="black")
    # mezzanine slab and the clad storey above it
    mb.box((0, 0, MEZZ_Z - 0.25), (2 * a + 0.3, 2 * a + 0.3, 0.5), mat="concrete")
    clad_z0, clad_z1 = MEZZ_Z, DECK_Z - 0.8
    # (fullstack.jpg: mid-grey stainless panelling with dark seams between a light slab and a light deck)
    mb.box((0, 0, (clad_z0 + clad_z1) / 2), (2 * a - 0.5, 2 * a - 0.5, clad_z1 - clad_z0), mat="stainless")
    for f in FACES:                                     # panel seams on the cladding
        for s in (-3.0, -1.0, 1.0, 3.0):
            mb.box(fp(f, a - 0.22, s, (clad_z0 + clad_z1) / 2), (0.14, 0.14, clad_z1 - clad_z0),
                   mat="steel_dark")
    # deck slab with a stainless fascia
    mb.box((0, 0, DECK_Z - 0.4), (2 * a + 0.6, 2 * a + 0.6, 0.8), mat="concrete")
    mb.box((0, 0, DECK_Z - 0.55), (2 * a + 0.7, 2 * a + 0.7, 0.3), mat="stainless")
    # steel above the deck
    columns(mb, DECK_Z, MODULE_Z0)
    for k in range(BASE_STEEL_BAYS):
        zb = DECK_Z + k * BAY
        if k > 0:
            floor_beams(mb, zb)
            floor_plan(mb, zb)
        bay(mb, zb)
        stairs(mb, zb)
    # elevator shaft from grade, the car parked at the ground floor, the ground-floor stair to the deck
    shaft(mb, 0.3, MODULE_Z0, braced=False)
    shaft(mb, DECK_Z, MODULE_Z0)
    mb.box((0, 0, 1.7), (2 * SHAFT - 0.4, 2 * SHAFT - 0.4, 2.8), mat="white")
    stairs(mb, 0.3)
    stairs(mb, MEZZ_Z)
    made["tower_base"] = finish(mb, "TowerBase", "Tower base", 0.0)

    # =========================================================================================================
    # TowerRoof: 126.5 .. 143 (three bays, the top one inverted), roof deck, crown overhang + block, mast
    # =========================================================================================================
    mb = sb.MeshBuilder()
    z0 = ROOF_Z0
    H = top - z0                                         # 16.5, roof-local top
    columns(mb, 0.0, H)
    for k in range(ROOF_BAYS):
        zb = k * BAY
        floor_beams(mb, zb)
        bay(mb, zb, inverted=(k == ROOF_BAYS - 1))
        floor_plan(mb, zb)
        if k < ROOF_BAYS - 1:
            stairs(mb, zb)
    floor_beams(mb, H)
    shaft(mb, 0.0, H - BAY)
    # roof: open joists between the floor beams (both photos show sky through the roof)
    nj = 9
    for i in range(nj):
        w = -ci + 0.5 + i * (2 * ci - 1.0) / (nj - 1)
        mb.beam((-ci, w, H - 0.3), (ci, w, H - 0.3), 0.22, 0.6)
    mb.beam((-ci, 0, H - 0.9), (ci, 0, H - 0.9), 0.4, 0.8)            # central girder under the joists
    # crown overhang: an L of CROWN_OUT past both front faces plus the corner square, 137.5 .. 143; it
    # houses the crown sheaves, the hoist falls leave through its open underside
    co = a + CROWN_OUT
    czb = CROWN_Z0 - z0                                  # overhang underside, roof-local (11.0)
    lo = 0.6                                             # inner end of the overhang along each face
    # top: joists across the band; bottom: a light frame
    njo = int((co - lo) / 1.1) + 1
    for i in range(njo):
        t = lo + 0.3 + i * (co - lo - 0.6) / (njo - 1)
        mb.beam((a - 0.2, t, H - 0.3), (co, t, H - 0.3), 0.22, 0.6)    # past the +u face, along u
        if t < a:
            mb.beam((t, a - 0.2, H - 0.3), (t, co, H - 0.3), 0.22, 0.6)  # past the +w face, along w
    for t in (lo + 0.3, (lo + a) / 2, a - 0.3):
        mb.beam((a, t, czb + 0.3), (co, t, czb + 0.3), 0.3, 0.5)
        mb.beam((t, a, czb + 0.3), (t, co, czb + 0.3), 0.3, 0.5)
    # edge beams of the overhang (box frame), top and bottom
    edge_pts = [(co, lo), (co, co), (lo, co)]
    for zz in (H - 0.45, czb + 0.35):
        for p, q in zip(edge_pts[:-1], edge_pts[1:]):
            mb.beam((p[0], p[1], zz), (q[0], q[1], zz), 0.45, 0.7, mat=FACE_MAT)
        mb.beam((a, lo, zz), (co, lo, zz), 0.4, 0.6, mat=FACE_MAT)
        mb.beam((lo, a, zz), (lo, co, zz), 0.4, 0.6, mat=FACE_MAT)
    # posts at the overhang's outer corners and its ends
    for (pu, pw) in ((co, co), (co, lo), (lo, co), (co, (lo + co) / 2), ((lo + co) / 2, co)):
        mb.box((pu - 0.2, pw - 0.2, (czb + H) / 2), (0.45, 0.45, H - czb), mat=FACE_MAT)
    # diagonals in the overhang's outer faces (X per panel)
    for (p, q) in (((co, lo), (co, (lo + co) / 2)), ((co, (lo + co) / 2), (co, co)),
                   ((lo, co), ((lo + co) / 2, co)), (((lo + co) / 2, co), (co, co))):
        mb.beam((p[0] - 0.2, p[1] - 0.2, czb + 0.6), (q[0] - 0.2, q[1] - 0.2, H - 0.8), 0.3, 0.3, mat=FACE_MAT)
        mb.beam((q[0] - 0.2, q[1] - 0.2, czb + 0.6), (p[0] - 0.2, p[1] - 0.2, H - 0.8), 0.3, 0.3, mat=FACE_MAT)
    # the cantilever's main diagonal in each end face of the L: from the outer bottom corner up to the tower
    # face near the top (ph_crown.png: the long strut seen end-on from the NW). It stays inside the overhang
    # (z >= 137.5), so nothing outside the front faces hangs into the carriage's path.
    mb.beam((co - 0.3, lo + 0.2, czb + 0.4), (a + 0.25, lo + 0.2, H - 0.7), 0.45, 0.45, mat=FACE_MAT)
    mb.beam((lo + 0.2, co - 0.3, czb + 0.4), (lo + 0.2, a + 0.25, H - 0.7), 0.45, 0.45, mat=FACE_MAT)
    # lower walkway along the overhang's outer edges, with its handrail (ph_crown.png: a railed deck at the
    # bottom outer edge). 0.9 m wide, so the middle of the underside stays open for the hoist falls.
    for (u0, u1, w0, w1) in ((co - 1.05, co - 0.15, lo + 0.3, co - 0.15), (lo + 0.3, co - 1.05, co - 1.05, co - 0.15)):
        mb.box(((u0 + u1) / 2, (w0 + w1) / 2, czb + 0.65), (u1 - u0, w1 - w0, 0.1), mat="grating")
    for p, q in (((co - 0.15, lo + 0.3), (co - 0.15, co - 0.15)), ((lo + 0.3, co - 0.15), (co - 0.15, co - 0.15))):
        P, Q = Vector(p), Vector(q)
        for zz in (czb + 0.7 + 1.1, czb + 0.7 + 0.55):
            mb.beam((P.x, P.y, zz), (Q.x, Q.y, zz), 0.07, 0.07)
        n = max(1, int(round((Q - P).length / 2.0)))
        for i in range(n + 1):
            r = P + (Q - P) * (i / n)
            mb.box((r.x, r.y, czb + 0.7 + 0.55), (0.08, 0.08, 1.1))
    # crown block: five sheaves on one shaft along world Y, inside the overhang just past the corner
    kb = CROWN_SHEAVE_UW
    kz = H - CROWN_SHEAVE_R - 1.0
    ydir = Vector((-1, 1, 0)).normalized()               # world +Y in tower-local
    kc = Vector((kb, kb, kz))
    kp = CROWN_SHEAVE_PITCH
    for i in range(5):
        c = kc + ydir * ((i - 2) * kp)
        mb.tube(c - ydir * 0.12, c + ydir * 0.12, CROWN_SHEAVE_R, seg=12, mat="steel_dark", smooth=False)
    kh = 2 * kp + 0.4                                    # bearing blocks just outside the outer sheaves
    mb.tube(kc - ydir * kh, kc + ydir * kh, 0.16, seg=6, mat="steel_dark", smooth=False)
    for s in (-1, 1):                                    # bearing blocks hung from the top frame
        c = kc + ydir * (s * kh)
        mb.box((c.x, c.y, (kz + H - 0.6) / 2), (0.5, 0.5, H - 0.6 - kz + 0.3), mat="steel_dark")
    # aviation-light caps on the column tops and on the overhang's front corner
    for su in (-1, 1):
        for sw in (-1, 1):
            mb.box((su * cc, sw * cc, H + 0.4), (0.9, 0.9, 0.8), mat="steel_dark")
    mb.box((co - 0.3, co - 0.3, H + 0.3), (0.6, 0.6, 0.6), mat="steel_dark")
    # handrails: the roof perimeter (back faces) and the overhang edge
    def railing(p, q, zdeck, post=2.5):
        p, q = Vector(p), Vector(q)
        L = (q - p).length
        n = max(1, int(round(L / post)))
        for zz in (zdeck + 1.1, zdeck + 0.55):
            mb.beam((p.x, p.y, zz), (q.x, q.y, zz), 0.07, 0.07)
        for i in range(n + 1):
            r = p + (q - p) * (i / n)
            mb.box((r.x, r.y, zdeck + 0.55), (0.08, 0.08, 1.1))
    rail_r = a - 0.1
    railing((-rail_r, -rail_r), (rail_r, -rail_r), H)
    railing((-rail_r, -rail_r), (-rail_r, rail_r), H)
    railing((rail_r, -rail_r), (rail_r, lo), H)
    railing((-rail_r, rail_r), (lo, rail_r), H)
    railing((co - 0.1, lo), (co - 0.1, co - 0.1), H)
    railing((lo, co - 0.1), (co - 0.1, co - 0.1), H)
    # lightning mast at the centre: a thin tapered pole with the weather-station cross arm at the top and a
    # second cross arm ~1.5 m above the roof (Tower_and_Booster.jpg); see the docstring for its height
    mz1 = MAST_TOP - z0
    mb.box((0, 0, H + 0.3), (1.2, 1.2, 0.6), mat="steel_dark")
    mb.tube((0, 0, H + 0.6), (0, 0, mz1), 0.22, 0.07, seg=6, mat="steel_grey", smooth=False)
    xa = Vector((1, -1, 0)).normalized()                 # cross arms along world X
    for zz, half in ((mz1 - 0.5, 0.9), (H + 1.5, 0.7)):
        mb.beam(Vector((0, 0, zz)) - xa * half, Vector((0, 0, zz)) + xa * half, 0.08, 0.08)
    mb.box((0, 0, mz1 - 0.3), (0.25, 0.25, 0.3), mat="steel_dark")           # anemometer head
    made["tower_roof"] = finish(mb, "TowerRoof", "Tower roof", z0)

    # =========================================================================================================
    # TowerRails: the six carriage rails, one mesh, 12 .. 137 m
    # =========================================================================================================
    mb = sb.MeshBuilder()
    zr = (RAIL_Z0 + RAIL_Z1) / 2
    hr = RAIL_Z1 - RAIL_Z0
    rails = []                                           # (face normal (u,w), position along the face plane)
    rails.append(((1, 0), cc))                           # front column, +u face, centred
    rails.append(((0, 1), cc))                           # front column, +w face, centred
    for s in (-1, 1):
        rails.append(((1, 0), -cc + s * RAIL_SIDE_OFFSET))   # starboard column (+u, -w), its +u face
        rails.append(((0, 1), -cc + s * RAIL_SIDE_OFFSET))   # port column (-u, +w), its +w face
    for (nu, nw), t in rails:
        for d0, d1, wdt, m in ((0.0, RAIL_WEB, 0.16, "steel_dark"),
                               (RAIL_WEB, RAIL_WEB + RAIL_HEAD, RAIL_HEAD_W, "steel_grey")):
            dc = a + (d0 + d1) / 2
            if nu:
                mb.box((dc, t, zr), (d1 - d0, wdt, hr), mat=m)
            else:
                mb.box((t, dc, zr), (wdt, d1 - d0, hr), mat=m)
        # brackets every bay
        z = RAIL_Z0 + 1.0
        while z < RAIL_Z1:
            if nu:
                mb.box((a + RAIL_WEB / 2, t, z), (RAIL_WEB, RAIL_BRACKET_W, 0.3), mat="steel_dark")
            else:
                mb.box((t, a + RAIL_WEB / 2, z), (RAIL_BRACKET_W, RAIL_WEB, 0.3), mat="steel_dark")
            z += BAY
    made["tower_rails"] = finish(mb, "TowerRails", "Tower rails", 0.0)

    # =========================================================================================================
    # TowerPipes: the white propellant downcomers inside the port side and their header across the tower at
    # the QD level, out through the starboard (-w) face onto qd_arm.py's feed lines; the black conduit
    # =========================================================================================================
    mb = sb.MeshBuilder()
    # Downcomers just inside the NW (-u) face near the port column (fullstack.jpg: two white verticals by the
    # port column), from the ground floor through the deck. At its turn height each one turns along -w (the white
    # header across the NW face, ph_mid.png), then along +u inside the -w face, then out through that face
    # to end on its QD feed line (QD_FEED). Lanes: along w at u = -4.0, along u at w = -4.0, one level each.
    lane = -ci + 0.4                                     # -4.0
    for pw, zt, k in DOWNCOMERS:
        qu, qw, r = QD_FEED[k]
        pts = [(lane, pw, 0.3), (lane, pw, zt), (lane, lane, zt), (qu, lane, zt), (qu, qw, zt)]
        for p, q in zip(pts[:-1], pts[1:]):
            mb.tube(p, q, r, seg=8, mat="white", smooth=False)
        for p in pts[1:-1]:                              # elbows
            mb.box(p, (2.2 * r, 2.2 * r, 2.2 * r), mat="white")
        for z in range(int(DECK_Z) + 3, int(zt) - 2, 11):     # clamps to the face floor beams' level
            mb.box(((lane - dface) / 2, pw, z), (dface + lane, 0.12, 0.25), mat="steel_grey")
    # three white open frames (valve racks?) on the floor just above the header (ph_mid.png, ~94-96 m)
    zf = DECK_Z + 15 * BAY                               # 93.5 floor
    for wf in (-1.2, 0.0, 1.2):
        for dw in (-0.45, 0.45):
            mb.box((lane, wf + dw, zf + 1.7), (0.12, 0.12, 3.4), mat="white")
        for zz in (zf + 1.1, zf + 3.35):
            mb.box((lane, wf, zz), (0.12, 1.02, 0.12), mat="white")
    # the black conduit: two dark pipes flat on the NW (-u) face of the back column, over its inner edge, from
    # the base deck to the floor at ~99 m (ph_mid.png / ph_base.png; identity unconfirmed: cable/utility runs)
    cu = -(a + 0.3)
    for cw in (-ci + 0.5, -ci - 0.2):                    # w -3.9 and -4.6
        mb.tube((cu, cw, DECK_Z), (cu, cw, CONDUIT_TOP), 0.22, seg=8, mat="black", smooth=False)
    for z in range(int(DECK_Z) + 5, int(CONDUIT_TOP) - 2, 11):  # straps onto the column face
        mb.box((cu, -ci + 0.15, z), (0.5, 1.3, 0.2), mat="steel_dark")
    made["tower_pipes"] = finish(mb, "TowerPipes", "Tower pipes", 0.0)

    # =========================================================================================================
    # TowerGround: drawworks house + mezzanine annex (back face, HOIST_SIDE), dead spool (other back face)
    # =========================================================================================================
    mb = sb.MeshBuilder()
    # The back faces: -w (normal world -X-Y, starboard) and -u (normal world -X+Y, port).
    if HOIST_SIDE < 0:
        dw_face, sp_face = ((0, -1), (1, 0)), ((-1, 0), (0, -1))
    else:
        dw_face, sp_face = ((-1, 0), (0, -1)), ((0, -1), (1, 0))
    f = dw_face
    out0, out1 = a + 0.45, a + ANNEX_OUT                 # house depth off the face
    s0, s1 = -5.5, 5.5
    hh = MEZZ_Z - 0.2

    def fbox(face, d0, d1, t0, t1, z0_, z1_, mat):
        c = fp(face, (d0 + d1) / 2, (t0 + t1) / 2, (z0_ + z1_) / 2)
        (nx, ny), _ = face
        sx = abs(d1 - d0) if nx else abs(t1 - t0)
        sy = abs(t1 - t0) if nx else abs(d1 - d0)
        mb.box(c, (sx, sy, z1_ - z0_), mat=mat)

    # drawworks house: dark, set back from the NW end, which is an open bay of posts and a diagonal strut
    # under the mezzanine (ph_base.png: open dark framing below the mezzanine)
    sh0 = s0 + 3.0
    fbox(f, out0, out1, sh0, s1, 0.0, hh, "steel_dark")                   # drawworks house
    fbox(f, out0 - 0.1, out1 + 0.15, s0 - 0.15, s1 + 0.15, hh, hh + 0.3, "steel_grey")   # mezzanine floor
    for d in (out0 + 0.2, out1 - 0.2):                                    # open bay posts
        fbox(f, d - 0.2, d + 0.2, s0 - 0.1, s0 + 0.3, 0.0, hh, "steel_grey")
    mb.beam(fp(f, out1 - 0.2, s0 + 0.1, 0.3), fp(f, out1 - 0.2, sh0 - 0.1, hh - 0.2), 0.25, 0.25)
    mb.beam(fp(f, (out0 + out1) / 2, s0 + 0.1, hh - 0.4), fp(f, (out0 + out1) / 2, sh0, hh - 0.4), 0.3, 0.4)
    fbox(f, out1 + 0.02, out1 + 0.06, -2.0, 2.0, 0.2, 4.4, "black")       # roll-up door
    fbox(f, out0 - 0.1, out0 + 1.2, -1.2, 1.2, hh + 0.3, hh + 1.6, "steel_dark")   # fairlead box (fast line)
    # canopy at deck level over the mezzanine, on four posts, with knee struts
    fbox(f, a + 0.3, out1 + 0.3, s0 - 0.3, s1 + 0.3, DECK_Z - 0.6, DECK_Z - 0.2, "steel_grey")
    for t in (s0, s1):
        for d in (out0 + 0.2, out1 - 0.1):
            fbox(f, d - 0.2, d + 0.2, t - 0.2 if t < 0 else t - 0.2, t + 0.2, hh + 0.3, DECK_Z - 0.6,
                 "steel_grey")
        mb.beam(fp(f, out1 - 0.1, t, hh + 0.4), fp(f, a + 0.2, t, hh + 3.5), 0.25, 0.25)
    # mezzanine railing
    for (p, q) in (((out1 - 0.1, s0), (out1 - 0.1, s1)), ((out0, s0), (out1 - 0.1, s0)),
                   ((out0, s1), (out1 - 0.1, s1))):
        P, Q = fp(f, p[0], p[1], 0), fp(f, q[0], q[1], 0)
        for zz in (hh + 1.4, hh + 0.85):
            mb.beam((P.x, P.y, zz), (Q.x, Q.y, zz), 0.07, 0.07, mat="yellow")
        n = max(1, int((Q - P).length / 2.0))
        for i in range(n + 1):
            r = P + (Q - P) * (i / n)
            mb.box((r.x, r.y, hh + 0.85), (0.08, 0.08, 1.1), mat="yellow")
    # dead spool skid near the back corner: base frame, two A-frame cheeks, the drum
    f = sp_face
    d0, d1 = a + 0.6, a + 3.4
    t0, t1 = 2.0, 5.2                                    # toward the back corner along this face
    fbox(f, d0, d1, t0, t1, 0.0, 0.5, "steel_dark")
    dc = (d0 + d1) / 2
    for t in (t0 + 0.25, t1 - 0.25):
        fbox(f, dc - 1.0, dc + 1.0, t - 0.12, t + 0.12, 0.5, 1.9, "steel_dark")
    mb.tube(fp(f, dc, t0 + 0.45, 2.0), fp(f, dc, t1 - 0.45, 2.0), 0.9, seg=12, mat="grating", smooth=False)
    for t in (t0 + 0.4, t1 - 0.4):                       # drum flanges
        mb.tube(fp(f, dc, t - 0.05, 2.0), fp(f, dc, t + 0.05, 2.0), 1.15, seg=12, mat="steel_dark",
                smooth=False)
    fbox(f, d0 - 0.2, d0 + 0.8, t1 + 0.2, t1 + 1.2, 0.0, 1.5, "steel_dark")   # deadline anchor
    made["tower_ground"] = finish(mb, "TowerGround", "Tower ground", 0.0)

    # =========================================================================================================
    # Colliders (on the root, static)
    # =========================================================================================================
    rz = Matrix.Rotation(math.radians(-45.0), 3, 'Z')

    def lbox(name, u0, u1, w0, w1, z0_, z1_):
        c = XF @ Vector(((u0 + u1) / 2, (w0 + w1) / 2, (z0_ + z1_) / 2))
        return sb.collider("Box", name, root, c, (u1 - u0, w1 - w0, z1_ - z0_), rz)

    cols = []
    # the whole lattice, up to the outer column faces only (the rails and the carriage stay outside it)
    cols.append(lbox("Lattice", -a, a, -a, a, 0.0, top))
    # clad base with its slab overhangs and piers
    cols.append(lbox("Base", -a - 0.35, a + 0.35, -a - 0.35, a + 0.35, 0.0, DECK_Z))
    # crown overhang (both arms of the L)
    cols.append(lbox("CrownU", a, co, lo, co, CROWN_Z0, top))
    cols.append(lbox("CrownW", lo, a, a, co, CROWN_Z0, top))
    # lightning mast
    cm = Vector((cx, cy, (top + MAST_TOP) / 2))
    cols.append(sb.collider("Cylinder", "Mast", root, cm, (0.4, MAST_TOP - top, 0.4),
                            Matrix.Rotation(math.radians(90.0), 3, 'X')))

    # ground machinery
    def face_box(name, face, d0_, d1_, t0_, t1_, z0_, z1_):
        (nx, ny), (tx, ty) = face
        us = [nx * d + tx * t for d in (d0_, d1_) for t in (t0_, t1_)]
        ws = [ny * d + ty * t for d in (d0_, d1_) for t in (t0_, t1_)]
        return lbox(name, min(us), max(us), min(ws), max(ws), z0_, z1_)

    cols.append(face_box("Drawworks", dw_face, a + 0.35, out1 + 0.3, s0 - 0.3, s1 + 0.3, 0.0, DECK_Z - 0.2))
    cols.append(face_box("DeadSpool", sp_face, d0 - 0.2, d1, t0, t1 + 1.2, 0.0, 3.2))
    for i, c in enumerate(cols):
        made[f"collider_{i}"] = c
    return made
