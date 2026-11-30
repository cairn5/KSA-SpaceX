"""Carriage and chopstick arms ("Mechazilla") of Starbase Pad A's tower, the original ~36 m arms (Flights 1-11).

Five moving subparts, parented to the tower part root:
    Carriage            rides the rails on the tower's two front faces; translates on world Z.
    ChopstickPort       +Y arm, hinged on a vertical axis at (hinge_x, +hinge_y); rides the carriage.
    ChopstickStarboard  -Y arm, its mirror image (its own mesh).
    RailCapPort         the port arm's rail cap, the catch rail along the arm's whole top on its struts: the shock
                        absorber (KSAStarbase.dll's sprung rail, CatchStrips). Modelled raised RAIL_CAP_STROKE above the
                        catch datum, it translates straight down (world Z, the arm's up) to it, where it rests on the
                        fixed sleeves of its struts; rides the port arm.
    RailCapStarboard    its mirror image on the starboard arm (its own mesh); rides the starboard arm.

Shapes from the photos (research/dl/img/fullstack.jpg; Commons "Tower_and_Booster.jpg" for the arm profile,
"Starbase launch tower arm, detail" for the root and the white rams, "Construction of Starbase launch tower arm"
for the pipe members, the Pad 1 aerial crop_pad1.png for the plan):
  - each arm is a pipe truss box: a triangular root frame from the hinge (plan) to a straight catch beam; the
    catch beam is about 7 m deep; in elevation the root is a deep open triangle too: heavy top chords level from
    the hinge, heavy knee chords from the catch beam's root down to the hinge column's foot ~15 m below the top,
    two fan struts and one cross strut (a big X) between them. Each arm has a heavy dark hinge column beside its
    axis with three knuckles; the two arms' knuckles interleave (port above each lug level, starboard below)
    between the carriage's knuckle plates. Two stabilizer posts hang under the inner bottom chord near the
    booster station; the catch (landing) rail runs along the inner top edge on dark dampers, flat, with nothing
    standing on it (no catch-point sleds: the pins land on the bare rail). As on the real tower, that rail and its
    struts are the part that moves down under the pins (the user, 2026-11-29 22:20): the rail cap, its own subpart,
    sprung up by the stroke and pressed down onto the dampers' fixed sleeves (the hard stop, where the arm's catch-rail
    collider stands, its top the datum). One catch pad per arm on the inner
    face, 4 m below the rail top at the vehicle station, is the only arm surface that meets a hull (the
    bumpers sit just behind the rail face, the stabilizer pads 0.15 m behind it); a narrow walkway (handrails) runs along
    the outer top chord and the outer root
    leg, the rest of the top is open lattice (as from above in the aerial). One white slewing ram per arm runs
    from a trunnion post on the carriage's hinge head (on the hinge axis) to a crosshead on the root.
    The rams cannot really push from the carriage off the axis: a carriage-fixed cylinder would have to pivot
    as the arm turns, i.e. a third moving subpart driven by a linkage, which the actuator metadata cannot
    express. With the rear eye on the axis the ram stays seated at every yaw.
  - the carriage ("a spine with ribcage-like arms", Teslarati) is two open frames, one outside each front face
    (posts, girders at the foot / knee lug / top lug / top, one diagonal per bay), joined at a chamfered nose at
    the front corner where the hinge head stands (knuckle plates with pin bosses at each lug level, the pins,
    the ram trunnion posts and a cap plate); guide skates (cheeks either side of tower.py's rail heads),
    walkway platforms at the top and ~9.5 m below the datum, and the travelling block hung from an outrigger in
    front of the corner, over the hinges (fullstack.jpg). It spans datum -17.0 .. +7.6 m (handrails included;
    SPEC carriage_height 20 is a guess, this is read from fullstack.jpg).

Travel limits are NOT SPEC's (for the SPEC owner; checked with work/chopsticks/clash.py against all components):
  - datum 35..129, not 30..135: below ~34 the parked arms' stabilizers and catch beams reach the mount ring and
    the BQD hood; above ~129.8 the top platform's handrails reach the crown overhang (137.5 m).
  - the catch beams are parallel when closed on the 9 m ship: at yaw 0 each rail face stands RAIL_FACE_CLOSED
    (hull radius + the catch's snug gap + the pad's proud) from the vehicle axis, so the pads sit snug and the beams
    run straight along the hull instead of pinching in toward the tips. The hinges are SPEC's (0.7 m apart): the
    beams moved in about them (the root frame narrows to meet them), the hinge points did not.
  - arm yaw ARM_YAW_MIN..+60 per arm, and a PAIR limit instead of a per-arm inner stop: the two arms rotate together
    (a swing toward an off-axis ship, each beam staying parallel to the other) and the closing arm of a swing may go
    well past yaw 0; what must not happen is the pair spreading in so far that the facing rail faces, tips and pads
    meet, or the root members meet at the hinges. That rule is KSAStarbase.dll's (CatchGeometry.PairGap, the
    TowerLimiter's pair rule, [[catchArms]] pairClearM / railRootAlongM / railTipAlongM). ARM_YAW_MIN itself is the
    lockstep clash sweep's (the closing arm's root against the carriage and the other arm, the opening arm moving
    the other way with it): see ARM_YAW_MIN below.
  - interlock with the QD arm (qd_arm.py): the starboard arm sweeps the QD arm (QD_NOTE below).

The arm datum (top of the catch rail) is SPEC carriage_rest_z at the modelled pose. All geometry is built in
world coordinates at the modelled pose (carriage at rest, arms at yaw 0); the object origins are then moved to
the pivots.
"""
import math

from mathutils import Matrix, Vector

# ---------------------------------------------------------------------------------------------------------
# Local numbers (not in SPEC). Sources: the photo reads named in the docstring, or guesses marked [G].
# ---------------------------------------------------------------------------------------------------------
CHORD_R = 0.50           # catch-beam chord pipes ~1 m (construction photo)
WEB_R = 0.30             # verticals
DIAG_R = 0.27            # diagonals
XBR_R = 0.22             # transverse / plan bracing
ROOT_TOP_R = 0.60        # root top chords and knee chords: visibly heavier than the catch-beam chords in
KNEE_R = 0.65            #   fullstack.jpg (~1.2-1.5 m against ~1 m, booster 9 m for scale)
FAN_R = 0.42             # the root's few heavy fan struts (no verticals: fullstack.jpg, Pad 2 side-on photos)
SEG = 8                  # pipe sides

TOP_CHORD_DZ = -1.4      # top chord centre below the datum: room for the dampers + catch rail above it
BOT_CHORD_DZ = -7.0      # bottom chord centre: silhouette datum .. -7.5 (Tower_and_Booster: depth/length ~0.22,
                         #   i.e. 7-8 m; real-photos.md ~7 m)
KNEE_DZ = -15.0          # lowest hinge lug = foot of the root's knee chords. Teslarati 2022-01-04 photo of the
                         #   lowered arms (side-on): foot ~2.3x the catch-beam depth below its top; fullstack.jpg
RAIL_W = 1.0             # catch rail plan width (inner top edge of the catch beam) [G]
RAIL_H = 0.5             # catch rail depth; its top is the datum [G]
TRUSS_END = 2.0          # top chords + rail run this far past the last truss vertical (photo: overhung tip)
N_PANELS = 6             # catch beam panels (photo: ~4 m bays)
STAB_X = (-4.17, -0.25)  # stabilizer posts (world x at yaw 0, truss nodes either side of the booster station)
STAB_DROP = 5.0          # stabilizer posts hang this far below the bottom chord (photo ~4-5 m)
BUMPER_X = (-2.2, 1.7)   # compressible bumpers on the inner face, around the pin station
RECESS = 0.02            # the bumpers' and the stabilizer pads' inner faces stand this far BEHIND the rail face,
                         #   so the catch pad is the first arm surface on a hull (the KSAStarbase catch design)
STAB_RECESS = 0.15       # the stabilizer pads (4.5-5 m under the catch beam) further back still: a hull leaning
                         #   a degree toward an arm comes ~0.08 m nearer there than at the beam's foot, and with
                         #   them off the rail-face line the catch's arm face ends at the beam (armBottomM -7.5)
PAD_R = 0.5              # catch pad: a sphere (collider, and the visual dome) per arm on the inner face at the
PAD_PROUD = 0.08         #   vehicle station (hinge_to_booster out from the hinge), PAD_DZ below the rail top;
PAD_DZ = -4.0            #   its innermost point PAD_PROUD in front of the rail face, so it stays the first
                         #   surface on a 4.5 m hull for an along-arm miss up to ~0.9 m
                         #   (sqrt(e^2 + 5.02^2) - 5.02 <= 0.08); 4 m below the datum is plain hull
CATCH_SNUG = 0.02        # KSAStarbase.dll's snug gap (PadSpringSpec.SnugGapM): the pads this far off the hull, closed


def rail_face_closed(S):
    """The rail face's distance from the vehicle axis with the arms at yaw 0: the closed pose on the 9 m ship, pads
    snug (CATCH_SNUG) and the beams parallel to the hull. Each beam is built this far from the axis (port coordinates;
    the hinges stay at SPEC hinge_y)."""
    return S["booster_d"] / 2.0 + CATCH_SNUG + PAD_PROUD


def tips_cross_deg(S):
    """The angle k (deg) at which the two catch rails' tips meet with both arms closed in by k: hy + a cos k = L sin k,
    a the rail face's offset from the hinge line, L the arm length (the facing tips, the first parts of the beams to
    meet)."""
    hy, a, L = S["hinge_y"], rail_face_closed(S) - S["hinge_y"], S["arm_length"]
    rho, beta = math.hypot(L, a), math.atan2(a, L)
    return math.degrees(math.asin(hy / rho) + beta)


HINGE_MARGIN_DEG = 1.0   # the hinge columns meet this much later than the rail tips would


def hinge_column_angle(S):
    """The hinge column's direction from its axis (rad, port coordinates, from +X): the root bisector, unless that
    would let the two columns meet before the rail tips do. The column's inner corner nearest the axis stands at
    hy + (HCOL_D - HCOL_W/2) sin t - (HCOL_W/2) cos t from the centre line; it reaches it (the other arm's column
    comes to the same place) at t0, so the columns stand at least t0 + tips_cross_deg + HINGE_MARGIN_DEG out: with
    the beams parallel when closed the root narrows and its bisector alone (32.7 deg) would let the columns meet at
    k 5.7, before the tips (7.6). The two arms closing together are the DLL's pair rule's; this keeps the hinge out
    of it."""
    hy, d, w = S["hinge_y"], HCOL_D - HCOL_W / 2.0, HCOL_W / 2.0
    rho, beta = math.hypot(d, w), math.atan2(w, d)             # d sin t - w cos t = rho sin(t - beta) = -hy
    t0 = beta - math.asin(hy / rho)
    return t0 + math.radians(tips_cross_deg(S) + HINGE_MARGIN_DEG)
RAIL_CAP_STROKE = 0.40   # the rail cap's travel (KSAStarbase.dll's sprung rail, [[catchArms]] railCapStrokeM; Bundle
                         #   checks the actuator against it): at rest its top stands this far above the catch datum, the
                         #   whole rail on its struts; pressed fully down it is the original rail exactly (top at the
                         #   datum, bottom on the dampers' sleeves 0.45 m above the top chord, so nothing sinks into the
                         #   arm and the arm's top did not have to move). MESH ONLY, NO _ColPrim_: the spring is a force
                         #   on the ship (a rail collider posed under her would arrest her rigidly at first touch), and
                         #   the arm's own catch-rail collider at the fully-down place is the hard stop, so Bundle's arm
                         #   measures, the datum (107 m at CATCH-READY) and AFC's keep-outs are unchanged
RAIL_CAP_RATE = 1.0      # m/s: the catch poses the cap under the pins; it goes back up by itself (returns) when free
STRUT_R = 0.12           # the cap's struts (stainless rods), sliding in the dampers' sleeves (r 0.2, the original dark
                         #   damper cylinders, fixed to the arm)

# Carriage (tower-local offsets from the tower centre, along a face normal)
SKATE_N = (6.37, 6.60)   # skate cheeks either side of the rail heads (tower.py: head a+0.25..a+0.45; the
                         #   rail brackets below the head stay clear)
FRAME_N = (6.62, 7.10)   # carriage frame members, just off the rail heads; 7.10 keeps the apex 0.46 m behind the
                         #   hinge axes
SIDE_RAIL_OFF = 0.5      # tower.py RAIL_SIDE_OFFSET: the side columns' rail pair, either side of the column centre
RAIL_S = 5.25            # rails on the column centres (along the face): 1.7 m column, faces at +/-6.1
CAR_BELOW = 17.0         # carriage spans datum-17 .. datum+6.5 (23.5 m; SPEC carriage_height 20 is a guess). From
CAR_ABOVE = 6.5          #   fullstack.jpg (booster = 9 m scale): top platform ~+7 m, mid platform ~-9.5 m, foot
MID_PLATFORM_DZ = -9.5   #   ~-15..-17 m (camera looks up ~30 deg, so those read ~15 % long)
PLATFORM_OUT = 1.0       # walkway platforms stand this far out from the frame
PIN_R = 0.25             # vertical hinge pins ("human-sized cylindrical pins", Teslarati 2021), dark steel
KNUCKLE_R = 0.60         # arm hinge knuckles (~1.2 m dia). The two hinge axes are only 0.7 m apart, so the
KNUCKLE_H = 0.90         #   arms' knuckles interleave: port's sit KNUCKLE_DZ above each lug level, starboard's
KNUCKLE_DZ = 0.60        #   below it, with the carriage's knuckle plates between and outside them
PLATE_T = 0.24           # carriage knuckle plates at lug level - 1.2, lug level, lug level + 1.2
PLATE_DZ = 1.20
BOSS_R = 0.55            # carriage plate bosses around the pins (inside the arms' hinge columns, 0.6 out)
HCOL_D = 1.30            # arm hinge column: a heavy dark box column (fullstack.jpg: a ~15 m dark vertical
HCOL_W = 1.40            #   mass at the carriage end of each arm), centred HCOL_D out along the root
                         #   bisector; its inner face is 0.6 m from the axis, clear of the carriage plates
                         #   (<= 0.47 m from the axis inside the arm's swept sector)
MEMBER_START = HCOL_D    # root members start at the hinge column's centre line
X_NOSE = -22.17          # carriage nose (chamfered corner) front face, world x: knuckles reach -22.10
ARM_YAW_MIN = -28.0      # per-arm closing limit, NOT SPEC arm_yaw_min: the closing arm of a pair swing (the other
                         #   opening with it). The clash sweep (pair_sweep.py beside this file, 2026-11-29: each
                         #   arm alone against the carriage and the tower, both turned together, and every pose
                         #   on a 1 deg grid inside the pair rule): each arm alone first meets the carriage at
                         #   -41, the two turned together touch each other at a 36.5 deg swing, and the first
                         #   contact inside the pair rule is the closing arm at -32 with the other at +19 (their
                         #   hinge columns, the pair near its limit). -28 keeps 4 deg of that. The swing's real
                         #   limit is the ship's pins (they leave the rails past about 15 deg off the arms'
                         #   normal), and two arms both closed in are the DLL's pair rule's (module docstring).
                         #   Stopping at the hull when a vehicle is there is the catch controller's job.
QD_NOTE = ("interlock (qd_arm.py, work/band.py sweep): with the QD arm out the carriage and arms can't pass it, so "
           "the carriage parks above it (datum >= ~110) or below it (<= ~85); retracted to -75 deg or more, nothing hits")
CAR_MIN_DATUM = 35.0     # local travel limits, NOT SPEC carriage_min_z/max_z (30/135): below ~34 the parked
CAR_MAX_DATUM = 129.0    #   arms' stabilizers and catch beams reach the mount ring and the BQD hood; above
                         #   ~129.8 the top platform's handrails reach the crown overhang (tower.py, 137.5 m)
                         #   and the top skates near the rail ends (137.0). Checked with work/chopsticks
                         #   overlap.py against the current tower.py and mount.py.
CAR_RATE = 2.0           # m/s: a gameplay rate (the real stacking average is ~0.07-0.1 m/s, SPEC.md item 22)
RAM_POST_R = 0.22        # carriage trunnion posts on the hinge axes (above the pins) for the rams' rear eyes
RAM_R = 0.30             # slewing ram cylinder (white, the 2021 "arm, detail" photo); one per arm
RAM_EYE_R = 0.45
RAM_DZ = {1: 0.30, -1: 0.95}   # ram centre above the datum: port and starboard at different heights, as their
                               #   rear eyes share the 0.7 m-spaced trunnion posts' height range


def build(sb, ctx):
    S = sb.SPEC
    Z = S["carriage_rest_z"]
    coll = ctx["coll_tower"]
    root = ctx["tower_root"]

    carriage = _build_carriage(sb, S, Z, coll, root)
    arms, caps = {}, {}
    for side, name, mesh_id in ((1, "Chopstick port", "ChopstickPort"),
                                (-1, "Chopstick starboard", "ChopstickStarboard")):
        arms[side] = _build_arm(sb, S, Z, side, name, mesh_id, coll, root, carriage)
        caps[side] = _build_rail_cap(sb, S, Z, side, coll, root, arms[side])
    return {"carriage": carriage, "chopstick_port": arms[1], "chopstick_starboard": arms[-1],
            "rail_cap_port": caps[1], "rail_cap_starboard": caps[-1]}


# ---------------------------------------------------------------------------------------------------------
# Carriage
# ---------------------------------------------------------------------------------------------------------
def _build_carriage(sb, S, Z, coll, root):
    xf = sb.tower_xf()
    a = S["tower_side"] / 2.0
    z0, z1 = Z - CAR_BELOW, Z + CAR_ABOVE
    nm = 0.5 * (FRAME_N[0] + FRAME_N[1])
    nd = FRAME_N[1] - FRAME_N[0]

    def P(face, s, n, z):
        """Tower-local point on a front face: 'port' is the w = +a face (normal +w), 'stbd' the u = +a face;
        s runs along the face toward the front corner (+), n out along its normal."""
        loc = Vector((s, n, z)) if face == "port" else Vector((n, s, z))
        return xf @ loc

    mb = sb.MeshBuilder()
    # "a spine with ribcage-like arms" (Teslarati 2021): a few heavy posts, girders at the hinge-lug levels and
    # the top/foot, one diagonal per bay (alternating), so the tower shows through (s_Pad-2 side-on photo)
    levels = [z0 + 0.3, Z + KNEE_DZ, Z + TOP_CHORD_DZ, z1 - 0.3]
    s_back = -a - 0.2                       # frames end just past the neighbouring columns
    apex = nm                               # along-face coordinate of the apex post (the frames meet there)
    posts = [s_back + 0.3, 0.0, RAIL_S, apex]
    # the corner is chamfered at world x = X_NOSE (u + w <= sqrt2 * (X_NOSE - tower x)): the arms' hinge knuckles
    # (r 0.6 about axes 1.87 m in front of the tower corner) turn just in front of it
    s_nose = (X_NOSE - S["tower_centre"][0]) * math.sqrt(2.0) - FRAME_N[1]
    for face in ("port", "stbd"):
        rot = _face_rot(xf, face)
        nrm = _face_normal(xf, face)
        for s in posts[:-1]:                                            # posts (the apex post is built once)
            mb.beam(P(face, s, nm, z0), P(face, s, nm, z1), 0.6, nd, up=nrm, mat="steel_dark")
        for z in levels:                                                # horizontal girders
            mb.beam(P(face, s_back, nm, z), P(face, s_nose, nm, z), 0.55, nd, up=nrm, mat="steel_dark")
        k = 0
        for sa, sb_ in zip(posts[:-1], posts[1:]):                      # one diagonal per bay, alternating
            if sb_ - sa < 2.0:
                continue
            for za, zb in zip(levels[:-1], levels[1:]):
                if k % 2 == 0:
                    mb.beam(P(face, sa, nm, za), P(face, sb_, nm, zb), 0.36, 0.36, up=nrm, mat="steel_dark")
                else:
                    mb.beam(P(face, sa, nm, zb), P(face, sb_, nm, za), 0.36, 0.36, up=nrm, mat="steel_dark")
                k += 1
        # skates: 2 upper + 2 lower on each neighbouring column's rail, 1 + 1 on each front-column rail (= 12)
        # (tower.py: one rail centred on each front-column face, a pair 1.0 m apart on each side column; rail
        # heads 0.36 wide, outer face at n = a + 0.45). Each skate: two cheeks either side of a rail head, in a
        # housing that stands just off the head.
        for rails_s, zs in (((-RAIL_S - SIDE_RAIL_OFF, -RAIL_S + SIDE_RAIL_OFF), (z1 - 1.4, z1 - 3.8, z0 + 1.4, z0 + 3.8)),
                            ((RAIL_S,), (z1 - 2.0, z0 + 2.0))):
            s_mid = 0.5 * (rails_s[0] + rails_s[-1])
            wdt = rails_s[-1] - rails_s[0] + 1.0
            for zc in zs:
                for sr in rails_s:
                    for dsg in (-1, 1):
                        mb.box(P(face, sr + dsg * 0.27, 0.5 * (SKATE_N[0] + SKATE_N[1]), zc),
                               (0.16, SKATE_N[1] - SKATE_N[0], 2.0), rot=rot, mat="black")
                mb.box(P(face, s_mid, 0.5 * (SKATE_N[1] + FRAME_N[1]), zc), (wdt, FRAME_N[1] - SKATE_N[1], 2.4),
                       rot=rot, mat="steel_dark")                                      # housing
        # walkway platforms (top and mid, fullstack.jpg): grating + handrail, outboard of the frame
        n_pl = FRAME_N[1] + PLATFORM_OUT
        for zp, s_pl in ((z1, RAIL_S + 0.8), (Z + MID_PLATFORM_DZ, RAIL_S - 1.0)):   # the mid one stops short of
                                                                                     # the arm roots' swing (60 deg)
            _slab(mb, rot, P, face, (s_back, s_pl), (FRAME_N[0], n_pl), zp - 0.15, zp, "grating")
            for s in _frange(s_back, s_pl, 1.6):
                mb.beam(P(face, s, n_pl - 0.05, zp), P(face, s, n_pl - 0.05, zp + 1.1), 0.07, 0.07, mat="steel_dark")
            for dz in (0.55, 1.1):
                mb.beam(P(face, s_back, n_pl - 0.05, zp + dz), P(face, s_pl, n_pl - 0.05, zp + dz), 0.07, 0.07,
                        mat="steel_dark")
        # back end post beside the neighbouring column
        mb.beam(P(face, s_back - 0.1, nm, z0), P(face, s_back - 0.1, nm, z1), 0.5, nd + 0.2, up=nrm,
                mat="steel_dark")

    # apex post (front corner of the carriage, where both frames meet)
    cpost = xf @ Vector((apex, apex, 0))            # (tower.py's crown block is matched to tbx below: keep cpost)
    mb.box((X_NOSE - 0.3, 0, 0.5 * (z0 + z1)), (0.6, 1.3, z1 - z0), mat="steel_dark")      # nose post (chamfer)

    # hinge head: a stack of knuckle plates (with bosses round the pins) between and outside the two arms'
    # interleaved knuckles, at each lug level, and the vertical pins; the heavy dark hinge columns of the arms
    # stand just outside the bosses, so the corner reads as one massive dark hinge mast
    hx, hy = S["hinge_x"], S["hinge_y"]
    x_back = cpost.x - 0.2
    plate_z = []
    for zl in _lug_levels(Z):
        plate_z += [zl - PLATE_DZ, zl, zl + PLATE_DZ]
    for zp in plate_z:
        mb.box(((x_back + hx + 0.25) / 2, 0, zp), (hx + 0.25 - x_back, 2 * (hy + 0.4), PLATE_T), mat="steel_dark")
        for s in (1, -1):
            mb.tube((hx, s * hy, zp - PLATE_T / 2), (hx, s * hy, zp + PLATE_T / 2), BOSS_R, seg=12,
                    mat="steel_dark", smooth=False)
        for face in ("port", "stbd"):                                   # gussets back into the frames
            zg = max(zp - 1.5, z0 + 0.3)
            mb.beam(P(face, apex - 0.2, nm, zp), P(face, apex - 3.0, nm, zg), 0.25, 0.25, mat="steel_dark")
    z_pin0, z_pin1 = min(plate_z) - 0.4, max(plate_z) + PLATE_T / 2
    for s in (1, -1):
        mb.tube((hx, s * hy, z_pin0), (hx, s * hy, z_pin1), PIN_R, seg=8, mat="steel_dark", smooth=False)
        mb.tube((hx, s * hy, z_pin0), (hx, s * hy, z_pin0 + 0.1), PIN_R + 0.12, seg=8, mat="black",
                smooth=False)                                           # pin keeper cap (under the stack)
    # ram trunnion posts on the hinge axes above the top plate: the arms' slewing rams' rear eyes ride on them
    for s in (1, -1):
        mb.tube((hx, s * hy, z_pin1), (hx, s * hy, Z + 1.3), RAM_POST_R, seg=8, mat="steel_dark", smooth=False)
    mb.box(((x_back + hx + 0.3) / 2, 0, Z + 1.4), (hx + 0.3 - x_back, 2 * (hy + 0.4), 0.2), mat="steel_dark")

    # travelling block (5-fall hoist sheaves): fullstack.jpg shows it in FRONT of the corner, hanging on the falls
    # from the roof's cantilevered crown ~1-4 m above the arm tops. Here it hangs from an outrigger off the apex
    # post's top, over the hinges; its underside (datum + 1.3) clears the arms' lugs, clevises and rams (<= +0.3).
    tbx = 0.5 * (cpost.x + hx)
    zb0 = Z + 1.3
    mb.box((0.5 * (cpost.x + hx + 0.7), 0, z1 - 0.4), (hx + 0.7 - cpost.x, 1.0, 0.8), mat="steel_dark")  # outrigger
    mb.beam((cpost.x, 0, z1 - 2.6), (hx + 0.5, 0, z1 - 0.8), 0.5, 0.5, mat="steel_dark")                # its brace
    for dy in (-1.0, 1.0):                                                  # links
        mb.beam((tbx, dy, zb0 + 3.0), (tbx, dy, z1 - 0.8), 0.25, 0.25, mat="steel_dark")
    mb.box((tbx, 0, zb0 + 1.6), (1.6, 2.4, 3.2), mat="steel_dark")             # side plates / frame
    for dy in (-0.75, -0.25, 0.25, 0.75):                                   # sheave stack, axles along Y
        mb.tube((tbx, dy - 0.15, zb0 + 2.0), (tbx, dy + 0.15, zb0 + 2.0), 1.15, seg=12, mat="black", smooth=False)
    mb.tube((tbx, -1.45, zb0 + 2.0), (tbx, 1.45, zb0 + 2.0), 0.18, seg=6, mat="stainless", smooth=False)
    tb = Vector((tbx, 0, 0))

    origin = xf @ Vector((a, a, 0))
    origin.z = Z
    car = _to_object(mb, sb.SUB + "Carriage", "Carriage", coll, root, origin)
    sb.actuator(car, "translate", (0, 0, 1), lo=CAR_MIN_DATUM - Z, hi=CAR_MAX_DATUM - Z, rate=CAR_RATE,
                pivot=origin)
    car["ksa_note"] = (f"datum (top of the catch rails) travel {CAR_MIN_DATUM:.0f}..{CAR_MAX_DATUM:.0f} m, not SPEC's "
                       f"{S['carriage_min_z']:.0f}..{S['carriage_max_z']:.0f}: the mount below, the crown above; " + QD_NOTE)

    # colliders: one box per face frame (with its platforms), the hinge bracket nose, the travelling block
    for face, tag in (("port", "Port"), ("stbd", "Stbd")):
        n_pl = FRAME_N[1] + PLATFORM_OUT
        c = P(face, 0.5 * (s_back + apex), 0.5 * (FRAME_N[0] + n_pl), 0.5 * (z0 + z1))
        sb.collider("Box", "CarriageFrame" + tag, car, c, (apex - s_back + 0.6, n_pl - FRAME_N[0], z1 - z0),
                    rot=_face_rot(xf, face))
    sb.collider("Box", "CarriageNose", car, ((x_back + hx + 0.25) / 2, 0, 0.5 * (z0 + z1)),
                (hx + 0.25 - x_back, 2 * (hy + 0.4), z1 - z0))
    sb.collider("Box", "CarriageBlock", car, (tb.x, 0, 0.5 * (zb0 + z1)), (2.4, 2.6, z1 - zb0))
    return car


def _lug_levels(Z):
    """The arms' hinge-lug levels (top chord, middle, knee foot): the knuckles interleave about these."""
    zt, zk = Z + TOP_CHORD_DZ, Z + KNEE_DZ
    return (zt, 0.5 * (zt + zk), zk)


def _to_object(mb, mesh_name, obj_name, coll, root, origin):
    """MeshBuilder.to_object with an origin, parented to `root`. Local workaround: sb_common's to_object reads
    ob.matrix_world right after setting ob.location (stale until a depsgraph update), so with both `origin` and
    `parent` the object lands at the world origin with its mesh shifted by -origin. Set the world matrix here."""
    o = Vector(origin)
    ob = mb.to_object(mesh_name, obj_name, coll, parent=None, origin=o)
    ob.parent = root
    ob.matrix_parent_inverse = root.matrix_world.inverted()
    ob.matrix_world = Matrix.Translation(o)
    return ob


def _face_normal(xf, face):
    r = xf.to_3x3()
    return tuple(r @ (Vector((0, 1, 0)) if face == "port" else Vector((1, 0, 0))))


def _face_rot(xf, face):
    """Rotation whose local X runs along the face, Y along its outward normal, Z up (a proper rotation: the
    collider markers must not carry a mirror)."""
    r = xf.to_3x3()
    along = r @ (Vector((1, 0, 0)) if face == "port" else Vector((0, -1, 0)))     # right-handed (no mirror)
    normal = r @ (Vector((0, 1, 0)) if face == "port" else Vector((1, 0, 0)))
    return Matrix((along, normal, Vector((0, 0, 1)))).transposed()


def _slab(mb, rot, P, face, s_rng, n_rng, z0, z1, mat):
    s0, s1 = s_rng
    n0, n1 = n_rng
    c = P(face, 0.5 * (s0 + s1), 0.5 * (n0 + n1), 0.5 * (z0 + z1))
    mb.box(c, (s1 - s0, n1 - n0, z1 - z0), rot=rot, mat=mat)


def _frange(a, b, step):
    n = max(1, int(round((b - a) / step)))
    return [a + (b - a) * i / n for i in range(n + 1)]


# ---------------------------------------------------------------------------------------------------------
# Arms
# ---------------------------------------------------------------------------------------------------------
def _build_arm(sb, S, Z, side, name, mesh_id, coll, root, carriage):
    hx, hy0 = S["hinge_x"], S["hinge_y"]
    bw = S["arm_beam_width"]
    xb0 = hx + S["arm_root_splay"]                 # start of the straight catch beam
    xtip = hx + S["arm_length"]                    # tip (end of the overhung top chords + rail)
    xe = xtip - TRUSS_END                          # last truss vertical
    y_in = rail_face_closed(S)                     # inner edge (port coordinates; mirrored by `side`): parallel and
    y_out = y_in + bw                              #   snug on the 9 m hull at yaw 0
    yic = y_in + CHORD_R                           # chord centre lines
    yoc = y_out - CHORD_R
    zt, zb, zk = Z + TOP_CHORD_DZ, Z + BOT_CHORD_DZ, Z + KNEE_DZ

    def p(x, y, z):                                # port coordinates -> this arm (mirror in Y)
        return Vector((x, side * y, z))

    H = Vector((hx, hy0, 0.0))                     # hinge, port coordinates

    def along(target, t, z, start=0.0):
        """Point on the plan line hinge -> target, `start` m out from the axis, then fraction t of the rest."""
        d = Vector((target[0] - H.x, target[1] - H.y, 0))
        L = d.length
        d.normalize()
        q = H + d * (start + (L - start) * t)
        return p(q.x, q.y, z)

    mb = sb.MeshBuilder()

    def T(a, b, r, m="steel_dark"):
        mb.tube(a, b, r, seg=SEG, mat=m, smooth=False)

    # ---- catch beam: two vertical pipe trusses (inner, outer) + plan bracing -----------------------------
    xs = [xb0 + (xe - xb0) * i / N_PANELS for i in range(N_PANELS + 1)]
    for yc in (yic, yoc):
        T(p(xb0, yc, zt), p(xtip, yc, zt), CHORD_R)               # top chord (runs on over the tip)
        T(p(xb0, yc, zb), p(xe, yc, zb), CHORD_R)                 # bottom chord
        for x in xs:
            T(p(x, yc, zb), p(x, yc, zt), WEB_R)                  # verticals
        for i in range(N_PANELS):                                 # diagonals, V pattern (photo)
            xa, xb_ = xs[i], xs[i + 1]
            if i % 2 == 0:
                T(p(xa, yc, zb), p(xb_, yc, zt), DIAG_R)
            else:
                T(p(xa, yc, zt), p(xb_, yc, zb), DIAG_R)
        T(p(xe, yc, zb), p(xtip - 0.3, yc, zt), DIAG_R)           # tip: brace up to the overhung chord end
    for i, x in enumerate(xs):
        T(p(x, yic, zt), p(x, yoc, zt), XBR_R)                    # transverse top / bottom
        T(p(x, yic, zb), p(x, yoc, zb), XBR_R)
        if i < N_PANELS:                                          # plan diagonals
            xn = xs[i + 1]
            T(p(x, yic, zt), p(xn, yoc, zt), XBR_R * 0.8)
            T(p(x, yoc, zb), p(xn, yic, zb), XBR_R * 0.8)
    T(p(xtip, yic, zt), p(xtip, yoc, zt), XBR_R)                  # tip end beam
    mb.box(p(xtip - 0.25, 0.5 * (yic + yoc), zt + 0.1), (0.5, bw, 1.2), mat="steel_dark")   # end plate (ends
                                                                                             # at the tip)

    # ---- the catch rail's dampers (inner top edge): their fixed sleeves, on which the rail cap (its own subpart,
    # _build_rail_cap) rests fully pressed; the cap's struts slide in them --------------------------------------
    ry, rail_x0 = rail_line(S)
    for x in _strut_xs(S):                                                           # damper sleeves (dark: no
        T(p(x, ry, zt + CHORD_R - 0.05), p(x, ry, Z - RAIL_H), 0.2, "black")           #   colour on the arms)

    # ---- bumpers on the inner face around the station, just behind the rail face (RECESS) ---------------
    zm = 0.5 * (zt + zb)
    y_rec = y_in + RECESS                          # the recessed inner-face plane
    T(p(xs[1], y_rec + 0.2, zm), p(xs[4], y_rec + 0.2, zm), 0.2)
    for xbmp in BUMPER_X:
        mb.box(p(xbmp, y_rec + 0.15, zm + 0.4), (1.3, 0.3, 3.4), mat="black")

    # ---- catch pad at the vehicle station: a rubber dome PAD_PROUD in front of the rail face, in a housing
    # flush with the recessed bumpers; the dome is the collider's sphere (r PAD_R) cut by the housing face --
    pad_x = hx + S["hinge_to_booster"]
    pad_y = y_in - PAD_PROUD + PAD_R               # sphere centre (port coordinates), behind the rail face
    pad_z = Z + PAD_DZ
    mb.box(p(pad_x, y_rec + 0.25, pad_z), (1.1, 0.5, 1.1), mat="steel_dark")             # housing
    d0 = pad_y - y_rec                             # sphere centre -> housing face
    rings = []
    for k in range(6):                             # dome: rings from the housing face to near the apex
        d = d0 + (PAD_R - d0) * (k / 5.0) * 0.97
        rr = math.sqrt(max(PAD_R * PAD_R - d * d, 1e-6))
        rings.append([p(pad_x + rr * math.cos(2 * math.pi * i / 16), pad_y - d,
                        pad_z + rr * math.sin(2 * math.pi * i / 16)) for i in range(16)])
    mb.loft(rings if side > 0 else [list(reversed(r)) for r in rings], mat="black")

    # ---- stabilizers hanging below the inner bottom chord ------------------------------------------------
    for xst in STAB_X:
        zf = zb - STAB_DROP
        T(p(xst, yic, zb), p(xst, yic, zf), WEB_R)
        T(p(xst, yic, zf + 0.3), p(xst - 3.9, yic, zb), DIAG_R)                       # brace up toward the tower
        T(p(xst, yic, zf + 0.6), p(xst, yoc, zb), XBR_R)                              # brace to the outer chord
        y_stab = y_in + STAB_RECESS                                                   # contact pad, recessed
        mb.box(p(xst, 0.5 * (y_stab + y_rec + 0.7), zf + 0.2), (0.9, y_rec + 0.7 - y_stab, 1.3), mat="black")

    # ---- walkway + handrails along the outer top chord: a narrow strip, so the beam stays an open lattice
    # from above (Pad 1 aerial, crop_pad1.png: ground shows through the catch beams and the root) -------------
    wy0, wy1 = yoc - 0.9, yoc + 0.3
    zw = zt + CHORD_R + 0.05
    mb.box(p(0.5 * (xb0 + xe), 0.5 * (wy0 + wy1), zw), (xe - xb0, wy1 - wy0, 0.1), mat="grating")
    for yr in (wy1, wy0):
        for x in _frange(xb0, xe, 2.0):
            mb.beam(p(x, yr, zw), p(x, yr, zw + 1.1), 0.07, 0.07, mat="steel_dark")
        for dz in (0.55, 1.1):
            mb.beam(p(xb0, yr, zw + dz), p(xe, yr, zw + dz), 0.07, 0.07, mat="steel_dark")

    # ---- triangular root frame from the hinge ------------------------------------------------------------
    # Plan: a triangle from the hinge to the catch beam's root (Bi, Bo). Side profile (Teslarati 2022-01-02/04
    # photos of the lowered arms, Tower_and_Booster.jpg, fullstack.jpg): the top chords run level from the hinge
    # column's top to the catch beam; the catch beam's bottom chords stop at its root, and heavy knee pipes run
    # from there DOWN to the hinge column's foot (~2x the truss depth below the top), so the root is a deep
    # open triangle in elevation too: two heavy fan struts from the foot up to the top chord and one cross
    # strut making a big X with the outer fan (fullstack.jpg zoom), no ladder of verticals.
    Bi, Bo = (xb0, yic), (xb0, yoc)
    s0 = MEMBER_START
    ab = max(0.5 * (math.atan2(Bi[1] - hy0, Bi[0] - hx) + math.atan2(Bo[1] - hy0, Bo[0] - hx)),
             hinge_column_angle(S))
    db = Vector((math.cos(ab), math.sin(ab), 0))                                      # root bisector (port), or
    rz = Matrix.Rotation(side * ab, 3, 'Z')                                           #   the hinge column's angle

    def U(B, t):                                                                      # top line
        return along(B, 0.0, zt, s0).lerp(p(B[0], B[1], zt), t)

    def L(B, t):                                                                      # lower (knee) line
        return along(B, 0.0, zk, s0).lerp(p(B[0], B[1], zb), t)

    for B in (Bi, Bo):
        T(U(B, 0.0), U(B, 1.0), ROOT_TOP_R)                                           # top chord
        T(L(B, 0.0), L(B, 1.0), KNEE_R)                                               # knee chord
        for t in (0.42, 0.78):
            T(L(B, 0.0), U(B, t), FAN_R)                                              # fan struts
        T(U(B, 0.42), L(B, 0.72), FAN_R * 0.85)                                       # cross strut (the X)
    for t in (0.42, 1.0):                                                             # cross members
        T(U(Bi, t), U(Bo, t), XBR_R)
    T(L(Bi, 0.72), L(Bo, 0.72), XBR_R)
    T(U(Bi, 0.42), U(Bo, 1.0), XBR_R * 0.8)                                           # top plan bracing
    T(U(Bo, 0.0), U(Bi, 0.42), XBR_R * 0.8)

    # hinge column: one heavy dark box column beside the axis, from the knee foot to the top chord, and the
    # knuckles (interleaved with the other arm's: port above each lug level, starboard below) webbed into it
    hc = H + db * HCOL_D
    zc0, zc1 = zk - KNUCKLE_DZ - KNUCKLE_H / 2, zt + ROOT_TOP_R
    mb.box(p(hc.x, hc.y, 0.5 * (zc0 + zc1)), (HCOL_W, HCOL_W, zc1 - zc0), rot=rz, mat="steel_dark")
    hw = H + db * (0.5 * HCOL_D)
    for zl in _lug_levels(Z):
        zkn = zl + side * KNUCKLE_DZ
        T(p(hx, hy0, zkn - KNUCKLE_H / 2), p(hx, hy0, zkn + KNUCKLE_H / 2), KNUCKLE_R)
        mb.box(p(hw.x, hw.y, zkn), (HCOL_D, 2 * KNUCKLE_R - 0.1, KNUCKLE_H), rot=rz, mat="steel_dark")

    # walkway strip + handrail along the outer root leg (no deck over the root: it stays open from above)
    nb_o = Vector((-(Bo[1] - hy0), Bo[0] - hx, 0)).normalized()                       # outward of the outer leg
    zh = zt + ROOT_TOP_R + 0.05

    def leg_pt(t, z, off):
        q_ = along(Bo, t, 0.0, s0)
        return Vector((q_.x, q_.y, z)) + p(nb_o.x * off, nb_o.y * off, 0)

    mb.beam(leg_pt(0.08, zh, -0.25), leg_pt(1.0, zh, -0.25), 1.2, 0.1, mat="grating")
    for t in _frange(0.15, 1.0, 0.2):
        q_ = leg_pt(t, zh, 0.3)
        mb.beam(q_, q_ + Vector((0, 0, 1.1)), 0.07, 0.07, mat="steel_dark")
    for dz in (0.55, 1.1):
        mb.beam(leg_pt(0.15, zh + dz, 0.3), leg_pt(1.0, zh + dz, 0.3), 0.07, 0.07, mat="steel_dark")

    # ---- slewing ram (white, as in the 2021 detail photo) ------------------------------------------------
    # The rear eye rides the carriage's trunnion post on the hinge axis, so the ram stays seated on the carriage
    # at every yaw (a carriage-fixed cylinder could not follow the arm without a linkage subpart: see the
    # module docstring); cylinder + rod run out along the root bisector to a crosshead on the root top chords.
    zr = Z + RAM_DZ[side]
    r_cyl, r_end = 4.6, 7.2
    a_ = H + db * RAM_EYE_R
    m_ = H + db * r_cyl
    b_ = H + db * r_end
    T(p(hx, hy0, zr - 0.25), p(hx, hy0, zr + 0.25), RAM_EYE_R, "white")              # rear eye (on the post)
    T(p(a_.x, a_.y, zr), p(m_.x, m_.y, zr), RAM_R, "white")                          # cylinder
    T(p(m_.x - 0.3 * db.x, m_.y - 0.3 * db.y, zr), p(m_.x, m_.y, zr), RAM_R + 0.06, "white")   # gland collar
    T(p(m_.x, m_.y, zr), p(b_.x, b_.y, zr), 0.15, "stainless")                       # rod
    zx0 = zt + ROOT_TOP_R - 0.1
    mb.box(p(b_.x, b_.y, 0.5 * (zx0 + zr + 0.4)), (0.8, 2.2, zr + 0.4 - zx0), rot=rz, mat="steel_dark")  # crosshead

    pivot = p(hx, hy0, Z)
    arm = _to_object(mb, sb.SUB + mesh_id, name, coll, root, pivot)
    sb.actuator(arm, "hinge", (0, 0, side), lo=ARM_YAW_MIN, hi=S["arm_yaw_max"], rate=6.0, pivot=pivot,
                rides=carriage)
    if side < 0:
        arm["ksa_note"] = QD_NOTE

    # ---- colliders (parented to the arm) ----------------------------------------------------------------
    tag = "Port" if side > 0 else "Stbd"
    yc_mid = 0.5 * (y_in + y_out)
    zbox0, zbox1 = zb - CHORD_R, Z - RAIL_H
    sb.collider("Box", f"{tag}CatchBeam", arm, p(0.5 * (xb0 + xtip), yc_mid, 0.5 * (zbox0 + zbox1)),
                (xtip - xb0, bw, zbox1 - zbox0))
    # the catch rail where the rail cap rests fully pressed: the hard stop under the sprung cap (whose spring is a force
    # on the ship, so the cap itself has no collider); its top is the datum, its inner face the rail face (Bundle
    # measures both)
    sb.collider("Box", f"{tag}CatchRail", arm, p(0.5 * (rail_x0 + xtip), ry, Z - RAIL_H / 2),
                (xtip - rail_x0, RAIL_W, RAIL_H))
    for B, k in ((Bi, "Inner"), (Bo, "Outer")):
        sb.beam_collider(f"{tag}RootTop{k}", arm, U(B, 0.0), U(B, 1.0), 2 * ROOT_TOP_R, 2 * ROOT_TOP_R + 0.6)
        sb.beam_collider(f"{tag}RootKnee{k}", arm, L(B, 0.0), L(B, 1.0), 2 * KNEE_R, 2 * KNEE_R)
    # stabilizers and bumpers: inner faces behind the rail face (RECESS, STAB_RECESS), so only the catch pad meets a hull
    y_stab = y_in + STAB_RECESS
    sb.collider("Box", f"{tag}Stabilizers", arm,
                p(0.5 * (STAB_X[0] + STAB_X[1]) - 1.0, 0.5 * (y_stab + y_rec + 1.6), zb - STAB_DROP / 2),
                (STAB_X[1] - STAB_X[0] + 3.0, y_rec + 1.6 - y_stab, STAB_DROP))
    sb.collider("Box", f"{tag}Bumpers", arm, p(0.5 * (BUMPER_X[0] + BUMPER_X[1]), y_rec + 0.15, zm + 0.4),
                (BUMPER_X[1] - BUMPER_X[0] + 1.3, 0.3, 3.4))
    # catch pad: a sphere, so a cylindrical hull gets one contact from it
    sb.collider("Sphere", f"{tag}CatchPad", arm, p(pad_x, pad_y, pad_z), (2 * PAD_R, 2 * PAD_R, 2 * PAD_R))
    return arm


def rail_line(S):
    """The catch rail's centre line across the arm and its root end (port coordinates, the arm at yaw 0): over the
    beam's inner top edge, from just inside the catch beam's root to the tip."""
    return rail_face_closed(S) + RAIL_W / 2.0, S["hinge_x"] + S["arm_root_splay"] - 0.5


def _strut_xs(S):
    """The rail cap's struts (and the dampers' sleeves they slide in), along the arm (world x at yaw 0)."""
    _, rail_x0 = rail_line(S)
    xtip = S["hinge_x"] + S["arm_length"]
    return _frange(rail_x0 + 0.6, xtip - 0.6, 4.5)


def _build_rail_cap(sb, S, Z, side, coll, root, arm):
    """The rail cap of this arm: the original catch rail (a RAIL_W x RAIL_H dark box with its black wear strip on top)
    along the arm's whole top, root to tip, on stainless struts, modelled raised RAIL_CAP_STROKE above the catch datum.
    It is the shock absorber, as on the real tower: the pins land on it anywhere along the rail and press it straight
    down (world Z, the arm's up; the arm turns about a vertical hinge) until it rests on the dampers' fixed sleeves, the
    fully-down place where the rail stood before and where the arm's catch-rail collider is (the hard stop). The struts
    reach down to the top chord at rest and slide on into the sleeves and the chord as it goes down, so neither end shows
    a gap. Its own mesh (no trailing digit), no collider: KSAStarbase.dll pushes the ship from a pure function
    (CatchStrips, over the rail's whole run) and poses the cap under the pins, so the cap is only for the eye. Rides the
    arm; goes back up by itself (returns)."""
    hx = S["hinge_x"]
    xtip = hx + S["arm_length"]
    ry, rail_x0 = rail_line(S)
    zt = Z + TOP_CHORD_DZ
    top = Z + RAIL_CAP_STROKE

    def p(x, y, z):
        return Vector((x, side * y, z))

    mb = sb.MeshBuilder()
    xm = 0.5 * (rail_x0 + xtip)
    mb.box(p(xm, ry, top - RAIL_H / 2), (xtip - rail_x0, RAIL_W, RAIL_H), mat="steel_dark")      # the rail
    mb.box(p(xm, ry, top - 0.03), (xtip - rail_x0, RAIL_W * 0.8, 0.08), mat="black")             # wear strip
    z_lo = zt + CHORD_R - 0.05                     # the struts' feet at rest: the top chord's top (the sleeves' foot)
    for x in _strut_xs(S):
        mb.tube(p(x, ry, z_lo), p(x, ry, top - RAIL_H), STRUT_R, seg=8, mat="stainless", smooth=False)
    origin = p(xm, ry, top)
    tag = "Port" if side > 0 else "Starboard"
    cap = _to_object(mb, sb.SUB + "RailCap" + tag, "Rail cap " + tag.lower(), coll, root, origin)
    sb.actuator(cap, "translate", (0, 0, 1), lo=-RAIL_CAP_STROKE, hi=0.0, rate=RAIL_CAP_RATE, pivot=origin, rides=arm,
                returns=True)
    cap["ksa_note"] = ("mesh only, no collider: the rail cap's spring is a force on the ship (KSAStarbase.dll "
                       "CatchStrips), the arm's catch-rail collider is the hard stop; the catch poses this under the pins")
    return cap
