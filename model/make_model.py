"""Procedural source model for KSAStarship: writes the .glb files and textures that KSA's own
part converter (KSA.GlbImport.PartAssetBundler, run by tools/Bundle) turns into part XML.

Retired as the source: model/KSAStarship.blend is now (built from this script's output by
tools/blender/setup_blend.py), and tools/Bundle writes model/source from it. This script refuses to
run while the .blend exists unless given --force; its .glb files would be overwritten by the next
bundle anyway, and its textures would replace edited ones.

Run: python model/make_model.py [--force]

Frame. KSA parts use the glTF axes as they are, with X along the stack: a part's top is +X and
engines fire towards -X. Blender's importer keeps X, so the ship lies along Blender's X axis, nose
at +X. Units are metres.

Names the converter reads (from the decompiled KSA.GlbImport):
  KSAStarship_MeshAtlas.glb   one node per subpart, at the origin with no transform. The node name
                              is the subpart id. Beside each, a "<name>_VM" node: its view mesh, which
                              the editor raycasts to pick the part and to seat surface-attached parts
                              on it. Keep one for every subpart (here a copy of its shape), or the
                              part can't be selected or attached to.
  KSAStarship_Prefab_*.glb    one file per part; the file name is the part id. Mesh nodes place
                              subparts: the MESH name (Blender's mesh data name, not the object
                              name) must be the subpart id. Trailing digits and ".001" are stripped,
                              so subpart ids never end in a digit.
  _connector*                 empty: an attach point. It faces its local +X; its uniform scale is the
                              connector size (9 for the 9 m stack, 1 for engine mounts).
  _ColPrim_Cylinder*          empty: a collider cylinder of diameter scale.X and height scale.Y along
                              its local Y (turned -90 deg about Z to lie along X). Box, Sphere and
                              Capsule work the same way.
  _ColPrim_Hull*              mesh: a convex-hull collider. Keep it closed and smooth (shared vertices),
                              and give its mesh data the same name as the object.
  _pivot                      empty, child of an engine's mesh node: makes that subpart a gimbal,
                              turning about this point.
  KSAStarship_TextureAtlas_Diffuse/Normal/PBR.png   the material. PBR is R = AO, G = roughness,
                              B = metalness. UVs: steel in u 0-1/3, heat tiles 1/3-2/3, engine 2/3-1.

Stock aero meshes the colliders, not the visual mesh, so the colliders are the shape that flies.
"""
import json
import math
import os
import struct

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "source")
SET = "KSAStarship"

R_HULL = 4.5          # 9 m stack
SEGMENTS = 64         # around the hull
# The belly is +Z. KSA's helm (the control part's frame, here the nose's) is aerospace-style: X
# forward, Y right, Z down, and the navball draws helm -Z at its top. So a ship flown belly (+Z)
# down shows sky up, and AFC's orbital entry takes a craft's own belly as +Z (BELLY AXIS 0). With
# the belly down and the nose forward, starboard (right) is +Y and port -Y.
TILE_SIDE = "+Z"      # heat tiles on the +Z half (the belly); flaps sit at +/-Y on the tile line

# Texture regions in U, inset so filtering never mixes neighbours.
REGIONS = {"steel": (0.02, 0.31), "tile": (0.36, 0.64), "engine": (0.69, 0.98)}


# ---------------------------------------------------------------------------------------------
# Lathed meshes
# ---------------------------------------------------------------------------------------------

class MeshData:
    def __init__(self):
        self.pos, self.nrm, self.tan, self.uv, self.idx = [], [], [], [], []

    def add(self, other):
        base = len(self.pos)
        self.pos += other.pos
        self.nrm += other.nrm
        self.tan += other.tan
        self.uv += other.uv
        self.idx += [i + base for i in other.idx]
        return self


def profile_normals(pts):
    """Outward normals in the (x, r) plane for a strip walked so the surface's outside is on the
    right: top to bottom on an outer wall, centre to rim on a top face."""
    n = len(pts)
    out = []
    for i in range(n):
        a = pts[max(i - 1, 0)]
        b = pts[min(i + 1, n - 1)]
        dx, dr = b[0] - a[0], b[1] - a[1]
        nx, nr = dr, -dx
        length = math.hypot(nx, nr) or 1.0
        out.append((nx / length, nr / length))
    return out


def lathe(strips, region_of_theta, segments=SEGMENTS, cap_normal_at_axis=True):
    """Revolve profile strips about X. Each strip is a list of (x, r) points and is smooth within
    itself; strips meet at hard edges. region_of_theta(theta) names the texture region; the
    revolution is split where the region changes so each side gets its own UVs."""
    mesh = MeshData()
    # Split the circle into arcs of one region each.
    thetas = [2 * math.pi * j / segments for j in range(segments + 1)]
    arcs, cur = [], [0]
    for j in range(1, segments + 1):
        mid = 0.5 * (thetas[j - 1] + thetas[j])
        prev_mid = 0.5 * (thetas[cur[-1] - 1] + thetas[cur[-1]]) if cur[-1] > 0 else mid
        if j > 1 and region_of_theta(mid) != region_of_theta(prev_mid):
            arcs.append(cur)
            cur = [j - 1]
        cur.append(j)
    arcs.append(cur)

    for strip in strips:
        normals = profile_normals(strip)
        if cap_normal_at_axis:
            for i, (x, r) in enumerate(strip):
                if r < 1e-9 and (i == 0 or i == len(strip) - 1):
                    # A point on the axis: its normal is along the axis, the way the strip faces.
                    nx = normals[i][0]
                    normals[i] = (1.0 if nx >= 0 else -1.0, 0.0)
        lengths = [0.0]
        for i in range(1, len(strip)):
            lengths.append(lengths[-1] + math.hypot(strip[i][0] - strip[i - 1][0], strip[i][1] - strip[i - 1][1]))
        total = lengths[-1] or 1.0
        for arc in arcs:
            t0, t1 = thetas[arc[0]], thetas[arc[-1]]
            mid = 0.5 * (thetas[arc[0]] + thetas[arc[1]])
            u0, u1 = REGIONS[region_of_theta(mid)]
            base = len(mesh.pos)
            cols = len(arc)
            for i, (x, r) in enumerate(strip):
                nx, nr = normals[i]
                for k, j in enumerate(arc):
                    th = thetas[j]
                    c, s = math.cos(th), math.sin(th)
                    mesh.pos.append((x, r * c, r * s))
                    mesh.nrm.append((nx, nr * c, nr * s))
                    mesh.tan.append((0.0, -s, c, 1.0))
                    u = u0 + (u1 - u0) * ((th - t0) / ((t1 - t0) or 1.0))
                    v = lengths[i] / total
                    mesh.uv.append((u, v))
            for i in range(len(strip) - 1):
                for k in range(cols - 1):
                    a = base + i * cols + k
                    b = base + (i + 1) * cols + k
                    tri1, tri2 = (a, b, b + 1), (a, b + 1, a + 1)
                    for tri in (tri1, tri2):
                        p = [np.array(mesh.pos[t]) for t in tri]
                        if np.linalg.norm(np.cross(p[1] - p[0], p[2] - p[0])) < 1e-12:
                            continue  # degenerate at the axis
                        mesh.idx += list(orient(tri, mesh))
    return mesh


def orient(tri, mesh):
    """Wind a triangle counter-clockwise seen from outside (glTF front faces)."""
    p = [np.array(mesh.pos[t]) for t in tri]
    face = np.cross(p[1] - p[0], p[2] - p[0])
    n = sum(np.array(mesh.nrm[t]) for t in tri)
    return tri if np.dot(face, n) >= 0 else (tri[0], tri[2], tri[1])


def hull_side(theta):
    on_tile = math.sin(theta) < 0 if TILE_SIDE == "-Z" else math.sin(theta) > 0
    return "tile" if on_tile else "steel"


def engine_side(theta):
    return "engine"


def solid_side(name):
    return lambda theta: name


def ring(x0, x1, r, step):
    """A wall from x0 down to x1 at radius r, with a ring every `step` metres."""
    n = max(1, int(math.ceil(abs(x0 - x1) / step)))
    return [(x0 + (x1 - x0) * i / n, r) for i in range(n + 1)]


def disc(x, r0, r1, facing_up):
    """A flat face at x from r0 to r1; walk centre to rim if it faces +X, rim to centre if -X."""
    pts = [(x, r0), (x, r1)]
    return pts if facing_up else pts[::-1]


def ogive(length, radius, n=40):
    """Tangent ogive from the tip (x = length, r = 0) down to the base (x = 0, r = radius)."""
    rho = (radius ** 2 + length ** 2) / (2 * radius)
    pts = []
    for k in range(n + 1):
        f = (k / n) ** 1.6                      # finer near the tip
        d = length * f                          # distance from the tip
        r = math.sqrt(max(rho ** 2 - (length - d) ** 2, 0.0)) + radius - rho
        pts.append((length - d, max(r, 0.0)))
    pts[0] = (length, 0.0)
    pts[-1] = (0.0, radius)
    return pts


def bell(x_throat, r_throat, x_exit, r_exit, n=24):
    """Parabolic bell from the throat down to the exit, 15 deg exit half-angle."""
    pts = []
    L = x_throat - x_exit
    for k in range(n + 1):
        t = k / n
        # Quadratic Bezier: steep at the throat, opening to the exit.
        p0 = np.array([x_throat, r_throat])
        p2 = np.array([x_exit, r_exit])
        p1 = np.array([x_throat - 0.25 * L, r_throat + 0.75 * (r_exit - r_throat)])
        p = (1 - t) ** 2 * p0 + 2 * (1 - t) * t * p1 + t ** 2 * p2
        pts.append((float(p[0]), float(p[1])))
    return pts


def engine_mesh(exit_r, length, k=1.0):
    powerhead_r, powerhead_len = 0.45 * k, 0.9 * k
    x_ch_top = -powerhead_len
    r_ch = 0.32 * k
    x_throat, r_throat = x_ch_top - 0.35 * k, 0.15 * k
    x_exit = -length
    wall = 0.02 * k
    outer = bell(x_throat, r_throat, x_exit, exit_r)
    inner = [(x, r - wall) for (x, r) in bell(x_throat, r_throat, x_exit, exit_r)][::-1]
    strips = [
        disc(0.0, 0.0, powerhead_r, True),                              # top
        ring(0.0, x_ch_top, powerhead_r, 0.3),                          # powerhead
        disc(x_ch_top, powerhead_r, r_ch, False),                       # powerhead underside
        [(x_ch_top, r_ch), (x_ch_top - 0.2 * k, r_ch), (x_throat, r_throat)],  # chamber to throat
        outer,                                                          # bell outside
        [(x_exit, exit_r), (x_exit, exit_r - wall)],                    # lip
        inner,                                                          # bell inside, up to the throat
        [(x_throat, r_throat - wall), (x_throat + 0.01, 0.0)],          # throat plug (dark)
    ]
    return lathe(strips, engine_side, segments=48)


# ---------------------------------------------------------------------------------------------
# Parts
# ---------------------------------------------------------------------------------------------

NOSE_LEN = 17.0
TANK_SHORT = 10.0                   # an optional stretch, stacked between nose and body
# The body is one barrel from the nose to the base, 33 m (the ship is 50 m with the nose). Its
# bottom 6 m is the skirt: open below, with the thrust puck up inside it and the engines hanging
# from the puck, so the barrel (and the aft flaps on it) run all the way down to the base. The
# methalox tank fills the barrel above the puck.
BODY_LEN = 33.0
SKIRT_LEN = 6.0
SKIRT_INNER = 4.35
# Raptor 2's real nozzle exits, 1.3 m and 2.3 m: the vacuum bells end just above the base, the
# sea-level ones higher up, clustered at the centre.
SEA_EXIT_R, SEA_LEN = 0.65, 3.1     # Raptor
VAC_EXIT_R, VAC_LEN = 1.15, 4.6     # Raptor Vacuum
BODY_BASE = -BODY_LEN / 2
MOUNT_X = BODY_BASE + 0.05 + VAC_LEN    # engine mounts (the puck's underside), body frame
SEA_RING, VAC_RING = 0.85, 3.1      # mount radii

# RCS built into the nose and the body: three pods each, one on the back centreline (-Z) and two on
# the belly side, so symmetric about the mirror plane. The flaps hinge at +/-Y and tuck flat against
# the back, covering about 47 deg of hull either side of the hinge; the pods stay clear of that at
# any fold.
#
# As on the real ship, the thrusters are gas thrusters on the main propellant (methane from the
# tanks), not a separate system, and they sit flush: each cluster is a low housing set into the
# skin, with four ports in its faces: one firing out from the hull, two round it (roll), one along
# the ship (aft clusters fire down, pushing the ship up the stack; nose clusters fire up).
RCS_POD_ANGLES = (270, 150, 30)
RCS_NOSE_H = 9.0                    # cluster height above the nose's base
RCS_BODY_X = BODY_BASE + 2.5        # cluster station on the body
RCS_HOUSING = (1.0, 1.0, 0.4, 0.05)    # across, along, height above the skin, sunk below it
RCS_PORT_R = 0.175                  # 0.35 m exit, as the game data has it
# Symmetric about the ship's mirror plane, the one through the belly (+Z) and the back (-Z): one
# vacuum engine on the back centreline and two either side of the belly, the sea-level engines the
# other way round, staggered between them. Angles from +Y towards +Z.
VAC_ANGLES = (270, 150, 30)
SEA_ANGLES = (90, 330, 210)

# Flaps, as KSAero flies them (KSAero/SurfaceSpec.cs): the hinge is part Z through the part origin,
# which the editor seats on the hull with part -X out along the surface normal. The flap is built
# 60 deg out from tucked, leaning towards part +Y, the leeward side it folds to. KSAero turns the
# subparts its SurfaceSpecs list about that hinge.
#
# The look is the real ship's planform: the trailing edge square to the hull, the outer edge
# parallel to it, the leading edge swept back from the root, tiles on the windward face, thickest
# at the root, and a hinge fairing along the root. A real port flap is the mirror of the starboard
# one, and a KSAero flap always leans to part +Y, so each comes as a port and a starboard part:
# seated belly down and nose forward, part Z points aft on the port side and forward on starboard,
# and the leading edge goes at the nose end.
#
# The flying shape is the box collider, a 10 mm sheet that stock aero meshes: a rectangle from the
# hinge to the tip with the planform's area, centred on its centroid along the chord.
FLAP_REST_FOLD = 60.0
FLAPS = {
    # name: (span, root chord, tip chord, root thickness, tip thickness)
    "FlapAft": (4.8, 10.0, 6.0, 0.45, 0.20),
    "FlapForward": (3.8, 7.0, 2.6, 0.35, 0.15),
}
FLAP_SIDES = {"Port": -1.0, "Starboard": 1.0}   # which way along part Z the leading edge lies
FLAP_ROOT_GAP = 0.15                # the plate starts this far out from the hinge line
FLAP_HINGE_R = 0.3                  # the hinge fairing along the root

# Hard points: a flap attaches only at its own place, by a stack connector at its hinge (the flap's
# _connectorRoot, at its part origin, facing into the hull) mating one on the hull. Mating turns the
# flap's frame to the hard point's turned half a turn about the hard point's Z
# (VehicleEditor.ComputeMatedConnectorRotation), so a hard point faces out of the hull (X), towards
# the belly (Y: the flap's +Y, its lean, then comes out leeward) and along the hinge (Z: aft on the
# port side, forward on starboard, which puts each flap's swept leading edge at the nose end). No
# symmetry group: symmetry would mirror a port flap onto the starboard point.
FLAP_HARDPOINT_SCALE = 0.5
AFT_FLAP_TE_ABOVE_BASE = 0.05       # the aft flaps' trailing edges sit just above the base
FWD_FLAP_H = 6.0                    # the forward flaps' hinge point, height above the nose's base


def flap_planform(span_len, root_chord, tip_chord):
    """Trailing-edge position and mean chord, so the planform's centroid along the chord is at 0,
    and the centroid's distance out along the span."""
    cr, ct = root_chord, tip_chord
    c_te = -(cr * cr + cr * ct + ct * ct) / (3 * (cr + ct))
    s_bar = span_len * (cr + 2 * ct) / (3 * (cr + ct))
    return c_te, (cr + ct) / 2, s_bar


def nose_mesh():
    return lathe([ogive(NOSE_LEN, R_HULL), disc(0.0, R_HULL, 0.0, True)[::-1]], hull_side)


def tank_mesh(length):
    h = length / 2
    return lathe([disc(h, 0.0, R_HULL, True), ring(h, -h, R_HULL, 3.0), disc(-h, 0.0, R_HULL, False)], hull_side)


def body_mesh():
    h = BODY_LEN / 2
    strips = [
        disc(h, 0.0, R_HULL, True),                       # top (hidden under the nose)
        ring(h, BODY_BASE, R_HULL, 3.0),                  # the barrel, all the way to the base
        [(BODY_BASE, R_HULL), (BODY_BASE, SKIRT_INNER)],  # base lip
        [(x, r) for (x, r) in ring(MOUNT_X, BODY_BASE, SKIRT_INNER, 1.0)][::-1],   # skirt inside, upwards
        [(MOUNT_X, SKIRT_INNER), (MOUNT_X, 0.0)],         # thrust puck underside, faces -X
    ]
    # Inside the skirt is steel all round: nothing in there is windward.
    return lathe(strips[:2], hull_side).add(lathe(strips[2:], solid_side("steel")))


def rcs_port_mesh():
    """One RCS thruster as it shows: a dark port flush in a housing face, firing towards -X from its
    origin (the port's face)."""
    r = RCS_PORT_R + 0.03
    strips = [
        [(0.01, r), (-0.004, r)],                            # rim, standing 4 mm proud of the face
        disc(-0.004, 0.0, r, False),                         # the port, facing out (-X)
    ]
    return lathe(strips, engine_side, segments=16)


def rcs_housing_mesh(region):
    """A cluster's housing: a low box with chamfered top edges, set into the skin. Local frame:
    X out from the hull, Y round it, Z along it. Steel or tiled to match the skin it sits in."""
    across, along, height, sunk = RCS_HOUSING
    c = 0.06                                                  # chamfer
    hy, hz = across / 2, along / 2
    bottom = [(-sunk, y, z) for y, z in ((-hy, -hz), (hy, -hz), (hy, hz), (-hy, hz))]
    mid = [(height - c, y, z) for y, z in ((-hy, -hz), (hy, -hz), (hy, hz), (-hy, hz))]
    top = [(height, y, z) for y, z in ((-hy + c, -hz + c), (hy - c, -hz + c), (hy - c, hz - c), (-hy + c, hz - c))]
    m = MeshData()
    centre = np.array([height / 2, 0.0, 0.0])
    add_quad(m, top, region, centre)
    for i in range(4):
        j = (i + 1) % 4
        add_quad(m, [bottom[i], bottom[j], mid[j], mid[i]], region, centre)     # walls
        add_quad(m, [mid[i], mid[j], top[j], top[i]], region, centre)           # chamfers
    return m


def rcs_clusters(surface_at, axial_exhaust):
    """Housings and ports for three clusters. surface_at(angle) is the cluster's point on the hull
    and the outward normal there. Returns ([(housing subpart, position, rotation)],
    [(port position, rotation)]); a port's local -X (its exhaust) is turned onto its firing
    direction, and it sits in the face it fires from."""
    across, along, height, sunk = RCS_HOUSING
    housings, ports = [], []
    for deg in RCS_POD_ANGLES:
        th = math.radians(deg)
        p, n = surface_at(th)
        t = np.array([0.0, -math.sin(th), math.cos(th)])          # round the hull
        a = np.cross(n, t)                                         # along it, towards the nose
        region = hull_side(th)
        housings.append((sub("RcsHousing" + region.capitalize()), p, quat_from_axes(n, t, a)))
        mid = p + n * (height / 2)
        axial = a * axial_exhaust
        for exhaust, at in ((n, p + n * height),
                            (t, mid + t * (across / 2)),
                            (-t, mid - t * (across / 2)),
                            (axial, mid + axial * (along / 2))):
            ex = -exhaust
            ey = np.cross(a if abs(ex @ a) < 0.9 else n, ex)
            ey /= np.linalg.norm(ey)
            ports.append((at, quat_from_axes(ex, ey, np.cross(ex, ey))))
    return housings, ports


def place_rcs(g, meshes, surface_at, axial_exhaust):
    """Put a part's RCS clusters in its prefab: housings, then a thruster port in each face."""
    housings, ports = rcs_clusters(surface_at, axial_exhaust)
    for name, pos, rot in housings:
        g.node(name, mesh=g.mesh(name, meshes[name]), t=pos, r=rot)
    port = g.mesh(sub("RcsThruster"), meshes[sub("RcsThruster")])
    for pos, rot in ports:
        g.node(sub("RcsThruster"), mesh=port, t=pos, r=rot)


def flap_hardpoints(part):
    """The hull's flap hard points as (connector name, position, rotation), port then starboard.
    part is "Body" (the aft pair) or "Nose" (the forward pair)."""
    out = []
    for side_name in ("Port", "Starboard"):
        th = math.pi if side_name == "Port" else 0.0                    # port is -Y, starboard +Y (belly +Z down)
        if part == "Body":
            c_te = flap_planform(*FLAPS["FlapAft"][:3])[0]
            x = BODY_BASE + AFT_FLAP_TE_ABOVE_BASE - c_te            # trailing edge |c_te| aft of the hinge
            p, n = body_surface(th)
            p = np.array([x, p[1], p[2]])
            kind = "Aft"
        else:
            p, n = nose_surface(th, FWD_FLAP_H)
            kind = "Forward"
        along = np.cross(n, np.array([0.0, 0.0, 1.0]))                  # up the hull towards the nose
        if along[0] < 0:
            along = -along
        z = -along if side_name == "Port" else along
        y = np.cross(z, n)                                              # towards the belly (+Z)
        out.append((f"_connectorFlap{kind}{side_name}", p, quat_from_axes(n, y, z)))
    return out


def nose_surface(th, d=RCS_NOSE_H):
    rho = (R_HULL ** 2 + NOSE_LEN ** 2) / (2 * R_HULL)
    r = math.sqrt(rho ** 2 - d ** 2) + R_HULL - rho
    slope = d / math.sqrt(rho ** 2 - d ** 2)                       # -dr/dh
    n = np.array([slope, math.cos(th), math.sin(th)])
    return np.array([d, r * math.cos(th), r * math.sin(th)]), n / np.linalg.norm(n)


def body_surface(th):
    n = np.array([0.0, math.cos(th), math.sin(th)])
    return np.array([RCS_BODY_X, 0.0, 0.0]) + R_HULL * n, n


def flap_axes():
    """Part-frame unit vectors of a flap at rest: span (root to tip), chord (the hinge, part Z),
    and the plate normal, towards the leeward side."""
    r = math.radians(FLAP_REST_FOLD)
    span = np.array([-math.sin(r), math.cos(r), 0.0])
    chord = np.array([0.0, 0.0, 1.0])
    return span, chord, np.cross(span, chord)


def add_quad(m, pts, region, centre):
    """A flat quad, wound and lit outward from `centre`."""
    pts = [np.asarray(p, float) for p in pts]
    normal = np.cross(pts[1] - pts[0], pts[3] - pts[0])
    normal /= np.linalg.norm(normal)
    if np.dot(normal, sum(pts) / 4 - centre) < 0:
        normal = -normal
    tangent = (pts[1] - pts[0]) / (np.linalg.norm(pts[1] - pts[0]) or 1.0)
    u0, u1 = REGIONS[region]
    base = len(m.pos)
    for k, q in enumerate(pts):
        m.pos.append(tuple(q))
        m.nrm.append(tuple(normal))
        m.tan.append((*tangent, 1.0))
        m.uv.append((u0 if k in (0, 3) else u1, 0.0 if k < 2 else 1.0))
    m.idx += list(orient((base, base + 1, base + 2), m)) + list(orient((base, base + 2, base + 3), m))


def flap_mesh(span_len, root_chord, tip_chord, t_root, t_tip, side):
    """The flap at rest: a tapered plate, trailing edge square to the hull, leading edge swept, at
    `side` (+1/-1) along part Z; steel leeward, tiles windward; and the hinge fairing."""
    u, z, n = flap_axes()
    c_te, _, _ = flap_planform(span_len, root_chord, tip_chord)
    s0, s1 = FLAP_ROOT_GAP, span_len
    chord_at = lambda s: root_chord + (tip_chord - root_chord) * s / span_len
    thick_at = lambda s: t_root + (t_tip - t_root) * (s - s0) / (s1 - s0)

    def p(s, c, t):        # c along the chord from the trailing edge towards the leading edge
        return s * u + side * (c_te + c) * z + t * thick_at(s) / 2 * n

    m = MeshData()
    centre = p((s0 + s1) / 2, chord_at((s0 + s1) / 2) / 2, 0)
    te0, te1 = (s0, 0.0), (s1, 0.0)
    le0, le1 = (s0, chord_at(s0)), (s1, chord_at(s1))
    outline = [te0, te1, le1, le0]                    # root TE, tip TE, tip LE, root LE
    add_quad(m, [p(s, c, 1) for s, c in outline], "steel", centre)    # leeward face
    add_quad(m, [p(s, c, -1) for s, c in outline], "tile", centre)    # windward face
    for (sa, ca), (sb, cb) in zip(outline, outline[1:] + outline[:1]):   # the four edges
        add_quad(m, [p(sa, ca, -1), p(sb, cb, -1), p(sb, cb, 1), p(sa, ca, 1)], "steel", centre)

    # Hinge fairing: a cylinder on the hinge line along the root, which looks the same at any fold.
    z0, z1 = sorted((side * c_te, side * (c_te + root_chord)))
    segs = 24
    base = len(m.pos)
    for zz in (z0, z1):
        for j in range(segs + 1):
            a = 2 * math.pi * j / segs
            d = np.array([math.cos(a), math.sin(a), 0.0])
            m.pos.append(tuple(FLAP_HINGE_R * d + zz * z))
            m.nrm.append(tuple(d))
            m.tan.append((0.0, 0.0, 1.0, 1.0))
            u0, u1 = REGIONS["steel"]
            m.uv.append((u0 + (u1 - u0) * j / segs, 0.0 if zz == z0 else 1.0))
    for j in range(segs):
        a, b = base + j, base + segs + 1 + j
        m.idx += list(orient((a, b, b + 1), m)) + list(orient((a, b + 1, a + 1), m))
    for zz, facing in ((z0, -1.0), (z1, 1.0)):                     # end caps
        cbase = len(m.pos)
        m.pos.append(tuple(zz * z)); m.nrm.append((0.0, 0.0, facing)); m.tan.append((1.0, 0.0, 0.0, 1.0)); m.uv.append((0.15, 0.5))
        for j in range(segs):
            a = 2 * math.pi * j / segs
            m.pos.append(tuple(FLAP_HINGE_R * np.array([math.cos(a), math.sin(a), 0.0]) + zz * z))
            m.nrm.append((0.0, 0.0, facing)); m.tan.append((1.0, 0.0, 0.0, 1.0)); m.uv.append((0.15, 0.5))
        for j in range(segs):
            m.idx += list(orient((cbase, cbase + 1 + j, cbase + 1 + (j + 1) % segs), m))
    return m


def flap_box(span_len, root_chord, tip_chord):
    """The collider box at rest: from the hinge to the tip along the span (local X), the planform's
    mean chord along the hinge (local Y), 10 mm through the plate (local Z), centred on the chordwise
    centroid, which flap_mesh puts at 0. Its axes are those of KSAero's own flap boxes."""
    u, z, n = flap_axes()
    _, mean_chord, _ = flap_planform(span_len, root_chord, tip_chord)
    ex, ey = -u, z
    return u * (span_len / 2), quat_from_axes(ex, ey, np.cross(ex, ey)), (span_len, mean_chord, 0.01)


def quat_from_axes(ex, ey, ez):
    """Quaternion (x, y, z, w) of the rotation whose columns are ex, ey, ez."""
    m = np.column_stack([ex, ey, ez])
    w = math.sqrt(max(0.0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2, m[2, 1] - m[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2, m[0, 2] - m[2, 0])
    zq = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2, m[1, 0] - m[0, 1])
    return (x, y, zq, w)


def hull_collider_mesh():
    """A low, closed, smooth ogive for the nose's convex-hull collider."""
    prof = ogive(NOSE_LEN, R_HULL, n=8)
    segs = 24
    pos = [(NOSE_LEN, 0.0, 0.0)]
    rings = []
    for (x, r) in prof[1:]:
        start = len(pos)
        for j in range(segs):
            th = 2 * math.pi * j / segs
            pos.append((x, r * math.cos(th), r * math.sin(th)))
        rings.append(start)
    base_centre = len(pos)
    pos.append((0.0, 0.0, 0.0))
    idx = []
    for j in range(segs):                                   # tip fan
        idx += [0, rings[0] + j, rings[0] + (j + 1) % segs]
    for a, b in zip(rings[:-1], rings[1:]):
        for j in range(segs):
            j1 = (j + 1) % segs
            idx += [a + j, b + j, b + j1, a + j, b + j1, a + j1]
    last = rings[-1]
    for j in range(segs):                                   # base fan
        idx += [base_centre, last + (j + 1) % segs, last + j]
    m = MeshData()
    m.pos = pos
    # Smooth normals: outward from the axis, good enough for a collision hull.
    for p in pos:
        v = np.array([0.15 * (p[0] - NOSE_LEN / 2), p[1], p[2]])
        v = v / (np.linalg.norm(v) or 1.0)
        m.nrm.append(tuple(v))
        m.tan.append((0.0, 0.0, 1.0, 1.0))
        m.uv.append((0.0, 0.0))
    # Wind outward.
    fixed = []
    for i in range(0, len(idx), 3):
        tri = (idx[i], idx[i + 1], idx[i + 2])
        p = [np.array(pos[t]) for t in tri]
        face = np.cross(p[1] - p[0], p[2] - p[0])
        centre = sum(p) / 3 - np.array([NOSE_LEN / 3, 0, 0])
        fixed += list(tri if np.dot(face, centre) >= 0 else (tri[0], tri[2], tri[1]))
    m.idx = fixed
    return m


# ---------------------------------------------------------------------------------------------
# glb writing
# ---------------------------------------------------------------------------------------------

Z_PI = (0.0, 0.0, 1.0, 0.0)               # 180 deg about Z: faces -X
Z_MINUS_90 = (0.0, 0.0, -math.sqrt(0.5), math.sqrt(0.5))   # local Y onto X, for cylinders


class Glb:
    def __init__(self):
        self.nodes, self.meshes, self.accessors, self.views = [], [], [], []
        self.blob = bytearray()
        self.roots = []
        self.mesh_ids = {}

    def _view(self, data, target):
        while len(self.blob) % 4:
            self.blob += b"\0"
        off = len(self.blob)
        self.blob += data
        self.views.append({"buffer": 0, "byteOffset": off, "byteLength": len(data), "target": target})
        return len(self.views) - 1

    def _acc(self, arr, kind, comp, target, minmax=False):
        view = self._view(arr.tobytes(), target)
        acc = {"bufferView": view, "componentType": comp, "count": int(arr.shape[0]), "type": kind}
        if minmax:
            acc["min"] = [float(v) for v in arr.min(axis=0)]
            acc["max"] = [float(v) for v in arr.max(axis=0)]
        self.accessors.append(acc)
        return len(self.accessors) - 1

    def mesh(self, name, m):
        if name in self.mesh_ids:
            return self.mesh_ids[name]
        pos = np.array(m.pos, dtype=np.float32)
        nrm = np.array(m.nrm, dtype=np.float32)
        nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)
        tan = np.array(m.tan, dtype=np.float32)
        uv = np.array(m.uv, dtype=np.float32)
        big = len(m.pos) > 65535
        idx = np.array(m.idx, dtype=np.uint32 if big else np.uint16)
        attrs = {
            "POSITION": self._acc(pos, "VEC3", 5126, 34962, minmax=True),
            "NORMAL": self._acc(nrm, "VEC3", 5126, 34962),
            "TANGENT": self._acc(tan, "VEC4", 5126, 34962),
            "TEXCOORD_0": self._acc(uv, "VEC2", 5126, 34962),
        }
        ind = self._acc(idx, "SCALAR", 5125 if big else 5123, 34963)
        self.meshes.append({"name": name, "primitives": [{"attributes": attrs, "indices": ind, "mode": 4}]})
        self.mesh_ids[name] = len(self.meshes) - 1
        return self.mesh_ids[name]

    def node(self, name, mesh=None, t=None, r=None, s=None, parent=None):
        n = {"name": name}
        if mesh is not None:
            n["mesh"] = mesh
        if t is not None and any(abs(v) > 1e-12 for v in t):
            n["translation"] = [float(v) for v in t]
        if r is not None and tuple(r) != (0.0, 0.0, 0.0, 1.0):
            n["rotation"] = [float(v) for v in r]
        if s is not None and tuple(s) != (1.0, 1.0, 1.0):
            n["scale"] = [float(v) for v in s]
        self.nodes.append(n)
        i = len(self.nodes) - 1
        if parent is None:
            self.roots.append(i)
        else:
            self.nodes[parent].setdefault("children", []).append(i)
        return i

    def write(self, path):
        doc = {
            "asset": {"version": "2.0", "generator": "KSAStarship make_model.py"},
            "scene": 0,
            "scenes": [{"nodes": self.roots}],
            "nodes": self.nodes,
            "meshes": self.meshes,
            "accessors": self.accessors,
            "bufferViews": self.views,
            "buffers": [{"byteLength": len(self.blob)}],
        }
        js = json.dumps(doc, separators=(",", ":")).encode()
        js += b" " * ((4 - len(js) % 4) % 4)
        while len(self.blob) % 4:
            self.blob += b"\0"
        total = 12 + 8 + len(js) + 8 + len(self.blob)
        with open(path, "wb") as f:
            f.write(struct.pack("<III", 0x46546C67, 2, total))
            f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
            f.write(struct.pack("<II", len(self.blob), 0x004E4942) + bytes(self.blob))


def sub(name):
    return f"{SET}_Subpart_{name}"


def cylinder_collider(g, name, centre_x, diameter, length, parent=None):
    g.node(name, t=(centre_x, 0, 0), r=Z_MINUS_90, s=(diameter, length, diameter), parent=parent)


def stack_connectors(g, top_x, bottom_x):
    g.node("_connectorTop", t=(top_x, 0, 0), s=(9, 9, 9))
    g.node("_connectorBottom", t=(bottom_x, 0, 0), r=Z_PI, s=(9, 9, 9))


def build():
    os.makedirs(OUT, exist_ok=True)
    meshes = {
        sub("Nose"): nose_mesh(),
        sub("Body"): body_mesh(),
        sub("TankShort"): tank_mesh(TANK_SHORT),
        sub("RcsThruster"): rcs_port_mesh(),
        sub("RcsHousingSteel"): rcs_housing_mesh("steel"),
        sub("RcsHousingTile"): rcs_housing_mesh("tile"),
        sub("RaptorSea"): engine_mesh(SEA_EXIT_R, SEA_LEN),
        sub("RaptorVac"): engine_mesh(VAC_EXIT_R, VAC_LEN),
    }
    flap_parts = {}                 # subpart name -> (flap class, side)
    for flap, (span_len, root_c, tip_c, t_root, t_tip) in FLAPS.items():
        for side_name, side in FLAP_SIDES.items():
            name = sub(flap + side_name)
            meshes[name] = flap_mesh(span_len, root_c, tip_c, t_root, t_tip, side)
            flap_parts[name] = flap

    # Mesh atlas: every subpart at the origin, and beside it its view mesh, "<name>_VM". The
    # converter gives a subpart whose atlas has one a MeshView, and the editor finds parts with it:
    # picking a part to select it, and seating a surface-attached part (a flap) on another, both
    # raycast the subparts' view meshes. Without one a subpart can't be clicked or attached to. The
    # view mesh is the subpart's own shape.
    atlas = Glb()
    for name, m in meshes.items():
        n = atlas.node(name, mesh=atlas.mesh(name, m))
        atlas.node(name + "_VM", mesh=atlas.mesh(name + "_VM", m))
        if name in flap_parts:
            # On the subpart, so the box turns with the flap.
            span_len, root_c, tip_c, _, _ = FLAPS[flap_parts[name]]
            centre, rot, size = flap_box(span_len, root_c, tip_c)
            atlas.node("_ColPrim_Box" + name.removeprefix(f"{SET}_Subpart_"), t=centre, r=rot, s=size, parent=n)
    atlas.write(os.path.join(OUT, f"{SET}_MeshAtlas.glb"))

    def prefab(part):
        return os.path.join(OUT, f"{SET}_Prefab_{part}.glb")

    # Nose: origin at the base centre, tip at +17 m.
    g = Glb()
    g.node(sub("Nose"), mesh=g.mesh(sub("Nose"), meshes[sub("Nose")]))
    g.node("_connectorBottom", r=Z_PI, s=(9, 9, 9))
    g.node("_ColPrim_Hull", mesh=g.mesh("_ColPrim_Hull", hull_collider_mesh()))
    place_rcs(g, meshes, nose_surface, +1.0)
    for name, pos, rot in flap_hardpoints("Nose"):
        g.node(name, t=pos, r=rot, s=(FLAP_HARDPOINT_SCALE,) * 3)
    g.write(prefab("NoseA"))

    g = Glb()
    g.node(sub("TankShort"), mesh=g.mesh(sub("TankShort"), meshes[sub("TankShort")]))
    stack_connectors(g, TANK_SHORT / 2, -TANK_SHORT / 2)
    cylinder_collider(g, "_ColPrim_Cylinder", 0.0, 2 * R_HULL, TANK_SHORT)
    g.write(prefab("TankShortA"))

    # Body: the barrel to the base, six engine mounts under the thrust puck facing -X, aft RCS.
    g = Glb()
    g.node(sub("Body"), mesh=g.mesh(sub("Body"), meshes[sub("Body")]))
    stack_connectors(g, BODY_LEN / 2, BODY_BASE)
    for k, deg in enumerate(SEA_ANGLES):
        th = math.radians(deg)
        g.node(f"_connectorSea{'ABC'[k]}", t=(MOUNT_X, SEA_RING * math.cos(th), SEA_RING * math.sin(th)), r=Z_PI)
    for k, deg in enumerate(VAC_ANGLES):
        th = math.radians(deg)
        g.node(f"_connectorVac{'ABC'[k]}", t=(MOUNT_X, VAC_RING * math.cos(th), VAC_RING * math.sin(th)), r=Z_PI)
    place_rcs(g, meshes, body_surface, -1.0)
    for name, pos, rot in flap_hardpoints("Body"):
        g.node(name, t=pos, r=rot, s=(FLAP_HARDPOINT_SCALE,) * 3)
    cylinder_collider(g, "_ColPrim_Cylinder", 0.0, 2 * R_HULL, BODY_LEN)
    g.write(prefab("BodyA"))

    # Engines: origin at the top (the mount), firing towards -X.
    for part, name, exit_r, length, gimbal in (
        ("RaptorSeaA", sub("RaptorSea"), SEA_EXIT_R, SEA_LEN, True),
        ("RaptorVacA", sub("RaptorVac"), VAC_EXIT_R, VAC_LEN, False),
    ):
        g = Glb()
        n = g.node(name, mesh=g.mesh(name, meshes[name]))
        if gimbal:
            g.node("_pivot", t=(-0.3, 0, 0), parent=n)
        g.node("_connectorTop")
        cylinder_collider(g, "_ColPrim_Cylinder", -length / 2, 2 * exit_r, length)
        g.write(prefab(part))

    # Flaps: the subpart at the part origin (the hinge line), seated by a surface connector there.
    for name in flap_parts:
        g = Glb()
        g.node(name, mesh=g.mesh(name, meshes[name]))
        g.node("_connectorRoot", s=(FLAP_HARDPOINT_SCALE,) * 3)   # mates a hull hard point
        g.write(prefab(name.removeprefix(f"{SET}_Subpart_") + "A"))
    for flap, (span_len, root_c, tip_c, _, _) in FLAPS.items():
        c_te, mean_c, s_bar = flap_planform(span_len, root_c, tip_c)
        u = flap_axes()[0]
        print(f"{flap}: area {span_len * mean_c:.2f} m2, box {span_len} x {mean_c:.4g} m, "
              f"centroid at ({u[0] * s_bar:.5f}, {u[1] * s_bar:.5f}, 0), extents X {abs(u[0]) * span_len:.5f} Y {abs(u[1]) * span_len:.5f}")

    write_textures()


def write_textures(size=256):
    third = size // 3
    cols = {
        # (diffuse RGB, AO, roughness, metal)
        "steel": ((178, 182, 186), 255, 90, 255),
        "tile": ((22, 22, 24), 255, 215, 0),
        "engine": ((70, 66, 62), 255, 140, 255),
    }
    diffuse = np.zeros((size, size, 4), np.uint8)
    pbr = np.zeros((size, size, 4), np.uint8)
    normal = np.zeros((size, size, 4), np.uint8)
    normal[...] = (128, 128, 255, 255)
    for k, key in enumerate(("steel", "tile", "engine")):
        x0, x1 = k * third, size if k == 2 else (k + 1) * third
        rgb, ao, rough, metal = cols[key]
        diffuse[:, x0:x1] = (*rgb, 255)
        pbr[:, x0:x1] = (ao, rough, metal, 255)
    # Faint tile seams in the tile column so the heat shield reads as tiles.
    t0, t1 = third, 2 * third
    for y in range(0, size, 8):
        diffuse[y, t0:t1, :3] = 40
    for x in range(t0, t1, 8):
        diffuse[:, x, :3] = 40
    for name, img in (("Diffuse", diffuse), ("Normal", normal), ("PBR", pbr)):
        Image.fromarray(img, "RGBA").save(os.path.join(OUT, f"{SET}_TextureAtlas_{name}.png"))


if __name__ == "__main__":
    import sys
    if os.path.exists(os.path.join(os.path.dirname(OUT), "KSAStarship.blend")) and "--force" not in sys.argv:
        sys.exit("model/KSAStarship.blend is the source now; pass --force to overwrite model/source anyway")
    build()
    for f in sorted(os.listdir(OUT)):
        print(f"{os.path.getsize(os.path.join(OUT, f)):>9}  {f}")
