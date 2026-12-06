"""Can an RCS layout give full 6-DOF control, and how much in each direction?

    python tools/rcs_check.py

Ship frame: X along the axis (nose +X, base at x = -16.5), belly -Y, back +Y, port flaps -Z. Each
thruster is (name, position, thrust direction): thrust is the push on the ship, opposite the exhaust.
Every thruster gives 0..F (16 kN, the KSAStarship hot-gas port in vacuum).

For each of the 12 directions (+-X, +-Y, +-Z force; +-roll, +-pitch, +-yaw torque about the centre of
mass) a small LP finds the largest *pure* force or torque the thrusters can make: that direction only,
with every other force and torque component exactly zero. Full 6-DOF means all 12 are > 0.

Super Heavy (booster_layout, booster_report): 8 roll ports on one station under the hot stage ring, rotation only. Pure roll
both ways; no pure force (any net force comes with a pitch or yaw torque) and no pure pitch or yaw (all eight sit at one
height, so a transverse torque always brings a side force of torque / lever), so those are given with the side force left
free. With the booster's mass, centre of mass and inertia, empty and full, from KSAStarshipGameData.xml (booster_mass), the
roll and pitch accelerations and the time for a 90 deg turn, rest to rest. tools/blender/booster_rcs.py places the ports
in the .blend from booster_layout().
"""
import math

import numpy as np

F = 16.0          # kN per thruster (vacuum)
S2 = math.sqrt(0.5)


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def new_layout():
    """The layout the .blend exports (positions from the hull at those stations)."""
    t = []
    # stern: 4 at the base rim, on the diagonals (45 deg from the belly/side axes), nozzles aft and
    # inward at 45 deg, so each pushes forward and out
    for k, th in enumerate((45, 135, 225, 315)):
        c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
        t.append((f"stern {k + 1}", (-16.51, 4.5 * c, 4.5 * s), unit((1.0, c, s))))
    # roll: a pair at each of three stations, one port 50 deg either side of the back centreline, each
    # exhausting 45 deg toward the belly (5 deg off the hull, room for the nozzle), so each rolls the
    # ship and pushes it up; fired together they push it straight up
    phi, tilt = math.radians(50), math.radians(45)
    for name, x in (("roll nose", 19.5), ("roll fwd", 13.9), ("roll aft", -4.0)):
        for zs in (+1, -1):
            t.append((f"{name} {'stbd' if zs > 0 else 'port'}", (x, 4.5 * math.cos(phi), 4.5 * math.sin(phi) * zs),
                      unit((0.0, math.sin(tilt), -math.cos(tilt) * zs))))
    # nose: 2 on the back either side of the centreline, nozzles up and forward: push down and back
    for zs in (+0.6, -0.6):
        t.append((f"nose {'stbd' if zs > 0 else 'port'}", (28.2, 3.43, zs), unit((-1.0, -1.0, 0.0))))
    return t


def old_layout():
    """The 24 ports the mod has had: six pods of four (thrust along each port's local +X)."""
    raw = [((-14, 4.9, 0), (0, -1, 0)), ((-14, 4.7, 0.5), (0, 0, -1)), ((-14, 4.7, -0.5), (0, 0, 1)),
           ((-14.5, 4.7, 0), (1, 0, 0)), ((-14, -2.45, -4.24), (0, 0.5, 0.87)), ((-14, -1.92, -4.32), (0, -0.87, 0.5)),
           ((-14, -2.78, -3.82), (0, 0.87, -0.5)), ((-14.5, -2.35, -4.07), (1, 0, 0)), ((-14, -2.45, 4.24), (0, 0.5, -0.87)),
           ((-14, -2.78, 3.82), (0, 0.87, 0.5)), ((-14, -1.92, 4.32), (0, -0.87, -0.5)), ((-14.5, -2.35, 4.07), (1, 0, 0)),
           ((26.37, 4.39, 0), (-0.22, -0.97, 0)), ((26.33, 4.2, 0.5), (0, 0, -1)), ((26.33, 4.2, -0.5), (0, 0, 1)),
           ((26.82, 4.08, 0), (-0.97, 0.22, 0)), ((26.37, -2.2, -3.8), (-0.22, 0.49, 0.84)), ((26.33, -1.67, -3.88), (0, -0.87, 0.5)),
           ((26.33, -2.53, -3.38), (0, 0.87, -0.5)), ((26.82, -2.04, -3.54), (-0.97, -0.11, -0.19)),
           ((26.37, -2.2, 3.8), (-0.22, 0.49, -0.84)), ((26.33, -2.53, 3.38), (0, 0.87, 0.5)), ((26.33, -1.67, 3.88), (0, -0.87, -0.5)),
           ((26.82, -2.04, 3.54), (-0.97, -0.11, 0.19))]
    return [(f"old {i}", p, unit(d)) for i, (p, d) in enumerate(raw)]


def wrench_matrix(layout, cg, thrust=None):
    cols = []
    for _, p, d in layout:
        f = (F if thrust is None else thrust) * np.asarray(d)
        r = np.asarray(p, float) - np.asarray(cg, float)
        cols.append(np.concatenate([f, np.cross(r, f)]))
    return np.array(cols).T                                   # 6 x n: Fx Fy Fz (kN), Mx My Mz (kN m)


def lp_max(A, d):
    """max t  s.t.  A u = t d,  0 <= u <= 1.  Dense two-phase simplex (Bland's rule)."""
    m6, n = A.shape
    # variables: u (n), s (n), t (1); rows: A u - d t = 0 (m6), u + s = 1 (n)
    nv = 2 * n + 1
    rows = m6 + n
    M = np.zeros((rows, nv)); b = np.zeros(rows)
    M[:m6, :n] = A; M[:m6, 2 * n] = -d
    M[m6:, :n] = np.eye(n); M[m6:, n:2 * n] = np.eye(n); b[m6:] = 1.0
    # phase I: artificials on every row
    T = np.zeros((rows + 1, nv + rows + 1))
    T[:rows, :nv] = M; T[:rows, nv:nv + rows] = np.eye(rows); T[:rows, -1] = b
    basis = list(range(nv, nv + rows))
    T[-1, :] = -T[:rows, :].sum(axis=0); T[-1, nv:nv + rows] = 0.0

    def pivot(T, r, c):
        T[r] /= T[r, c]
        for i in range(T.shape[0]):
            if i != r and abs(T[i, c]) > 0:
                T[i] -= T[i, c] * T[r]

    def run(T, allowed):
        for _ in range(5000):
            cost = T[-1, :-1]
            cands = [j for j in allowed if cost[j] < -1e-9]
            if not cands:
                return True
            c = min(cands)
            col = T[:-1, c]
            ratios = [(T[i, -1] / col[i], basis[i], i) for i in range(len(col)) if col[i] > 1e-12]
            if not ratios:
                return False                                  # unbounded
            _, _, r = min(ratios)
            pivot(T, r, c); basis[r] = c
        return True

    run(T, list(range(nv + rows)))
    if T[-1, -1] < -1e-7:
        return 0.0                                            # infeasible (cannot happen: u = 0, t = 0)
    # drive artificials out of the basis where possible, then phase II on the real variables
    for i, bv in enumerate(basis):
        if bv >= nv:
            for j in range(nv):
                if abs(T[i, j]) > 1e-9:
                    pivot(T, i, j); basis[i] = j
                    break
    T2 = np.zeros((rows + 1, nv + 1)); T2[:rows, :nv] = T[:rows, :nv]; T2[:rows, -1] = T[:rows, -1]
    T2[-1, 2 * n] = -1.0                                      # maximise t
    for i, bv in enumerate(basis):
        if bv < nv and abs(T2[-1, bv]) > 0:
            T2[-1] -= T2[-1, bv] * T2[i]
    if not run(T2, list(range(nv))):
        return math.inf
    return max(T2[-1, -1], 0.0)


AXES = ["+X fwd", "-X back", "+Y up", "-Y down", "+Z stbd", "-Z port",
        "+roll", "-roll", "+pitch", "-pitch", "+yaw", "-yaw"]


def authority(layout, cg, thrust=None):
    A = wrench_matrix(layout, cg, thrust)
    out = []
    for k in range(6):
        for sgn in (1, -1):
            d = np.zeros(6); d[k] = sgn
            out.append(lp_max(A, d))
    return out


def report(name, layout, cgs):
    print(f"\n{name}: {len(layout)} thrusters, {F:.0f} kN each")
    print("  pure authority (kN for forces, kN m for torques); full 6-DOF needs every entry > 0")
    print("  " + "cg x".rjust(6) + "".join(a.rjust(9) for a in AXES))
    for cg in cgs:
        a = authority(layout, cg)
        print("  " + f"{cg[0]:6.1f}" + "".join(f"{v:9.1f}" for v in a)
              + ("   FULL 6-DOF" if min(a) > 1e-6 else "   missing: " + ", ".join(AXES[i] for i, v in enumerate(a) if v <= 1e-6)))


# ---- Super Heavy: 8 roll ports, rotation only ------------------------------------------------------------------------
# Booster frame as the .blend (and the ship above): X up the stack in the ship's metres (the ring's top, the ship's base, at
# x = -16.5; the tank -88.3..-18.3; the skirt's foot -92.3), Y the back (fin C), Z starboard (fin A; fin B and the pins -Z).
# The ports are KSAStarship_Subpart_BoosterRcsThruster (KSAStarshipGameData.xml): the ship's hot-gas port, the same chamber
# and nozzle, so BOOSTER_F is the ship's F; its ControlMap keeps stock's per-axis RCS off translation.
BOOSTER_F, BOOSTER_F_SL = 16.0, 6.3      # kN per port, vacuum and sea level (tools/engine_estimate.py, as the ship's port)
BOOSTER_X = -21.1                        # the ports' station: 0.4 m under the hot stage struts' feet, 0.85 m over the grid fins
BOOSTER_R = 4.5                          # flush in the 9 m skin
BOOSTER_AZ = (45.0, 135.0, 225.0, 315.0)  # stations, degrees from +Y (fin C) towards +Z (fin A): the diagonals, 45 deg off each fin
BOOSTER_PAIR_ARC = 0.2                   # m round the hull from each station's centre to each port of its pair
BOOSTER_TILT = 5.0                       # deg the exhaust leans off the skin, outward (room for the nozzle, as the ship's roll ports)
RHO_STEEL = 7916.0                       # kg/m3, KSA's Steel.304L
BOOSTER_PROPELLANT_T = 3400.0            # t of methalox, full (KSAStarshipGameData.xml: about 3,400 t)


def booster_layout():
    """8 ports, a pair at each station: one thrusting +roll (right-handed about +X) and one -roll, each exhausting away from
    the other along the skin, BOOSTER_TILT off it."""
    t = []
    tilt = math.radians(BOOSTER_TILT)
    for az in BOOSTER_AZ:
        for sense in (+1, -1):             # +1: thrust +roll (towards +az), exhaust towards -az
            phi = math.radians(az) - sense * BOOSTER_PAIR_ARC / BOOSTER_R     # the +roll port sits on the station's -az side
            radial = np.array([0.0, math.cos(phi), math.sin(phi)])
            tangent = np.array([0.0, -math.sin(phi), math.cos(phi)])        # +roll direction at phi
            thrust = unit(sense * math.cos(tilt) * tangent - math.sin(tilt) * radial)
            t.append((f"booster {az:.0f} {'+roll' if sense > 0 else '-roll'}",
                      (BOOSTER_X, BOOSTER_R * radial[1], BOOSTER_R * radial[2]), thrust))
    return t


def booster_mass(full):
    """Mass (t), centre of mass x (m) and moments of inertia about it (roll, transverse; t m2) from KSAStarshipGameData.xml's
    booster parts, as KSA builds them: hollow and solid cylinders, the tank's 4 mm wall with its ends, the propellant as a solid
    cylinder over the tank's length (KSA keeps a bipropellant as one mixed fill), the three 3 t fins 1.85 m out."""
    items = []                                                          # (mass t, x, I_axial own, I_transverse own)

    def hollow(x, L, R, w):
        r = R - w
        m = RHO_STEEL * math.pi * (R * R - r * r) * L / 1000.0
        items.append((m, x, 0.5 * m * (R * R + r * r), m / 12.0 * (3 * (R * R + r * r) + L * L)))

    def solid(m, x, L, R):
        items.append((m, x, 0.5 * m * R * R, m / 12.0 * (3 * R * R + L * L)))

    hollow(-17.4, 1.8, 4.5, 0.020)                                      # hot stage ring
    hollow(-53.3, 68.0, 4.5, 0.004)                                     # tank wall
    for xe in (-53.3 + 34.0, -53.3 - 34.0):                             # tank ends
        m = RHO_STEEL * math.pi * 4.5 ** 2 * 0.004 / 1000.0
        items.append((m, xe, 0.5 * m * 4.5 ** 2, 0.25 * m * 4.5 ** 2))
    solid(70.0, -53.3, 70.0, 4.5)                                       # domes, stringers, chines, COPVs, avionics
    solid(52.8, -90.3, 2.5, 3.8)                                        # 33 Raptors
    solid(15.0, -88.75, 0.3, 4.4)                                       # thrust puck
    hollow(-90.3, 4.0, 4.5, 0.006)                                      # aft skirt
    for k in range(3):                                                  # grid fins: 3 t point masses 6.35 m out; about a
        # transverse axis two of the three are 6.35 m off it on average (sum of r2 sin2 = 1.5 r2), so 0.5 m r2 each
        items.append((3.0, -22.228, 3.0 * 6.35 ** 2, 0.5 * 3.0 * 6.35 ** 2))
    if full:
        solid(BOOSTER_PROPELLANT_T, -53.3, 68.0, 4.496)
    m = sum(i[0] for i in items)
    x = sum(i[0] * i[1] for i in items) / m
    i_roll = sum(i[2] for i in items)
    i_tr = sum(i[3] + i[0] * (i[1] - x) ** 2 for i in items)
    return m, x, i_roll, i_tr


def booster_report():
    lay = booster_layout()
    print(f"\nSuper Heavy: {len(lay)} roll ports at x = {BOOSTER_X}, stations {BOOSTER_AZ} deg, {BOOSTER_F:.0f} kN vac / {BOOSTER_F_SL} kN SL each")
    for name, p, d in lay:
        print(f"  {name:20s} at ({p[0]:7.2f}, {p[1]:6.3f}, {p[2]:6.3f})  thrust ({d[0]:5.2f}, {d[1]:6.3f}, {d[2]:6.3f})")
    for full in (False, True):
        m, xcg, i_roll, i_tr = booster_mass(full)
        cg = (xcg, 0.0, 0.0)
        lever = BOOSTER_X - xcg
        print(f"  {'full' if full else 'empty'}: {m:7.0f} t, centre of mass x = {xcg:6.2f} m ({lever:4.1f} m below the ports), "
              f"I roll {i_roll:9.0f} t m2, I pitch/yaw {i_tr:11.0f} t m2")
        for label, thrust in (("vac", BOOSTER_F), ("SL", BOOSTER_F_SL)):
            a = authority(lay, cg, thrust)
            A = wrench_matrix(lay, cg, thrust)
            # pitch and yaw with the force left free: every port is on one station, so any torque about a transverse axis comes
            # with a side force of torque / lever (it cannot be had pure: the pure LP above gives 0 for them)
            free = []
            for k in (1, 2):
                for sgn in (1, -1):
                    d = np.zeros(3); d[k] = sgn
                    free.append(lp_max(A[3:], d))
            roll = min(a[6], a[7])
            alpha = roll / i_roll                                       # kN m / t m2 = rad/s2 (k / k)
            t90 = 2.0 * math.sqrt((math.pi / 2) / alpha)                # bang-bang, rest to rest
            tr = min(free)
            alpha_t = tr / i_tr
            print(f"    {label:3s}: pure roll +-{roll:6.1f} kN m -> {alpha:6.4f} rad/s2, 90 deg rest to rest {t90:5.1f} s; "
                  f"pitch/yaw (roll held at 0, side force free) +-{tr:7.1f} kN m with {tr / abs(lever):5.1f} kN side force -> "
                  f"{alpha_t:7.5f} rad/s2, 90 deg {2.0 * math.sqrt((math.pi / 2) / alpha_t):5.1f} s; pure forces "
                  + ", ".join(f"{AXES[i]} {a[i]:.1f}" for i in range(6)))


if __name__ == "__main__":
    cgs = [(x, 0.0, 0.0) for x in (-8.0, -4.0, 0.0, 4.0, 8.0, 10.0)]
    report("Current layout", new_layout(), cgs)
    report("Old layout (24 ports in six pods)", old_layout(), cgs)
    booster_report()
