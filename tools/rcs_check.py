"""Can an RCS layout give full 6-DOF control, and how much in each direction?

    python tools/rcs_check.py

Ship frame: X along the axis (nose +X, base at x = -16.5), belly -Y, back +Y, port flaps -Z. Each
thruster is (name, position, thrust direction): thrust is the push on the ship, opposite the exhaust.
Every thruster gives 0..F (16 kN, the KSAStarship hot-gas port in vacuum).

For each of the 12 directions (+-X, +-Y, +-Z force; +-roll, +-pitch, +-yaw torque about the centre of
mass) a small LP finds the largest *pure* force or torque the thrusters can make: that direction only,
with every other force and torque component exactly zero. Full 6-DOF means all 12 are > 0.
"""
import math

import numpy as np

F = 16.0          # kN per thruster (vacuum)
S2 = math.sqrt(0.5)


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def new_layout():
    """The proposed layout (positions from the hull at those stations)."""
    t = []
    # stern: 4 at the base rim, on the diagonals (45 deg from the belly/side axes), nozzles aft and
    # inward at 45 deg, so each pushes forward and out
    for k, th in enumerate((45, 135, 225, 315)):
        c, s = math.cos(math.radians(th)), math.sin(math.radians(th))
        t.append((f"stern {k + 1}", (-15.9, 4.5 * c, 4.5 * s), unit((1.0, c, s))))
    # roll: tangential pairs (one firing each way round) on the back and belly centrelines forward,
    # and on the back centreline aft, just ahead of the aft flaps
    for name, x, y in (("roll fwd back", 13.9, 4.5), ("roll fwd belly", 13.9, -4.5), ("roll aft back", -4.0, 4.5)):
        t.append((name + " +Z", (x, y, 0.0), unit((0, 0, 1))))
        t.append((name + " -Z", (x, y, 0.0), unit((0, 0, -1))))
    # nose: 2 on the back either side of the centreline, nozzles up and forward: push down and back
    for zs in (+0.6, -0.6):
        t.append((f"nose {'stbd' if zs > 0 else 'port'}", (28.2, 3.43, zs), unit((-1.0, -1.0, 0.0))))
    # fin fairings: at the forward flaps' leading-edge roots, nozzles down and forward: push up and back
    for zs in (+1, -1):
        t.append((f"fairing {'stbd' if zs > 0 else 'port'}", (29.9, -0.15, 3.0 * zs), unit((-1.0, 1.0, 0.0))))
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


def wrench_matrix(layout, cg):
    cols = []
    for _, p, d in layout:
        f = F * np.asarray(d)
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


def authority(layout, cg):
    A = wrench_matrix(layout, cg)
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


if __name__ == "__main__":
    cgs = [(x, 0.0, 0.0) for x in (-2.0, 2.0, 6.0, 10.0)]
    report("Proposed layout", new_layout(), cgs)
    report("Old layout (24 ports in six pods)", old_layout(), cgs)
