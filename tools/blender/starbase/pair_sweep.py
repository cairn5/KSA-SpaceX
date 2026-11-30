"""Clash sweep of the chopsticks for the pair limits (chopsticks.py ARM_YAW_MIN and KSAStarbase.dll's pair rule).

Headless:
    blender -b --factory-startup --python-exit-code 1 --python tools/blender/starbase/pair_sweep.py [-- --clear 1.0]

Builds the tower (build_starbase.build), then turns the arms about their own hinges and tests the meshes' triangles
for overlap (mathutils BVH):

  * EACH ARM alone, closing from 0 to -45 deg, against the carriage and the tower lattice: the first contact.
  * SWING: both arms turned together by s (the closing arm past yaw 0, the opening one with it), both ways: the first
    s at which the arms touch each other.
  * SPREAD: both arms closed in together by k at swings 0..20: the first k at which they touch, against the rails'
    face gap at their tips there.
  * ALLOWED: every pose on a 1 deg grid inside the limits (each arm at ARM_YAW_MIN or more, the pair's rail face gap,
    as the DLL's CatchGeometry.PairGap measures it, at --clear or more) with an arm past yaw 0: any contact there is
    a FAILED line (exit 1). The arms' knuckles (turning about their own pins in the carriage's hinge head) are left out
    of the carriage contacts.

The carriage and the tower stand at the modelled pose (datum 120). Nothing is saved.
"""
import math
import os
import sys

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import build_starbase  # noqa: E402
import chopsticks  # noqa: E402
import sb_common as sb  # noqa: E402


def _world_mesh(o):
    dg = bpy.context.evaluated_depsgraph_get()
    me = o.evaluated_get(dg).to_mesh()
    mw = o.matrix_world.copy()
    verts = [mw @ v.co for v in me.vertices]
    polys = [tuple(p.vertices) for p in me.polygons]
    o.evaluated_get(dg).to_mesh_clear()
    return verts, polys


def _turned(mesh, pivot, axis, deg):
    verts, polys = mesh
    r = (Matrix.Translation(pivot) @ Matrix.Rotation(math.radians(deg), 4, Vector(axis))
         @ Matrix.Translation(-Vector(pivot)))
    return BVHTree.FromPolygons([r @ v for v in verts], polys)


def pair_gap(S, yp, ys):
    """The DLL's pair gap (CatchGeometry.PairGap) in Blender's plan (x along the arms, y port): the least distance from
    either arm's rail face, at the rail's root and tip and (less the pad's proud) the pad station, to the other arm's
    rail face line, positive while each stays on its own side."""
    hx, hy = S["hinge_x"], S["hinge_y"]
    a = chopsticks.rail_face_closed(S) - hy
    root, tip, pad = S["arm_root_splay"] - 0.5, S["arm_length"], S["hinge_to_booster"]

    def face(side, yaw, u):
        t = math.radians(yaw)
        d = (math.cos(t), side * math.sin(t))
        n = (-side * math.sin(t), math.cos(t))              # toward this arm's side (port +y at yaw 0)
        if side < 0:
            n = (-n[0], -n[1])
        h = (hx, side * hy)
        return (h[0] + u * d[0] + a * n[0], h[1] + u * d[1] + a * n[1]), d, n

    g = 1e9
    for side, yaw, oyaw in ((1, yp, ys), (-1, ys, yp)):
        (q0, d0, n0) = face(-side, oyaw, 0.0)
        for u, less in ((root, 0.0), (tip, 0.0), (pad, chopsticks.PAD_PROUD)):
            p, _, _ = face(side, yaw, u)
            # signed distance from the other face line, measured toward this arm (the other face's normal points away
            # from this arm, so this arm's points stand at -n0 of it)
            g = min(g, -((p[0] - q0[0]) * n0[0] + (p[1] - q0[1]) * n0[1]) - less)
    return g


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    clear = float(argv[argv.index("--clear") + 1]) if "--clear" in argv else 1.0
    build_starbase.build(None)
    S = sb.SPEC
    port, stbd = bpy.data.objects["Chopstick port"], bpy.data.objects["Chopstick starboard"]
    arms = {1: port, -1: stbd}
    mesh = {s: _world_mesh(o) for s, o in arms.items()}
    piv = {s: Vector(o["ksa_pivot"]) for s, o in arms.items()}
    ax = {s: Vector(o["ksa_axis"]) for s, o in arms.items()}
    skip = {port.name, stbd.name, "Rail cap port", "Rail cap starboard"}
    fixed = {}
    car = bpy.data.objects["Carriage"]
    fixed["carriage"] = BVHTree.FromPolygons(*_world_mesh(car))
    for o in bpy.data.objects:
        if o.type != 'MESH' or o.get("ksa_reference") or o.name in skip or o.name == car.name or o.get("ksa_actuator"):
            continue
        v, p = _world_mesh(o)
        if v and max(q.z for q in v) > 60.0:          # the lattice near the arms (not the mount or the base)
            fixed[o.name] = BVHTree.FromPolygons(v, p)
    print(f"[sweep] fixed meshes: {', '.join(fixed)}")
    print(f"[sweep] rail face from the axis closed: {chopsticks.rail_face_closed(S):.3f} m; tips cross at k "
          f"{chopsticks.tips_cross_deg(S):.2f} deg; hinge column at {math.degrees(chopsticks.hinge_column_angle(S)):.2f} deg")
    failed = []

    # The arms' knuckles turn about their own pins inside the carriage's hinge head (their facets cut the pins, the other
    # arm's pin included, at any yaw): contacts of arm triangles that near the arm's own axis are left out.
    def near_axis(s):
        verts, polys = mesh[s]
        lim = chopsticks.KNUCKLE_R + 0.05
        out = set()
        for i, p in enumerate(polys):
            c = sum((verts[j] for j in p), Vector()) / len(p)
            if math.hypot(c.x - piv[s].x, c.y - piv[s].y) < lim:
                out.add(i)
        return out

    knuckle = {s: near_axis(s) for s in (1, -1)}
    # The hinge pins (carriage) run through every lug level, so the knuckle webs' inner ends graze the other arm's pin
    # (the webs are 2 KNUCKLE_R - 0.1 wide at the hinge): the pins are left out too.
    cv, cp = _world_mesh(car)
    pins = set()
    for i, p in enumerate(cp):
        c = sum((cv[j] for j in p), Vector()) / len(p)
        if min(math.hypot(c.x - piv[s].x, c.y - piv[s].y) for s in (1, -1)) < chopsticks.PIN_R + 0.05:
            pins.add(i)

    def contacts(s, yaw):
        t = _turned(mesh[s], piv[s], ax[s], yaw)
        return {k for k, f in fixed.items()
                if any(a not in knuckle[s] and not (k == "carriage" and b in pins) for a, b in t.overlap(f))}

    base_fixed = {s: contacts(s, 0.0) for s in (1, -1)}
    print(f"[sweep] at yaw 0 (contacts kept as the modelled pose's): port {sorted(base_fixed[1])}, stbd {sorted(base_fixed[-1])}")

    for s, nm in ((1, "port"), (-1, "stbd")):
        first = None
        for i in range(0, 91):
            y = -0.5 * i
            new = sorted(contacts(s, y) - base_fixed[s])
            if new:
                first = (y, new)
                break
        print(f"[sweep] EACH ARM {nm} closing: first contact at {first[0] if first else '< -45'} deg {first[1] if first else ''}")
        if first and first[0] >= chopsticks.ARM_YAW_MIN:
            failed.append(f"{nm} arm meets {first[1]} at {first[0]} deg, inside ARM_YAW_MIN {chopsticks.ARM_YAW_MIN}")

    def arm_arm(yp, ys):
        return len(_turned(mesh[1], piv[1], ax[1], yp).overlap(_turned(mesh[-1], piv[-1], ax[-1], ys)))

    for sgn, name in ((1, "toward port (starboard closing)"), (-1, "toward starboard (port closing)")):
        first = None
        for i in range(0, 121):
            s = 0.5 * i
            if arm_arm(sgn * s, -sgn * s):
                first = s
                break
        print(f"[sweep] SWING {name}: the arms first touch at {first if first is not None else '>60'} deg")

    for s in (0.0, 5.0, 10.0, 15.0, 20.0):
        first = None
        for i in range(0, 241):
            k = 0.05 * i
            if arm_arm(s - k, -s - k):
                first = k
                break
        print(f"[sweep] SPREAD at swing {s:4.1f}: the arms first touch at k "
              + (f"{first:.2f} deg (pair gap there {pair_gap(S, s - first, -s - first):.2f} m)" if first is not None else ">12"))

    lo, n, worst = chopsticks.ARM_YAW_MIN, 0, None
    yp = lo
    while yp <= 60.0 + 1e-9:
        ys = lo
        while ys <= 60.0 + 1e-9:
            g = pair_gap(S, yp, ys)
            if g >= clear and min(yp, ys) < 0.0:      # an arm past yaw 0 (else both stand open of the closed pose)
                n += 1
                if arm_arm(yp, ys):
                    failed.append(f"the arms touch at port {yp:.0f} / stbd {ys:.0f} (pair gap {g:.2f} m)")
                if worst is None or g < worst[0]:
                    worst = (round(g, 3), yp, ys)
            ys += 1.0
        yp += 1.0
    print(f"[sweep] ALLOWED: {n} poses with an arm past yaw 0 (clear {clear} m, ARM_YAW_MIN {lo}); "
          f"nearest the pair limit {worst}")

    # The QD arm interlock (build_starbase.py: the carriage stays out of datum 85.5..110.5 m unless the QD arm is back past
    # -77): each arm over its whole range, the carriage over its travel, against the QD arm out (0) and retracted (-77).
    qd = bpy.data.objects.get("QdArm")
    if qd is not None:
        qmesh = _world_mesh(qd)
        qpiv, qax = Vector(qd["ksa_pivot"]), Vector(qd["ksa_axis"])
        Z = S["carriage_rest_z"]
        for qyaw in (0.0, -77.0):
            tq = _turned(qmesh, qpiv, qax, qyaw)
            hit = []
            for s in (1, -1):
                verts, polys = mesh[s]
                for datum in range(int(chopsticks.CAR_MIN_DATUM), int(chopsticks.CAR_MAX_DATUM) + 1):
                    dz = datum - Z
                    for yi in range(int(lo), 61, 2):
                        r = (Matrix.Translation((0.0, 0.0, dz)) @ Matrix.Translation(piv[s])
                             @ Matrix.Rotation(math.radians(float(yi)), 4, ax[s]) @ Matrix.Translation(-piv[s]))
                        if BVHTree.FromPolygons([r @ v for v in verts], polys).overlap(tq):
                            hit.append(datum)
                            break
            band = (min(hit), max(hit)) if hit else None
            print(f"[sweep] QD at {qyaw:.0f}: the arms meet it for datums {band if band else 'none'}")
            if qyaw <= -77.0 and hit:
                failed.append(f"the arms meet the retracted QD arm at datums {band}")
            if qyaw == 0.0 and hit and (min(hit) < 85.5 or max(hit) > 110.5):
                failed.append(f"the arms meet the QD arm out at datums {band}, outside the interlock band 85.5..110.5")
    for f in failed:
        print(f"[sweep] FAILED {f}")
    if failed:
        sys.exit(1)


if __name__ == "__main__":
    main()
