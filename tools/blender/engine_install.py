"""Install an engine reshaped in its workbench into the ship, scaled to a real exit diameter and moved so a
chosen station of the profile is the mount (the part's origin, where it meets the thrust structure).

    blender -b model/KSAStarship.blend --python tools/blender/engine_install.py -- \\
        --engine "Raptor SL" --exit-d 1.3 [--mount top] [--pivot mount] \\
        [--tol-mm 0.6] [--max-steps 32] [--max-err-mm 5] [--full] [--no-save] [--dry] \
        [--workbench <path>] [--joins-from <path> --joins-engine <name> --joins-mount-x <x>] \
        [--joins-max-depth <m>] [--joins-tol-mm <mm>] [--joins-max-steps <n>] [--quiet-depth 1.85]

  * Reads model/<engine>_workbench.blend, or --workbench <path> (never writes it). An engine with a
    model/<engine>_bell.json (the Raptor Vac) has no workbench: it is assembled on every install from its head
    engine's workbench (the SL's, as it is now: profile down to the last ridge, joins, revolve inputs) and the
    bell in that file (tools/blender/engine_bell.py); the joins come from the head by default, mount at its top.
  * Carries the joined pieces (pipes, turbopumps: objects with ksa_join = "<engine> engine") along with
    tools/blender/engine_joins.py, placed as the profile is ((x - mount_x) * s ...). --joins-from takes them
    from another workbench (the Vac wears the SL's powerhead pieces: --joins-engine "Raptor SL engine",
    --joins-mount-x the SL profile's top), in this engine's material; --joins-max-depth leaves out a piece
    reaching more than that far below the mount. Their resolution is capped (engine_joins.cap) to --joins-tol-mm
    and --joins-max-steps (default: --tol-mm and --max-steps). Their UVs go into the V band of the engine's
    layout that only faces less than --quiet-depth below the mount use, so the bell's heat glow stays off them.
  * Scales the profile uniformly so the nozzle exit's OUTER radius (the profile's furthest point from the
    axis at its lowest station) is exit-d/2, about the mount station, and shifts it so the mount is x = 0.
    --mount top (default): the profile's highest station (the end of the engine); or a number (workbench x).
  * Copies the revolve's non-reference inputs (Steps, Mode, UV ...) from the workbench engine, onto every
    object of the ship whose revolve reads this profile (the engine and its copies B, C).
  * Drops single-point splines (they make no geometry).
  * Caps the installed mesh (the workbench keeps its own settings): each Bezier spline of the profile gets the
    lowest resolution whose polyline stays within --tol-mm of the true curve (never more than the workbench's;
    straight segments are one point whatever the resolution), and the revolve's Steps go down to --max-steps.
    Then the capped engine is measured against the uncapped one: the side silhouette over every view angle and
    the profile (every surface, inside the nozzle too) in the (axis, radius) plane. Over --max-err-mm and
    nothing is saved. --full installs the workbench's resolutions and Steps as they are.
    The defaults took the Raptor SL from 47,184 to 12,064 vertices (2026-11-28): outline within 3.0 mm, profile
    within 0.6 mm of the workbench's (--max-steps 48 keeps the facets as they were: about 18,100 vertices).
  * Fits the part's cylinder collider (the "_ColPrim_Cylinder*" child of the engine's part root) to the
    engine: the exit diameter, from the mount to the exit plane.
  * Puts the gimbal pivot (the "_pivot" child of the engine mesh, or of the part root) at the mount (--pivot
    mount, the default), or at a number of metres below it.
  * Saves the ship (Blender keeps the previous save as .blend1), unless --dry (the ship is not touched) or
    --no-save (everything is done and measured in memory, and the file is left as it was).
"""
import json
import math
import os
import sys

import bpy
import numpy as np
from mathutils import Matrix, Vector

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []


def opt(name, default=None):
    return argv[argv.index(name) + 1] if name in argv else default


ENGINE = opt("--engine", "Raptor SL")
EXIT_D = float(opt("--exit-d", "1.3"))
MOUNT = opt("--mount", "top")
PIVOT = opt("--pivot", "mount")
TOL = float(opt("--tol-mm", "0.6")) / 1000.0
MAX_STEPS = int(opt("--max-steps", "32"))
MAX_ERR = float(opt("--max-err-mm", "5")) / 1000.0
FULL = "--full" in argv
DRY = "--dry" in argv
SAVE = not DRY and "--no-save" not in argv
SLUG = ENGINE.lower().replace(" ", "_")
ENG, PROF = f"{ENGINE} engine", f"{ENGINE} profile"
BELL_PATH = opt("--bell", os.path.join(REPO, "model", f"{SLUG}_bell.json"))
BELL = None
if os.path.isfile(BELL_PATH):
    with open(BELL_PATH) as fh:
        BELL = json.load(fh)
    WB = os.path.abspath(opt("--workbench", os.path.join(REPO, BELL["head_workbench"])))
    WB_ENG, WB_PROF = f"{BELL['head_engine']} engine", f"{BELL['head_engine']} profile"
else:
    WB = os.path.abspath(opt("--workbench", os.path.join(REPO, "model", f"{SLUG}_workbench.blend")))
    WB_ENG, WB_PROF = ENG, PROF
JOINS_WB = os.path.abspath(opt("--joins-from", WB))
JOINS_ENG = opt("--joins-engine", WB_ENG)
JOINS_MAX_DEPTH = float(opt("--joins-max-depth")) if opt("--joins-max-depth") else None
QUIET_DEPTH = float(opt("--quiet-depth", "1.85"))
JOINS_TOL = float(opt("--joins-tol-mm")) / 1000.0 if opt("--joins-tol-mm") else TOL
JOINS_MAX_STEPS = int(opt("--joins-max-steps", str(MAX_STEPS)))

ship_eng, ship_prof = bpy.data.objects[ENG], bpy.data.objects[PROF]
root = ship_eng.parent


def revolve_users(profile):
    """The ship's objects whose revolve reads this profile: the engine and its copies."""
    users = []
    for o in bpy.data.objects:
        for m in o.modifiers:
            if m.type == 'NODES' and m.node_group is not None:
                for it in m.node_group.interface.items_tree:
                    if getattr(it, 'in_out', '') == 'INPUT' and it.socket_type == 'NodeSocketObject':
                        try:
                            if getattr(m.properties.inputs, it.identifier).value == profile:
                                users.append((o, m))
                        except Exception:
                            pass
    return users


def mesh_arrays(obj):
    """The evaluated mesh of obj in its own frame: vertex positions (n, 3) and edges (m, 2)."""
    bpy.context.view_layer.update()
    ev = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    me = ev.to_mesh()
    co = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", co)
    ed = np.empty(len(me.edges) * 2, dtype=np.int64)
    me.edges.foreach_get("vertices", ed)
    tris = sum(len(p.vertices) - 2 for p in me.polygons)
    ev.to_mesh_clear()
    return co.reshape(-1, 3), ed.reshape(-1, 2), tris


ship_before = mesh_arrays(ship_eng)
_sm = next(m for m in ship_eng.modifiers if m.type == 'NODES')
ship_steps = next((int(getattr(_sm.properties.inputs, it.identifier).value) for it in _sm.node_group.interface.items_tree
                   if getattr(it, 'in_out', '') == 'INPUT' and it.name == "Steps"), 0)
with bpy.data.libraries.load(WB, link=False) as (src, dst):
    dst.objects = [WB_ENG, WB_PROF]
wb_eng, wb_prof = dst.objects

cu = wb_prof.data.copy()
bell_report = None
if BELL is not None:
    sys.path.insert(0, os.path.join(REPO, "tools", "blender"))
    import engine_bell
    bell_report = engine_bell.stitch(cu, BELL)
for s in list(cu.splines):
    n = len(s.bezier_points) if s.type == 'BEZIER' else len(s.points)
    if n < 2:
        cu.splines.remove(s)


def points(c):
    for s in c.splines:
        if s.type == 'BEZIER':
            for bp in s.bezier_points:
                yield bp.co
        else:
            for p in s.points:
                yield p.co


xs = [p[0] for p in points(cu)]
x_top, x_low = max(xs), min(xs)
mount_x = x_top if MOUNT == "top" else float(MOUNT)
exit_r = max(abs(p[1]) for p in points(cu) if p[0] <= x_low + 1e-4)
s = (EXIT_D / 2.0) / exit_r


def tf(v):
    return ((v[0] - mount_x) * s, v[1] * s, v[2] * s)


for sp in cu.splines:
    if sp.type == 'BEZIER':
        for bp in sp.bezier_points:
            bp.co, bp.handle_left, bp.handle_right = tf(bp.co), tf(bp.handle_left), tf(bp.handle_right)
    else:
        for p in sp.points:
            p.co = (*tf(p.co), p.co[3])

length = (mount_x - x_low) * s
report = {"engine": ENGINE, "workbench": WB, "mount_x_workbench": round(mount_x, 4), "scale": round(s, 6),
          "exit_d": EXIT_D, "length_below_mount": round(length, 4), "above_mount": round((x_top - mount_x) * s, 4)}
if bell_report is not None:
    report["bell"] = dict(bell_report, file=os.path.relpath(BELL_PATH, REPO))


# ---- the cap: per-spline Bezier resolution from a chord tolerance ----

def _bez(p0, p1, p2, p3, t):
    u = 1.0 - t
    return (u ** 3)[:, None] * p0 + (3 * u * u * t)[:, None] * p1 + (3 * u * t * t)[:, None] * p2 + (t ** 3)[:, None] * p3


def _dist_to_polyline(q, poly):
    """Distance of each point of q (k, 3) to the polyline poly (m, 3)."""
    a, b = poly[:-1], poly[1:]
    ab = b - a
    ll = np.maximum((ab * ab).sum(1), 1e-30)
    t = np.clip((((q[:, None, :] - a[None]) * ab[None]).sum(2)) / ll[None], 0.0, 1.0)
    d = q[:, None, :] - (a[None] + t[..., None] * ab[None])
    return np.sqrt((d * d).sum(2)).min(1)


def spline_resolution(sp, tol):
    """The lowest resolution (1 .. the spline's own) whose evaluated polyline is within tol of the true curve."""
    bps = sp.bezier_points
    n = len(bps)
    segs = []
    for i in range(n if sp.use_cyclic_u else n - 1):
        a, b = bps[i], bps[(i + 1) % n]
        # Blender's curve evaluator gives a segment with vector handles at both ends one point, at any resolution.
        if a.handle_right_type == 'VECTOR' and b.handle_left_type == 'VECTOR':
            continue
        segs.append([np.array(v[:], dtype=float) for v in (a.co, a.handle_right, b.handle_left, b.co)])
    if not segs:
        return 1, 0.0
    dense = np.linspace(0.0, 1.0, 129)
    true = [_bez(*g, dense) for g in segs]
    for res in range(1, sp.resolution_u + 1):
        knots = np.linspace(0.0, 1.0, res + 1)
        err = max(_dist_to_polyline(q, _bez(*g, knots)).max() for g, q in zip(segs, true))
        if err <= tol:
            return res, err
    return sp.resolution_u, err


cap = {}
if not FULL:
    for i, sp in enumerate(cu.splines):
        if sp.type != 'BEZIER':
            continue
        res, err = spline_resolution(sp, TOL)
        cap[f"spline{i}"] = {"points": len(sp.bezier_points), "resolution": [sp.resolution_u, res], "chord_err_mm": round(err * 1000.0, 3)}
report["profile_cap"] = cap


# ---- the measurement: capped against uncapped ----

def silhouette(co, ed, x0, h, nx, phis):
    """The engine's side silhouette, exactly (the upper envelope of every edge), for each view angle: (len(phis), nx)."""
    x = co[:, 0]
    e = ed[np.abs(x[ed[:, 1]] - x[ed[:, 0]]) > 1e-9]
    swap = x[e[:, 0]] > x[e[:, 1]]
    e[swap] = e[swap][:, ::-1]
    x1, x2 = x[e[:, 0]], x[e[:, 1]]
    i0 = np.ceil((x1 - x0) / h).astype(np.int64)
    i1 = np.minimum(np.floor((x2 - x0) / h).astype(np.int64), nx - 1)
    cnt = np.maximum(i1 - i0 + 1, 0)
    rep = np.repeat(np.arange(len(e)), cnt)
    idx = np.repeat(i0, cnt) + (np.arange(cnt.sum()) - np.repeat(np.cumsum(cnt) - cnt, cnt))
    w = (x0 + idx * h - x1[rep]) / (x2 - x1)[rep]
    va, vb = e[rep, 0], e[rep, 1]
    out = np.full((len(phis), nx), -np.inf)
    for k, phi in enumerate(phis):
        sv = co[:, 1] * math.cos(phi) + co[:, 2] * math.sin(phi)
        np.maximum.at(out[k], idx, sv[va] + w * (sv[vb] - sv[va]))
    return out


def profile_segments(co, ed, theta):
    """The profile in the (axis, radius) plane: the edges that run along the ring angle theta."""
    r = np.hypot(co[:, 1], co[:, 2])
    th = np.arctan2(co[:, 2], co[:, 1])
    on = (np.abs(np.angle(np.exp(1j * (th - theta)))) < 1e-4) | (r < 1e-7)
    e = ed[on[ed[:, 0]] & on[ed[:, 1]]]
    pr = np.stack([co[:, 0], r], 1)
    return pr[e[:, 0]], pr[e[:, 1]]


def _dist_points_segments(p, a, b):
    out = np.empty(len(p))
    ab = b - a
    ll = np.maximum((ab * ab).sum(1), 1e-30)
    for k in range(0, len(p), 512):
        q = p[k:k + 512]
        t = np.clip(((q[:, None, :] - a[None]) * ab[None]).sum(2) / ll[None], 0.0, 1.0)
        d = q[:, None, :] - (a[None] + t[..., None] * ab[None])
        out[k:k + 512] = np.sqrt((d * d).sum(2)).min(1)
    return out


def compare(A, B, steps_a, steps_b):
    (ca, ea, _), (cb, eb, _) = A, B
    lo = max(ca[:, 0].min(), cb[:, 0].min())
    hi = min(ca[:, 0].max(), cb[:, 0].max())
    h = 0.0005
    nx = int((hi - lo) / h) + 1
    # Every view angle that matters: both meshes' ring angles and their midpoints, over their common period, and between.
    period = 2.0 * math.pi / math.gcd(steps_a, steps_b)
    phis = sorted({round(p % period, 9) for n in (steps_a, steps_b) for k in range(2 * n) for p in [k * math.pi / n]}
                  | {round(k * period / 64, 9) for k in range(64)})
    sa, sb = silhouette(ca, ea, lo, h, nx, phis), silhouette(cb, eb, lo, h, nx, phis)
    both = np.isfinite(sa) & np.isfinite(sb)
    radial = float(np.abs(sa - sb)[both].max())
    # The radius error where the outline is not steep (neither outline steeper than 2:1 over 2 mm either side).
    def _steep(S):
        g = np.abs(np.roll(S, -4, 1) - np.roll(S, 4, 1)) / (8 * h)
        return ~np.isfinite(g) | (g > 2.0)
    flat = both & ~_steep(sa) & ~_steep(sb)
    radial_flat = float(np.abs(sa - sb)[flat].max())
    # The outlines' distance (the nearest point of the other outline, not the one at the same station): at a vertical
    # tangent (a bolt ring's ends, a flange) the radial difference at one station overstates a sub-mm shift.
    xg = lo + np.arange(nx) * h
    win = int(math.ceil(2.0 * MAX_ERR / h))
    dist = np.zeros(sa.shape)
    for P, Q in ((sa, sb), (sb, sa)):
        best = np.full(sa.shape, np.inf)
        for o in range(-win, win):
            j = np.clip(np.arange(nx) + o, 0, nx - 2)
            ax, ay, bx, by = xg[j][None], Q[:, j], xg[j + 1][None], Q[:, j + 1]
            px, py = xg[None], P
            dx, dy = bx - ax, by - ay
            t = np.clip(((px - ax) * dx + (py - ay) * dy) / np.maximum(dx * dx + dy * dy, 1e-30), 0.0, 1.0)
            d = np.hypot(px - (ax + t * dx), py - (ay + t * dy))
            best = np.minimum(best, np.where(np.isfinite(d), d, np.inf))
        dist = np.maximum(dist, best)
    sil = float(dist[both].max())
    worst = np.unravel_index(np.argmax(np.where(both, dist, -1.0)), sa.shape)
    # The profile, two-sided: every vertex and segment midpoint of one to the nearest segment of the other.
    pa, pb = profile_segments(ca, ea, 0.0), profile_segments(cb, eb, 0.0)
    qa = np.concatenate([pa[0], pa[1], 0.5 * (pa[0] + pa[1])])
    qb = np.concatenate([pb[0], pb[1], 0.5 * (pb[0] + pb[1])])
    prof = float(max(_dist_points_segments(qa, *pb).max(), _dist_points_segments(qb, *pa).max()))
    ext = float(max(abs(ca[:, 0].min() - cb[:, 0].min()), abs(ca[:, 0].max() - cb[:, 0].max()),
                    abs(np.hypot(ca[:, 1], ca[:, 2]).max() - np.hypot(cb[:, 1], cb[:, 2]).max())))
    return {"silhouette_max_err_mm": round(sil * 1000.0, 3), "silhouette_worst_at": {"x_m": round(lo + worst[1] * h, 4),
            "view_deg": round(math.degrees(phis[worst[0]]), 3)}, "silhouette_radial_max_mm": round(radial * 1000.0, 3),
            "silhouette_radial_max_not_steep_mm": round(radial_flat * 1000.0, 3),
            "view_angles": len(phis), "x_samples": nx,
            "profile_max_err_mm": round(prof * 1000.0, 3), "profile_segments": [len(pa[0]), len(pb[0])],
            "extent_err_mm": round(ext * 1000.0, 3)}


def counts(M):
    return {"verts": int(len(M[0])), "tris": int(M[2])}


def steps_of(m):
    for it in m.node_group.interface.items_tree:
        if getattr(it, 'in_out', '') == 'INPUT' and it.name == "Steps":
            return it.identifier
    return None


ok = True
if not DRY:
    users = revolve_users(ship_prof)
    old = ship_prof.data
    cu.name = old.name
    ship_prof.data = cu
    if old.users == 0:
        bpy.data.curves.remove(old)
    # the revolve's own inputs (not its Profile / Material references), on the engine and its copies
    wm = next(m for m in wb_eng.modifiers if m.type == 'NODES')
    changed = {}
    for o, sm in users:
        for it in sm.node_group.interface.items_tree:
            if getattr(it, 'in_out', '') != 'INPUT' or it.socket_type in ('NodeSocketGeometry', 'NodeSocketObject',
                                                                         'NodeSocketMaterial', 'NodeSocketCollection'):
                continue
            try:
                new = getattr(wm.properties.inputs, it.identifier).value
                cur = getattr(sm.properties.inputs, it.identifier).value
            except Exception:
                continue
            nv = tuple(new) if hasattr(new, "__len__") and not isinstance(new, str) else new
            cv = tuple(cur) if hasattr(cur, "__len__") and not isinstance(cur, str) else cur
            if nv != cv:
                getattr(sm.properties.inputs, it.identifier).value = new
                changed[f"{o.name}: {it.name}"] = [cv, nv]
    report["revolve_users"] = [o.name for o, _ in users]
    report["revolve_inputs_changed"] = changed

    # The workbench's engine as it is, then capped, measured against each other.
    sid = steps_of(wm)
    wb_steps = int(getattr(wm.properties.inputs, sid).value) if sid else 0
    full = mesh_arrays(ship_eng)
    report["mesh"] = {"ship_before": counts(ship_before), "workbench_full": counts(full)}
    if not FULL:
        for i, sp in enumerate(cu.splines):
            if f"spline{i}" in cap:
                sp.resolution_u = cap[f"spline{i}"]["resolution"][1]
        steps = min(wb_steps, MAX_STEPS) if sid else 0
        for o, sm in users:
            if sid and int(getattr(sm.properties.inputs, sid).value) != steps:
                getattr(sm.properties.inputs, sid).value = steps
        report["steps"] = [wb_steps, steps]
        capped = mesh_arrays(ship_eng)
        report["mesh"]["installed"] = counts(capped)
        report["mesh"]["lighter_x"] = round(len(full[0]) / max(1, len(capped[0])), 2)
        err = compare(full, capped, wb_steps, steps)
        report["error_vs_full"] = err
        ok = max(err["silhouette_max_err_mm"], err["profile_max_err_mm"], err["extent_err_mm"]) <= MAX_ERR * 1000.0
        report["error_ok"] = ok
    else:
        report["steps"] = [wb_steps, wb_steps]
        report["mesh"]["installed"] = counts(full)
    # Against the ship as it was: the cap's error plus whatever the workbench changed since the last install.
    report["change_vs_ship_before"] = compare(ship_before, mesh_arrays(ship_eng), max(1, ship_steps), max(1, report["steps"][1]))

    # collider: the cylinder child of the part root, from the mount to the exit plane, exit diameter across
    col = next((c for c in root.children if c.name.startswith("_ColPrim_Cylinder")), None)
    if col is not None:
        rot = col.matrix_world.to_quaternion()
        up = root.matrix_world.to_3x3() @ Vector((1.0, 0.0, 0.0))      # the engine's axis (part +X, up)
        centre = root.matrix_world.translation - up * (length / 2.0)
        col.matrix_world = Matrix.Translation(centre) @ rot.to_matrix().to_4x4() @ Matrix.Diagonal((EXIT_D, EXIT_D, length, 1.0))
        report["collider"] = {"name": col.name, "centre": [round(x, 4) for x in centre], "size": [EXIT_D, EXIT_D, round(length, 4)]}
    # the _pivot rides the engine mesh (export_glb.py turns a mesh child _pivot into its <Gimbal>), not the root
    piv = next((c for c in list(root.children) + list(ship_eng.children) if c.name.startswith("_pivot")), None)
    if piv is not None:
        below = 0.0 if PIVOT == "mount" else float(PIVOT)
        up = root.matrix_world.to_3x3() @ Vector((1.0, 0.0, 0.0))
        w = piv.matrix_world.copy()
        w.translation = root.matrix_world.translation - up * below
        piv.matrix_world = w
        report["pivot"] = {"name": piv.name, "below_mount": below, "at": [round(x, 4) for x in w.translation]}

for o in (wb_eng, wb_prof):
    d = o.data
    bpy.data.objects.remove(o, do_unlink=True)
    if d is not None and d.users == 0:
        (bpy.data.curves if isinstance(d, bpy.types.Curve) else bpy.data.meshes).remove(d)
bpy.context.view_layer.update()
if not DRY:
    sys.path.insert(0, os.path.join(REPO, "tools", "blender"))
    import engine_joins
    jx = float(opt("--joins-mount-x", mount_x))
    band = engine_joins.quiet_band(ship_eng, QUIET_DEPTH)
    mat = None
    if JOINS_ENG != ENG:
        sm = next(m for m in ship_eng.modifiers if m.type == 'NODES')
        mat = next((p.value for it, p in engine_joins._inputs(sm) if it.socket_type == 'NodeSocketMaterial'), None)
    report["joins"] = engine_joins.carry(JOINS_WB, JOINS_ENG, ship_eng, install=Matrix.Scale(s, 4) @ Matrix.Translation((-jx, 0.0, 0.0)),
                                         tol=JOINS_TOL, max_steps=JOINS_MAX_STEPS, material=mat, uv_band=band,
                                         max_depth=JOINS_MAX_DEPTH)
    report["joins"]["mount_x"] = jx
    dg = bpy.context.evaluated_depsgraph_get()
    ev = ship_eng.evaluated_get(dg)
    me = ev.to_mesh()
    loc = [ship_eng.matrix_world.inverted() @ (ship_eng.matrix_world @ v.co) for v in me.vertices]
    report["result_mesh"] = {"verts": len(loc), "x": [round(min(v.x for v in loc), 4), round(max(v.x for v in loc), 4)],
                             "exit_r": round(max(math.hypot(v.y, v.z) for v in loc if v.x <= min(v.x for v in loc) + 0.02), 4)}
    ev.to_mesh_clear()
    if SAVE and ok:
        bpy.ops.wm.save_mainfile()
    report["saved"] = bool(SAVE and ok)
print("[install] " + json.dumps(report))
if not ok:
    print(f"[install] the capped engine is more than {MAX_ERR * 1000.0:g} mm off the workbench's: not saved "
          "(raise --tol-mm / --max-steps headroom, or --full)")
    sys.exit(1)
