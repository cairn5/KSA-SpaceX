"""Carry an engine's joined pieces (pipes, ducts: objects with ksa_join = "<engine object>") from its workbench
into the ship, placed the way the engine is installed and with their resolution capped.

Not run on its own: tools/blender/engine_install.py and engine_swap.py import it, inside the ship file:
    sys.path.insert(0, os.path.join(REPO, "tools", "blender")); import engine_joins
    report = engine_joins.carry(WB, "Raptor SL engine", ship_eng, install=M, tol=TOL, max_steps=MAX_STEPS)
where M maps the workbench engine's frame to the ship engine's (engine_install.py: the profile's
((x - mount_x) * s, y * s, z * s), so M = Matrix.Scale(s, 4) @ Matrix.Translation((-mount_x, 0, 0));
engine_swap.py: the identity).

What it does:
  * Finds the workbench's objects with ksa_join == the engine's name (by linking them for a look, then
    dropping the link), and appends them with their children (a sweep's spine and profile curves) and the
    curves their modifiers read.
  * Replaces what an earlier carry brought (objects marked ksa_from_workbench = <the workbench file>), so it
    can be run again; joined pieces made in the ship itself are left alone.
  * Each piece is parented to the ship's engine (its engine-relative placement through M), in the engine's
    collection. The appended copies of node groups, materials and images the ship already has (KSA Sweep,
    KSA Part UV, the engine's material) are swapped for the ship's own; "KSA Sweep" is rebuilt from
    tools/blender/sweep.py first, so the ship's matches the repo.
  * Caps the resolution: each Bezier spline of the curves a piece reads gets the lowest resolution whose
    polyline stays within tol of the true curve (never more than it had), and the modifier's Steps go down
    to the fewest whose circle stays within tol of the true one at the piece's largest radius, but not under
    MIN_STEPS nor over max_steps (when given), and never up.
  * dry=True: reports what it would do and leaves the ship as it was.
"""
import math
import os
import re

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
MIN_STEPS = 6
MARK = "ksa_from_workbench"


# ---- finding the pieces ----------------------------------------------------------------------------
def find(wb_path, engine_name):
    """The names of the workbench's objects joined into engine_name, and of their descendants."""
    libs_before = set(bpy.data.libraries)
    linked_before = set(_linked_ids())
    with bpy.data.libraries.load(wb_path, link=True) as (src, dst):
        dst.objects = list(src.objects)
    try:
        objs = [o for o in dst.objects if o is not None]
        joined = [o for o in objs if o.get("ksa_join") == engine_name]
        names, seen = [], set()

        def walk(o):
            if o.name in seen:
                return
            seen.add(o.name)
            names.append(o.name)
            for c in o.children:
                walk(c)
        for o in joined:
            walk(o)
        return [o.name for o in joined], names
    finally:
        # drop the look and whatever it linked in (from a library the file already had, too: an earlier
        # append leaves the workbench's entry behind)
        stale = [i for i in _linked_ids() if i not in linked_before and i.library in libs_before]
        if stale:
            bpy.data.batch_remove(stale)
        for lib in set(bpy.data.libraries) - libs_before:
            bpy.data.libraries.remove(lib)


def _linked_ids():
    for name in dir(bpy.data):
        coll = getattr(bpy.data, name, None)
        if isinstance(coll, bpy.types.bpy_prop_collection) and name != "libraries":
            for i in coll:
                if isinstance(i, bpy.types.ID) and i.library is not None:
                    yield i


# ---- capping ---------------------------------------------------------------------------------------
def _bez(p0, p1, p2, p3, t):
    u = 1.0 - t
    return p0 * (u * u * u) + p1 * (3 * u * u * t) + p2 * (3 * u * t * t) + p3 * (t * t * t)


def _dist_to_polyline(q, poly):
    best = math.inf
    for a, b in zip(poly, poly[1:]):
        ab = b - a
        L = ab.length_squared
        t = 0.0 if L == 0.0 else max(0.0, min(1.0, (q - a).dot(ab) / L))
        best = min(best, (a + ab * t - q).length)
    return best


def spline_resolution(sp, tol, scale=1.0):
    """The lowest resolution (1 .. the spline's own) whose evaluated polyline is within tol (in the ship's
    metres: scale is what the piece is scaled by) of the true Bezier curve, and its error."""
    if sp.type != 'BEZIER' or len(sp.bezier_points) < 2:
        return sp.resolution_u, 0.0
    bps = list(sp.bezier_points)
    segs = [(bps[i], bps[i + 1]) for i in range(len(bps) - 1)]
    if sp.use_cyclic_u:
        segs.append((bps[-1], bps[0]))
    curves = [(Vector(a.co), Vector(a.handle_right), Vector(b.handle_left), Vector(b.co)) for a, b in segs]
    fine = [[_bez(*c, i / 64.0) for i in range(65)] for c in curves]
    err = 0.0
    for res in range(1, sp.resolution_u + 1):
        err = 0.0
        for c, pts in zip(curves, fine):
            poly = [_bez(*c, i / res) for i in range(res + 1)]
            err = max(err, max(_dist_to_polyline(q, poly) for q in pts) * scale)
            if err > tol:
                break
        if err <= tol:
            return res, err
    return sp.resolution_u, err


def _inputs(mod):
    for it in mod.node_group.interface.items_tree:
        if it.item_type == 'SOCKET' and it.in_out == 'INPUT':
            try:
                yield it, getattr(mod.properties.inputs, it.identifier)
            except AttributeError:
                pass


def _curves_read(obj):
    """The curve objects obj's geometry-nodes modifiers read (a sweep's spine and profile, a revolve's profile)."""
    out = []
    for m in obj.modifiers:
        if m.type == 'NODES' and m.node_group is not None:
            for it, prop in _inputs(m):
                if it.socket_type == 'NodeSocketObject' and prop.value is not None and prop.value.type == 'CURVE':
                    out.append(prop.value)
    return out


def _max_radius(obj, mod):
    """The largest radius of a piece's circle, in its own frame: its profile's largest |y| (a sweep's or a
    revolve's), else half the smallest side of its evaluated bounding box."""
    ev = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
    for it, prop in _inputs(mod):
        if it.name == "Profile" and prop.value is not None and prop.value.type == 'CURVE':
            ys = [abs(p.co[1]) for s in prop.value.data.splines
                  for p in (s.bezier_points if s.type == 'BEZIER' else s.points)]
            if ys:
                return max(ys)
    return min(ev.dimensions) / 2.0


def cap(obj, tol, max_steps=None, dry=False):
    """Cap a piece's curves' Bezier resolution and its modifier's Steps (see the module notes)."""
    scale = max(obj.matrix_world.to_scale())
    report = {"curves": {}, "steps": {}}
    for c in _curves_read(obj):
        for i, sp in enumerate(c.data.splines):
            res, err = spline_resolution(sp, tol, scale)
            report["curves"][f"{c.name}/{i}"] = {"resolution": [sp.resolution_u, res], "chord_err_mm": round(err * 1000, 3)}
            if not dry:
                sp.resolution_u = res
    for m in obj.modifiers:
        if m.type != 'NODES' or m.node_group is None:
            continue
        for it, prop in _inputs(m):
            if it.name != "Steps":
                continue
            r = _max_radius(obj, m) * scale
            # the sagitta of one step, r (1 - cos(pi / n)), within tol
            need = MIN_STEPS if r <= tol else math.ceil(math.pi / math.acos(max(-1.0, 1.0 - tol / r)))
            n = max(MIN_STEPS, need)
            if max_steps:
                n = min(n, max_steps)
            n = min(n, int(prop.value))
            report["steps"][m.name] = [int(prop.value), n]
            if not dry:
                prop.value = n
    return report


# ---- carrying --------------------------------------------------------------------------------------
_SUFFIX = re.compile(r"^(.*)\.\d{3}$")


def _dedupe(new_ids, collection):
    """Swap appended copies ("Name.001") of IDs the ship already had for the ship's own."""
    swapped = []
    for idb in list(new_ids):
        m = _SUFFIX.match(idb.name)
        if not m:
            continue
        own = collection.get(m.group(1))
        if own is not None and own not in new_ids and type(own) is type(idb):
            idb.user_remap(own)
            swapped.append(idb.name)
            collection.remove(idb)
    return swapped


def carry(wb_path, engine_name, ship_eng, install=None, tol=0.0006, max_steps=None, dry=False):
    install = install or Matrix.Identity(4)
    joined, names = find(wb_path, engine_name)
    report = {"workbench": wb_path, "pieces": joined, "objects": names, "replaced": [], "caps": {}}
    old = [o for o in bpy.data.objects if o.get(MARK) == os.path.basename(wb_path)]
    report["replaced"] = [o.name for o in old]
    if dry or not joined:
        report["dry_run"] = dry
        return report

    # the ship's KSA Sweep, from the repo (if a piece sweeps), before the append so its copy is swapped for it
    import importlib.util
    spec = importlib.util.spec_from_file_location("sweep", os.path.join(HERE, "sweep.py"))
    sweep = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sweep)
    if bpy.data.node_groups.get("KSA Part UV") is not None:
        sweep.build()

    for o in old:                                   # an earlier carry's pieces and their curves
        data = o.data
        bpy.data.objects.remove(o, do_unlink=True)
        if data is not None and data.users == 0:
            (bpy.data.meshes if isinstance(data, bpy.types.Mesh) else bpy.data.curves).remove(data)

    kinds = ("node_groups", "materials", "images", "objects", "meshes", "curves")
    before = {k: set(getattr(bpy.data, k)) for k in kinds}
    libs_before = set(bpy.data.libraries)
    with bpy.data.libraries.load(wb_path, link=False) as (src, dst):
        dst.objects = list(names)
    for lib in set(bpy.data.libraries) - libs_before:     # the append leaves the workbench's (empty) entry
        if not any(i.library == lib for i in _linked_ids()):
            bpy.data.libraries.remove(lib)
    pieces = [o for o in dst.objects if o is not None and o.get("ksa_join") == engine_name]
    for k in ("node_groups", "materials", "images"):
        report.setdefault("swapped", []).extend(_dedupe(set(getattr(bpy.data, k)) - before[k], getattr(bpy.data, k)))
    new_objs = [o for o in bpy.data.objects if o not in before["objects"]]
    bpy.context.view_layer.update()
    # The append drags in what the pieces point at: their curves (kept), and their parent, the workbench's
    # engine with its profile (only to place them by, then dropped).
    keep = set()
    for o in pieces:
        stack = [o]
        while stack:
            k = stack.pop()
            if k in keep:
                continue
            keep.add(k)
            stack.extend(k.children)
            stack.extend(_curves_read(k))
    for o in pieces:
        rel = (o.parent.matrix_world.inverted() @ o.matrix_world) if o.parent is not None else o.matrix_world.copy()
        o.parent = ship_eng
        o.matrix_parent_inverse.identity()
        o.matrix_basis = install @ rel
        o["ksa_join"] = ship_eng.name
    coll = ship_eng.users_collection[0]
    dropped = []
    for o in new_objs:
        if o in keep:
            o[MARK] = os.path.basename(wb_path)
            if not o.users_collection:
                coll.objects.link(o)
            if o.type == 'CURVE':
                o.hide_render = True
        else:
            dropped.append(o.name)
            bpy.data.objects.remove(o, do_unlink=True)
    for k in ("meshes", "curves"):                  # the dropped objects' data
        for d in set(getattr(bpy.data, k)) - before[k]:
            if d.users == 0:
                getattr(bpy.data, k).remove(d)
    report["dropped"] = dropped
    bpy.context.view_layer.update()
    for o in pieces:
        report["caps"][o.name] = cap(o, tol, max_steps)
    report["dry_run"] = False
    return report
