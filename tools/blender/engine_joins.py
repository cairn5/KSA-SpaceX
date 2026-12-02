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
    dropping the link), and the untagged visible meshes beside them (in a collection holding a tagged piece
    or the engine, not a reference collection, not a modifier's cutter); a piece cut by a boolean is baked
    to its evaluated shape and the cutter dropped, and appends them with their children (a sweep's spine and profile curves) and the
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
  * material: every material of the pieces (slots and the modifiers' Material inputs) becomes this one (pieces
    carried from another engine's workbench: the Vac wears the SL's powerhead pieces in its own set).
  * uv_band=(v0, v1): each piece's UVs are squeezed into that V band of the engine's set (U kept), through
    its modifier's UV Offset / UV Scale, or on a plain mesh's own UV map. quiet_band() finds the band of the
    engine's layout that only the powerhead uses, so the bell's heat glow (its _TFI map) stays off them.
  * max_depth: a piece reaching more than this far below the mount (the engine's -x) is left out (the Vac:
    nothing that hangs over the SL-only bell below the stitch ridge).
  * The pieces' curves that aren't their children (a revolve's profile) are parented to them, so they move
    with them; each carried object is marked with the engine it went to (ksa_carried_to), and a re-run
    replaces only what went to that engine (one workbench's pieces can ride several engines).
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
TO = "ksa_carried_to"


# ---- finding the pieces ----------------------------------------------------------------------------
def find(wb_path, engine_name):
    """The names of the workbench's objects joined into engine_name, and of their descendants."""
    libs_before = set(bpy.data.libraries)
    linked_before = set(_linked_ids())
    with bpy.data.libraries.load(wb_path, link=True) as (src, dst):
        dst.objects = list(src.objects)
        dst.collections = list(src.collections)
    try:
        objs = [o for o in dst.objects if o is not None]
        joined = [o for o in objs if o.get("ksa_join") == engine_name]
        # Meshes modelled beside the tagged pieces but never tagged (the powerhead's block, plate and bolt
        # ring, 2026-11-30): every visible mesh in a collection that holds a tagged piece or the engine,
        # except the engine itself, other engines' pieces, reference collections and the objects a modifier
        # reads (a boolean's cutter).
        operands = {getattr(m, "object", None) for o in objs for m in o.modifiers if m.type != 'NODES'}
        home = {c for c in dst.collections if c is not None and "reference" not in c.name.lower()
                and any(o in joined or o.name == engine_name for o in c.objects)}
        for c in home:
            for o in c.objects:
                if (o.type == 'MESH' and o not in joined and o.name != engine_name and not o.get("ksa_join")
                        and not o.get("ksa_workbench_of") and o.parent is None and o not in operands
                        and not o.hide_render and not o.hide_viewport and o.display_type not in ('BOUNDS', 'WIRE')):
                    joined.append(o)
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


# ---- UVs -------------------------------------------------------------------------------------------
def quiet_band(eng, depth, pad=6.0 / 1024.0, margin=0.01):
    """The widest V band of eng's evaluated UV layout that only faces less than depth below the mount (its
    local -x) cover: no bell face within pad of it. (v0, v1) inside margin, or None."""
    import numpy as np
    dg = bpy.context.evaluated_depsgraph_get()
    ev = eng.evaluated_get(dg)
    me = ev.to_mesh()
    me.calc_loop_triangles()
    n = len(me.loop_triangles)
    loops = np.zeros(n * 3, np.int64); me.loop_triangles.foreach_get("loops", loops)
    verts = np.zeros(n * 3, np.int64); me.loop_triangles.foreach_get("vertices", verts)
    uv = np.zeros(len(me.loops) * 2); me.uv_layers[0].data.foreach_get("uv", uv)
    co = np.zeros(len(me.vertices) * 3); me.vertices.foreach_get("co", co)
    ev.to_mesh_clear()
    v = uv.reshape(-1, 2)[loops, 1].reshape(n, 3)
    d = -co.reshape(-1, 3)[verts, 0].reshape(n, 3)
    N = 2048
    lo = np.clip(np.floor((v.min(1) - pad) * N).astype(int), 0, N - 1)
    hi = np.clip(np.ceil((v.max(1) + pad) * N).astype(int), 0, N - 1)
    risk, used = np.zeros(N + 1), np.zeros(N + 1)
    deep = d.max(1) >= depth
    np.add.at(risk, lo[deep], 1); np.add.at(risk, hi[deep] + 1, -1)
    np.add.at(used, lo[~deep], 1); np.add.at(used, hi[~deep] + 1, -1)
    ok = (np.cumsum(used)[:N] > 0) & (np.cumsum(risk)[:N] == 0)
    best, i = None, 0
    while i < N:
        if ok[i]:
            j = i
            while j < N and ok[j]:
                j += 1
            if best is None or j - i > best[1] - best[0]:
                best = (i, j)
            i = j
        else:
            i += 1
    if best is None or (best[1] - best[0]) / N <= 2 * margin:
        return None
    return best[0] / N + margin, best[1] / N - margin


def squeeze_uv(obj, v0, v1):
    """Put obj's UVs' V range [0, 1] into [v0, v1]: its modifiers' UV Offset / UV Scale, else its own UV map."""
    k = v1 - v0
    done = False
    for m in obj.modifiers:
        if m.type != 'NODES' or m.node_group is None:
            continue
        ins = {it.name: prop for it, prop in _inputs(m)}
        if "UV Offset" in ins and "UV Scale" in ins:
            o, s = list(ins["UV Offset"].value), list(ins["UV Scale"].value)
            o[1], s[1] = v0 + o[1] * k, s[1] * k
            ins["UV Offset"].value, ins["UV Scale"].value = o, s
            done = True
    if not done and obj.type == 'MESH' and obj.data.uv_layers:
        for lay in obj.data.uv_layers:
            for d in lay.data:
                d.uv = (d.uv[0], v0 + d.uv[1] * k)
        done = True
    return done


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


def carry(wb_path, engine_name, ship_eng, install=None, tol=0.0006, max_steps=None, dry=False,
          material=None, uv_band=None, max_depth=None):
    install = install or Matrix.Identity(4)
    joined, names = find(wb_path, engine_name)
    report = {"workbench": wb_path, "pieces": joined, "objects": names, "replaced": [], "caps": {}}
    old = [o for o in bpy.data.objects if o.get(MARK) == os.path.basename(wb_path)
           and o.get(TO, ship_eng.name) == ship_eng.name]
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
    jset = set(joined)                              # by position: an append renames a clashing name
    pieces = [o for n, o in zip(names, dst.objects) if o is not None and n in jset]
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
    # a boolean's cutter: kept until the piece is baked below, then removed
    cutters = {m.object for o in pieces for m in o.modifiers if m.type == 'BOOLEAN' and m.object is not None}
    keep |= cutters
    # (from the stored transforms: appended objects aren't in the scene yet, so their matrix_world isn't
    # kept up to date)
    def world(o):
        own = o.matrix_basis.copy()
        return world(o.parent) @ o.matrix_parent_inverse @ own if o.parent is not None else own
    rels = {o: (o.matrix_parent_inverse @ o.matrix_basis if o.parent is not None else o.matrix_basis.copy()) for o in pieces}
    for o in pieces:                                # a revolve's profile rides its piece
        for c in _curves_read(o):
            if c in keep and c.parent not in keep:
                w = world(c)
                c.matrix_basis = world(o).inverted() @ w
                c.parent = o
                c.matrix_parent_inverse.identity()
    for o in pieces:
        rel = rels[o]
        o.parent = ship_eng
        o.matrix_parent_inverse.identity()
        o.matrix_basis = install @ rel
        o["ksa_join"] = ship_eng.name
    coll = ship_eng.users_collection[0]
    dropped = []
    for o in new_objs:
        if o in keep:
            o[MARK] = os.path.basename(wb_path)
            o[TO] = ship_eng.name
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
    if cutters:                                     # pieces cut by booleans: baked to their evaluated shape
        dg = bpy.context.evaluated_depsgraph_get()
        report["baked"] = []
        for o in pieces:
            if any(m.type == 'BOOLEAN' for m in o.modifiers):
                me = bpy.data.meshes.new_from_object(o.evaluated_get(dg))
                old_me, o.data = o.data, me
                o.modifiers.clear()
                if old_me.users == 0:
                    bpy.data.meshes.remove(old_me)
                report["baked"].append(o.name)
        for c in cutters:
            d = c.data
            bpy.data.objects.remove(c, do_unlink=True)
            if d is not None and d.users == 0:
                bpy.data.meshes.remove(d)
        bpy.context.view_layer.update()
    if max_depth is not None:                       # pieces hanging below max_depth: left out
        inv = ship_eng.matrix_world.inverted()
        dg = bpy.context.evaluated_depsgraph_get()
        report["left_out"] = {}
        for o in list(pieces):
            ev = o.evaluated_get(dg)
            me = ev.to_mesh()
            low = -min(((inv @ (o.matrix_world @ v.co)).x for v in me.vertices), default=0.0)
            ev.to_mesh_clear()
            if low > max_depth:
                report["left_out"][o.name] = round(low, 4)
                group = [o] + list(o.children_recursive) + _curves_read(o)
                pieces.remove(o)
                for k in group:
                    if k.name in bpy.data.objects:
                        bpy.data.objects.remove(k, do_unlink=True)
        for k in ("meshes", "curves"):
            for d in set(getattr(bpy.data, k)) - before[k]:
                if d.users == 0:
                    getattr(bpy.data, k).remove(d)
    for o in pieces:
        if material is not None:
            if o.type == 'MESH':
                for i in range(len(o.data.materials)):
                    o.data.materials[i] = material
            for m in o.modifiers:
                if m.type == 'NODES' and m.node_group is not None:
                    for it, prop in _inputs(m):
                        if it.socket_type == 'NodeSocketMaterial':
                            prop.value = material
        if uv_band is not None:
            squeeze_uv(o, *uv_band)
    report["uv_band"] = [round(x, 4) for x in uv_band] if uv_band else None
    bpy.context.view_layer.update()
    for o in pieces:
        report["caps"][o.name] = cap(o, tol, max_steps)
    report["dry_run"] = False
    return report
