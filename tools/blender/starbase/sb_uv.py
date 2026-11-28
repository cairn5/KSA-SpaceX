"""Deterministic UVs for the starbase texture sets: one function the bake (sb_textures.py) and the exporter
(export_starbase_glb.py) both run on the same evaluated mesh, so the baked images and the exported UVs match
without anything stored in the .blend. Pure Python and bmesh: no Blender unwrap or pack operators, no
randomness; a sha1 of the result (unwrap()["uv_hash"]) tells the exporter whether a set's bake still fits
the mesh (any geometry edit falls back to the palette instead of drawing mismatched textures).

    import sb_uv
    info = sb_uv.unwrap(mesh, sb_uv.SETS["TowerModule"])   # cuts long members, writes "UVMap"
    info["uv_hash"], info["density"]                        # px/m at the Diffuse size

What it does:
  1. Cuts components longer than about half the texture (the 98 m pipes, the 125 m rails) across their
     long axis (bmesh bisect: straight cuts, no T-junctions).
  2. Unfolds charts: from the largest unassigned face, neighbours are hinged flat across shared edges
     (smallest fold first, then the longest edge), so a box beam's four sides become one strip with its
     ends attached, a tube one strip, a flat ring an arc. Rigid (no stretch, no mirroring), so texels are
     square in metres and a height map's UV gradient is the tangent-space normal. A face that would overlap
     the chart, push it past the size limit, or make it too sparse in its box, starts another chart.
  3. Packs: each chart turned to its smallest box, long side across, then shelf-packed with GUTTER px
     between charts at one texel density for the whole set (binary search for the largest that fits).

rasterize() turns the UVs back into per-texel faces and positions for the bake, and check() is the
self-test (two runs give the same hash, no texel claimed by two charts, all UVs in 0..1):
    blender -b model/KSAStarbase.blend --factory-startup --python tools/blender/starbase/sb_uv.py -- [--only A,B]
"""
import hashlib
import heapq
import math
import struct

import bmesh

# set id (the subpart's short id) -> Diffuse size; Normal and PBR are half that (sb_textures.py)
SETS = {
    "TowerModule": 2048, "TowerBase": 2048, "Carriage": 2048, "ChopstickPort": 2048,
    "ChopstickStarboard": 2048, "QdArm": 2048, "MountTable": 2048,
    "TowerRoof": 1024, "TowerRails": 1024, "TowerGround": 1024, "TowerPipes": 1024, "Bqd": 1024,
    "MountDeluge": 1024,
    "QdArmMount": 512, "MountLeg": 512,
    "BaseTileA": 2048, "BaseTileB": 2048, "BaseEdge": 1024,
}
VERSION = 1                 # bump when the algorithm changes (it is part of the hash)
GUTTER = 4                  # px between charts at the Diffuse size
MAX_FOLD = 100.0            # deg: never hinge across a sharper edge than this (box edges are 90)
SPARSE = 1.7                # a chart's box may be at most this times its faces' area (once past 1 m^2)
EPS = 1e-4                  # m: touching is not overlapping


# ---------------------------------------------------------------------------------------------------------
def _components(bm):
    seen = {}
    comps = []
    for f in bm.faces:
        if f.index in seen:
            continue
        cid = len(comps)
        seen[f.index] = cid
        stack, comp = [f], []
        while stack:
            g = stack.pop()
            comp.append(g)
            for e in g.edges:
                for h in e.link_faces:
                    if h.index not in seen:
                        seen[h.index] = cid
                        stack.append(h)
        comps.append(sorted(comp, key=lambda x: x.index))
    return comps


def _reindex(bm):
    bm.verts.index_update()
    bm.edges.index_update()
    bm.faces.index_update()
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()


def _cut_long(bm, lmax):
    """Bisect every component longer than lmax along its longest edge's direction into equal pieces."""
    _reindex(bm)
    cuts = 0
    for comp in _components(bm):
        edges = sorted({e for f in comp for e in f.edges}, key=lambda e: (-round(e.calc_length(), 5), e.index))
        if not edges:
            continue
        e0 = edges[0]
        axis = (e0.verts[1].co - e0.verts[0].co).normalized()
        verts = sorted({v for f in comp for v in f.verts}, key=lambda v: v.index)
        ts = [axis.dot(v.co) for v in verts]
        lo, hi = min(ts), max(ts)
        if hi - lo <= lmax:
            continue
        n = math.ceil((hi - lo) / lmax)
        geom = list(verts) + edges + list(comp)
        for k in range(1, n):
            t = lo + (hi - lo) * k / n
            res = bmesh.ops.bisect_plane(bm, geom=geom, dist=1e-5, plane_co=axis * t, plane_no=axis,
                                         clear_inner=False, clear_outer=False)
            geom = [g for g in res["geom"] if g.is_valid]
            cuts += 1
    _reindex(bm)
    return cuts


# ---------------------------------------------------------------------------------------------------------
def _frame(f):
    """Face-local right-handed 2-D frame (e1, e2, origin) with e1 x e2 = the face normal."""
    n = f.normal
    o = f.loops[0].vert.co
    e1 = None
    for l in f.loops:
        d = l.link_loop_next.vert.co - l.vert.co
        d = d - n * n.dot(d)
        if d.length > 1e-9:
            e1 = d.normalized()
            break
    if e1 is None or n.length < 0.5:
        from mathutils import Vector
        return Vector((1, 0, 0)), Vector((0, 1, 0)), o
    return e1, n.cross(e1), o


def _local(f):
    e1, e2, o = _frame(f)
    return [((l.vert.co - o).dot(e1), (l.vert.co - o).dot(e2)) for l in f.loops]


def _bbox(pts):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return min(xs), min(ys), max(xs), max(ys)


def _overlap(pa, ba, pb, bb):
    """Convex polygons a, b (with their boxes) overlap by more than EPS (separating axis test)."""
    if ba[0] >= bb[2] - EPS or bb[0] >= ba[2] - EPS or ba[1] >= bb[3] - EPS or bb[1] >= ba[3] - EPS:
        return False
    for poly in (pa, pb):
        m = len(poly)
        for i in range(m):
            x0, y0 = poly[i]
            x1, y1 = poly[(i + 1) % m]
            nx, ny = y0 - y1, x1 - x0
            ln = math.hypot(nx, ny)
            if ln < 1e-12:
                continue
            nx /= ln
            ny /= ln
            a = [nx * x + ny * y for x, y in pa]
            b = [nx * x + ny * y for x, y in pb]
            if max(min(a), min(b)) >= min(max(a), max(b)) - EPS:
                return False
    return True


def _fold(f, g):
    c = max(-1.0, min(1.0, f.normal.dot(g.normal)))
    return math.degrees(math.acos(c))


def _charts(bm, lmax):
    """Unfold the faces into charts: [ {face index: [(x, y) per loop]} ]."""
    faces = list(bm.faces)
    area = {f.index: f.calc_area() for f in faces}
    local = {f.index: _local(f) for f in faces}
    assigned = set()
    charts = []
    order = sorted(faces, key=lambda f: (-round(area[f.index], 6), f.index))
    for seed in order:
        if seed.index in assigned:
            continue
        placed = {seed.index: local[seed.index]}
        boxes = {seed.index: _bbox(local[seed.index])}
        assigned.add(seed.index)
        cbox = list(boxes[seed.index])
        carea = area[seed.index]
        heap = []
        tick = [0]

        def push(f):
            for k, l in enumerate(f.loops):
                e = l.edge
                if len(e.link_faces) != 2:
                    continue
                g = e.link_faces[0] if e.link_faces[1] == f else e.link_faces[1]
                if g.index in assigned:
                    continue
                fold = _fold(f, g)
                if fold > MAX_FOLD:
                    continue
                tick[0] += 1
                heapq.heappush(heap, (round(fold, 1), -round(e.calc_length(), 4), g.index, tick[0], f.index, k))
        push(seed)
        while heap:
            _, _, gi, _, fi, k = heapq.heappop(heap)
            if gi in assigned:
                continue
            f = bm.faces[fi]
            g = bm.faces[gi]
            # the shared edge in f's placement (loop vert -> next vert) and in g's local frame
            fl = list(f.loops)
            loop = fl[k]
            A = placed[fi][k]
            B = placed[fi][(k + 1) % len(fl)]
            gl = list(g.loops)
            va, vb = loop.vert, loop.link_loop_next.vert
            ia = next(i for i, l in enumerate(gl) if l.vert == va)
            ib = next(i for i, l in enumerate(gl) if l.vert == vb)
            a, b = local[gi][ia], local[gi][ib]
            ang = math.atan2(B[1] - A[1], B[0] - A[0]) - math.atan2(b[1] - a[1], b[0] - a[0])
            c, s = math.cos(ang), math.sin(ang)
            pts = []
            for x, y in local[gi]:
                dx, dy = x - a[0], y - a[1]
                pts.append((A[0] + c * dx - s * dy, A[1] + s * dx + c * dy))
            bx = _bbox(pts)
            nb = (min(cbox[0], bx[0]), min(cbox[1], bx[1]), max(cbox[2], bx[2]), max(cbox[3], bx[3]))
            w, h = nb[2] - nb[0], nb[3] - nb[1]
            if w > lmax or h > lmax:
                continue
            if w * h > 1.0 and w * h > SPARSE * (carea + area[gi]):
                continue
            if any(_overlap(pts, bx, placed[j], boxes[j]) for j in placed):
                continue
            placed[gi] = pts
            boxes[gi] = bx
            assigned.add(gi)
            cbox = list(nb)
            carea += area[gi]
            push(g)
        charts.append(placed)
    return charts


# ---------------------------------------------------------------------------------------------------------
def _hull(pts):
    pts = sorted(set((round(x, 7), round(y, 7)) for x, y in pts))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def _orient(chart):
    """Turn a chart (in place) to its smallest box, long side along x, its corner at (0, 0); -> (w, h)."""
    pts = [p for poly in chart.values() for p in poly]
    hull = _hull(pts)
    best = None
    for i in range(len(hull)):
        x0, y0 = hull[i]
        x1, y1 = hull[(i + 1) % len(hull)]
        ang = -math.atan2(y1 - y0, x1 - x0)
        c, s = math.cos(ang), math.sin(ang)
        r = [(c * x - s * y, s * x + c * y) for x, y in hull]
        b = _bbox(r)
        a = (b[2] - b[0]) * (b[3] - b[1])
        if best is None or a < best[0] - 1e-9:
            best = (a, ang, b)
    ang = best[1] if best else 0.0
    b = best[2] if best else _bbox(pts)
    if b[3] - b[1] > b[2] - b[0]:                # long side across: a quarter turn
        ang += math.pi / 2
    c, s = math.cos(ang), math.sin(ang)
    for k in chart:
        chart[k] = [(c * x - s * y, s * x + c * y) for x, y in chart[k]]
    b = _bbox([p for poly in chart.values() for p in poly])
    for k in chart:
        chart[k] = [(x - b[0], y - b[1]) for x, y in chart[k]]
    return b[2] - b[0], b[3] - b[1]


def _shelves(dims, size, d, gutter):
    """Shelf-pack chart boxes (w, h in m) at d px/m into size px; -> [(x, y) px] or None."""
    px = [(math.ceil(w * d) + gutter, math.ceil(h * d) + gutter) for w, h in dims]
    order = sorted(range(len(dims)), key=lambda i: (-px[i][1], -px[i][0], i))
    shelves = []                         # [y, height, x used]
    top = 0
    pos = [None] * len(dims)
    for i in order:
        W, H = px[i]
        if W > size:
            return None
        for sh in shelves:
            if H <= sh[1] and sh[2] + W <= size:
                pos[i] = (sh[2], sh[0])
                sh[2] += W
                break
        else:
            if top + H > size:
                return None
            shelves.append([top, H, W])
            pos[i] = (0, top)
            top += H
    return pos


def _pack(charts, size, gutter):
    dims = [_orient(c) for c in charts]
    area = sum((w * h) for w, h in dims) or 1.0
    lo, hi = 0.0, math.sqrt(size * size / area) * 1.05
    best = None
    for _ in range(40):
        mid = (lo + hi) / 2
        p = _shelves(dims, size, mid, gutter)
        if p is not None:
            lo, best = mid, p
        else:
            hi = mid
    if best is None:
        raise RuntimeError("sb_uv: charts don't fit at any density")
    return best, lo


# ---------------------------------------------------------------------------------------------------------
def unwrap(mesh, size, gutter=GUTTER):
    """Cut, unfold and pack `mesh` (in place) for a size x size texture; writes and activates "UVMap".
    -> {"uv_hash", "density" (px/m), "charts", "cuts", "fill" (share of the texture under faces)}"""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.normal_update()
    total = sum(f.calc_area() for f in bm.faces) or 1.0
    est = math.sqrt(0.6 * size * size / total)
    lmax = 0.45 * size / est
    cuts = _cut_long(bm, lmax)
    bm.normal_update()
    charts = _charts(bm, lmax)
    pos, d = _pack(charts, size, gutter)
    uv = bm.loops.layers.uv.get("UVMap") or bm.loops.layers.uv.new("UVMap")
    half = gutter / 2
    for chart, (x0, y0) in zip(charts, pos):
        for fi, pts in chart.items():
            f = bm.faces[fi]
            for l, (x, y) in zip(f.loops, pts):
                l[uv].uv = ((x0 + half + x * d) / size, (y0 + half + y * d) / size)
    h = hashlib.sha1()
    h.update(struct.pack("<iiii", VERSION, size, gutter, len(bm.faces)))
    for v in bm.verts:
        h.update(struct.pack("<3i", *(round(c * 1e4) for c in v.co)))
    for f in bm.faces:
        for l in f.loops:
            u, w = l[uv].uv
            h.update(struct.pack("<i2i", l.vert.index, round(u * 1e6), round(w * 1e6)))
    bm.to_mesh(mesh)
    bm.free()
    mesh.uv_layers.active = mesh.uv_layers["UVMap"]
    mesh.uv_layers["UVMap"].active_render = True
    return {"uv_hash": h.hexdigest(), "density": d, "charts": len(charts), "cuts": cuts,
            "fill": total * d * d / (size * size)}


def xform_hash(matrix):
    """Short hash of a 4x4 world matrix (mm / 1e-5 rounding). The bake shades at world points (height bands,
    radial soot about the mount's axis) and uv_hash only sees the mesh's own coordinates, so the bake's
    sidecar keeps this too: a set whose source object moved is stale even though its UVs still fit."""
    h = hashlib.sha1()
    for r in range(4):
        for c in range(4):
            x = matrix[r][c]
            h.update(struct.pack("<i", round(x * (1e3 if c == 3 and r < 3 else 1e5))))
    return h.hexdigest()[:16]


def bake_source(objects, sub_prefix, set_id):
    """The object a set is baked from: the first by name showing the subpart's mesh (data named
    sub_prefix + set_id), reference stand-ins left out. sb_textures and the exporter both use this."""
    for o in sorted(objects, key=lambda o: o.name):
        if o.type == 'MESH' and o.data.name == sub_prefix + set_id and not o.get("ksa_reference"):
            return o
    return None


# ---------------------------------------------------------------------------------------------------------
def face_data(mesh):
    """Per face: (uv polygon, 3-D points, normal, chart id) from a mesh unwrap() wrote, plus the convex
    edges of each face (loop indices whose edge is a convex fold or open), for the bake."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.normal_update()
    _reindex(bm)
    uv = bm.loops.layers.uv["UVMap"]
    out = []
    for f in bm.faces:
        conv = []
        for k, l in enumerate(f.loops):
            e = l.edge
            if len(e.link_faces) != 2:
                conv.append(k)
                continue
            g = e.link_faces[0] if e.link_faces[1] == f else e.link_faces[1]
            if _fold(f, g) > 20.0 and (g.calc_center_median() - f.calc_center_median()).dot(f.normal) < 0:
                conv.append(k)
        out.append({"uv": [tuple(l[uv].uv) for l in f.loops], "co": [tuple(l.vert.co) for l in f.loops],
                    "n": tuple(f.normal), "convex": conv, "mat": f.material_index})
    # charts: faces joined by an edge whose two loops share UVs
    parent = list(range(len(out)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for e in bm.edges:
        if len(e.link_faces) != 2:
            continue
        f, g = e.link_faces
        uf = {l.vert.index: l[uv].uv for l in f.loops if l.vert in e.verts}
        ug = {l.vert.index: l[uv].uv for l in g.loops if l.vert in e.verts}
        if all((uf[k] - ug[k]).length < 1e-5 for k in uf):
            parent[find(f.index)] = find(g.index)
    for i, o in enumerate(out):
        o["chart"] = find(i)
    bm.free()
    return out


def rasterize(faces, size, convex_width=None, clashes=None):
    """Texels of each face at size x size (numpy, row 0 = v 0): -> fid (int32, -1 = empty),
    P (float32 x 3, mesh coordinates), and, with convex_width (px), the distance in px to the nearest
    convex edge of the texel's face (capped at convex_width). clashes (a list): gets the number of texels
    claimed by faces of two different charts appended."""
    import numpy as np
    fid = np.full((size, size), -1, np.int32)
    P = np.zeros((size, size, 3), np.float32)
    edge = np.full((size, size), np.float32(convex_width or 0), np.float32) if convex_width else None
    n_clash = 0
    for i, f in enumerate(faces):
        uv = np.array(f["uv"], np.float64) * size
        co = np.array(f["co"], np.float64)
        m = len(uv)
        if m < 3:
            continue
        # affine uv(px) -> 3-D from the best-conditioned corner triple
        best = None
        for j in range(m):
            a, b, c = j, (j + 1) % m, (j + 2) % m
            M = np.array([uv[b] - uv[a], uv[c] - uv[a]]).T
            det = abs(np.linalg.det(M))
            if best is None or det > best[0]:
                best = (det, a, M, co[b] - co[a], co[c] - co[a])
        det, a, M, d1, d2 = best
        if det < 1e-12:
            continue
        Minv = np.linalg.inv(M)
        x0, y0 = np.floor(uv.min(0)).astype(int)
        x1, y1 = np.ceil(uv.max(0)).astype(int)
        x0, y0 = max(x0, 0), max(y0, 0)
        x1, y1 = min(x1, size), min(y1, size)
        if x1 <= x0 or y1 <= y0:
            continue
        xs, ys = np.meshgrid(np.arange(x0, x1) + 0.5, np.arange(y0, y1) + 0.5)
        inside = np.ones(xs.shape, bool)
        for j in range(m):
            p, q = uv[j], uv[(j + 1) % m]
            cr = (q[0] - p[0]) * (ys - p[1]) - (q[1] - p[1]) * (xs - p[0])
            inside &= cr >= -1e-6 * np.hypot(*(q - p))
        if not inside.any():
            continue
        ry, rx = np.nonzero(inside)
        dx = xs[ry, rx] - uv[a][0]
        dy = ys[ry, rx] - uv[a][1]
        st = Minv @ np.vstack([dx, dy])
        pts = co[a][None, :] + st[0][:, None] * d1[None, :] + st[1][:, None] * d2[None, :]
        Y, X = ry + y0, rx + x0
        if clashes is not None:
            prev = fid[Y, X]
            prev = prev[prev >= 0]
            if len(prev):
                charts = np.array([faces[k]["chart"] for k in prev])
                n_clash += int((charts != f["chart"]).sum())
        fid[Y, X] = i
        P[Y, X] = pts
        if edge is not None and f["convex"]:
            dmin = np.full(len(Y), float(convex_width))
            for j in f["convex"]:
                p, q = uv[j], uv[(j + 1) % m]
                L2 = max(((q - p) ** 2).sum(), 1e-12)
                t = np.clip(((xs[ry, rx] - p[0]) * (q[0] - p[0]) + (ys[ry, rx] - p[1]) * (q[1] - p[1])) / L2, 0, 1)
                ex = p[0] + t * (q[0] - p[0]) - xs[ry, rx]
                ey = p[1] + t * (q[1] - p[1]) - ys[ry, rx]
                dmin = np.minimum(dmin, np.hypot(ex, ey))
            edge[Y, X] = dmin
    if clashes is not None:
        clashes.append(n_clash)
    return fid, P, edge


def check(mesh, size):
    """Self-test on a copy of `mesh`: -> dict with the problems found (empty list = fine)."""
    import numpy as np
    import bpy
    problems = []
    a = mesh.copy()
    b = mesh.copy()
    ia = unwrap(a, size)
    ib = unwrap(b, size)
    if ia["uv_hash"] != ib["uv_hash"]:
        problems.append("two runs gave different hashes")
    faces = face_data(a)
    uvs = np.array([p for f in faces for p in f["uv"]])
    if uvs.min() < 0 or uvs.max() > 1:
        problems.append(f"UVs outside 0..1: {uvs.min():.4f} .. {uvs.max():.4f}")
    # coverage: a texel centre inside faces of two different charts
    clashes = []
    fid, _, _ = rasterize(faces, size, clashes=clashes)
    if clashes[0]:
        problems.append(f"{clashes[0]} texels claimed by two charts")
    used = (fid >= 0).mean()
    bpy.data.meshes.remove(a)
    bpy.data.meshes.remove(b)
    ia.update({"problems": problems, "covered": float(used)})
    return ia


if __name__ == "__main__":
    import os
    import sys
    import time
    import bpy
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    only = argv[argv.index("--only") + 1].split(",") if "--only" in argv else None
    dg = bpy.context.evaluated_depsgraph_get()
    bad = 0
    for sid, size in SETS.items():
        if only and sid not in only:
            continue
        obj = next((o for o in sorted(bpy.data.objects, key=lambda o: o.name)
                    if o.type == 'MESH' and o.data.name == "KSAStarbase_Subpart_" + sid), None)
        if obj is None:
            print(f"[uv] {sid}: no object")
            bad += 1
            continue
        me = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
        t = time.time()
        r = check(me, size)
        bad += bool(r["problems"])
        print(f"[uv] {sid:20s} {size}: {r['charts']} charts, {r['cuts']} cuts, {r['density']:.1f} px/m, "
              f"fill {r['fill']:.2f}, covered {r['covered']:.2f}, {time.time() - t:.1f} s "
              f"{'OK' if not r['problems'] else 'PROBLEMS ' + '; '.join(r['problems'])}")
    sys.exit(1 if bad else 0)
