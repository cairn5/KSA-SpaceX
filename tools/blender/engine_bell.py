"""An engine assembled from another engine's head and a bell of its own: the Raptor Vacuum is the sea-level
Raptor's workbench profile (model/raptor_sl_workbench.blend) down to its last small ridge, plus the vacuum bell
kept in model/raptor_vac_bell.json. engine_install.py does this on every install of an engine that has a
model/<engine>_bell.json, so the head is always the SL as it is now and there is no Vac workbench to keep in step.

The bell file holds, in ship metres with the mount (the head's top) at x = 0 and the radius as y:
  * "outer": the outer wall's Bezier points from the ridge down to the exit, "inner": the inner wall's from the
    exit up to the ridge (each point: co, handle_left, handle_right, handle types);
  * "head_engine" / "head_workbench": where the head comes from; "head_exit_d": the head engine's installed exit
    diameter, which sets its workbench's scale (its outer exit radius is head_exit_d / 2);
  * "exit_d": this engine's installed exit diameter (the bell's outer exit radius x 2).

stitch() cuts the head's outer and inner walls at the ridge (the lowest closed spline under 2 cm across) and puts
the bell on: its first outer and last inner points go to the cut points and their handles turn into the head's
tangents there (G1), the lip is a straight line from the outer to the inner exit, and the head's rings (closed
splines) come along. Everything else of the bell is as stored. The ridge's distance from the stored bell's
first point is reported ("ridge_gap_mm"): 0 while the SL's walls at the ridge are unchanged.

Extract the bell once from a full engine workbench (it was the stitched model/raptor_vac_workbench.blend):

    blender -b --factory-startup --python tools/blender/engine_bell.py -- --extract model/raptor_vac_workbench.blend \\
        --engine "Raptor Vac" --exit-d 2.3 --head "Raptor SL" --head-exit-d 1.3 --out model/raptor_vac_bell.json
"""
import json
import os
import sys

from mathutils import Vector

SMALL_RING = 0.02           # workbench units: a closed spline smaller across than this is a ridge


def _bz(sp):
    return [dict(co=Vector(b.co[:2]), hl=Vector(b.handle_left[:2]), hr=Vector(b.handle_right[:2]),
                 tl=b.handle_left_type, tr=b.handle_right_type) for b in sp.bezier_points]


def _cubic(p0, p1, p2, p3, t):
    return (1 - t) ** 3 * p0 + 3 * t * (1 - t) ** 2 * p1 + 3 * t * t * (1 - t) * p2 + t ** 3 * p3


def _split(p0, p1, p2, p3, t):
    a, b, c = p0.lerp(p1, t), p1.lerp(p2, t), p2.lerp(p3, t)
    d, e = a.lerp(b, t), b.lerp(c, t)
    f = d.lerp(e, t)
    return (p0, a, d, f), (f, e, c, p3)


def _t_at(q, val, axis):
    lo, hi = 0.0, 1.0
    f0 = _cubic(*q, 0)[axis] - val
    for _ in range(80):
        m = (lo + hi) / 2
        fm = _cubic(*q, m)[axis] - val
        if (fm > 0) == (f0 > 0):
            lo, f0 = m, fm
        else:
            hi = m
    return (lo + hi) / 2


def _walls(curve):
    """outer (the open Bezier with the most points), inner (the other open Bezier), rings (closed Beziers)."""
    opens = [sp for sp in curve.splines if sp.type == 'BEZIER' and not sp.use_cyclic_u]
    outer = max(opens, key=lambda sp: len(sp.bezier_points))
    inner = [sp for sp in opens if sp is not outer]
    if len(inner) != 1:
        raise RuntimeError(f"expected two open Bezier walls, found {len(opens)}")
    rings = [sp for sp in curve.splines if sp.type == 'BEZIER' and sp.use_cyclic_u]
    return outer, inner[0], rings


def _ridge_x(rings):
    small = []
    for r in rings:
        c = sum((Vector(b.co[:2]) for b in r.bezier_points), Vector((0.0, 0.0))) / len(r.bezier_points)
        if max((Vector(b.co[:2]) - c).length for b in r.bezier_points) < SMALL_RING:
            small.append(c.x)
    if not small:
        raise RuntimeError("no ridge (small closed spline) on the head")
    return min(small)


def _top(curve):
    return max(p.co[0] for sp in curve.splines for p in (sp.bezier_points if sp.type == 'BEZIER' else sp.points))


def _exit_r(outer):
    P = _bz(outer)
    x_low = min(p['co'].x for p in P)
    return max(abs(p['co'].y) for p in P if p['co'].x <= x_low + 1e-6)


def _pt(p, f):
    return dict(co=list(f(p['co'])), hl=list(f(p['hl'])), hr=list(f(p['hr'])), tl=p['tl'], tr=p['tr'])


def extract(curve, exit_d, head_engine, head_workbench, head_exit_d):
    """The bell of a stitched engine profile (head down to the ridge + bell), in metres from its top."""
    outer, inner, rings = _walls(curve)
    xr, x_top = _ridge_x(rings), _top(curve)
    s = (exit_d / 2.0) / _exit_r(outer)
    O, I = _bz(outer), _bz(inner)
    io = next(i for i, p in enumerate(O) if abs(p['co'].x - xr) < 1e-5)
    ii = next(i for i, p in enumerate(I) if abs(p['co'].x - xr) < 1e-5)
    f = lambda v: [round((v.x - x_top) * s, 7), round(v.y * s, 7)]
    return {"head_engine": head_engine, "head_workbench": head_workbench, "head_exit_d": head_exit_d,
            "exit_d": exit_d, "outer": [_pt(p, f) for p in O[io:]], "inner": [_pt(p, f) for p in I[:ii + 1]]}


def stitch(curve, bell):
    """Rebuild curve (the head engine's workbench profile, edited in place) as the head + the bell. Returns a report."""
    outer, inner, rings = _walls(curve)
    O, I = _bz(outer), _bz(inner)
    x_top = _top(curve)
    s = (bell["head_exit_d"] / 2.0) / _exit_r(outer)          # head workbench -> ship metres
    xr = _ridge_x(rings)

    def cut(P):
        for i in range(len(P) - 1):
            a, b = P[i]['co'].x, P[i + 1]['co'].x
            if min(a, b) <= xr <= max(a, b):
                q = (P[i]['co'], P[i]['hr'], P[i + 1]['hl'], P[i + 1]['co'])
                return i, _split(*q, _t_at(q, xr, 0))
        raise RuntimeError("the ridge is not on the wall")

    oi, (oL, _) = cut(O)
    ii, (_, iR) = cut(I)
    Sp, Si = oL[3], iR[0]
    wb = lambda v: Vector((x_top + v[0] / s, v[1] / s))
    B = [dict(co=wb(p['co']), hl=wb(p['hl']), hr=wb(p['hr']), tl=p['tl'], tr=p['tr']) for p in bell["outer"]]
    BI = [dict(co=wb(p['co']), hl=wb(p['hl']), hr=wb(p['hr']), tl=p['tl'], tr=p['tr']) for p in bell["inner"]]
    gap = max((B[0]['co'] - Sp).length, (BI[-1]['co'] - Si).length) * s
    dir_o = (oL[3] - oL[2]).normalized()                      # the head's outer tangent at the ridge, going down
    B[0] = dict(B[0], co=Sp.copy(), hl=oL[2], hr=Sp + dir_o * (B[0]['hr'] - B[0]['co']).length)
    dir_i = (iR[1] - iR[0]).normalized()                      # the head's inner tangent at the ridge, going up
    BI[-1] = dict(BI[-1], co=Si.copy(), hl=Si - dir_i * (BI[-1]['hl'] - BI[-1]['co']).length, hr=iR[1])
    head_o = O[:oi + 1]
    head_o[-1] = dict(head_o[-1], hr=oL[1])
    head_i = I[ii + 1:]
    head_i[0] = dict(head_i[0], hl=iR[2])
    newO, newI = head_o + B, BI + head_i

    ring_data = [(r.resolution_u, [dict(co=Vector(b.co[:2]), hl=Vector(b.handle_left[:2]), hr=Vector(b.handle_right[:2]),
                                        tl=b.handle_left_type, tr=b.handle_right_type) for b in r.bezier_points])
                 for r in rings]
    res_o, res_i = outer.resolution_u, inner.resolution_u
    curve.splines.clear()

    def add_bez(P, res, cyclic=False):
        sp = curve.splines.new('BEZIER')
        sp.bezier_points.add(len(P) - 1)
        sp.resolution_u, sp.use_cyclic_u = res, cyclic
        for b, p in zip(sp.bezier_points, P):
            b.handle_left_type = b.handle_right_type = 'FREE'
            b.co, b.handle_left, b.handle_right = (*p['co'], 0), (*p['hl'], 0), (*p['hr'], 0)
        for b, p in zip(sp.bezier_points, P):
            b.handle_left_type, b.handle_right_type = p['tl'], p['tr']

    add_bez(newO, res_o)
    lip = curve.splines.new('POLY')
    lip.points.add(1)
    lip.points[0].co = (*newO[-1]['co'], 0, 1)
    lip.points[1].co = (*newI[0]['co'], 0, 1)
    add_bez(newI, res_i)
    for res, P in ring_data:
        add_bez(P, res, cyclic=True)
    return {"head_top_wb": round(x_top, 5), "head_scale": round(s, 6), "ridge_below_top_m": round((x_top - xr) * s, 4),
            "ridge_gap_mm": round(gap * 1000.0, 3), "outer_points": [len(head_o), len(B)],
            "inner_points": [len(BI), len(head_i)], "rings": len(ring_data),
            "exit_m": [round((newO[-1]['co'].x - x_top) * s, 4), round(newO[-1]['co'].y * s, 4)]}


if __name__ == "__main__" and "--extract" in sys.argv:
    import bpy
    argv = sys.argv[sys.argv.index("--") + 1:]
    opt = lambda n, d=None: argv[argv.index(n) + 1] if n in argv else d
    eng = opt("--engine", "Raptor Vac")
    with bpy.data.libraries.load(os.path.abspath(opt("--extract")), link=False) as (src, dst):
        dst.objects = [f"{eng} profile"]
    out = extract(dst.objects[0].data, float(opt("--exit-d", "2.3")), opt("--head", "Raptor SL"),
                  opt("--head-workbench", "model/raptor_sl_workbench.blend"), float(opt("--head-exit-d", "1.3")))
    with open(opt("--out"), "w", newline="\n") as fh:
        json.dump(out, fh, indent=1)
        fh.write("\n")
    print(f"[bell] {len(out['outer'])} outer, {len(out['inner'])} inner points -> {opt('--out')}")
