"""The Raptors' thin-film maps (model/textures/KSAStarship_RaptorSea_TFI.png, _RaptorVac_TFI.png): what lets
the game make the bells glow with heat.

KSA heat-tints a part's PartModelDynamic subparts with its FxTemperature: the game gives every full part with
a dynamic subpart one, and while its engines burn it eases EmissivityFraction (15 s time constant, cooling
15 s too) toward the burning nozzles' exhaust density x temperature over their maximum. The mesh shader
(MeshIndirect.frag, ENABLE_TEMPERATURE) then adds TemperatureLut(G x EmissivityFraction x 1.75) as light,
where G is this map's green channel: black, then dull red (LUT 0.1-0.3), orange (0.45-0.6), yellow-white
above. tools/Bundle gives a set with a _TFI map a ThinFilm texture and draws its subparts as
PartModelDynamic, so nothing in KSAStarbase.dll is needed for this.

Here: R = 0 (no thin-film tint), B = 0 (the engines never frost), G = 0 on the powerhead and the bell's
top, then a smooth ramp down the bell from the ridge ring (BELL_TOP below the mount) to GLOW_MAX on the
lower bell, both walls. GLOW_MAX x 1.75 is the LUT point at full steady thrust: ~0.5 (orange) on the
Sea-level bell, ~0.6 on the Vac's radiatively cooled extension; after a few seconds' burn EmissivityFraction
is ~0.2-0.4, which is dull red. One emissivity per full part: every engine of the ship glows alike.

The engine's joined pieces (ksa_join = the engine: turbopump, pipes; tools/blender/engine_joins.py puts their
UVs in a V band only the powerhead uses) share the set: they're drawn black over the ramp, and the report
counts how many of their pixels the ramp had lit (glow_under_pieces_px; 0 = the glow stays on the bell).

Run inside Blender with the ship open (it reads the engines' UV layouts; nothing in the .blend changes):
    blender -b model/KSAStarship.blend --factory-startup --python-exit-code 1 --python tools/blender/heat_map.py
"""
import os

import bpy
import numpy as np

SIZE = 1024
BELL_TOP = 1.92            # m below the mount: the last ridge ring, where the bell starts (both engines)
PAD = 4                    # px of dilation round each UV island, so filtering doesn't pull in black
ENGINES = {
    # set: (object, GLOW_MAX, ramp start, ramp end as fractions of the bell's length)
    "RaptorSea": ("Raptor SL engine", 0.28, 0.10, 0.80),
    "RaptorVac": ("Raptor Vac engine", 0.34, 0.08, 0.70),
}


def _smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3 - 2 * t)


def _triangles(name):
    ob = bpy.data.objects[name] if isinstance(name, str) else name
    me = ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh()
    me.calc_loop_triangles()
    n = len(me.loop_triangles)
    loops = np.zeros(n * 3, np.int64); me.loop_triangles.foreach_get("loops", loops)
    verts = np.zeros(n * 3, np.int64); me.loop_triangles.foreach_get("vertices", verts)
    uv = np.zeros(len(me.loops) * 2); me.uv_layers[0].data.foreach_get("uv", uv)
    co = np.zeros(len(me.vertices) * 3); me.vertices.foreach_get("co", co)
    uv = uv.reshape(-1, 2)[loops].reshape(n, 3, 2)
    depth = -co.reshape(-1, 3)[verts, 0].reshape(n, 3)         # the engine points down its local -x
    ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).to_mesh_clear()
    return uv, depth


def _rasterize(uv, val):
    """Barycentric fill of each UV triangle with its corners' values; pixel rows bottom-up like Blender's."""
    img = np.zeros((SIZE, SIZE), np.float32)
    hit = np.zeros((SIZE, SIZE), bool)
    p = uv * SIZE - 0.5
    for (a, b, c), (va, vb, vc) in zip(p, val):
        x0 = max(int(np.floor(min(a[0], b[0], c[0]))), 0); x1 = min(int(np.ceil(max(a[0], b[0], c[0]))), SIZE - 1)
        y0 = max(int(np.floor(min(a[1], b[1], c[1]))), 0); y1 = min(int(np.ceil(max(a[1], b[1], c[1]))), SIZE - 1)
        if x1 < x0 or y1 < y0:
            continue
        den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1])
        if abs(den) < 1e-12:
            continue
        xs, ys = np.meshgrid(np.arange(x0, x1 + 1), np.arange(y0, y1 + 1))
        w0 = ((b[1] - c[1]) * (xs - c[0]) + (c[0] - b[0]) * (ys - c[1])) / den
        w1 = ((c[1] - a[1]) * (xs - c[0]) + (a[0] - c[0]) * (ys - c[1])) / den
        w2 = 1 - w0 - w1
        m = (w0 >= -1e-4) & (w1 >= -1e-4) & (w2 >= -1e-4)
        img[ys[m], xs[m]] = w0[m] * va + w1[m] * vb + w2[m] * vc
        hit[ys[m], xs[m]] = True
    for _ in range(PAD):                                       # grow each island by a pixel, max of neighbours
        grown = img.copy(); g_hit = hit.copy()
        for dy, dx in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            sh = np.roll(np.roll(img, dy, 0), dx, 1); sh_hit = np.roll(np.roll(hit, dy, 0), dx, 1)
            take = ~hit & sh_hit
            grown[take] = np.maximum(grown[take], sh[take]); g_hit |= take
        img, hit = grown, g_hit
    return img, hit


def build_one(set_name, obj, glow_max, ramp0, ramp1, path=None):
    uv, depth = _triangles(obj)
    length = float(depth.max())
    t = (depth - BELL_TOP) / (length - BELL_TOP)
    g = glow_max * _smoothstep(ramp0, ramp1, t)
    img, hit = _rasterize(uv, g)
    covered = int(hit.sum())
    pieces = [o for o in bpy.data.objects if o.get("ksa_join") == obj and o.type == 'MESH']
    under, piece_tris = 0, 0
    if pieces:
        puv = np.concatenate([_triangles(o)[0] for o in pieces])
        piece_tris = len(puv)
        _, phit = _rasterize(puv, np.ones(puv.shape[:2], np.float32))
        under = int((phit & (img > 1 / 255)).sum())
        img[phit] = 0.0
    path = path or bpy.path.abspath(f"//textures/KSAStarship_{set_name}_TFI.png")
    im = bpy.data.images.new("_heat_map", SIZE, SIZE, alpha=False)
    im.colorspace_settings.name = "Non-Color"                  # first: changing it later resets the pixels
    px = np.zeros((SIZE, SIZE, 4), np.float32)
    px[..., 1] = np.round(np.clip(img, 0, 1) * 255) / 255.0
    px[..., 3] = 1.0
    im.pixels.foreach_set(px.ravel())
    im.filepath_raw = path; im.file_format = "PNG"; im.save()
    bpy.data.images.remove(im)
    return {"file": os.path.basename(path), "tris": len(uv), "length_m": round(length, 3),
            "glow_max": glow_max, "lut_at_full": round(glow_max * 1.75, 3), "covered_px": covered,
            "glowing_px": int((img > 1 / 255).sum()), "pieces": len(pieces), "piece_tris": piece_tris,
            "glow_under_pieces_px": under}


def build():
    return [build_one(s, *spec) for s, spec in ENGINES.items()]


if __name__ == "__main__":
    for r in build():
        print("HEATMAP", r)
