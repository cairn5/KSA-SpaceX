"""Bakes the starbase texture sets: one set per subpart (sb_uv.SETS), on sb_uv's unwrap of the subpart's
evaluated mesh, into model/textures/<stem>_<Id>_{Diffuse,Normal,PBR}.png plus <stem>_<Id>_Bake.json
(the uv_hash the exporter checks before it uses the set; tools/Bundle's TextureSets.cs does the rest).

    blender -b model/KSAStarbase.blend --factory-startup --python tools/blender/starbase/sb_textures.py --
            [--force] [--only TowerModule,MountTable] [--scale 0.5] [--samples 32]

A set is skipped when its three PNGs and its sidecar exist and the sidecar's uv_hash, recipe version,
source transform (xform: the recipes shade at world points), AO distance and samples all still match.
The exporter checks uv_hash (a bake that no longer fits falls back to the palette) and xform (a note).
--force bakes everything again. The .blend is never saved.

How a set is made:
  * Ambient occlusion: a Cycles AO bake of the subpart alone (its own members shade each other; the
    distance is per set, AO_DISTANCE), at the Normal/PBR size.
  * Everything else is computed per texel in numpy, not with shader nodes: sb_uv.rasterize gives each
    texel its face and 3-D point, so a recipe (RECIPES) can use the world position (height above grade,
    radius from the mount's axis), the face normal (dust on up-facing faces, streaks on walls) and the
    distance to the face's convex edges (paint chips). The unwrap is rigid, so a height map's gradient in
    UV is the tangent-space normal (glTF/OpenGL: green = +V).
  * Diffuse (sRGB, full size) = recipe colour, darkened by 30 % of the occlusion so sunlit crevices
    darken too; PBR (half size) = R occlusion (not below 0.35: the game adds its own SSAO), G roughness,
    B metallic; Normal (half size; panel seams and slab joints get bevels a few Normal texels wide and
    deep enough for a stock-like edge tilt, EDGE_TILT; a set with no relief at that size, the lattice,
    gets a FLAT_SIZE flat Normal instead). All 8-bit with a one-step dither, extended past the charts' edges
    (MARGIN) and filled with the set's mean beyond, so small mips keep their colour.

Which recipe a face gets: (set, palette swatch) in OVERRIDES, else the swatch's default in DEFAULTS; the
swatch is the face material's ksa_swatch (sb_common.mat). Swatch names are used loosely by the component
scripts (the tower lattice is 'stainless', the mount legs are 'grating'), hence the per-set overrides.
An override may be a list [(z_max, recipe), ...]: by world height (the tower base's 'stainless' is the
clad storey below the deck and lattice above it). Recipe colours are sRGB 0..255 from the reference
photos (scratchpad research real-photos.md); after a look in game adjust a recipe and re-run with
--force --only <set>.
"""
import json
import math
import os
import struct
import sys
import time
import zlib

import bpy
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import sb_common as sb  # noqa: E402
import sb_uv  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
TEXTURES = os.path.join(REPO, "model", "textures")
RECIPE_VERSION = 4
AO_FLOOR = 0.35
AO_IN_COLOUR = 0.3
NORMAL_GAIN = 3.0                  # relief reads flat in the game at true scale (bake_textures.py)
EDGE_TILT = 0.45                   # seams and slab joints: the normal's peak tilt (xy) at their bevel, like
                                   # the stock parts' panel edges (up to ~0.6)
BEVEL_TEXELS = 1.5                 # ... over a bevel at least this many Normal texels wide each side (a groove
                                   # narrower than a texel averages flat in the half-size Normal)
FLAT_TILT = 3.0                    # deg: a Normal whose 99.5th percentile tilts less is written FLAT_SIZE flat
FLAT_SIZE = 64                     # (the lattice sets: no relief at this texel size; saves the memory)
AO_DISTANCE = {"TowerModule": 1.5, "TowerRoof": 1.5, "TowerBase": 1.5, "TowerRails": 0.6, "TowerPipes": 0.5,
               "MountDeluge": 2.0, "MountTable": 1.0}
AO_DEFAULT = 0.8
DECK_Z = 11.0                      # tower.py: the clad base ends at the deck, lattice above
NODES = (11.0, 5.5)                # tower floor levels: the deck, then every bay (tower.py BAY)
SPLICES = (27.5, 16.5, 1.2)        # tower.py: modules from z 27.5, 16.5 m each, column splice 1.2 m up

SAND = (186, 166, 132)
RUST = (112, 70, 44)
SOOT = (26, 26, 28)
DIRT = (92, 80, 64)

BASE = dict(
    col=(128, 128, 128), rough=0.6, metal=0.0,
    mottle=0.0, mottle_scale=1.5,  # +- brightness in blotches this size (m)
    grain=0.03,                    # fine speckle
    rough_var=0.08,
    dust=0.0,                      # sand on up-facing faces
    streaks=0.0, streak_col=RUST,  # vertical streaks on walls
    node_rust=0.0,                 # rust bleed 0.1..1.5 m below each tower floor level (NODES)
    splice=0.0,                    # darker band (this much darker) about each module splice (SPLICES)
    chips=0.0, chip_col=(75, 75, 77), chip_metal=0.0, chip_width=0.06,
    grime=0.0, grime_h=1.5,        # dirt up from grade
    soot=0.0, soot_mode="all", soot_a=0.0, soot_b=1.0,   # 'all' | 'low' (z soot_a..soot_b fades out) |
                                                        # 'radial' (radius soot_a..soot_b from the mount axis)
    seams=None,                    # (spacing across m, spacing up m, width m): panel seams on walls
    seam_dark=0.55,
    dots=None,                     # (pitch m, radius m): perforations on up-facing faces
    grid=None,                     # (pitch m, bar m): grating bars on up-facing faces
    joints=None,                   # (pitch m, width m): slab joints on up-facing faces (world x, y)
    panel_var=0.0,                 # +- brightness per joint panel (each pour cures a little differently)
    stains=0.0, stain_scale=4.0,   # darker water/rubber stains in blotches this size on up-facing faces
    stain_col=(96, 90, 80),
    spots=0.0,                     # small dark oil/fuel spots on up-facing faces
    scuff=0.0,                     # vertical wear scratches (rail heads)
    relief=0.0006,                 # m of unevenness
)


def R(**kw):
    r = dict(BASE)
    r.update(kw)
    return r


RECIPES = {
    # tower lattice: light grey galvanising/paint, matte, blotchy, rust bleed under the gussets, dust on top
    "lattice": R(col=(154, 156, 155), rough=0.70, mottle=0.15, mottle_scale=1.0, grain=0.04, dust=0.3,
                 node_rust=0.4, streaks=0.12, streak_col=(96, 90, 82), splice=0.22),
    "lattice_inner": R(col=(140, 142, 141), rough=0.70, mottle=0.12, mottle_scale=1.0, grain=0.04, dust=0.35,
                       node_rust=0.45, streaks=0.10, streak_col=(96, 90, 82), splice=0.22),
    "rail_head": R(col=(140, 140, 138), rough=0.35, metal=1.0, mottle=0.05, scuff=0.6, streaks=0.10,
                   rough_var=0.10),
    "dark_paint": R(col=(36, 36, 38), rough=0.65, mottle=0.08, mottle_scale=2.0, grain=0.05, chips=0.25,
                    chip_metal=0.0, dust=0.12, streaks=0.06, rough_var=0.10),
    "rubber": R(col=(22, 22, 22), rough=0.85, grain=0.05, dust=0.15),
    "white": R(col=(215, 215, 208), rough=0.55, mottle=0.05, streaks=0.18, streak_col=(120, 110, 95), grime=0.3,
               dust=0.2, chips=0.12, chip_col=(120, 120, 118)),
    "yellow": R(col=(225, 175, 30), rough=0.5, chips=0.3, chip_col=(60, 60, 60), dust=0.2, mottle=0.05),
    "chrome": R(col=(200, 200, 200), rough=0.15, metal=1.0, grain=0.01, rough_var=0.03, relief=0.0001),
    "primer": R(col=(176, 150, 108), rough=0.7, mottle=0.08, chips=0.2, chip_col=(60, 60, 60), dust=0.2,
                streaks=0.1),
    "walkway": R(col=(115, 117, 117), rough=0.7, grid=(0.25, 0.04), dust=0.3, mottle=0.06),
    "galvanised": R(col=(150, 152, 152), rough=0.6, mottle=0.08, mottle_scale=1.0, dust=0.25, streaks=0.1),
    "stainless": R(col=(150, 152, 155), rough=0.45, metal=1.0, mottle=0.06, streaks=0.15,
                   streak_col=(90, 85, 80), seams=(1.5, 2.5, 0.03)),
    "concrete": R(col=(168, 160, 146), rough=0.9, mottle=0.10, mottle_scale=3.0, grain=0.06,
                  seams=(2.4, 1.2, 0.02), seam_dark=0.85, grime=0.5, streaks=0.2, streak_col=(110, 100, 85),
                  relief=0.002),
    # tower base: clad storey under the deck, stainless with heavy soot (fullstack.jpg reads ~40)
    "clad": R(col=(120, 122, 126), rough=0.5, metal=1.0, seams=(1.5, 2.6, 0.03), soot=0.75, streaks=0.3,
              streak_col=SOOT, mottle=0.1),
    # launch mount
    "ring_band": R(col=(150, 152, 155), rough=0.45, metal=1.0, mottle=0.06, seams=(2.0, 10.0, 0.03),
                   soot=0.55, soot_mode="low", soot_a=17.2, soot_b=19.6, streaks=0.25, streak_col=SOOT),
    # under-ring truss and leg bracing: black and sooty in every photo, no rust hue
    "soot_black": R(col=(30, 30, 32), rough=0.8, mottle=0.1, grain=0.06, chips=0.1, chip_col=(70, 70, 72),
                    streaks=0.15, streak_col=(45, 45, 47)),
    "deck": R(col=(115, 117, 117), rough=0.75, grid=(0.25, 0.04), soot=0.5, mottle=0.08),
    # legs: among the darkest surfaces (photos: ring band : leg ~1.9, concrete : leg ~2.6), sooty streaks
    "leg": R(col=(50, 50, 53), rough=0.8, mottle=0.14, mottle_scale=2.5, streaks=0.35, streak_col=(40, 40, 42),
             soot=0.6, soot_mode="radial", soot_a=4.0, soot_b=9.5, grime=0.3, seams=(2.0, 3.0, 0.02),
             seam_dark=0.8),
    "hood": R(col=(22, 23, 26), rough=0.7, mottle=0.1, chips=0.15, chip_col=(70, 70, 72), soot=0.3),
    "framework": R(col=(90, 92, 95), rough=0.65, mottle=0.08, soot=0.4, streaks=0.15, streak_col=SOOT),
    "deluge_plate": R(col=(85, 70, 58), rough=0.8, metal=0.0, mottle=0.18, mottle_scale=1.5, dots=(0.3, 0.05),
                      soot=0.5, soot_mode="radial", soot_a=3.0, soot_b=9.0),
    "concrete_aged": R(col=(140, 136, 128), rough=0.9, mottle=0.12, mottle_scale=2.0, grain=0.06,
                       seams=(2.4, 1.2, 0.02), seam_dark=0.85, grime=0.6, streaks=0.3, streak_col=(70, 66, 60),
                       soot=0.3, relief=0.002),
    # deluge plate rim: dark burnt steel, not brown paint
    "rusty_rim": R(col=(58, 54, 50), rough=0.8, metal=0.0, mottle=0.18, mottle_scale=1.0, grain=0.06, soot=0.4,
                   streaks=0.2, streak_col=(72, 56, 44)),
    "water_lines": R(col=(140, 142, 140), rough=0.6, mottle=0.06, streaks=0.2, dust=0.2),
    "apron": R(col=(170, 160, 145), rough=0.9, mottle=0.12, mottle_scale=4.0, grain=0.06, joints=(6.0, 0.03),
               soot=0.9, soot_mode="radial", soot_a=8.0, soot_b=25.0, relief=0.002),
    # the concrete base (base.py): light broom-finished slab, 5 m expansion joints (sawn, dark-filled), each
    # panel a touch lighter or darker, water and rubber stains, a few oil spots; the joints line up across
    # tiles (tile centres sit on the 5 m grid, base.py)
    "pad_concrete": R(col=(182, 178, 168), rough=0.88, mottle=0.08, mottle_scale=6.0, grain=0.05,
                      joints=(5.0, 0.025), panel_var=0.05, stains=0.3, stain_scale=5.0, spots=0.5,
                      rough_var=0.06, relief=0.0015),
    "pad_edge": R(col=(170, 166, 156), rough=0.9, mottle=0.1, mottle_scale=3.0, grain=0.06, grime=0.0,
                  streaks=0.25, streak_col=(110, 100, 85), stains=0.2, relief=0.002),
}

DEFAULTS = {
    "steel_grey": "lattice_inner", "stainless": "stainless", "steel_dark": "dark_paint", "black": "rubber",
    "white": "white", "yellow": "yellow", "grating": "walkway", "concrete": "concrete", "ref": "concrete",
}
OVERRIDES = {
    ("TowerModule", "stainless"): "lattice",
    ("TowerRoof", "stainless"): "lattice",
    ("TowerBase", "stainless"): [(DECK_Z + 0.05, "clad"), (1e9, "lattice")],
    ("TowerRails", "steel_grey"): "rail_head",
    ("TowerGround", "steel_grey"): "galvanised",
    ("Carriage", "stainless"): "chrome",
    ("ChopstickPort", "stainless"): "chrome",
    ("ChopstickStarboard", "stainless"): "chrome",
    ("QdArmMount", "stainless"): "chrome",
    ("QdArm", "concrete"): "primer",
    ("MountTable", "stainless"): "ring_band",
    ("MountTable", "steel_dark"): "soot_black",
    ("MountTable", "grating"): "deck",
    ("MountTable", "steel_grey"): "galvanised",
    ("MountLeg", "grating"): "leg",
    ("MountLeg", "steel_dark"): "soot_black",
    ("MountLeg", "concrete"): "concrete_aged",
    ("Bqd", "steel_dark"): "hood",
    ("Bqd", "grating"): "framework",
    ("Bqd", "steel_grey"): "galvanised",
    ("MountDeluge", "grating"): "deluge_plate",
    ("MountDeluge", "steel_dark"): "rusty_rim",
    ("MountDeluge", "steel_grey"): "water_lines",
    ("MountDeluge", "concrete"): "apron",
    ("BaseTileA", "concrete"): "pad_concrete",
    ("BaseTileB", "concrete"): "pad_concrete",
    ("BaseEdge", "concrete"): "pad_edge",
}


# ---------------------------------------------------------------------------------------------------------
# noise
# ---------------------------------------------------------------------------------------------------------
def _hash(ix, iy, iz, seed):
    with np.errstate(over='ignore'):
        h = (ix.astype(np.uint32) * np.uint32(0x8DA6B343)) ^ (iy.astype(np.uint32) * np.uint32(0xD8163841)) \
            ^ (iz.astype(np.uint32) * np.uint32(0xCB1AB31F)) ^ np.uint32((seed * 0x9E3779B1) & 0xFFFFFFFF)
        h ^= h >> np.uint32(15)
        h *= np.uint32(0x2C1B3C6D)
        h ^= h >> np.uint32(12)
        h *= np.uint32(0x297A2D39)
        h ^= h >> np.uint32(15)
    return h.astype(np.float32) * np.float32(1.0 / 4294967295.0)


def vnoise(p, seed=0):
    """Value noise 0..1 at points p (n, 3), lattice spacing 1."""
    pf = np.floor(p)
    f = (p - pf).astype(np.float32)
    i = pf.astype(np.int64)
    u = f * f * (3.0 - 2.0 * f)
    out = np.zeros(len(p), np.float32)
    for dx in (0, 1):
        wx = u[:, 0] if dx else 1.0 - u[:, 0]
        for dy in (0, 1):
            wy = u[:, 1] if dy else 1.0 - u[:, 1]
            for dz in (0, 1):
                wz = u[:, 2] if dz else 1.0 - u[:, 2]
                out += wx * wy * wz * _hash(i[:, 0] + dx, i[:, 1] + dy, i[:, 2] + dz, seed)
    return out


def fbm(p, octaves=3, seed=0):
    out = np.zeros(len(p), np.float32)
    amp, tot = 1.0, 0.0
    for k in range(octaves):
        out += amp * vnoise(p * (2.0 ** k), seed + 17 * k)
        tot += amp
        amp *= 0.5
    return out / tot


def smoothstep(a, b, x):
    t = np.clip((x - a) / (b - a), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def lin(c):
    c = np.asarray(c, np.float32) / 255.0
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def srgb(x):
    x = np.clip(x, 0.0, 1.0)
    return np.where(x <= 0.0031308, x * 12.92, 1.055 * np.power(x, 1 / 2.4) - 0.055)


def mix(a, b, w):
    w = w[:, None] if np.ndim(w) == 1 else w
    return a * (1.0 - w) + b * w


# ---------------------------------------------------------------------------------------------------------
# a recipe on a set of texels
# ---------------------------------------------------------------------------------------------------------
def bevel(d, width, texel):
    """Depth (m, >= 0) of a groove `width` wide at distance d from its centre line, with bevels at least
    BEVEL_TEXELS Normal texels wide, as deep as EDGE_TILT wants after NORMAL_GAIN (smoothstep's peak slope
    is 1.5 / run). Not true to scale: a 2 cm seam's real 1.5 mm would average flat in a 5 cm texel."""
    run = max(width / 2, BEVEL_TEXELS * texel)
    depth = EDGE_TILT * run / (1.5 * NORMAL_GAIN)
    return depth * (1.0 - smoothstep(0.0, run, d))


def shade(r, P, N, edge, texel=0.05):
    """-> colour (n, 3 linear), roughness, metallic, height (m) for texels at world points P with normals N
    and distance to a convex edge `edge` (m); `texel` = m per Normal texel (seam bevels are sized by it)."""
    n = len(P)
    z = P[:, 2]
    up = N[:, 2]
    wall = 1.0 - np.abs(up)
    col = np.tile(lin(r["col"]), (n, 1)).astype(np.float32)
    rough = np.full(n, r["rough"], np.float32)
    metal = np.full(n, r["metal"], np.float32)
    height = np.zeros(n, np.float32)
    if r["mottle"]:
        m = fbm(P / r["mottle_scale"], 3, 1) * 2 - 1
        col *= (1.0 + r["mottle"] * 1.6 * m)[:, None]
    if r["grain"]:
        col *= (1.0 + r["grain"] * (vnoise(P * 14.0, 2) * 2 - 1))[:, None]
    if r["rough_var"]:
        rough += r["rough_var"] * (fbm(P / 0.7, 2, 3) * 2 - 1)
    if r["relief"]:
        height += r["relief"] * (fbm(P / 0.12, 2, 4) - 0.5)
    if r["scuff"]:
        s = vnoise(P * np.array([40.0, 40.0, 0.4], np.float32), 5)
        w = smoothstep(0.55, 0.9, s) * r["scuff"] * wall
        col = mix(col, col * 1.35, w)
        rough = rough * (1 - w) + 0.22 * w
    if r["seams"] or r["grid"] or r["dots"] or r["joints"]:
        line = np.zeros(n, np.float32)
        if r["seams"]:
            ah, av, wd = r["seams"]
            t = np.cross(np.array([0.0, 0.0, 1.0], np.float32), N)
            tl = np.linalg.norm(t, axis=1)
            t = t / np.maximum(tl, 1e-6)[:, None]
            s = (P * t).sum(1)
            dh = np.abs((s / ah + 0.5) % 1.0 - 0.5) * ah
            dv = np.abs((z / av + 0.5) % 1.0 - 0.5) * av
            ds = np.minimum(dh, dv)
            onwall = (wall > 0.5).astype(np.float32)
            seam = (ds < wd / 2).astype(np.float32) * onwall
            line = np.maximum(line, seam)
            col = mix(col, col * r["seam_dark"], seam)
            height -= bevel(ds, wd, texel) * onwall
        top = (up > 0.7).astype(np.float32)
        if r["joints"]:
            pj, wj = r["joints"]
            d = np.minimum(np.abs((P[:, 0] / pj + 0.5) % 1.0 - 0.5), np.abs((P[:, 1] / pj + 0.5) % 1.0 - 0.5)) * pj
            j = (d < wj / 2).astype(np.float32) * top
            col = mix(col, col * 0.6, j)
            height -= bevel(d, wj, texel) * top
        if r["panel_var"] and r["joints"]:
            pj = r["joints"][0]
            ix = np.floor(P[:, 0] / pj).astype(np.int64)
            iy = np.floor(P[:, 1] / pj).astype(np.int64)
            h = _hash(ix, iy, np.zeros_like(ix), 21) * 2 - 1
            col *= (1.0 + r["panel_var"] * h * top)[:, None]
        if r["grid"]:
            pg, bar = r["grid"]
            d = np.minimum(np.abs((P[:, 0] / pg + 0.5) % 1.0 - 0.5), np.abs((P[:, 1] / pg + 0.5) % 1.0 - 0.5)) * pg
            hole = (smoothstep(bar * 0.5, bar * 0.5 + 0.015, d) * top)
            col = mix(col, col * 0.3, hole * 0.85)
            rough = rough * (1 - hole) + 0.9 * hole
            height -= 0.01 * hole
        if r["dots"]:
            pd, rd = r["dots"]
            dx = (P[:, 0] / pd) % 1.0 - 0.5
            dy = (P[:, 1] / pd) % 1.0 - 0.5
            d = np.hypot(dx, dy) * pd
            hole = (1.0 - smoothstep(rd * 0.8, rd * 1.1, d)) * top
            col = mix(col, col * 0.15, hole)
            height -= 0.01 * hole
    if r["stains"]:
        flat_up = smoothstep(0.6, 0.8, up)
        s = fbm(P / r["stain_scale"], 3, 22)
        w = smoothstep(0.55, 0.78, s) * r["stains"] * flat_up * (0.6 + 0.4 * fbm(P / 0.4, 2, 24))
        col = mix(col, lin(r["stain_col"])[None, :] * (0.85 + 0.3 * fbm(P / 1.5, 1, 25))[:, None], w)
        rough = rough * (1 - w * 0.3) + 0.75 * w * 0.3
    if r["spots"]:
        # round spots: at most one per 2 m cell, at a random place in it, 0.1..0.5 m across, ragged edges
        flat_up = smoothstep(0.6, 0.8, up)
        cell = 2.0
        ix = np.floor(P[:, 0] / cell).astype(np.int64)
        iy = np.floor(P[:, 1] / cell).astype(np.int64)
        z0 = np.zeros_like(ix)
        on = (_hash(ix, iy, z0, 26) < 0.25 * r["spots"]).astype(np.float32)
        cx = (ix + 0.2 + 0.6 * _hash(ix, iy, z0, 27)) * cell
        cy = (iy + 0.2 + 0.6 * _hash(ix, iy, z0, 28)) * cell
        rad = 0.05 + 0.2 * _hash(ix, iy, z0, 29) ** 2
        d = np.hypot(P[:, 0] - cx, P[:, 1] - cy) * (0.8 + 0.4 * fbm(P / 0.08, 2, 30))
        w = (1.0 - smoothstep(rad * 0.6, rad, d)) * on * flat_up * 0.8
        col = mix(col, lin((60, 57, 52))[None, :], w)
        rough = rough * (1 - w) + 0.55 * w
    if r["streaks"]:
        s = fbm(P * np.array([3.0, 3.0, 0.18], np.float32), 3, 6)
        w = smoothstep(0.52, 0.78, s) * r["streaks"] * wall
        col = mix(col, lin(r["streak_col"])[None, :] * (0.8 + 0.4 * fbm(P, 1, 7))[:, None], w)
    if r["node_rust"]:
        z0, per = NODES
        below = per - ((z - z0) % per)                # distance down from the floor level above
        s = vnoise(P * np.array([5.0, 5.0, 0.6], np.float32), 8)
        w = (1.0 - smoothstep(0.15, 1.5, below)) * smoothstep(0.45, 0.8, s) * r["node_rust"] * wall
        w *= (z > z0).astype(np.float32)
        col = mix(col, lin(RUST)[None, :], w)
        rough = rough * (1 - w) + 0.8 * w
    if r["splice"]:
        z0, per, at = SPLICES
        zl = (z - z0) % per
        d = np.minimum(np.abs(zl - at), per - np.abs(zl - at))     # distance to the module's splice
        w = (1.0 - smoothstep(0.25, 0.6, d)) * (0.7 + 0.3 * fbm(P / 0.8, 2, 15)) * (z > z0 - 1.0)
        col *= (1.0 - r["splice"] * w)[:, None]
    if r["dust"]:
        d = smoothstep(0.25, 0.8, up) * r["dust"] * (0.4 + 0.6 * fbm(P / 0.6, 2, 9))
        col = mix(col, lin(SAND)[None, :], d)
        rough = rough * (1 - d) + 0.9 * d
        metal = metal * (1 - d)
    if r["grime"]:
        w = r["grime"] * (1.0 - smoothstep(0.0, r["grime_h"], z)) * (0.6 + 0.4 * fbm(P / 0.5, 2, 10))
        col = mix(col, lin(DIRT)[None, :], w)
    if r["soot"]:
        if r["soot_mode"] == "low":
            mask = 1.0 - smoothstep(r["soot_a"], r["soot_b"], z)
        elif r["soot_mode"] == "radial":
            mask = 1.0 - smoothstep(r["soot_a"], r["soot_b"], np.hypot(P[:, 0], P[:, 1]))
        else:
            mask = np.ones(n, np.float32)
        s = fbm(P * np.array([1.2, 1.2, 0.35], np.float32), 3, 11)
        w = r["soot"] * mask * (0.45 + 0.9 * s)
        if r["soot_mode"] == "radial":
            # flat ground about the mount: a continuous scorch growing inwards, streaked outwards (noise on
            # a circle in noise space: high frequency round the axis, low along the radius; no seam)
            a = np.arctan2(P[:, 1], P[:, 0])
            rr = np.hypot(P[:, 0], P[:, 1])
            q = np.stack([np.cos(a) * 40.0, np.sin(a) * 40.0, rr / 5.0], 1).astype(np.float32)
            sr = fbm(q, 3, 16)
            flat = smoothstep(0.6, 0.8, np.abs(up))
            w = w * (1 - flat) + r["soot"] * mask * (0.75 + 0.3 * (sr * 2 - 1)) * flat
        w = np.clip(w, 0, 1)
        col = mix(col, lin(SOOT)[None, :], w)
        rough = rough * (1 - w) + 0.85 * w
        metal = metal * (1.0 - smoothstep(0.15, 0.45, w))    # soot is matte: no half-metal sheen
    if r["chips"] and edge is not None:
        near = np.clip(1.0 - edge / r["chip_width"], 0.0, 1.0)
        nb = fbm(P * 7.0, 2, 12)
        chip = (near * (0.5 + 0.9 * nb) > 1.0 - r["chips"] * 0.6).astype(np.float32)
        chip = np.maximum(chip, (vnoise(P * 9.0, 13) > 1.0 - r["chips"] * 0.08).astype(np.float32))
        bare = (vnoise(P * 23.0, 14) > 0.6).astype(np.float32) * chip
        col = mix(col, lin(r["chip_col"])[None, :], chip)
        col = mix(col, lin((120, 118, 115))[None, :], bare * 0.7)
        rough = rough * (1 - chip) + 0.5 * chip
        metal = np.maximum(metal, bare * 0.8 + chip * r["chip_metal"])
        height -= 0.0004 * chip
    return col, np.clip(rough, 0.05, 1.0), np.clip(metal, 0.0, 1.0), height


def recipe_of(set_id, swatch, z):
    """-> recipe name per texel (array) for this swatch on this set."""
    o = OVERRIDES.get((set_id, swatch), DEFAULTS.get(swatch, "concrete"))
    if isinstance(o, str):
        return np.full(len(z), o, object)
    out = np.empty(len(z), object)
    lo = -1e9
    for zmax, name in o:
        out[(z >= lo) & (z < zmax)] = name
        lo = zmax
    return out


# ---------------------------------------------------------------------------------------------------------
# images
# ---------------------------------------------------------------------------------------------------------
def write_png(path, img):
    """img: (h, w, 3) uint8 with row 0 = v 0 (bottom); PNG rows go top down. Up filter, zlib."""
    a = np.ascontiguousarray(img[::-1])
    h, w, _ = a.shape
    f = a.astype(np.int16)
    up = np.empty_like(a)
    up[0] = a[0]
    up[1:] = ((f[1:] - f[:-1]) % 256).astype(np.uint8)
    raw = np.concatenate([np.full((h, 1), 2, np.uint8), up.reshape(h, w * 3)], axis=1).tobytes()

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    data = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0)) \
        + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")
    tmp = path + ".tmp"
    with open(tmp, "wb") as fh:
        fh.write(data)
    os.replace(tmp, path)


def to_bytes(x, seed):
    """float 0..1 image -> uint8 with a triangular one-step dither."""
    rng = np.random.default_rng(seed)
    noise = (rng.random(x.shape, np.float32) - rng.random(x.shape, np.float32))
    return np.clip(np.round(x * 255.0 + noise), 0, 255).astype(np.uint8)


def extend(img, mask, iters):
    """Spread the charts' values `iters` texels into the empty texels around them, then fill the rest
    with the mean (so the small mips keep the set's colour)."""
    img = img.copy()
    m = mask.copy()
    mean = img[mask].mean(0)
    for _ in range(iters):
        acc = np.zeros_like(img)
        cnt = np.zeros(m.shape, np.float32)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            sm = np.roll(m, (dy, dx), (0, 1))
            acc += np.roll(img, (dy, dx), (0, 1)) * sm[..., None]
            cnt += sm
        new = (~m) & (cnt > 0)
        if not new.any():
            break
        img[new] = acc[new] / cnt[new][:, None]
        m |= new
    img[~m] = mean
    return img


def down2(x, mask):
    """2x2 masked average of (h, w, c) -> (h/2, w/2, c), and the half-size mask."""
    h, w = mask.shape
    m = mask.reshape(h // 2, 2, w // 2, 2).astype(np.float32)
    s = (x * mask[..., None]).reshape(h // 2, 2, w // 2, 2, -1).sum((1, 3))
    c = m.sum((1, 3))
    return s / np.maximum(c, 1)[..., None], c > 0


def up2(x):
    y = np.repeat(np.repeat(x, 2, 0), 2, 1)
    # a 3x3 box blur smooths the blocks (occlusion is low-frequency)
    acc = np.zeros_like(y)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            acc += np.roll(y, (dy, dx), (0, 1))
    return acc / 9.0


# ---------------------------------------------------------------------------------------------------------
def bake_ao(me, mw, size, distance, samples):
    sc = bpy.context.scene
    sc.render.engine = 'CYCLES'
    sc.cycles.device = 'CPU'
    sc.cycles.samples = samples
    if sc.world is None:
        sc.world = bpy.data.worlds.new("World")
    sc.world.light_settings.distance = distance
    m = me.copy()
    img = bpy.data.images.new("_sb_ao", size, size, alpha=False, float_buffer=True)
    img.colorspace_settings.name = 'Non-Color'
    mat = bpy.data.materials.new("_sb_ao")
    mat.use_nodes = True
    tex = mat.node_tree.nodes.new('ShaderNodeTexImage')
    tex.image = img
    mat.node_tree.nodes.active = tex
    m.materials.clear()
    m.materials.append(mat)
    for p in m.polygons:
        p.material_index = 0
    ob = bpy.data.objects.new("_sb_ao", m)
    sc.collection.objects.link(ob)
    ob.matrix_world = mw
    keep = {o.name: o.hide_render for o in sc.objects}
    for o in sc.objects:
        o.hide_render = o is not ob
        o.select_set(o is ob)
    bpy.context.view_layer.objects.active = ob
    bk = sc.render.bake
    bk.margin = max(2, size // 128)
    bk.margin_type = 'EXTEND'
    bk.use_clear = True
    bk.target = 'IMAGE_TEXTURES'
    bpy.ops.object.bake(type='AO')
    px = np.empty(size * size * 4, np.float32)
    img.pixels.foreach_get(px)
    ao = px.reshape(size, size, 4)[..., 0].copy()
    for o in sc.objects:
        if o.name in keep:
            o.hide_render = keep[o.name]
    bpy.data.objects.remove(ob)
    bpy.data.meshes.remove(m)
    bpy.data.materials.remove(mat)
    bpy.data.images.remove(img)
    return ao


def source(set_id):
    """-> (object, stem): the first object showing the subpart's mesh, and its stem (part or static)."""
    o = sb_uv.bake_source(bpy.data.objects, sb.SUB, set_id)
    if o is None:
        return None, None
    r = o
    while r is not None and "ksa_part" not in r and "ksa_static" not in r:
        r = r.parent
    if r is None:
        return o, None
    return o, (r.get("ksa_part") or r.get("ksa_static")).split("_Prefab_")[0]


def paths(stem, set_id):
    base = os.path.join(TEXTURES, f"{stem}_{set_id}")
    return {k: f"{base}_{k}.png" for k in ("Diffuse", "Normal", "PBR")}, base + "_Bake.json"


def bake_set(set_id, size, force=False, samples=32):
    obj, stem = source(set_id)
    if obj is None or stem is None:
        print(f"[bake] {set_id}: no object (or no part/static root)")
        return False
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
    info = sb_uv.unwrap(me, size)
    pngs, side = paths(stem, set_id)
    # what the images depend on besides the UVs and the recipes: where the source stands (the recipes shade
    # at world points) and the occlusion bake's settings
    key = {"xform": sb_uv.xform_hash(obj.matrix_world), "ao_distance": AO_DISTANCE.get(set_id, AO_DEFAULT),
           "samples": samples}
    if not force and all(os.path.exists(p) for p in pngs.values()) and os.path.exists(side):
        with open(side, encoding="utf-8") as f:
            old = json.load(f)
        stale = [k for k, v in (("uv_hash", info["uv_hash"]), ("recipe_version", RECIPE_VERSION), *key.items())
                 if old.get(k) != v]
        if not stale:
            print(f"[bake] {stem}_{set_id}: up to date")
            bpy.data.meshes.remove(me)
            return True
        print(f"[bake] {stem}_{set_id}: stale ({', '.join(stale)})")
    t0 = time.time()
    half = size // 2
    mw = obj.matrix_world.copy()
    rot = np.array(mw.to_3x3(), np.float64)
    faces = sb_uv.face_data(me)
    swatches = [m.get("ksa_swatch") if m is not None else None for m in me.materials]
    ao = bake_ao(me, mw, half, AO_DISTANCE.get(set_id, AO_DEFAULT), samples)
    t_ao = time.time() - t0

    fid, P, edge_px = sb_uv.rasterize(faces, size, convex_width=8.0)
    mask = fid >= 0
    Y, X = np.nonzero(mask)
    F = fid[Y, X]
    Pl = P[Y, X].astype(np.float64)
    Pw = (Pl @ rot.T + np.array(mw.translation)).astype(np.float32)
    fn = np.array([f["n"] for f in faces], np.float64) @ rot.T
    fn /= np.maximum(np.linalg.norm(fn, axis=1), 1e-9)[:, None]
    Nw = fn[F].astype(np.float32)
    edge = (edge_px[Y, X] / info["density"]).astype(np.float32)
    texel = 2.0 / info["density"]                        # m per half-size (Normal) texel
    fsw = np.array([swatches[f["mat"]] if f["mat"] < len(swatches) else None for f in faces], object)
    names = np.empty(len(F), object)
    for sw in sorted({s for s in fsw if s is not None} | ({None} if None in set(fsw) else set()), key=str):
        sel = fsw[F] == sw
        names[sel] = recipe_of(set_id, sw, Pw[sel, 2])
    col = np.zeros((len(F), 3), np.float32)
    rough = np.zeros(len(F), np.float32)
    metal = np.zeros(len(F), np.float32)
    height = np.zeros(len(F), np.float32)
    used = {}
    for name in sorted(set(names)):
        sel = names == name
        used[name] = int(sel.sum())
        c, r_, m_, h_ = shade(RECIPES[name], Pw[sel], Nw[sel], edge[sel], texel)
        col[sel], rough[sel], metal[sel], height[sel] = c, r_, m_, h_

    # occlusion: full size for the colour, half for PBR
    ao_full = up2(ao[..., None])[..., 0] if size == 2 * half else ao
    ao_t = np.clip(ao_full[Y, X], 0, 1)
    col *= (1.0 - AO_IN_COLOUR * (1.0 - ao_t))[:, None]

    full = np.zeros((size, size, 3), np.float32)
    full[Y, X] = srgb(col)
    margin = max(4, size // 128)
    diffuse = extend(full, mask, margin)

    # half size: roughness, metallic, height (masked 2x2 averages), chart ids for the normal's gradient
    data = np.zeros((size, size, 3), np.float32)
    data[Y, X, 0] = rough
    data[Y, X, 1] = metal
    data[Y, X, 2] = height
    hdata, hmask = down2(data, mask)
    charts = np.array([f["chart"] for f in faces], np.int64)
    cid = np.where(mask, charts[np.maximum(fid, 0)], -1)
    hcid = cid.reshape(half, 2, half, 2).max((1, 3))
    hcid[~hmask] = -1
    h = hdata[..., 2]

    def grad(axis):
        fwd = np.roll(h, -1, axis)
        bwd = np.roll(h, 1, axis)
        cf = np.roll(hcid, -1, axis) == hcid
        cb = np.roll(hcid, 1, axis) == hcid
        g = np.where(cf & cb, (fwd - bwd) / 2, np.where(cf, fwd - h, np.where(cb, h - bwd, 0.0)))
        return g / texel
    gx = grad(1) * NORMAL_GAIN
    gy = grad(0) * NORMAL_GAIN
    nrm = np.stack([-gx, -gy, np.ones_like(gx)], -1)
    nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
    tilt = np.degrees(np.arccos(np.clip(nrm[..., 2][hmask], -1, 1)))
    tilt995 = float(np.percentile(tilt, 99.5)) if tilt.size else 0.0
    flat = tilt995 < FLAT_TILT
    if flat:
        nrm_bytes = np.tile(np.array([128, 128, 255], np.uint8), (FLAT_SIZE, FLAT_SIZE, 1))
    else:
        nrm_bytes = to_bytes(extend(nrm * 0.5 + 0.5, hmask, max(2, margin // 2)), 2)
    pbr = np.stack([np.maximum(ao, AO_FLOOR), hdata[..., 0], hdata[..., 1]], -1)
    pbr = extend(pbr, hmask, max(2, margin // 2))

    os.makedirs(TEXTURES, exist_ok=True)
    write_png(pngs["Diffuse"], to_bytes(diffuse, 1))
    write_png(pngs["Normal"], nrm_bytes)
    write_png(pngs["PBR"], to_bytes(pbr, 3))
    with open(side, "w", encoding="utf-8") as f:
        json.dump({"uv_hash": info["uv_hash"], "size": size, "normal_size": FLAT_SIZE if flat else half,
                   "normal_flat": flat, "normal_tilt995": round(tilt995, 2),
                   "density": round(info["density"], 3), "charts": info["charts"], "fill": round(info["fill"], 3),
                   "recipe_version": RECIPE_VERSION, **key, "recipes": used, "source": obj.name,
                   "blender": bpy.app.version_string}, f, indent=2)
        f.write("\n")
    bpy.data.meshes.remove(me)
    print(f"[bake] {stem}_{set_id}: {size}/{half} px, {info['density']:.1f} px/m, {info['charts']} charts, "
          f"normal {'flat ' + str(FLAT_SIZE) if flat else half} (tilt99.5 {tilt995:.1f} deg), "
          f"recipes {used}, AO {t_ao:.0f} s, total {time.time() - t0:.0f} s")
    return True


def main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    force = "--force" in argv
    only = argv[argv.index("--only") + 1].split(",") if "--only" in argv else None
    scale = float(argv[argv.index("--scale") + 1]) if "--scale" in argv else 1.0
    samples = int(argv[argv.index("--samples") + 1]) if "--samples" in argv else 32
    ok = True
    for set_id, size in sb_uv.SETS.items():
        if only and set_id not in only:
            continue
        ok &= bake_set(set_id, max(64, int(size * scale)), force, samples)
    sys.exit(0 if ok else 1)


if __name__ == "__main__" and bpy.app.background:
    main()
