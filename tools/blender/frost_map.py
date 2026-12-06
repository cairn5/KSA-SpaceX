"""The Body's thin-film map (model/textures/KSAStarship_Body_TFI.png): what lets the game frost the tanks.

KSA frosts a part's PartModelDynamic subparts when its tanks are full and cold (FxTemperature), but only
where its material's thin-film map says: R thin-film thickness (heat tint), G heat gradient, B frost
gradient. As the part gets colder the frost spreads from the highest B down (grooves first). tools/Bundle
gives a set with a _TFI map a ThinFilm texture and draws its subparts as PartModelDynamic, so only the
Body frosts (the Nose has no map: it never does).

Here: R = G = 0 (no heat tint); B over the tank section of the hull: 1 just above the aft dome (frosts
first, like the real ship from the bottom up), easing to FROST_TOP at the top of the tank, nothing on the
engine-bay skirt below it, the forward dome above it, or the strips the trunking and the greebles' colour
swatches use. A little low-frequency breakup so the frost front isn't a ruler line.

The Super Heavy's tank (BoosterTank, booster_steel.py) gets one the same way: its barrel from the bottom up,
nothing on its forward dome.

Run inside Blender with the ship open (it reads the shell's UV layout; nothing in the .blend changes):
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/frost_map.py").read(), ns)
    ns["build"]()                     # or ns["build"](set_name="BoosterTank")
"""
import os

import bpy
import numpy as np

SIZE = 1024
SKIN_RADIUS = 4.4          # outer skin vertices are at ~4.495; the skirt's inner wall at 4.35
HULL_U = 0.84              # the hull's U range (0 .. this); beyond it: other strips, no frost
TANK_BOTTOM = -11.4        # ship x: the aft dome (below it the engine bay skirt)
TANK_TOP = 15.6            # ship x: the top of the main tank's barrel
FROST_TOP = 0.45           # frost gradient at the top of the tank (1 at the bottom)
RAMP = 0.5                 # m: the gradient comes in / goes out over this at each end
BREAKUP = 0.12             # +- of the gradient, in patches ~1 m
# set -> (its shell, frosted ship x from, to, the hull's U range): the booster's barrel runs the whole of
# its UV round (booster_steel.py's layout), from its foot to the top of the barrel under the forward dome
SETS = {"Body": ("Body shell", TANK_BOTTOM, TANK_TOP, HULL_U),
        "BoosterTank": ("Booster tank shell", -88.628, -20.345, 1.0)}


def _value_noise(shape, cells, rng):
    """Smooth noise in 0..1: a coarse random grid, cosine-interpolated up to `shape`."""
    gy, gx = cells
    grid = rng.random((gy + 2, gx + 2))
    ys = np.linspace(0, gy, shape[0], endpoint=False); xs = np.linspace(0, gx, shape[1], endpoint=False)
    y0 = ys.astype(int); x0 = xs.astype(int)
    fy = (1 - np.cos((ys - y0) * np.pi)) / 2; fx = (1 - np.cos((xs - x0) * np.pi)) / 2
    a = grid[y0][:, x0]; b = grid[y0][:, x0 + 1]; c = grid[y0 + 1][:, x0]; d = grid[y0 + 1][:, x0 + 1]
    top = a + (b - a) * fx[None, :]; bot = c + (d - c) * fx[None, :]
    return top + (bot - top) * fy[:, None]


def _v_to_x(source="Body shell"):
    """The hull's V -> ship x along the outer skin, fitted from the shell itself (V is linear in x
    there: the revolve lays V along the profile)."""
    sh = bpy.data.objects[source].evaluated_get(bpy.context.evaluated_depsgraph_get())
    me = sh.data
    mw = sh.matrix_world                                 # ship frame (the Body shell's own is the ship's)
    uv = me.attributes["UVMap"]
    vs, xs = [], []
    for poly in me.polygons:
        if abs(poly.normal.x) > 0.3:                   # the barrel's own faces (not the caps or the skirt floor)
            continue
        corners = [(mw @ me.vertices[me.loops[li].vertex_index].co, uv.data[li].vector[1]) for li in poly.loop_indices]
        if all((co.y * co.y + co.z * co.z) ** 0.5 > SKIN_RADIUS for co, _ in corners):
            for co, vv in corners:
                vs.append(vv); xs.append(co.x)
    k, c = np.polyfit(vs, xs, 1)
    resid = float(np.abs(np.polyval((k, c), vs) - np.array(xs)).max())
    return (k, c), (min(vs), max(vs)), resid


def build(path=None, set_name="Body"):
    source, tank_bottom, tank_top, hull_u = SETS[set_name]
    (k, c), (vmin, vmax), resid = _v_to_x(source)
    assert resid < 0.05, f"the hull's V isn't linear in x along the skin (worst {resid:.3f} m)"
    u = (np.arange(SIZE) + 0.5) / SIZE
    v = 1.0 - (np.arange(SIZE) + 0.5) / SIZE                  # image rows top-down; UV v bottom-up
    x = k * v + c                                              # ship x of each row (on the skin)
    t = np.clip((x - tank_bottom) / (tank_top - tank_bottom), 0.0, 1.0)
    grad = 1.0 + (FROST_TOP - 1.0) * t
    fade = np.clip((x - tank_bottom) / RAMP, 0, 1) * np.clip((tank_top - x) / RAMP, 0, 1)
    skin = (v >= vmin) & (v <= vmax)
    rows = grad * fade * skin
    rng = np.random.default_rng(7)
    noise = _value_noise((SIZE, SIZE), (34, 28), rng)          # ~1 m patches round and along
    b = rows[:, None] * (1.0 + BREAKUP * (2 * noise - 1))
    b[:, u > hull_u] = 0.0
    b = np.clip(b, 0, 1)
    img = np.zeros((SIZE, SIZE, 3), np.uint8)
    img[..., 2] = (b * 255 + 0.5).astype(np.uint8)
    path = path or bpy.path.abspath(f"//textures/KSAStarship_{set_name}_TFI.png")
    im = bpy.data.images.new("_frost_map", SIZE, SIZE, alpha=False)
    im.colorspace_settings.name = 'Non-Color'                  # first: changing it later resets the pixels
    px = np.ones((SIZE, SIZE, 4), np.float32)
    px[..., :3] = img[::-1] / 255.0                            # Blender pixels run bottom-up
    im.pixels.foreach_set(px.ravel())
    im.filepath_raw = path; im.file_format = 'PNG'; im.save()
    bpy.data.images.remove(im)
    return {"file": os.path.basename(path), "v_to_x": (round(k, 4), round(c, 4)), "skin_v": (round(vmin, 4), round(vmax, 4)),
            "fit_error_m": round(resid, 4), "frost_rows": int((rows > 0).sum())}
