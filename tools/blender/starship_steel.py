"""Procedural Starship stainless-steel skin (shader node group + material).

Run inside Blender (Text editor or the MCP), e.g.
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/starship_steel.py").read(), ns)
    ns["build_group"](); ns["setup_material"]("Cylinder")

The group works in object space on a Z-up cylinder centred on the origin. Its
"Size" input is driven from the object's scale so every length is in metres;
our ship is 9 m across (true 4.5 m radius), so a unit cylinder scaled 4.5 matches.

Height (m) goes to a Displacement node (World space, midlevel 0) on the material
output, with the material set to Bump Only, so no extra geometry is needed.

Layers
  * Grid: welded barrel rings (every Ring Height) and internal stringers
    (Stringers around), each a soft Gaussian dip. Each line gets its own
    strength and fades in and out along its length; none vanish entirely.
  * Spot welds: a faint line of dimples down every stringer.
  * Large-scale unevenness: low-detail 3D noise, waves over several panels.
  * Segment variants: the skin is cut into tiles (Tile Bays stringer bays x one
    ring). Most are plain; a few carry a greeble: a doubler plate with a
    fastener border, an access hatch, or a column of repeating bracket pads.
    Whole rings can also carry a fastener band (an internal frame).
  * Ring grime: oxidation/dirt along the ring welds, mostly below the weld,
    strongly random per weld (Ring Grime Bias: a few welds are filthy).
  * Streaks: stains running down from spot welds and from grimy ring welds.
  * Per-ring and per-sheet tint, vertical roll streaks in roughness.
"""
import math

import bpy

GROUP = "KSA Starship Steel"
MATERIAL = "Starship Steel"

F, V, C = 'NodeSocketFloat', 'NodeSocketVector', 'NodeSocketColor'

INPUTS = [  # (panel, name, type, default, min, max, description)
    (None, "Size", V, (1, 1, 1), None, None, "Object space to metres (driven from the object's scale)"),
    ("Grid", "Ring Height", F, 1.83, 0.05, 100, "Height of each welded barrel ring (m)"),
    ("Grid", "Stringers", F, 72, 1, 2000, "Internal stringers around the circumference (whole number)"),
    ("Grid", "Ring Groove Width", F, 0.09, 0, 1, "Soft width of the ring weld indentation (m)"),
    ("Grid", "Ring Groove Depth", F, 0.003, 0, 0.1, "Deepest ring weld indentation (m)"),
    ("Grid", "Stringer Groove Width", F, 0.07, 0, 1, "Soft width of the stringer indentation (m)"),
    ("Grid", "Stringer Groove Depth", F, 0.0015, 0, 0.1, "Deepest stringer indentation (m)"),
    ("Grid", "Groove Variation", F, 0.7, 0, 1, "How much grid lines differ from each other (0 = all equal)"),
    ("Grid", "Groove Along Variation", F, 0.6, 0, 1, "How much a line fades in and out along its length"),
    ("Grid", "Pillow", F, 0.0, 0, 0.1, "Optional bulge of each panel between grid lines (m)"),
    ("Spot Welds", "Weld Pitch", F, 0.05, 0.005, 1, "Spacing of spot welds down a stringer (m)"),
    ("Spot Welds", "Weld Radius", F, 0.006, 0.001, 0.05, "(m)"),
    ("Spot Welds", "Weld Depth", F, 0.00015, 0, 0.005, "Dimple depth (m); keep faint"),
    ("Unevenness", "Unevenness", F, 0.02, 0, 0.3, "Amplitude of large-scale skin waviness (m)"),
    ("Unevenness", "Unevenness Scale", F, 0.22, 0, 10, "Noise frequency per metre (0.22 = waves over several panels)"),
    ("Unevenness", "Unevenness Detail", F, 0.8, 0, 15, "Noise octaves; keep low or every panel ripples"),
    ("Unevenness", "Dents", F, 0.0, 0, 2, "Optional smaller dents, as a fraction of Unevenness"),
    ("Segments", "Tile Bays", F, 4, 1, 100, "Stringer bays per tile; should divide Stringers"),
    ("Segments", "Doubler Chance", F, 0.06, 0, 1, "Tiles with a doubler plate"),
    ("Segments", "Hatch Chance", F, 0.03, 0, 1, "Tiles with an access hatch"),
    ("Segments", "Pad Column Chance", F, 0.07, 0, 1, "Tiles with a column of bracket pads"),
    ("Segments", "Frame Band Chance", F, 0.15, 0, 1, "Rings with a fastener band (internal frame)"),
    ("Segments", "Band Fasteners per Bay", F, 8, 1, 100, "Whole number"),
    ("Segments", "Fastener Radius", F, 0.007, 0.001, 0.05, "(m)"),
    ("Segments", "Fastener Depth", F, 0.0004, 0, 0.01, "Recess depth (m)"),
    ("Segments", "Plate Thickness", F, 0.0012, 0, 0.02, "Doubler plate / pad thickness (m)"),
    ("Segments", "Greeble Dirt", F, 0.5, 0, 1, "Dirt in fastener recesses (random per tile)"),
    ("Ring Grime", "Ring Grime", F, 1.6, 0, 3, "Grime on the dirtiest ring welds (clamped to 1)"),
    ("Ring Grime", "Ring Grime Bias", F, 2.5, 0.1, 20, "Higher = fewer welds carry heavy grime"),
    ("Ring Grime", "Grime Width Above", F, 0.05, 0, 1, "Band width above the weld (m)"),
    ("Ring Grime", "Grime Width Below", F, 0.25, 0, 2, "Band width below the weld (m)"),
    ("Ring Grime", "Oxidation Color", C, (0.07, 0.04, 0.02, 1), None, None, "Heat tint / oxidation"),
    ("Dirt", "Groove Dirt", F, 0.3, 0, 1, "Grime along the stringer seams"),
    ("Streaks", "Streak Chance", F, 0.1, 0, 1, "Chance a stretch of stringer leaks a streak"),
    ("Streaks", "Ring Streak Chance", F, 0.35, 0, 1, "Chance a spot on a ring weld leaks (x that weld's grime)"),
    ("Streaks", "Streak Length", F, 1.2, 0, 5, "Typical streak length (m); capped near Ring Height"),
    ("Streaks", "Streak Width", F, 0.03, 0.001, 0.5, "Width at the source (m); widens downwards"),
    ("Streaks", "Streak Opacity", F, 0.7, 0, 1, "Strongest a streak gets"),
    ("Streaks", "Streak Color", C, (0.18, 0.13, 0.08, 1), None, None, "Stain colour"),
    ("Surface", "Steel Color", C, (0.62, 0.62, 0.60, 1), None, None, "Clean steel"),
    ("Surface", "Ring Tint Random", F, 0.08, 0, 0.5, "Brightness variation between rings / sheets"),
    ("Surface", "Roughness", F, 0.28, 0, 1, "Clean steel roughness"),
    ("Surface", "Roughness Streaks", F, 0.03, 0, 0.5, "Vertical roll streaks"),
    ("Surface", "Dirt Color", C, (0.10, 0.08, 0.06, 1), None, None, "Grime"),
    ("Surface", "Dirt Roughness", F, 0.9, 0, 1, "Roughness where dirt is thick"),
]
OUTPUTS = [("Base Color", C), ("Metallic", F), ("Roughness", F), ("Specular", F), ("Height", F),
           ("Dirt", F), ("Ring Grime", F), ("Streaks", F), ("Variant", F), ("Panel Random", F)]
STREAK_CELLS_PER_RING = 4  # streak sources down a stringer: one possible source per quarter ring
STREAK_REACH = 4  # source cells above a point that can stain it (4 x 0.46 m = 1.8 m)


def build_group():
    ng = bpy.data.node_groups.get(GROUP) or bpy.data.node_groups.new(GROUP, 'ShaderNodeTree')
    ng.nodes.clear()
    ng.interface.clear()
    ng.description = "Procedural Starship stainless skin for a Z-up cylinder (see tools/blender/starship_steel.py)"
    N, L, I = ng.nodes, ng.links, ng.interface

    for name, typ in OUTPUTS:
        I.new_socket(name, in_out='OUTPUT', socket_type=typ)
    panels = {}
    for pnl, name, typ, default, mn, mx, desc in INPUTS:
        parent = None
        if pnl:
            parent = panels.get(pnl) or panels.setdefault(pnl, I.new_panel(pnl))
        s = I.new_socket(name, description=desc, in_out='INPUT', socket_type=typ, parent=parent)
        s.default_value = default
        if mn is not None:
            s.min_value, s.max_value = mn, mx

    # ---------------- helpers ----------------
    sec = {"cur": None}
    secmap, gins = {}, {}

    def new(t, **props):
        n = N.new(t)
        for k, v in props.items():
            setattr(n, k, v)
        secmap[n.name] = sec["cur"]
        return n

    def G(name):
        if sec["cur"] not in gins:
            gins[sec["cur"]] = new('NodeGroupInput')
        return gins[sec["cur"]].outputs[name]

    def link(a, s):
        if isinstance(a, (int, float, tuple)):
            s.default_value = a
        else:
            L.new(a, s)

    def M(op, a, b=None, c=None, label=None):
        n = new('ShaderNodeMath', operation=op)
        if label:
            n.label = label
        link(a, n.inputs[0])
        if b is not None:
            link(b, n.inputs[1])
        if c is not None:
            link(c, n.inputs[2])
        return n.outputs[0]

    def add(a, b): return M('ADD', a, b)
    def sub(a, b): return M('SUBTRACT', a, b)
    def mul(a, b): return M('MULTIPLY', a, b)
    def div(a, b): return M('DIVIDE', a, b)
    def madd(a, b, c): return M('MULTIPLY_ADD', a, b, c)
    def mx(a, b): return M('MAXIMUM', a, b)
    def mn(a, b): return M('MINIMUM', a, b)
    def lt(a, b): return M('LESS_THAN', a, b)
    def sq(a): return mul(a, a)
    def absv(a): return M('ABSOLUTE', a)
    def rand_pm(a): return madd(a, 2.0, -1.0)  # 0..1 -> -1..1
    def signed_off(t): return sub(M('FRACT', add(t, 0.5)), 0.5)  # offset from nearest integer
    def gauss(dist, width): return M('EXPONENT', mul(sq(div(dist, width)), -1.0))  # soft, no edge or crease
    def length2(a, b): return M('SQRT', add(sq(a), sq(b)))

    def lbl(sock, text):
        sock.node.label = text
        return sock

    def xyz(a, b, c):
        n = new('ShaderNodeCombineXYZ')
        for i, v in enumerate((a, b, c)):
            link(v, n.inputs[i])
        return n.outputs[0]

    def vmul(a, b):
        n = new('ShaderNodeVectorMath', operation='MULTIPLY')
        link(a, n.inputs[0]); link(b, n.inputs[1])
        return n.outputs[0]

    def vadd(a, b):
        n = new('ShaderNodeVectorMath', operation='ADD')
        link(a, n.inputs[0]); link(b, n.inputs[1])
        return n.outputs[0]

    def smooth(v, f0, f1, t0=0.0, t1=1.0, label=None):
        n = new('ShaderNodeMapRange', interpolation_type='SMOOTHSTEP', clamp=True)
        if label:
            n.label = label
        for i, a in enumerate((v, f0, f1, t0, t1)):
            link(a, n.inputs[i])
        return n.outputs[0]

    def white(vec, label):
        n = new('ShaderNodeTexWhiteNoise', noise_dimensions='3D', label=label)
        link(vec, n.inputs['Vector'])
        return n

    def rgb(col):
        n = new('ShaderNodeSeparateColor')
        link(col, n.inputs[0])
        return n.outputs

    def noise(vec, scale, detail, rough, label):
        n = new('ShaderNodeTexNoise', noise_dimensions='3D', label=label)
        link(vec, n.inputs['Vector']); link(scale, n.inputs['Scale'])
        n.inputs['Detail'].default_value = detail
        n.inputs['Roughness'].default_value = rough
        return n.outputs['Fac']

    def rrect(px, py, hx, hy, rc):
        """Signed distance to a rounded rectangle (half sizes hx, hy, corner radius rc); < 0 inside."""
        qx = add(sub(absv(px), hx), rc)
        qy = add(sub(absv(py), hy), rc)
        outside = length2(mx(qx, 0.0), mx(qy, 0.0))
        inside = mn(mx(qx, qy), 0.0)
        return sub(add(outside, inside), rc)

    def grid_axis(p, n, step):
        """Offset from the nearest of n points spaced step, centred on 0 (clamped to the end points)."""
        half = mul(sub(n, 1.0), 0.5)
        i = mn(mx(M('ROUND', add(div(p, step), half)), 0.0), sub(n, 1.0))
        return sub(p, mul(sub(i, half), step)), i

    def fastener_border(px, py, hx, hy, pitch):
        """Recess field for fasteners round the border of a rectangle (half sizes hx, hy)."""
        nx = add(M('ROUND', div(mul(hx, 2.0), pitch)), 1.0)
        ny = add(M('ROUND', div(mul(hy, 2.0), pitch)), 1.0)
        dx, ix = grid_axis(px, nx, div(mul(hx, 2.0), sub(nx, 1.0)))
        dy, iy = grid_axis(py, ny, div(mul(hy, 2.0), sub(ny, 1.0)))
        edge = mx(mx(lt(ix, 0.5), M('GREATER_THAN', ix, sub(nx, 1.5))),
                  mx(lt(iy, 0.5), M('GREATER_THAN', iy, sub(ny, 1.5))))
        return mul(gauss(length2(dx, dy), G("Fastener Radius")), edge)

    # ---------------- coordinates ----------------
    sec["cur"] = "Coordinates (metres, cylindrical)"
    tc = new('ShaderNodeTexCoord')
    P = vmul(tc.outputs['Object'], G("Size"))
    sp = new('ShaderNodeSeparateXYZ'); L.new(P, sp.inputs[0])
    x, y, z = sp.outputs
    R = M('SQRT', add(sq(x), sq(y)), label="radius")
    ang = M('ARCTAN2', y, x, label="angle")
    s = lbl(mul(add(ang, math.pi), div(G("Stringers"), 2 * math.pi)), "s: stringer coord")
    bayW = lbl(div(mul(R, 2 * math.pi), G("Stringers")), "bay width m")
    r = lbl(div(z, G("Ring Height")), "r: ring coord")
    es, er = signed_off(s), signed_off(r)
    iR = M('FLOOR', r, label="ring index")

    # ---------------- grid grooves ----------------
    sec["cur"] = "Grid indentations"
    dS = lbl(mul(absv(es), bayW), "dist to stringer m")
    dR = lbl(mul(absv(er), G("Ring Height")), "dist to ring m")

    def strength(line_id, seed, label):
        """Per-line strength (Groove Variation) times a slow fade along the line (Groove Along Variation)."""
        rnd = white(xyz(line_id, seed, 9.0), label + " random").outputs['Value']
        per_line = madd(rnd, G("Groove Variation"), sub(1.0, G("Groove Variation")))
        along = noise(vadd(P, (seed * 31.0, 0.0, 0.0)), 0.5, 1.0, 0.5, label + " along")
        fade = smooth(along, 0.3, 0.7, sub(1.0, G("Groove Along Variation")), 1.0)
        # never fully gone: every line stays visible, some much more than others
        return lbl(mx(mul(per_line, fade), 0.15), label + " strength")

    lineS = M('FLOORED_MODULO', M('FLOOR', add(s, 0.5)), G("Stringers"), label="nearest stringer")
    lineR = M('FLOOR', add(r, 0.5), label="nearest ring weld")
    strS = strength(lineS, 1.0, "stringer")
    gS = mul(gauss(dS, G("Stringer Groove Width")), strS)
    gR = mul(gauss(dR, G("Ring Groove Width")), strength(lineR, 2.0, "ring"))
    groove = lbl(add(mul(gS, G("Stringer Groove Depth")), mul(gR, G("Ring Groove Depth"))), "groove depth")
    iS = M('FLOOR', s)
    pan = white(xyz(iS, iR, 3.0), "panel random").outputs['Value']
    # sin^2 meets the grid line flat, so pillowing adds no crease
    pil = mul(sq(M('SINE', mul(M('FRACT', s), math.pi))), sq(M('SINE', mul(M('FRACT', r), math.pi))))
    pillow = lbl(mul(pil, mul(G("Pillow"), madd(pan, 1.0, 0.5))), "pillow")

    # ---------------- spot welds ----------------
    sec["cur"] = "Spot welds down the stringers"
    nW = M('ROUND', div(G("Ring Height"), G("Weld Pitch")))  # whole number per ring: no seam at the welds
    wv = mul(r, nW)
    wdv = mul(sub(M('FRACT', wv), 0.5), div(G("Ring Height"), nW))
    welds = lbl(mul(mul(gauss(length2(mul(es, bayW), wdv), G("Weld Radius")), G("Weld Depth")),
                    madd(strS, 0.6, 0.4)), "spot weld depth")

    # ---------------- unevenness ----------------
    sec["cur"] = "Large-scale unevenness"
    n1 = noise(P, G("Unevenness Scale"), 0.0, 0.45, "large waviness")
    L.new(G("Unevenness Detail"), n1.node.inputs['Detail'])
    n2 = noise(P, mul(G("Unevenness Scale"), 9.0), 2.0, 0.5, "dents")
    unev = lbl(mul(add(rand_pm(n1), mul(rand_pm(n2), G("Dents"))), G("Unevenness")), "unevenness m")

    # ---------------- segment variants ----------------
    sec["cur"] = "Segment variants (tiles)"
    tS = div(s, G("Tile Bays"))
    tile = M('FLOOR', tS, label="tile index")
    tileW = mul(bayW, G("Tile Bays"))
    px = lbl(mul(sub(M('FRACT', tS), 0.5), tileW), "tile x m")
    py = lbl(mul(sub(M('FRACT', r), 0.5), G("Ring Height")), "tile y m")
    pick = white(xyz(tile, iR, 41.0), "variant pick").outputs['Value']
    a = rgb(white(xyz(tile, iR, 43.0), "tile random A").outputs['Color'])
    b = rgb(white(xyz(tile, iR, 47.0), "tile random B").outputs['Color'])
    c1 = G("Doubler Chance")
    c2 = add(c1, G("Hatch Chance"))
    c3 = add(c2, G("Pad Column Chance"))
    isD = lbl(lt(pick, c1), "doubler?")
    isH = lbl(sub(lt(pick, c2), isD), "hatch?")
    isP = lbl(sub(lt(pick, c3), lt(pick, c2)), "pads?")
    variant = lbl(add(add(isD, mul(isH, 2.0)), mul(isP, 3.0)), "variant 0-3")

    sec["cur"] = "Doubler plate"
    hx = madd(a[0], 0.25, 0.15); hy = madd(a[1], 0.30, 0.12)
    qx = sub(px, mul(rand_pm(a[2]), 0.15)); qy = sub(py, mul(rand_pm(b[0]), 0.2))
    plate = smooth(rrect(qx, qy, hx, hy, 0.02), 0.003, -0.003, label="plate")
    dblF = fastener_border(qx, qy, sub(hx, 0.025), sub(hy, 0.025), 0.05)
    dblH = lbl(mul(sub(mul(plate, G("Plate Thickness")), mul(dblF, G("Fastener Depth"))), isD), "doubler height")
    dblDirt = mul(dblF, isD)

    sec["cur"] = "Access hatch"
    hx = madd(a[0], 0.12, 0.18); hy = madd(a[1], 0.15, 0.2)
    qx = sub(px, mul(rand_pm(a[2]), 0.2)); qy = sub(py, mul(rand_pm(b[0]), 0.2))
    outline = gauss(rrect(qx, qy, hx, hy, 0.05), 0.004)
    hatF = fastener_border(qx, qy, sub(hx, 0.025), sub(hy, 0.025), 0.06)
    hatH = lbl(mul(add(mul(outline, 0.0008), mul(hatF, G("Fastener Depth"))), mul(isH, -1.0)), "hatch height")
    hatDirt = mul(add(hatF, mul(outline, 0.5)), isH)

    sec["cur"] = "Bracket pad column"
    period = madd(a[1], 0.2, 0.25)
    qx = sub(px, mul(rand_pm(a[0]), 0.4))
    qy = mul(sub(M('FRACT', div(py, period)), 0.5), period)
    pad = smooth(rrect(qx, qy, 0.035, 0.03, 0.008), 0.002, -0.002, label="pad")
    dx, _ = grid_axis(qx, 2.0, 0.04)
    dy, _ = grid_axis(qy, 2.0, 0.03)
    padF = gauss(length2(dx, dy), G("Fastener Radius"))
    padH = lbl(mul(sub(mul(pad, mul(G("Plate Thickness"), 0.7)), mul(padF, G("Fastener Depth"))), isP), "pad height")
    padDirt = mul(padF, isP)

    sec["cur"] = "Frame band (whole ring)"
    wr = rgb(white(xyz(iR, 0.0, 53.0), "ring variant").outputs['Color'])
    isF = lbl(lt(wr[0], G("Frame Band Chance")), "frame band?")
    bandY = mul(rand_pm(wr[1]), 0.5)
    fdy = sub(absv(sub(py, bandY)), 0.02)  # two rows, 4 cm apart
    fdx = mul(sub(M('FRACT', mul(s, G("Band Fasteners per Bay"))), 0.5), div(bayW, G("Band Fasteners per Bay")))
    bandF = mul(gauss(length2(fdx, fdy), G("Fastener Radius")), isF)
    bandH = lbl(mul(bandF, mul(G("Fastener Depth"), -1.0)), "band height")

    sec["cur"] = "Greebles combined"
    greebleH = lbl(add(add(dblH, hatH), add(padH, bandH)), "greeble height")
    greebleDirt = lbl(mul(mul(mx(mx(dblDirt, hatDirt), mx(padDirt, bandF)), G("Greeble Dirt")), sq(b[1])),
                      "greeble dirt")

    # ---------------- ring grime ----------------
    def ring_weight(line_id, label):
        return M('POWER', white(xyz(line_id, 2.0, 77.0), label).outputs['Value'], G("Ring Grime Bias"))

    sec["cur"] = "Ring weld grime"
    wRing = lbl(mul(ring_weight(lineR, "ring grime random"), G("Ring Grime")), "weld grime weight")
    rc = rgb(white(xyz(lineR, 3.0, 79.0), "ring grime shape").outputs['Color'])
    dvR = mul(er, G("Ring Height"))  # + above the nearest weld, - below
    wa = mul(G("Grime Width Above"), madd(rc[0], 0.8, 0.6))
    wb = mul(G("Grime Width Below"), madd(rc[1], 1.2, 0.4))
    width = madd(lt(dvR, 0.0), sub(wb, wa), wa)
    prof = gauss(dvR, width)
    blot = smooth(noise(P, 1.5, 3.0, 0.6, "grime blotches"), 0.3, 0.7, 0.45, 1.0)
    runs = smooth(noise(vmul(P, (30.0, 30.0, 1.0)), 1.0, 3.0, 0.5, "grime runs"), 0.3, 0.7, 0.7, 1.0)
    grime = lbl(mn(mul(mul(prof, wRing), mul(blot, runs)), 1.0), "RING GRIME")

    # ---------------- streaks ----------------
    def streak(du, down, id_vec, chance, tag):
        """Stain from a source at du = 0, down = 0, running downwards (down > 0 below the source)."""
        w = white(vadd(id_vec, (0.0, 0.0, 29.0)), tag + " streak random")
        c = rgb(w.outputs['Color'])
        leaks = lt(w.outputs['Value'], chance)
        length = mul(G("Streak Length"), madd(c[0], 0.8, 0.6))  # 0.6..1.4 x
        t = mx(div(down, length), 0.0)
        across = gauss(du, mul(G("Streak Width"), madd(t, 2.0, 1.0)))
        along = mul(smooth(t, 1.0, 0.0), smooth(down, 0.0, 0.01))  # starts at the source, fades out
        return lbl(mul(mul(mul(across, along), madd(c[1], 0.5, 0.5)), leaks), tag + " streak")

    sec["cur"] = "Streaks from stringer spot welds"
    cellV = div(G("Ring Height"), float(STREAK_CELLS_PER_RING))
    sv = mul(r, float(STREAK_CELLS_PER_RING))
    iV = M('FLOOR', sv)
    dvc = mul(sub(M('FRACT', sv), 0.5), cellV)  # point above its cell centre
    duS = mul(es, bayW)
    stS = None
    for k in range(STREAK_REACH):
        idk = xyz(lineS, add(iV, float(k)), 1.0)
        src = mul(rand_pm(rgb(white(idk, f"source +{k}").outputs['Color'])[0]), mul(cellV, 0.4))
        down = sub(add(mul(cellV, float(k)), src), dvc)  # source height above the point
        sk = streak(duS, down, idk, G("Streak Chance"), f"stringer +{k}")
        stS = sk if stS is None else mx(stS, sk)

    sec["cur"] = "Streaks from ring welds"
    above = add(iR, 1.0)  # weld above this point: its streaks can run the whole ring down
    downR = mul(sub(above, r), G("Ring Height"))
    sr = mul(s, 2.0)  # two possible sources per bay
    duR0 = mul(sub(M('FRACT', sr), 0.5), div(bayW, 2.0))
    idR = xyz(M('FLOOR', sr), above, 2.0)
    duR = sub(duR0, mul(rand_pm(rgb(white(idR, "ring source").outputs['Color'])[0]), div(bayW, 6.0)))
    chanceR = mul(G("Ring Streak Chance"), mul(ring_weight(above, "ring grime random (above)"), G("Ring Grime")))
    stR = streak(duR, downR, idR, chanceR, "ring")

    # ---------------- combine ----------------
    sec["cur"] = "Combine height + dirt"
    height = lbl(sub(add(add(unev, pillow), greebleH), add(groove, welds)), "HEIGHT m")
    blotch = smooth(noise(P, 7.0, 3.0, 0.6, "dirt breakup"), 0.3, 0.7, 0.35, 1.0)
    dirt = lbl(mn(mul(mx(mul(gS, G("Groove Dirt")), greebleDirt), blotch), 1.0), "DIRT")
    streaky = smooth(noise(vmul(P, (45.0, 45.0, 1.5)), 1.0, 4.0, 0.5, "streak breakup"), 0.3, 0.7, 0.55, 1.0)
    streaks = lbl(mn(mul(mul(mx(stS, stR), streaky), G("Streak Opacity")), 1.0), "STREAKS")
    soil = mx(dirt, grime)
    # roughness and metallic only change where grime is thick: changing them at the thin edge
    # catches the sky before the colour has darkened, which reads as a pale rim
    thick = M('POWER', soil, 3.0, label="thick grime")

    # ---------------- surface ----------------
    sec["cur"] = "Surface"
    ringRand = white(xyz(iR, 0.0, 5.0), "ring random").outputs['Value']
    tint = lbl(add(1.0, mul(G("Ring Tint Random"), add(mul(rand_pm(ringRand), 0.7), mul(rand_pm(pan), 0.3)))), "tint")
    steel = new('ShaderNodeVectorMath', operation='SCALE')
    L.new(G("Steel Color"), steel.inputs[0]); L.new(tint, steel.inputs['Scale'])
    roll = noise(vmul(P, (25.0, 25.0, 0.6)), 1.0, 6.0, 0.6, "roll streaks")
    rough = add(G("Roughness"), add(mul(rand_pm(roll), G("Roughness Streaks")), mul(rand_pm(ringRand), 0.03)))
    # a stain tints and dims the reflection; much roughness and it catches the sky and goes white
    rough = lbl(madd(streaks, 0.04, rough), "steel roughness")

    def mixc(fac, a_col, b_col, label):  # Mix inputs: 0 Factor_Float, 6 A_Color, 7 B_Color; output 2
        n = new('ShaderNodeMix', data_type='RGBA', label=label)
        L.new(fac, n.inputs[0]); L.new(a_col, n.inputs[6]); L.new(b_col, n.inputs[7])
        return n.outputs[2]

    col = mixc(streaks, steel.outputs[0], G("Streak Color"), "streak stain")
    col = mixc(grime, col, G("Oxidation Color"), "ring grime")
    col = lbl(mixc(dirt, col, G("Dirt Color"), "dirt"), "BASE COLOR")
    roughF = lbl(madd(thick, sub(G("Dirt Roughness"), rough), rough), "ROUGHNESS")
    # streaks stay metallic (a brown-tinted, dimmer reflection): any diffuse in them lights up pale in sun
    metal = lbl(sub(1.0, thick), "METALLIC")
    spec = lbl(madd(soil, -0.3, 0.5), "SPECULAR")

    out = new('NodeGroupOutput')
    for name, sock in [("Base Color", col), ("Metallic", metal), ("Roughness", roughF), ("Specular", spec),
                       ("Height", height), ("Dirt", dirt), ("Ring Grime", grime), ("Streaks", streaks),
                       ("Variant", variant), ("Panel Random", pan)]:
        L.new(sock, out.inputs[name])

    _layout(ng, secmap, gins)
    return ng


def _layout(ng, secmap, gins):
    N, L = ng.nodes, ng.links
    depth = {}

    def d(n):
        if n.name not in depth:
            depth[n.name] = 0
            ins = [l.from_node for l in L if l.to_node == n]
            depth[n.name] = 1 + max(d(m) for m in ins) if ins else 0
        return depth[n.name]

    for n in list(N):
        d(n)
    for gi in gins.values():
        tos = [depth[l.to_node.name] for l in L if l.from_node == gi]
        depth[gi.name] = (min(tos) - 1) if tos else 0
        for s in gi.outputs:
            s.hide = not s.is_linked
    order = []
    for n in N:
        if secmap.get(n.name) not in order:
            order.append(secmap.get(n.name))
    y0 = 0
    for sec in order:
        nodes = [n for n in N if secmap.get(n.name) == sec]
        fr = N.new('NodeFrame')
        fr.label, fr.label_size = sec or "", 28
        cols = {}
        for n in nodes:
            cols.setdefault(depth[n.name], []).append(n)
        band = 0
        for dep, ns in cols.items():
            yy = y0
            for n in ns:
                if n.type == 'GROUP_INPUT':
                    h = 40 + 22 * sum(1 for s in n.outputs if s.is_linked)
                else:
                    h = 60 + 24 * sum(1 for s in n.inputs if s.enabled and not s.hide) \
                        + 22 * sum(1 for s in n.outputs if s.enabled)
                n.parent = fr
                n.location_absolute = (dep * 210, yy)
                yy -= h + 20
            band = min(band, yy - y0)
        y0 += band - 120


def setup_material(obj_name, material=MATERIAL):
    """Give obj_name a material using the group: Principled + bump-only displacement, Size driven by scale."""
    o = bpy.data.objects[obj_name]
    ng = bpy.data.node_groups[GROUP]
    m = bpy.data.materials.get(material) or bpy.data.materials.new(material)
    m.use_nodes = True
    nt = m.node_tree
    if nt.animation_data:
        for fc in list(nt.animation_data.drivers):
            nt.animation_data.drivers.remove(fc)
    nt.nodes.clear()
    g = nt.nodes.new('ShaderNodeGroup')
    g.node_tree, g.name, g.label, g.location, g.width = ng, "Starship Steel", "Starship Steel", (-500, 0), 260
    b = nt.nodes.new('ShaderNodeBsdfPrincipled'); b.location = (0, 150)
    dsp = nt.nodes.new('ShaderNodeDisplacement'); dsp.location = (0, -450); dsp.space = 'WORLD'
    dsp.inputs['Midlevel'].default_value, dsp.inputs['Scale'].default_value = 0.0, 1.0
    out = nt.nodes.new('ShaderNodeOutputMaterial'); out.location = (350, 0)
    for a, bb in [("Base Color", "Base Color"), ("Metallic", "Metallic"), ("Roughness", "Roughness"),
                  ("Specular", "Specular IOR Level")]:
        nt.links.new(g.outputs[a], b.inputs[bb])
    nt.links.new(g.outputs['Height'], dsp.inputs['Height'])
    nt.links.new(b.outputs[0], out.inputs['Surface'])
    nt.links.new(dsp.outputs[0], out.inputs['Displacement'])
    m.displacement_method = 'BUMP'
    for i in range(3):  # signed scale, so "down" stays world-down on mirrored objects
        drv = g.inputs['Size'].driver_add("default_value", i).driver
        drv.type = 'SCRIPTED'
        v = drv.variables.new()
        v.name, v.type = "s", 'SINGLE_PROP'
        v.targets[0].id_type, v.targets[0].id, v.targets[0].data_path = 'OBJECT', o, f"scale[{i}]"
        drv.expression = "s"
    if o.material_slots:
        o.material_slots[0].material = m
    else:
        o.data.materials.append(m)
    return m
