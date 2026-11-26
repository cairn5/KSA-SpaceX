"""Real geometry for every greeble on the hull, laid out exactly where the Body steel (starship_steel.py)
used to draw them; the hull itself now draws none (the Body's Greebles On Hull is 0). Ports are placed
by hand instead (port.py).

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/greebles.py").read(), ns)
    ns["setup"]()          # (re)builds the "KSA Greebles" group and the "Greebles" object

How it matches the shader: the steel picks greebles per panel (ring x tile of Tile Bays stringer bays)
from White Noise hashes of (tile, ring, seed); geometry nodes have the same White Noise node, so the same
inputs give the same picks, offsets and sizes. The dense rings and spacers use the material's Seed (the
shader no longer uses the object's random number). The layout values (Stringers, Ring Height, chances,
sizes...) are copied from the Body material's steel node by setup(): change them there and re-run.

  * Doubler plates (Doubler Chance) in plain rings (not dense, not ridged), at the shader's offsets and
    sizes, with their bolt borders; dash ladders, bay-group and ring-row dashes and dots; the dense rings'
    dot fields, dashed verticals, tick rows and tall ticks; spacer fasteners. (Port Chance still takes
    its share of the panel picks, so the others land where they always did.)
  * Spacer strips: every other ring, Spacers per Ring round it, at the shader's phase, each across the
    weld at the top of its ring (half in each ring).
  * The ridged ring (the third from the base): a raised band with Ridges per Bay close ribs on it
    (cuboids), and below it Wide Ridges per Bay rounded bars.
  * Heights are the shader's x Height Scale (2: the game reads relief flat; the bake's normal maps use 3).
  * Built flat in (arc metres round, X along, height) and wrapped onto the hull: every vertex is put on the
    Body shell's real (faceted) surface by a ray from outside, then lifted along its normal; each sinks
    Embed below the skin so no gap shows anywhere.
  * Anything under the heat shield's baked shell, the aft flap shrouds or the trunking is left out, and
    anything straddling the hull's UV seam (port side, under the aft shroud).
  * Colour: each mark carries ksa_mark (and ksa_rust, picked like the shader's 12 cm rust cells), which
    the steel's Mark Paint / Mark Rust turn into Mark Color or Mark Brown, matte and flat. In the game
    their UVs point at small swatches (SWATCHES) in the Body set's free strip, baked from SWATCH_OBJ
    (bake only, never exported); plates, strips and the ridged ring wear the hull's own UVs (steel).
  * ksa_join = "Body shell": export_glb.py joins it into the body's mesh; ksa_no_bake: the steel bake
    leaves it out (it shares the hull's texels).
  * The Body material's Greebles On Hull is 0: the hull's steel is plain, the greebles are all here.
"""
import math

import bpy

GROUP = "KSA Greebles"
NAME = "Greebles"
ROOT = "Body"
HULL = "Body shell"
MATERIAL = "KSAStarship_Body"
COVERS = ("Heat shield bake (Body)", "Flap shroud aft", "Trunking")
# Greeble colours for the game: small swatches in the Body texture's free strip (U 0.845-0.879, left
# by the old shroud strips), painted by the bake from SWATCH_OBJ; every mark's faces point their UVs at
# one. (u, v) centres, SWATCH half size.
SWATCHES = {"dark": (0.852, 0.008), "rust": (0.868, 0.008), "port": (0.852, 0.024)}
SWATCH = 0.006
SWATCH_OBJ = "Greeble swatches"
RIDGED_RING = 2                 # starship_steel.RIDGED_RING: the ridged ring is the third from the base
FROM_MATERIAL = ("Stringers", "Ring Height", "Base", "Length", "Tile Bays", "Doubler Chance", "Port Chance",
                 "Seed", "Dense Ring Chance", "Dense Ring Offset Max", "Dense Bottom Rings", "Ridged Ring",
                 "Ridges per Bay", "Ridge Height", "Wide Ridges per Bay", "Wide Ridge Height", "Plate Thickness",
                 "Spacers per Ring", "Spacer Width", "Spacer Length", "Spacer Thickness", "Ladder Chance",
                 "Bay Group Chance", "Dash Row Chance", "Group Skip", "Fastener Radius", "Dense Panel Bays",
                 "Dense Smooth Panels", "Dense Odd Panels", "Rust Frequency")
FLOATS = [  # name, default
    ("Stringers", 72.0), ("Ring Height", 1.83), ("Base", -16.5), ("Length", 33.0), ("Tile Bays", 6.0),
    ("Doubler Chance", 0.03), ("Port Chance", 0.015), ("Seed", 0.0), ("Dense Ring Chance", 1.0),
    ("Dense Ring Offset Max", 4.0), ("Dense Bottom Rings", 3.0), ("Ridged Ring", 1.0), ("Ridges per Bay", 9.0),
    ("Ridge Height", 0.004), ("Wide Ridges per Bay", 3.0), ("Wide Ridge Height", 0.009),
    ("Plate Thickness", 0.0012), ("Port Cover Thickness", 0.0008), ("Spacers per Ring", 4.0),
    ("Spacer Width", 0.1), ("Spacer Length", 0.7), ("Spacer Thickness", 0.001), ("Band Thickness", 0.0015),
    ("Height Scale", 2.0), ("Hull Radius", 4.495), ("Embed", 0.002), ("Cover Reach", 0.8),
    ("Ladder Chance", 0.08), ("Bay Group Chance", 0.1), ("Dash Row Chance", 0.25), ("Group Skip", 0.25),
    ("Fastener Radius", 0.015), ("Dense Panel Bays", 2.0), ("Dense Smooth Panels", 0.15), ("Dense Odd Panels", 0.15),
    ("Mark Height", 0.0015), ("Gasket Height", 0.0015), ("Rust Frequency", 0.65),
]


def build_group():
    ng = bpy.data.node_groups.get(GROUP) or bpy.data.node_groups.new(GROUP, 'GeometryNodeTree')
    ng.nodes.clear(); ng.interface.clear()
    ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for nm in ("Hull", "Cover 1", "Cover 2", "Cover 3"):
        ng.interface.new_socket(nm, in_out='INPUT', socket_type='NodeSocketObject')
    ng.interface.new_socket("Material", in_out='INPUT', socket_type='NodeSocketMaterial')
    for nm, v in FLOATS:
        sk = ng.interface.new_socket(nm, in_out='INPUT', socket_type='NodeSocketFloat'); sk.default_value = v
    N, L = ng.nodes, ng.links
    gi = N.new('NodeGroupInput'); go = N.new('NodeGroupOutput')
    G = gi.outputs

    def link(a, sock):
        if isinstance(a, (int, float)):
            sock.default_value = a
        elif isinstance(a, tuple):
            sock.default_value = a
        else:
            L.new(a, sock)

    def M(op, a, b=None, c=None):
        n = N.new('ShaderNodeMath'); n.operation = op
        for k, x in enumerate((a, b, c)):
            if x is not None:
                link(x, n.inputs[k])
        return n.outputs[0]

    def add(a, b): return M('ADD', a, b)
    def sub(a, b): return M('SUBTRACT', a, b)
    def mul(a, b): return M('MULTIPLY', a, b)
    def div(a, b): return M('DIVIDE', a, b)
    def madd(a, b, c): return M('MULTIPLY_ADD', a, b, c)
    def lt(a, b): return M('LESS_THAN', a, b)
    def gt(a, b): return M('GREATER_THAN', a, b)
    def floor(a): return M('FLOOR', a)
    def fract(a): return M('FRACT', a)
    def rand_pm(a): return madd(a, 2.0, -1.0)

    def V(op, a, b=None, scale=None):
        n = N.new('ShaderNodeVectorMath'); n.operation = op
        link(a, n.inputs[0])
        if b is not None:
            link(b, n.inputs[1])
        if scale is not None:
            link(scale, n.inputs[3])
        return n.outputs['Vector'] if op not in ('DOT_PRODUCT', 'LENGTH', 'DISTANCE') else n.outputs['Value']

    def xyz(a, b, c):
        n = N.new('ShaderNodeCombineXYZ')
        for i, v in enumerate((a, b, c)):
            link(v, n.inputs[i])
        return n.outputs[0]

    def sep(v):
        n = N.new('ShaderNodeSeparateXYZ'); L.new(v, n.inputs[0])
        return n.outputs

    def white(vec):
        """The shader's white(): (Value, (r, g, b))."""
        n = N.new('ShaderNodeTexWhiteNoise'); n.noise_dimensions = '3D'
        link(vec, n.inputs['Vector'])
        sc = N.new('FunctionNodeSeparateColor'); L.new(n.outputs['Color'], sc.inputs[0])
        return n.outputs['Value'], (sc.outputs[0], sc.outputs[1], sc.outputs[2])

    def AND(*xs):
        out = xs[0]
        for x in xs[1:]:
            out = mul(out, x)
        return out

    idx = N.new('GeometryNodeInputIndex').outputs[0]
    H = G["Ring Height"]
    hs = G["Height Scale"]
    emb = G["Embed"]
    bayW = div(mul(G["Hull Radius"], 2 * math.pi), G["Stringers"])     # arc metres per stringer bay
    NR = floor(div(G["Length"], H))                                    # whole rings
    topFull = sub(NR, 1.0)

    # ---- the shader's per-object dense rings and spacer phase, from the Seed ----
    seedV = xyz(G["Seed"], 0.0, 91.0)
    _, sd = white(seedV)
    presV, _ = white(V('ADD', seedV, (0.0, 0.0, 2.0)))
    present = lt(presV, G["Dense Ring Chance"])
    start = sub(topFull, floor(mul(sd[0], G["Dense Ring Offset Max"])))
    count = add(lt(sd[1], 0.5), 1.0)

    def plain_ring(iR):
        isTop = AND(lt(iR, add(start, 0.5)), gt(iR, sub(start, sub(count, 0.5))), present)
        isBottom = AND(lt(iR, sub(G["Dense Bottom Rings"], 0.5)), gt(iR, -0.5))
        dense = M('MAXIMUM', isTop, isBottom)
        ridged = AND(lt(M('ABSOLUTE', sub(iR, float(RIDGED_RING))), 0.5), G["Ridged Ring"])
        return mul(sub(1.0, dense), sub(1.0, ridged))

    def ring_mid(iR):
        return add(G["Base"], mul(add(iR, 0.5), H))

    def points(count_sock, pos):
        p = N.new('GeometryNodePoints'); link(count_sock, p.inputs['Count']); link(pos, p.inputs['Position'])
        return p.outputs[0]

    def instance(pts, sel, inst, scale, rot=None):
        n = N.new('GeometryNodeInstanceOnPoints')
        L.new(pts, n.inputs['Points']); link(sel, n.inputs['Selection']); L.new(inst, n.inputs['Instance'])
        link(scale, n.inputs['Scale'])
        if rot is not None:
            n.inputs['Rotation'].default_value = rot
        return n.outputs[0]

    def cube(vx=2):
        n = N.new('GeometryNodeMeshCube'); n.inputs['Size'].default_value = (1.0, 1.0, 1.0)
        n.inputs['Vertices X'].default_value = vx
        return n.outputs['Mesh']

    def cylinder(verts, fill='NGON'):
        n = N.new('GeometryNodeMeshCylinder'); n.fill_type = fill
        n.inputs['Vertices'].default_value = verts
        n.inputs['Radius'].default_value = 1.0; n.inputs['Depth'].default_value = 1.0
        return n.outputs['Mesh']

    def raised(top):
        """(centre height, total height) of a block from Embed below the skin to `top` above it."""
        return mul(sub(top, emb), 0.5), add(top, emb)

    parts = []

    # ---- panels (ring x tile): doubler plates and port covers ----
    NT = div(G["Stringers"], G["Tile Bays"])
    iR = floor(div(idx, NT)); tile = M('FLOORED_MODULO', idx, NT)
    pick, _ = white(xyz(tile, iR, 41.0))
    _, a = white(xyz(tile, iR, 43.0))
    _, b = white(xyz(tile, iR, 47.0))
    c1 = G["Doubler Chance"]; c2 = add(c1, G["Port Chance"])
    plain = plain_ring(iR)
    isD = AND(lt(pick, c1), plain)
    isO = AND(sub(lt(pick, c2), lt(pick, c1)), plain)
    u_tile = mul(mul(add(tile, 0.5), G["Tile Bays"]), bayW)               # the tile's centre, arc metres
    # doubler: centre offset (shader qx = px - rand_pm(a2) 0.3, qy = py - rand_pm(b0) 0.2), half sizes
    tD = mul(G["Plate Thickness"], hs)
    zcD, hD = raised(tD)
    pD = xyz(add(u_tile, mul(rand_pm(a[2]), 0.3)), add(ring_mid(iR), mul(rand_pm(b[0]), 0.2)), zcD)
    sD = xyz(mul(madd(a[0], 0.35, 0.25), 2.0), mul(madd(a[1], 0.3, 0.25), 2.0), hD)
    nCells = mul(NR, NT)
    parts.append(instance(points(nCells, pD), isD, cube(12), sD))
    # ---- spacer strips: every other ring (phase from the seed), Spacers per Ring round it ----
    spr = M('MAXIMUM', M('ROUND', G["Spacers per Ring"]), 1.0)
    iRs = floor(div(idx, spr)); k = M('FLOORED_MODULO', idx, spr)
    per = div(G["Stringers"], spr)
    phase = add(floor(mul(sd[2], per)), 0.5)
    onRing = M('FLOORED_MODULO', add(iRs, floor(mul(sd[2], 2.0))), 2.0)
    # across the weld at the top of their ring, half in each ring (the one above must be plain too)
    isSp = AND(lt(onRing, 0.5), plain_ring(iRs), plain_ring(add(iRs, 1.0)), lt(add(iRs, 1.0), NR),
               gt(G["Spacers per Ring"], 0.5))
    tS = mul(G["Spacer Thickness"], hs)
    zcS, hS = raised(tS)
    pS = xyz(mul(add(phase, mul(k, per)), bayW), add(ring_mid(iRs), mul(H, 0.5)), zcS)
    sS = xyz(G["Spacer Width"], mul(H, G["Spacer Length"]), hS)
    parts.append(instance(points(mul(NR, spr), pS), isSp, cube(2), sS))

    # ---- the ridged ring ----
    on = gt(G["Ridged Ring"], 0.5)
    base_r = add(G["Base"], mul(float(RIDGED_RING), H))                # its bottom weld
    rpb = M('MAXIMUM', M('ROUND', G["Ridges per Bay"]), 1.0)
    nU = mul(G["Stringers"], rpb)
    sU = div(add(idx, 0.5), rpb)
    yU0, yU1 = mul(H, 0.51), mul(H, 0.93)                              # the upper band (shader 0.50-0.52 .. 0.92-0.94)
    vU = add(base_r, mul(add(yU0, yU1), 0.5)); lenU = sub(yU1, yU0)
    tBand = mul(G["Band Thickness"], hs)
    zcB, hB = raised(tBand)
    pitch = div(bayW, rpb)
    parts.append(instance(points(nU, xyz(mul(sU, bayW), vU, zcB)), on, cube(2), xyz(pitch, lenU, hB)))
    tRib = mul(add(G["Band Thickness"], G["Ridge Height"]), hs)          # the ribs stand on the band
    zcR, hR = raised(tRib)
    parts.append(instance(points(nU, xyz(mul(sU, bayW), vU, zcR)), on, cube(2), xyz(0.018, lenU, hR)))
    wpb = M('MAXIMUM', M('ROUND', G["Wide Ridges per Bay"]), 1.0)
    nW = mul(G["Stringers"], wpb)
    sW = div(add(idx, 0.5), wpb)
    yW0, yW1 = mul(H, 0.09), mul(H, 0.41)
    vW = add(base_r, mul(add(yW0, yW1), 0.5))
    hW = mul(G["Wide Ridge Height"], hs)
    # rounded bars: an 8-sided cylinder along X (the ship's axis), half sunk, 7 cm wide
    parts.append(instance(points(nW, xyz(mul(sW, bayW), vW, 0.0)), on, cylinder(8),
                          xyz(0.035, hW, sub(yW1, yW0)), rot=(math.pi / 2, 0.0, 0.0)))


    # ================= the marks: every fastener, clip and dash the shader draws =================
    # Each pattern: candidate points over its grid (cells x sub-positions), selected where the shader
    # draws that mark, instanced as a small stud (hexagon: round marks) or block (rectangular ones).
    tM = mul(G["Mark Height"], hs)

    def stud():
        return cylinder(6)

    cutR = sub(1.0, G["Rust Frequency"])

    def mark_set(count_sock, u, v, base_h, sel, size_xy, shape, rot=None):
        top = add(base_h, tM)
        zc, ht = raised(top)
        pts = points(count_sock, xyz(u, v, zc))
        # its colour: a mark (ksa_mark); rust-coloured or dark, picked like the shader (12 cm cells)
        pickR, _ = white(xyz(floor(div(u, 0.12)), floor(div(v, 0.12)), 83.0))
        for nm, val in (("ksa_mark", 1.0), ("ksa_rust", gt(pickR, cutR))):
            st_ = N.new('GeometryNodeStoreNamedAttribute'); st_.data_type = 'FLOAT'; st_.domain = 'POINT'
            st_.inputs['Name'].default_value = nm; L.new(pts, st_.inputs['Geometry']); link(val, st_.inputs['Value'])
            pts = st_.outputs[0]
        n = N.new('GeometryNodeInstanceOnPoints')
        L.new(pts, n.inputs['Points']); link(sel, n.inputs['Selection'])
        L.new(shape, n.inputs['Instance']); link(xyz(size_xy[0], size_xy[1], ht), n.inputs['Scale'])
        if rot is not None:
            link(rot, n.inputs['Rotation'])
        parts.append(n.outputs[0])

    c3 = add(c2, G["Ladder Chance"]); c4 = add(c3, G["Bay Group Chance"])

    def cell_fields(cell):
        """The shader's per-panel picks for panel `cell` (ring x tile)."""
        iRc = floor(div(cell, NT)); tl = M('FLOORED_MODULO', cell, NT)
        pk, _ = white(xyz(tl, iRc, 41.0))
        _, aa = white(xyz(tl, iRc, 43.0))
        _, bb = white(xyz(tl, iRc, 47.0))
        pl = plain_ring(iRc)
        return dict(iR=iRc, tile=tl, a=aa, b=bb, pl=pl,
                    isD=AND(lt(pk, c1), pl), isO=AND(sub(lt(pk, c2), lt(pk, c1)), pl),
                    isL=AND(sub(lt(pk, c3), lt(pk, c2)), pl), isB=AND(sub(lt(pk, c4), lt(pk, c3)), pl),
                    u=mul(mul(add(tl, 0.5), G["Tile Bays"]), bayW), v=ring_mid(iRc))

    def sub_index(K):
        return floor(div(idx, K)), M('FLOORED_MODULO', idx, K)

    rF = G["Fastener Radius"]
    # -- doubler bolt borders: a grid round the plate's edge, 4 cm in, ~10 cm apart --
    K = 144.0
    cell, sb = sub_index(K)
    f = cell_fields(cell)
    i = floor(div(sb, 12.0)); j = M('FLOORED_MODULO', sb, 12.0)
    hx2 = sub(madd(f["a"][0], 0.35, 0.25), 0.04); hy2 = sub(madd(f["a"][1], 0.3, 0.25), 0.04)
    nx = add(M('ROUND', div(mul(hx2, 2.0), 0.1)), 1.0); ny = add(M('ROUND', div(mul(hy2, 2.0), 0.1)), 1.0)
    edge = M('MAXIMUM', M('MAXIMUM', lt(i, 0.5), gt(i, sub(nx, 1.5))), M('MAXIMUM', lt(j, 0.5), gt(j, sub(ny, 1.5))))
    sel = AND(f["isD"], lt(i, nx), lt(j, ny), edge)
    u = add(add(f["u"], mul(rand_pm(f["a"][2]), 0.3)), add(mul(hx2, -1.0), mul(i, div(mul(hx2, 2.0), sub(nx, 1.0)))))
    v = add(add(f["v"], mul(rand_pm(f["b"][0]), 0.2)), add(mul(hy2, -1.0), mul(j, div(mul(hy2, 2.0), sub(ny, 1.0)))))
    mark_set(mul(nCells, K), u, v, tD, sel, (rF, rF), stud())

    # -- dash ladders: 1-2 columns of rungs beside an interior stringer of the panel --
    K = 32.0
    cell, sb = sub_index(K)
    f = cell_fields(cell)
    col = M('FLOORED_MODULO', sb, 2.0); kk = sub(floor(div(sb, 2.0)), 8.0)
    cols = add(floor(mul(f["b"][2], 2.0)), 1.0)
    rung = madd(f["a"][2], 0.03, 0.09); half = madd(f["b"][1], 0.4, 0.3)
    ly = mul(add(kk, 0.5), rung)
    ks = add(floor(mul(f["a"][0], sub(G["Tile Bays"], 1.0))), 1.0)
    sel = AND(f["isL"], lt(col, cols), lt(M('ABSOLUTE', ly), half))
    u = add(add(f["u"], mul(sub(ks, mul(G["Tile Bays"], 0.5)), bayW)),
            add(mul(rand_pm(f["a"][1]), 0.08), mul(sub(col, mul(sub(cols, 1.0), 0.5)), 0.14)))
    v = add(add(f["v"], mul(rand_pm(f["b"][0]), 0.2)), ly)
    mark_set(mul(nCells, K), u, v, 0.0, sel, (0.11, 0.036), cube(2))

    # -- dash/dot groups: in every bay of a panel (Bay Group Chance) or of a whole ring (Dash Row Chance) --
    def groups(n_cells, bay_of, iR_of, on_of, gy_of, kind_of, count_of, seed):
        """6 sub-positions per bay: 2-3 dashes (kind < 0.5) or a 2-3 x 1-2 block of dots."""
        cellg, sbg = sub_index(6.0)
        bay = bay_of(cellg); iRg = iR_of(cellg)
        skipv, _ = white(xyz(bay, iRg, seed))
        keep = AND(on_of(cellg), sub(1.0, lt(skipv, G["Group Skip"])))
        gyv, kd, ct = gy_of(cellg), kind_of(cellg), count_of(cellg)
        cu_ = add(mul(add(bay, 0.5), bayW), mul(rand_pm(ct), 0.03))
        cv_ = add(ring_mid(iRg), gyv)
        isDash = lt(kd, 0.5)
        nd = add(floor(mul(ct, 2.0)), 2.0)
        mark_set(mul(n_cells, 6.0), add(cu_, mul(sub(sbg, mul(sub(nd, 1.0), 0.5)), 0.145)), cv_, 0.0,
                 AND(keep, isDash, lt(sbg, nd)), (0.12, 0.044), cube(2))
        nxd = add(floor(mul(ct, 2.0)), 2.0); nyd = add(floor(mul(fract(mul(ct, 7.0)), 2.0)), 1.0)
        ix = M('FLOORED_MODULO', sbg, 3.0); iy = floor(div(sbg, 3.0))
        mark_set(mul(n_cells, 6.0), add(cu_, mul(sub(ix, mul(sub(nxd, 1.0), 0.5)), 0.065)),
                 add(cv_, mul(sub(iy, mul(sub(nyd, 1.0), 0.5)), 0.065)), 0.0,
                 AND(keep, sub(1.0, isDash), lt(ix, nxd), lt(iy, nyd)), (0.04, 0.04), cube(2))

    TBs = G["Tile Bays"]

    def pcell(c):
        return floor(div(c, TBs))

    # panel groups: cell = (ring x tile) x bay-in-tile
    groups(mul(nCells, TBs),
           lambda c: add(mul(M('FLOORED_MODULO', pcell(c), NT), TBs), M('FLOORED_MODULO', c, TBs)),
           lambda c: floor(div(pcell(c), NT)),
           lambda c: cell_fields(pcell(c))["isB"],
           lambda c: mul(rand_pm(cell_fields(pcell(c))["b"][0]), 0.6),
           lambda c: cell_fields(pcell(c))["a"][1],
           lambda c: cell_fields(pcell(c))["a"][2], 61.0)
    # ring rows: cell = ring x bay
    nS = G["Stringers"]

    def ringv(c, seed):
        _, w = white(xyz(floor(div(c, nS)), 0.0, seed))
        return w

    groups(mul(NR, nS),
           lambda c: M('FLOORED_MODULO', c, nS),
           lambda c: floor(div(c, nS)),
           lambda c: AND(lt(ringv(c, 53.0)[0], G["Dash Row Chance"]), plain_ring(floor(div(c, nS)))),
           lambda c: mul(rand_pm(ringv(c, 53.0)[1]), 0.65),
           lambda c: ringv(c, 53.0)[2],
           lambda c: ringv(c, 59.0)[0], 67.0)

    # -- dense rivet rings: their dot fields, dashed verticals, tick rows and tall-tick band --
    def dense_sel(iRd, s_mark, wantA):
        isTop = AND(lt(iRd, add(start, 0.5)), gt(iRd, sub(start, sub(count, 0.5))), present)
        isBottom = AND(lt(iRd, sub(G["Dense Bottom Rings"], 0.5)), gt(iRd, -0.5))
        ridged = AND(lt(M('ABSOLUTE', sub(iRd, float(RIDGED_RING))), 0.5), G["Ridged Ring"])
        dense = mul(M('MAXIMUM', isTop, isBottom), sub(1.0, ridged))
        sty, _ = white(xyz(iRd, G["Seed"], 95.0))
        styleA = lt(sty, 0.5)
        pv, _ = white(xyz(floor(div(s_mark, G["Dense Panel Bays"])), iRd, 97.0))
        plainp = lt(pv, G["Dense Smooth Panels"])
        odd = sub(lt(pv, add(G["Dense Smooth Panels"], G["Dense Odd Panels"])), plainp)
        styleP = madd(odd, madd(styleA, -2.0, 1.0), styleA)
        isA = styleP if wantA else sub(1.0, styleP)
        return AND(dense, isA, sub(1.0, plainp))

    lowerH = mul(H, 0.55)

    def dense_field(cols_, rows_, s_of, yb_of, lo, hi, wantA, size, shape):
        K_ = float(cols_ * rows_)
        cellr, sbr = sub_index(K_)
        rj = floor(div(sbr, float(cols_))); cc = M('FLOORED_MODULO', sbr, float(cols_))
        s_m = s_of(cc, rj); yb = yb_of(rj)
        sel_ = AND(dense_sel(cellr, s_m, wantA), gt(yb, lo), lt(yb, hi))
        mark_set(mul(NR, K_), mul(s_m, bayW), add(add(G["Base"], mul(cellr, H)), yb), 0.0, sel_, size, shape)

    # style A: staggered dots, 4 a bay, rows 10 cm apart, low in the ring
    dense_field(288, 10, lambda c, r: div(sub(add(c, 0.5), mul(M('FLOORED_MODULO', r, 2.0), 0.5)), 4.0),
                lambda r: mul(add(r, 0.5), 0.1), 0.08, sub(lowerH, 0.04), True, (0.024, 0.024), stud())
    # style A: dashed verticals every half bay above them
    dense_field(144, 16, lambda c, r: div(add(c, 0.5), 2.0), lambda r: mul(add(r, 0.5), 0.12),
                lowerH, sub(H, 0.08), True, (0.022, 0.08), cube(2))
    # style B: rows of ticks, 3 a bay, 24 cm apart
    dense_field(216, 8, lambda c, r: div(add(c, 0.5), 3.0), lambda r: mul(add(r, 0.5), 0.24),
                0.4, sub(H, 0.1), False, (0.024, 0.07), cube(2))
    # style B: a band of tall ticks along the bottom, 6 a bay
    dense_field(432, 1, lambda c, r: div(add(c, 0.5), 6.0), lambda r: add(mul(r, 0.0), 0.2),
                0.1, 0.3, False, (0.022, 0.15), cube(2))

    # -- spacer fasteners: a row 1.8 cm in from each long edge, 4 cm apart --
    K = 80.0
    cellsp, sb = sub_index(K)
    iRp = floor(div(cellsp, spr)); kp = M('FLOORED_MODULO', cellsp, spr)
    onp = M('FLOORED_MODULO', add(iRp, floor(mul(sd[2], 2.0))), 2.0)
    selp = AND(lt(onp, 0.5), plain_ring(iRp), plain_ring(add(iRp, 1.0)), lt(add(iRp, 1.0), NR),
               gt(G["Spacers per Ring"], 0.5))
    side = madd(M('FLOORED_MODULO', sb, 2.0), 2.0, -1.0); jj = floor(div(sb, 2.0))
    spy = mul(sub(jj, 19.5), 0.04)
    shx = mul(G["Spacer Width"], 0.5); shy = mul(mul(H, G["Spacer Length"]), 0.5)
    sel = AND(selp, lt(M('ABSOLUTE', spy), sub(shy, 0.02)))
    u = add(mul(add(phase, mul(kp, per)), bayW), mul(side, sub(shx, 0.018)))
    mark_set(mul(mul(NR, spr), K), u, add(add(ring_mid(iRp), mul(H, 0.5)), spy), tS, sel, (0.009, 0.009), stud())

    join = N.new('GeometryNodeJoinGeometry')
    for p in reversed(parts):
        L.new(p, join.inputs[0])
    real = N.new('GeometryNodeRealizeInstances'); L.new(join.outputs[0], real.inputs[0])
    geo = real.outputs[0]

    # ---- wrap onto the hull: (u arc, v along, h up) -> the Body shell's surface, lifted ----
    hull = N.new('GeometryNodeObjectInfo'); hull.transform_space = 'RELATIVE'; L.new(G["Hull"], hull.inputs['Object'])
    pos = sep(N.new('GeometryNodeInputPosition').outputs[0])
    th = sub(div(pos[0], G["Hull Radius"]), math.pi)                  # shader: s = (angle + pi) Stringers / 2pi
    out_d = xyz(0.0, M('COSINE', th), M('SINE', th))                   # hull frame (y, z) = object (Y, Z)
    ray = N.new('GeometryNodeRaycast'); L.new(hull.outputs['Geometry'], ray.inputs['Target Geometry'])
    L.new(V('ADD', xyz(pos[1], 0.0, 0.0), V('SCALE', out_d, scale=30.0)), ray.inputs['Source Position'])
    L.new(V('SCALE', out_d, scale=-1.0), ray.inputs['Ray Direction']); ray.inputs['Ray Length'].default_value = 60.0
    skin, nrm = ray.outputs['Hit Position'], ray.outputs['Hit Normal']
    st_base = N.new('GeometryNodeStoreNamedAttribute'); st_base.data_type = 'FLOAT_VECTOR'; st_base.domain = 'POINT'
    st_base.inputs['Name'].default_value = "ksa_base"; L.new(geo, st_base.inputs['Geometry']); L.new(skin, st_base.inputs['Value'])
    st_dir = N.new('GeometryNodeStoreNamedAttribute'); st_dir.data_type = 'FLOAT_VECTOR'; st_dir.domain = 'POINT'
    st_dir.inputs['Name'].default_value = "ksa_out"; L.new(st_base.outputs[0], st_dir.inputs['Geometry']); L.new(out_d, st_dir.inputs['Value'])
    st_h = N.new('GeometryNodeStoreNamedAttribute'); st_h.data_type = 'FLOAT'; st_h.domain = 'POINT'
    st_h.inputs['Name'].default_value = "ksa_h"; L.new(st_dir.outputs[0], st_h.inputs['Geometry']); L.new(pos[2], st_h.inputs['Value'])
    setp = N.new('GeometryNodeSetPosition'); L.new(st_h.outputs[0], setp.inputs['Geometry'])
    L.new(V('ADD', skin, V('SCALE', V('NORMALIZE', nrm), scale=pos[2])), setp.inputs['Position'])
    geo = setp.outputs[0]

    def named(name, dtype='FLOAT_VECTOR'):
        n = N.new('GeometryNodeInputNamedAttribute'); n.data_type = dtype; n.inputs['Name'].default_value = name
        return n.outputs[0]

    # ---- leave out what's covered (heat shield shell, aft shrouds, trunking) or on the UV seam ----
    covers = N.new('GeometryNodeJoinGeometry')
    for nm in ("Cover 1", "Cover 2", "Cover 3"):
        oi = N.new('GeometryNodeObjectInfo'); oi.transform_space = 'RELATIVE'; L.new(G[nm], oi.inputs['Object'])
        L.new(oi.outputs['Geometry'], covers.inputs[0])
    cray = N.new('GeometryNodeRaycast'); L.new(covers.outputs[0], cray.inputs['Target Geometry'])
    # from just above the skin: some covers (the trunking) dip a little under it, which mustn't count
    L.new(V('ADD', named("ksa_base"), V('SCALE', named("ksa_out"), scale=0.0005)), cray.inputs['Source Position'])
    L.new(named("ksa_out"), cray.inputs['Ray Direction']); L.new(G["Cover Reach"], cray.inputs['Ray Length'])
    snu = N.new('GeometryNodeSampleNearestSurface'); snu.data_type = 'FLOAT_VECTOR'
    L.new(hull.outputs['Geometry'], snu.inputs['Mesh']); L.new(named("UVMap"), snu.inputs['Value'])
    L.new(named("ksa_base"), snu.inputs['Sample Position'])
    uu = sep(snu.outputs['Value'])[0]
    isl = N.new('GeometryNodeInputMeshIsland').outputs['Island Index']

    def island_total(val):
        acc = N.new('GeometryNodeAccumulateField'); acc.data_type = 'FLOAT'; acc.domain = 'POINT'
        link(val, acc.inputs[0]); L.new(isl, acc.inputs[1])
        return acc.outputs['Total']

    # a greeble goes if anything over it comes within 1 mm of its own top (it would show through: the trunking's
    # foot, the shield's flush margins, a shroud's edge), or if it's covered all over (hidden anyway)
    hit = cray.outputs['Is Hit']
    poke = mul(hit, lt(cray.outputs['Hit Distance'], add(named("ksa_h", 'FLOAT'), 0.0005)))
    covered = M('MAXIMUM', gt(island_total(poke), 0.5),
                gt(island_total(hit), sub(island_total(1.0), 0.5)))
    seam = mul(gt(island_total(lt(uu, 0.15)), 0.5), gt(island_total(gt(uu, 0.6)), 0.5))
    drop = N.new('GeometryNodeDeleteGeometry'); drop.domain = 'POINT'
    L.new(geo, drop.inputs['Geometry']); L.new(M('MAXIMUM', covered, seam), drop.inputs['Selection'])
    geo = drop.outputs[0]

    # faces looking into the hull (the bottoms of blocks and studs, the bars' sunk half) are never seen
    inward = lt(V('DOT_PRODUCT', N.new('GeometryNodeInputNormal').outputs[0], named("ksa_out")), -0.7)
    dfi = N.new('GeometryNodeDeleteGeometry'); dfi.domain = 'FACE'; dfi.mode = 'ONLY_FACE'
    L.new(geo, dfi.inputs['Geometry']); L.new(inward, dfi.inputs['Selection'])
    geo = dfi.outputs[0]

    # ---- UVs: the hull's own, at the skin point beneath ----
    snu2 = N.new('GeometryNodeSampleNearestSurface'); snu2.data_type = 'FLOAT_VECTOR'
    L.new(hull.outputs['Geometry'], snu2.inputs['Mesh']); L.new(named("UVMap"), snu2.inputs['Value'])
    L.new(named("ksa_base"), snu2.inputs['Sample Position'])
    uv_hull = snu2.outputs['Value']
    sw = N.new('GeometryNodeSwitch'); sw.input_type = 'VECTOR'
    L.new(gt(named("ksa_rust", 'FLOAT'), 0.5), sw.inputs['Switch'])
    sw.inputs['False'].default_value = SWATCHES["dark"] + (0.0,); sw.inputs['True'].default_value = SWATCHES["rust"] + (0.0,)
    swp = N.new('GeometryNodeSwitch'); swp.input_type = 'VECTOR'
    L.new(gt(named("ksa_port", 'FLOAT'), 0.5), swp.inputs['Switch']); L.new(sw.outputs[0], swp.inputs['False'])
    swp.inputs['True'].default_value = SWATCHES["port"] + (0.0,)
    swm = N.new('GeometryNodeSwitch'); swm.input_type = 'VECTOR'
    L.new(M('MAXIMUM', gt(named("ksa_mark", 'FLOAT'), 0.5), gt(named("ksa_port", 'FLOAT'), 0.5)), swm.inputs['Switch'])
    L.new(uv_hull, swm.inputs['False']); L.new(swp.outputs[0], swm.inputs['True'])
    stuv = N.new('GeometryNodeStoreNamedAttribute'); stuv.data_type = 'FLOAT2'; stuv.domain = 'CORNER'
    stuv.inputs['Name'].default_value = "UVMap"; L.new(geo, stuv.inputs['Geometry']); L.new(swm.outputs[0], stuv.inputs['Value'])
    geo = stuv.outputs[0]
    for nm in ("ksa_base", "ksa_out", "ksa_h"):
        rm = N.new('GeometryNodeRemoveAttribute'); L.new(geo, rm.inputs['Geometry']); rm.inputs['Name'].default_value = nm
        geo = rm.outputs[0]
    sm = N.new('GeometryNodeSetMaterial'); L.new(geo, sm.inputs['Geometry']); L.new(G["Material"], sm.inputs['Material'])
    # faces looking outward (disc and plate tops, the bars' rounded sides) smooth: they're bent over the hull's
    # facets and would show those; sides and ends stay crisp
    fp = sep(N.new('GeometryNodeInputPosition').outputs[0])
    radial = V('NORMALIZE', xyz(0.0, fp[1], fp[2]))
    up = gt(V('DOT_PRODUCT', N.new('GeometryNodeInputNormal').outputs[0], radial), 0.3)
    flat = N.new('GeometryNodeSetShadeSmooth'); L.new(sm.outputs[0], flat.inputs['Geometry'])
    link(up, flat.inputs['Shade Smooth'])
    L.new(flat.outputs[0], go.inputs[0])
    for n_, node in enumerate(N):
        node.location = ((n_ % 12) * 200, -(n_ // 12) * 220)
    return ng


def swatches():
    """SWATCH_OBJ: one small quad per swatch, its UVs covering that swatch, carrying the colour
    attributes, tucked inside the hull. Baked with the Body set (ksa_join), never exported (ksa_bake_only)."""
    import bmesh
    me = bpy.data.meshes.get(SWATCH_OBJ) or bpy.data.meshes.new(SWATCH_OBJ)
    bm = bmesh.new()
    uvl = bm.loops.layers.uv.new("UVMap")
    att = {nm: bm.verts.layers.float.new(nm) for nm in ("ksa_mark", "ksa_rust", "ksa_port")}
    for k, (key, (cu, cv)) in enumerate(SWATCHES.items()):
        x0 = k * 2.0                                    # inside the hull, well apart (no occlusion
        vs = [bm.verts.new((x0 + dx * 0.1, 0.0, dz * 0.1)) for dx, dz in ((0, 0), (1, 0), (1, 1), (0, 1))]   # in the AO bake)
        f = bm.faces.new(vs)
        for lp, (du, dv) in zip(f.loops, ((-1, -1), (1, -1), (1, 1), (-1, 1))):
            lp[uvl].uv = (cu + du * SWATCH, cv + dv * SWATCH)
        for v_ in vs:
            v_[att["ksa_mark"]] = 1.0 if key != "port" else 0.0
            v_[att["ksa_rust"]] = 1.0 if key == "rust" else 0.0
            v_[att["ksa_port"]] = 1.0 if key == "port" else 0.0
    bm.to_mesh(me); bm.free()
    o = bpy.data.objects.get(SWATCH_OBJ)
    if o is None:
        o = bpy.data.objects.new(SWATCH_OBJ, me)
        bpy.data.objects[ROOT].users_collection[0].objects.link(o)
    o.data = me
    o.parent = bpy.data.objects[ROOT]; o.matrix_parent_inverse.identity(); o.matrix_basis.identity()
    o.data.materials.clear(); o.data.materials.append(bpy.data.materials[MATERIAL])
    o["ksa_join"] = HULL
    o["ksa_bake_only"] = True
    o.hide_set(True)
    return o


def setup():
    ng = build_group()
    root = bpy.data.objects[ROOT]
    o = bpy.data.objects.get(NAME)
    if o is None:
        o = bpy.data.objects.new(NAME, bpy.data.meshes.new(NAME))
        root.users_collection[0].objects.link(o)
    o.parent = root; o.matrix_parent_inverse.identity(); o.matrix_basis.identity()
    o["ksa_join"] = HULL
    o["ksa_no_bake"] = True
    o["ksa_game_height"] = 2.0     # twice as tall in the game (export_glb / bake_textures GameHeights)
    o.data.materials.clear(); o.data.materials.append(bpy.data.materials[MATERIAL])
    swatches()
    mod = next((m for m in o.modifiers if m.type == 'NODES' and m.node_group is ng), None) or o.modifiers.new(GROUP, 'NODES')
    mod.node_group = ng
    steel = bpy.data.materials[MATERIAL].node_tree.nodes["SS Starship Steel"]
    vals = {k: steel.inputs[k].default_value for k in FROM_MATERIAL}
    vals.update({"Hull": bpy.data.objects[HULL], "Material": bpy.data.materials[MATERIAL]})
    for i, nm in enumerate(COVERS, 1):
        vals[f"Cover {i}"] = bpy.data.objects.get(nm)
    for it in ng.interface.items_tree:
        if getattr(it, 'in_out', '') != 'INPUT' or it.socket_type == 'NodeSocketGeometry':
            continue
        tgt = getattr(mod.properties.inputs, it.identifier)
        tgt.value = vals[it.name] if it.name in vals else it.default_value
    return o
