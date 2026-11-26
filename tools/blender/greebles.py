"""Real geometry for the hull's raised greebles: doubler plates, port covers, spacer strips and the ridged
ring, laid out exactly where the Body steel (starship_steel.py) draws their marks.

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/greebles.py").read(), ns)
    ns["setup"]()          # (re)builds the "KSA Greebles" group and the "Greebles" object

How it matches the shader: the steel picks greebles per panel (ring x tile of Tile Bays stringer bays)
from White Noise hashes of (tile, ring, seed); geometry nodes have the same White Noise node, so the same
inputs give the same picks, offsets and sizes. The dense rings and spacers use the material's Seed (the
shader no longer uses the object's random number). The layout values (Stringers, Ring Height, chances,
sizes...) are copied from the Body material's steel node by setup(): change them there and re-run.

  * Doubler plates (Doubler Chance), port cover discs (Port Chance): in plain rings (not dense, not
    ridged), at the shader's offsets and sizes.
  * Spacer strips: every other ring, Spacers per Ring round it, at the shader's phase.
  * The ridged ring (the third from the base): a raised band with Ridges per Bay close ribs on it
    (cuboids), and below it Wide Ridges per Bay rounded bars.
  * Heights are the shader's x Height Scale (2: the game reads relief flat; the bake's normal maps use 3).
  * Built flat in (arc metres round, X along, height) and wrapped onto the hull: every vertex is put on the
    Body shell's real (faceted) surface by a ray from outside, then lifted along its normal; each sinks
    Embed below the skin so no gap shows anywhere.
  * Anything under the heat shield's baked shell, the aft flap shrouds or the trunking is left out, and
    anything straddling the hull's UV seam (port side, under the aft shroud).
  * UVs: the Body shell's own UVs at the point beneath each vertex, so each greeble wears the hull's
    baked steel there, its marks (port gaskets, bolt rows, spacer fasteners) and all. No new texture.
  * ksa_join = "Body shell": export_glb.py joins it into the body's mesh; ksa_no_bake: the steel bake
    leaves it out (it shares the hull's texels).
  * The Body material's Greeble Relief is 0, so the shader stops faking these reliefs.
"""
import math

import bpy

GROUP = "KSA Greebles"
NAME = "Greebles"
ROOT = "Body"
HULL = "Body shell"
MATERIAL = "KSAStarship_Body"
COVERS = ("Heat shield bake (Body)", "Flap shroud aft", "Trunking")
RIDGED_RING = 2                 # starship_steel.RIDGED_RING: the ridged ring is the third from the base
FROM_MATERIAL = ("Stringers", "Ring Height", "Base", "Length", "Tile Bays", "Doubler Chance", "Port Chance",
                 "Seed", "Dense Ring Chance", "Dense Ring Offset Max", "Dense Bottom Rings", "Ridged Ring",
                 "Ridges per Bay", "Ridge Height", "Wide Ridges per Bay", "Wide Ridge Height", "Plate Thickness",
                 "Spacers per Ring", "Spacer Width", "Spacer Length", "Spacer Thickness")
FLOATS = [  # name, default
    ("Stringers", 72.0), ("Ring Height", 1.83), ("Base", -16.5), ("Length", 33.0), ("Tile Bays", 6.0),
    ("Doubler Chance", 0.03), ("Port Chance", 0.015), ("Seed", 0.0), ("Dense Ring Chance", 1.0),
    ("Dense Ring Offset Max", 4.0), ("Dense Bottom Rings", 3.0), ("Ridged Ring", 1.0), ("Ridges per Bay", 9.0),
    ("Ridge Height", 0.004), ("Wide Ridges per Bay", 3.0), ("Wide Ridge Height", 0.009),
    ("Plate Thickness", 0.0012), ("Port Cover Thickness", 0.0008), ("Spacers per Ring", 4.0),
    ("Spacer Width", 0.1), ("Spacer Length", 0.7), ("Spacer Thickness", 0.001), ("Band Thickness", 0.0015),
    ("Height Scale", 2.0), ("Hull Radius", 4.495), ("Embed", 0.002), ("Cover Reach", 0.8),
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
    # port: centre offset (rand_pm(a2) 0.25, rand_pm(b0) 0.08), cover disc radius R1 - 0.11
    tO = mul(G["Port Cover Thickness"], hs)
    zcO, hO = raised(tO)
    pO = xyz(add(u_tile, mul(rand_pm(a[2]), 0.25)), add(ring_mid(iR), mul(rand_pm(b[0]), 0.08)), zcO)
    rO = sub(madd(a[0], 0.06, 0.44), 0.11)
    parts.append(instance(points(nCells, pO), isO, cylinder(40, 'TRIANGLE_FAN'), xyz(rO, rO, hO)))

    # ---- spacer strips: every other ring (phase from the seed), Spacers per Ring round it ----
    spr = M('MAXIMUM', M('ROUND', G["Spacers per Ring"]), 1.0)
    iRs = floor(div(idx, spr)); k = M('FLOORED_MODULO', idx, spr)
    per = div(G["Stringers"], spr)
    phase = add(floor(mul(sd[2], per)), 0.5)
    onRing = M('FLOORED_MODULO', add(iRs, floor(mul(sd[2], 2.0))), 2.0)
    isSp = AND(lt(onRing, 0.5), plain_ring(iRs), gt(G["Spacers per Ring"], 0.5))
    tS = mul(G["Spacer Thickness"], hs)
    zcS, hS = raised(tS)
    pS = xyz(mul(add(phase, mul(k, per)), bayW), ring_mid(iRs), zcS)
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

    # ---- UVs: the hull's own, at the skin point beneath ----
    snu2 = N.new('GeometryNodeSampleNearestSurface'); snu2.data_type = 'FLOAT_VECTOR'
    L.new(hull.outputs['Geometry'], snu2.inputs['Mesh']); L.new(named("UVMap"), snu2.inputs['Value'])
    L.new(named("ksa_base"), snu2.inputs['Sample Position'])
    stuv = N.new('GeometryNodeStoreNamedAttribute'); stuv.data_type = 'FLOAT2'; stuv.domain = 'CORNER'
    stuv.inputs['Name'].default_value = "UVMap"; L.new(geo, stuv.inputs['Geometry']); L.new(snu2.outputs['Value'], stuv.inputs['Value'])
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
    o.data.materials.clear(); o.data.materials.append(bpy.data.materials[MATERIAL])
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
