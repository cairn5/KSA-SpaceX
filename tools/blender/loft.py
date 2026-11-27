"""Lofts: a surface through a series of editable profile curves, its cross-section changing along it.
Used for the flap hinge shrouds on the windward side; a starting set of profiles is made per flap pair
for you to reshape.

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/loft.py").read(), ns)
    ns["setup_shrouds"]()        # the loft node group, starter profiles, the loft objects (re-run: profiles kept)

Editing: the profiles are closed Bezier curves in the collections under "Loft profiles (edit me)". Move,
rotate or reshape them (edit mode), add one (duplicate a neighbour) or delete one: the loft follows. The
loft goes through them in NAME order, so keep the numbering in order along the loft. Every profile is
resampled to the same number of points starting at its first control point, so keep the profiles'
point order and direction alike (duplicating a profile keeps them so).

"KSA Loft" (geometry nodes): Profiles (collection), Around (points round each section), Between
(sections between neighbouring profiles; a Catmull-Rom blend through them, so the surface flows
smoothly through every profile), Caps, Flip (if the normals face in), Material, and UVs into a strip of
a texture set (U Start/U Width round, V along: Loft Length metres over V Length).

The shroud lofts sit under the hull roots (aft: Body, forward: Nose) with ksa_join, so the export joins
them into the hull's mesh (export_glb.py) and the steel bake bakes them into its set (bake_textures.py);
a Mirror modifier makes the starboard ones, their UVs in the next strip.
"""
import math

import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

GROUP = "KSA Loft"
EDIT_COLL = "Loft profiles (edit me)"
SHROUDS = {  # flap: settings of its shroud loft
    "Flap aft": dict(name="Flap shroud aft", root="Body", join="Body shell", material="KSAStarship_Body", shield="Body",
                     radius=0.6, end=0.35, u0=0.845, width=0.016, pitch=0.018, v_length=33.0),
    "Flap forward": dict(name="Flap shroud forward", root="Nose", join="Nose shell", material="KSAStarship_Nose", shield="Nose",
                         radius=0.45, end=0.35, u0=0.963, width=0.016, pitch=0.018, v_length=17.8),
}
PROFILES = 5
# The Solid shrouds' cut faces and inside: a dark swatch in each part's heat shield texture, in UV space its
# shell leaves free (heat_shield_bake.py DARK_SWATCH paints the same squares): centre, half size
DARK_SWATCH = {"Body": (0.978, 0.5), "Nose": (0.978, 0.5)}
DARK_SIZE = 0.015
CUT_INSET = 0.5                   # the cut stops this far short of the fin root's ends: closed shroud ends
HULL = ("Body shell", "Nose shell")


# --------------------------------------------------------------------------------------------------
# The node group

def build_group():
    ng = bpy.data.node_groups.get(GROUP) or bpy.data.node_groups.new(GROUP, 'GeometryNodeTree')
    ng.nodes.clear(); ng.interface.clear()
    I = ng.interface
    I.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    I.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for name, typ, default in (("Profiles", 'NodeSocketCollection', None), ("Around", 'NodeSocketInt', 64),
                               ("Between", 'NodeSocketInt', 12), ("Caps", 'NodeSocketBool', True),
                               ("Flip", 'NodeSocketBool', False), ("Material", 'NodeSocketMaterial', None),
                               ("U Start", 'NodeSocketFloat', 0.0), ("U Width", 'NodeSocketFloat', 1.0),
                               ("Loft Length", 'NodeSocketFloat', 1.0), ("V Length", 'NodeSocketFloat', 1.0),
                               # cut away: faces within Cut Radius of the Cut Object (the fin) and on its lee side
                               ("Cut", 'NodeSocketBool', False), ("Cut Object", 'NodeSocketObject', None),
                               ("Cut Radius", 'NodeSocketFloat', 0.08), ("Lee Offset", 'NodeSocketFloat', 0.0),
                               # only along this stretch of the fin (its local X): the shroud's ends stay closed
                               ("Cut Start", 'NodeSocketFloat', -1000.0), ("Cut End", 'NodeSocketFloat', 1000.0),
                               # the lee test's rays start no further inboard than this (the fin's local Y at
                               # its root), so the strip between the root and the hull counts as over the fin
                               ("Root Y", 'NodeSocketFloat', -1000.0),
                               # nothing more than Body Depth inside the Body Object (the hull it sits on)
                               ("Body Object", 'NodeSocketObject', None), ("Body Depth", 'NodeSocketFloat', 0.005),
                               # tiles instead of the surface: small hex tiles laid over it
                               ("Tiles", 'NodeSocketBool', False), ("Tile Material", 'NodeSocketMaterial', None),
                               ("Tile Radius", 'NodeSocketFloat', 0.05), ("Tile Thickness", 'NodeSocketFloat', 0.035),
                               ("Tile Gap", 'NodeSocketFloat', 0.002), ("Coating", 'NodeSocketFloat', 0.004),
                               # the black under-seal the tiles sit on (with the tiles only)
                               ("Coating Material", 'NodeSocketMaterial', None),
                               # the game's cheat: the surface wears the hull heat shield's baked texture,
                               # UVs from the UV Object (its bake shell) at the nearest point, lifted to
                               # its tile tops, so the hull's tiles carry straight on with no seam
                               ("Hull UVs", 'NodeSocketBool', False), ("UV Object", 'NodeSocketObject', None),
                               ("Lift", 'NodeSocketFloat', 0.039),
                               # with Hull UVs: the starboard copy made here (Z -> -Z: the ship's centre plane
                               # in the Body and Nose frames), so it takes its own side's UVs; the object's
                               # Mirror modifier is then off
                               ("Mirror Z", 'NodeSocketBool', False),
                               # Solid (not with Tiles): the shroud is the loft's bottom half, a solid, with
                               # the flap booleaned away: cut exactly (the hull, its ends, the flap, everything
                               # above Lee Offset) instead of whole faces deleted. Cut faces go dark (Dark UV).
                               ("Solid", 'NodeSocketBool', True),
                               # Solid: the space the flap and its tiles (Flap Tiles, an object) enclose (their
                               # convex hull) booleaned away, Flap Gap clear of it
                               ("Flap Tiles", 'NodeSocketObject', None), ("Flap Gap", 'NodeSocketFloat', 0.05),
                               # the shroud sinks this far into the hull (under its tile tops): no seam
                               ("Hull Embed", 'NodeSocketFloat', 0.003),
                               ("Hull Around", 'NodeSocketInt', 384), ("Hull Step", 'NodeSocketFloat', 0.04),
                               # with Hull UVs: the cut faces' and the inside's UVs, a small dark swatch in
                               # the shield's texture (heat_shield_bake.py paints it): centre, half size
                               ("Dark UV", 'NodeSocketVector', (0.0, 0.0, 0.0)), ("Dark Size", 'NodeSocketFloat', 0.015),
                               ("Smooth Angle", 'NodeSocketFloat', 0.5236),
                               # Solid: the loft subdivided (Catmull-Clark) this many times before the cuts,
                               # so they run across a smooth surface, not its facets
                               ("Subdivide", 'NodeSocketInt', 1)):
        s = I.new_socket(name, in_out='INPUT', socket_type=typ)
        if default is not None:
            s.default_value = default
    N, L = ng.nodes, ng.links
    gi, go = N.new('NodeGroupInput'), N.new('NodeGroupOutput')

    def link(a, sock):
        if isinstance(a, (int, float, bool)):
            sock.default_value = a
        else:
            L.new(a, sock)

    def math_(op, a, b=None, c=None):
        n = N.new('ShaderNodeMath'); n.operation = op
        for k, x in enumerate((a, b, c)):
            if x is not None:
                link(x, n.inputs[k])
        return n.outputs[0]

    def vmath(op, a, b=None, scale=None):
        n = N.new('ShaderNodeVectorMath'); n.operation = op
        L.new(a, n.inputs[0])
        if b is not None:
            L.new(b, n.inputs[1])
        if scale is not None:
            link(scale, n.inputs[3])
        return n.outputs[0]

    G = gi.outputs
    ci = N.new('GeometryNodeCollectionInfo'); ci.transform_space = 'RELATIVE'
    L.new(G["Profiles"], ci.inputs['Collection']); ci.inputs['Separate Children'].default_value = True
    ci.inputs['Reset Children'].default_value = False
    real = N.new('GeometryNodeRealizeInstances'); L.new(ci.outputs[0], real.inputs[0])
    rs = N.new('GeometryNodeResampleCurve')
    if hasattr(rs, "mode"):
        rs.mode = 'COUNT'
    elif "Mode" in rs.inputs:
        rs.inputs["Mode"].default_value = 'Count'
    L.new(real.outputs[0], rs.inputs['Curve']); L.new(G["Around"], rs.inputs['Count'])
    prof = rs.outputs[0]
    ds = N.new('GeometryNodeAttributeDomainSize'); ds.component = 'CURVE'; L.new(prof, ds.inputs[0])
    K = ds.outputs['Spline Count']
    segs = math_('MAXIMUM', math_('MULTIPLY', math_('SUBTRACT', K, 1.0), G["Between"]), 1.0)

    def cylinder(fill):
        c = N.new('GeometryNodeMeshCylinder'); c.fill_type = fill
        L.new(G["Around"], c.inputs['Vertices']); L.new(segs, c.inputs['Side Segments'])
        if 'Fill Segments' in c.inputs:
            c.inputs['Fill Segments'].default_value = 1
        return c.outputs['Mesh']

    sw = N.new('GeometryNodeSwitch'); sw.input_type = 'GEOMETRY'
    L.new(G["Caps"], sw.inputs['Switch']); L.new(cylinder('NONE'), sw.inputs['False']); L.new(cylinder('NGON'), sw.inputs['True'])
    mesh = sw.outputs[0]

    idx = N.new('GeometryNodeInputIndex').outputs[0]
    ring = math_('FLOOR', math_('DIVIDE', idx, G["Around"]))
    i = math_('FLOORED_MODULO', idx, G["Around"])
    t = math_('DIVIDE', ring, G["Between"])
    k1 = math_('MINIMUM', math_('FLOOR', t), math_('MAXIMUM', math_('SUBTRACT', K, 2.0), 0.0))
    f = math_('MINIMUM', math_('SUBTRACT', t, k1), 1.0)
    last = math_('SUBTRACT', K, 1.0)
    ks = (math_('MAXIMUM', math_('SUBTRACT', k1, 1.0), 0.0), k1,
          math_('MINIMUM', math_('ADD', k1, 1.0), last), math_('MINIMUM', math_('ADD', k1, 2.0), last))
    pos_in = N.new('GeometryNodeInputPosition').outputs[0]
    P = []
    for k in ks:
        si = N.new('GeometryNodeSampleIndex'); si.data_type = 'FLOAT_VECTOR'; si.domain = 'POINT'
        L.new(prof, si.inputs['Geometry']); L.new(pos_in, si.inputs['Value'])
        L.new(math_('MULTIPLY_ADD', k, G["Around"], i), si.inputs['Index'])
        P.append(si.outputs[0])
    # Catmull-Rom through the profiles: 0.5 * (2 P1 + (P2 - P0) f + (2 P0 - 5 P1 + 4 P2 - P3) f^2 + (3 P1 - P0 - 3 P2 + P3) f^3)
    f2, f3 = math_('MULTIPLY', f, f), math_('MULTIPLY', math_('MULTIPLY', f, f), f)
    P0, P1, P2, P3 = P
    a = vmath('SCALE', P1, scale=2.0)
    b = vmath('SCALE', vmath('SUBTRACT', P2, P0), scale=f)
    c = vmath('SCALE', vmath('ADD', vmath('SUBTRACT', vmath('SCALE', P0, scale=2.0), vmath('SCALE', P1, scale=5.0)),
                             vmath('SUBTRACT', vmath('SCALE', P2, scale=4.0), P3)), scale=f2)
    d = vmath('SCALE', vmath('ADD', vmath('SUBTRACT', vmath('SCALE', P1, scale=3.0), P0),
                             vmath('SUBTRACT', P3, vmath('SCALE', P2, scale=3.0))), scale=f3)
    pos = vmath('SCALE', vmath('ADD', vmath('ADD', a, b), vmath('ADD', c, d)), scale=0.5)
    sp = N.new('GeometryNodeSetPosition'); L.new(mesh, sp.inputs['Geometry']); L.new(pos, sp.inputs['Position'])
    fl = N.new('GeometryNodeFlipFaces'); L.new(sp.outputs[0], fl.inputs['Mesh']); L.new(G["Flip"], fl.inputs['Selection'])
    sm = N.new('GeometryNodeSetMaterial'); L.new(fl.outputs[0], sm.inputs['Geometry']); L.new(G["Material"], sm.inputs['Material'])
    ss = N.new('GeometryNodeSetShadeSmooth'); L.new(sm.outputs[0], ss.inputs[0])
    # UVs: U round the section (its seam's faces brought round to their own side), V along
    u = math_('DIVIDE', i, G["Around"])
    onf = N.new('GeometryNodeFieldOnDomain'); onf.data_type = 'FLOAT'; onf.domain = 'FACE'; L.new(u, onf.inputs[0])
    u = math_('ADD', u, math_('GREATER_THAN', math_('SUBTRACT', onf.outputs[0], u), 0.5))
    v = math_('DIVIDE', math_('MULTIPLY', math_('DIVIDE', ring, segs), G["Loft Length"]), G["V Length"])
    uv = N.new('ShaderNodeCombineXYZ'); L.new(math_('MULTIPLY_ADD', u, G["U Width"], G["U Start"]), uv.inputs[0]); L.new(v, uv.inputs[1])
    st = N.new('GeometryNodeStoreNamedAttribute'); st.data_type = 'FLOAT2'; st.domain = 'CORNER'
    st.inputs['Name'].default_value = "UVMap"; L.new(ss.outputs[0], st.inputs['Geometry']); L.new(uv.outputs[0], st.inputs['Value'])
    # ---- the cut: faces near the fin or on its lee side go (the shroud is open there) ----
    oi = N.new('GeometryNodeObjectInfo'); oi.transform_space = 'RELATIVE'; L.new(G["Cut Object"], oi.inputs['Object'])
    inv = N.new('FunctionNodeInvertMatrix'); L.new(oi.outputs['Transform'], inv.inputs['Matrix'])

    def cut_at(p, parts=False):
        """Whether point p (this object's space) is cut away: within Cut Radius of the fin, or on its lee
        side (the fin's local Z above Lee Offset)."""
        prox = N.new('GeometryNodeProximity'); prox.target_element = 'FACES'
        L.new(oi.outputs['Geometry'], prox.inputs['Target']); L.new(p, prox.inputs['Source Position'])
        tp = N.new('FunctionNodeTransformPoint'); L.new(p, tp.inputs['Vector']); L.new(inv.outputs['Matrix'], tp.inputs['Transform'])
        sep = N.new('ShaderNodeSeparateXYZ'); L.new(tp.outputs[0], sep.inputs[0])
        near = N.new('FunctionNodeCompare'); near.data_type = 'FLOAT'; near.operation = 'LESS_THAN'
        L.new(prox.outputs['Distance'], near.inputs['A']); L.new(G["Cut Radius"], near.inputs['B'])
        lee = N.new('FunctionNodeCompare'); lee.data_type = 'FLOAT'; lee.operation = 'GREATER_THAN'
        L.new(sep.outputs[2], lee.inputs['A']); L.new(G["Lee Offset"], lee.inputs['B'])
        # the clearance round the fin only along its chord (the shroud's ends stay closed below the fin);
        # the lee side only where the point sits over the fin: a ray from it down the fin's normal (its
        # local -Z) hits the fin. Ahead of the leading edge (or past the tip or trailing edge) it misses,
        # so the shroud wraps round the leading edge and only what's over the fin's lee face goes.
        span = math_('MULTIPLY', math_('GREATER_THAN', sep.outputs[0], G["Cut Start"]), math_('LESS_THAN', sep.outputs[0], G["Cut End"]))
        near_span = N.new('FunctionNodeBooleanMath'); near_span.operation = 'AND'; L.new(near.outputs[0], near_span.inputs[0]); L.new(span, near_span.inputs[1])
        down = N.new('FunctionNodeTransformDirection'); down.inputs['Direction'].default_value = (0.0, 0.0, -1.0)
        L.new(oi.outputs['Transform'], down.inputs['Transform'])
        # inboard of the root a ray would slip past the root edge: start it at the root (along the span),
        # so only the chord position decides there; ahead of the leading edge it still misses
        cl = N.new('ShaderNodeCombineXYZ'); L.new(sep.outputs[0], cl.inputs[0]); L.new(sep.outputs[2], cl.inputs[2])
        L.new(math_('MAXIMUM', sep.outputs[1], G["Root Y"]), cl.inputs[1])
        src = N.new('FunctionNodeTransformPoint'); L.new(cl.outputs[0], src.inputs['Vector']); L.new(oi.outputs['Transform'], src.inputs['Transform'])
        ray = N.new('GeometryNodeRaycast'); L.new(oi.outputs['Geometry'], ray.inputs['Target Geometry'])
        L.new(src.outputs[0], ray.inputs['Source Position']); L.new(down.outputs[0], ray.inputs['Ray Direction'])
        ray.inputs['Ray Length'].default_value = 50.0
        over = N.new('FunctionNodeBooleanMath'); over.operation = 'AND'; L.new(lee.outputs[0], over.inputs[0]); L.new(ray.outputs['Is Hit'], over.inputs[1])
        o = N.new('FunctionNodeBooleanMath'); o.operation = 'OR'; L.new(near_span.outputs[0], o.inputs[0]); L.new(over.outputs[0], o.inputs[1])
        a = N.new('FunctionNodeBooleanMath'); a.operation = 'AND'; L.new(G["Cut"], a.inputs[0]); L.new(o.outputs[0], a.inputs[1])
        if parts:
            def gate(x):
                g_ = N.new('FunctionNodeBooleanMath'); g_.operation = 'AND'; L.new(G["Cut"], g_.inputs[0]); L.new(x, g_.inputs[1])
                return g_.outputs[0]
            return gate(near_span.outputs[0]), gate(over.outputs[0]), prox.outputs['Position']
        return a.outputs[0]

    bo = N.new('GeometryNodeObjectInfo'); bo.transform_space = 'RELATIVE'; L.new(G["Body Object"], bo.inputs['Object'])

    def nearest_body(p):
        """The body's outer skin over p, along the line out from the hull's axis (this object's X: the
        Body and Nose frames): (more than Body Depth inside it?, the skin point, the outward direction).
        A ray from well outside, in towards the axis through p, meets the outer skin first: p is inside by
        how far that hit is beyond it. Rays rather than the nearest surface: the aft skirt has an inner
        wall and the aft dome inside it, which a nearest-surface test or a ray out from p meet first.
        No Body Object: never inside."""
        far = 30.0
        sp_ = N.new('ShaderNodeSeparateXYZ'); L.new(p, sp_.inputs[0])
        rad = N.new('ShaderNodeCombineXYZ'); L.new(sp_.outputs[1], rad.inputs[1]); L.new(sp_.outputs[2], rad.inputs[2])
        out_d = vmath('NORMALIZE', rad.outputs[0])
        ray = N.new('GeometryNodeRaycast'); L.new(bo.outputs['Geometry'], ray.inputs['Target Geometry'])
        L.new(vmath('ADD', p, vmath('SCALE', out_d, scale=far)), ray.inputs['Source Position'])
        L.new(vmath('SCALE', out_d, scale=-1.0), ray.inputs['Ray Direction']); ray.inputs['Ray Length'].default_value = 2 * far
        depth = math_('SUBTRACT', far, ray.outputs['Hit Distance'])          # > 0: the skin is beyond p
        deep = math_('MULTIPLY', ray.outputs['Is Hit'], math_('GREATER_THAN', depth, G["Body Depth"]))
        return deep, ray.outputs['Hit Position'], out_d

    # the body's ends (along X): nothing past them either (the aft shroud would run past the skirt)
    bst = N.new('GeometryNodeAttributeStatistic'); bst.data_type = 'FLOAT'; bst.domain = 'POINT'
    bsep = N.new('ShaderNodeSeparateXYZ'); L.new(N.new('GeometryNodeInputPosition').outputs[0], bsep.inputs[0])
    L.new(bo.outputs['Geometry'], bst.inputs['Geometry']); L.new(bsep.outputs[0], bst.inputs['Attribute'])

    def past_ends(p):
        """Whether p is more than Body Depth beyond the body's ends along X (no body: never)."""
        sx = N.new('ShaderNodeSeparateXYZ'); L.new(p, sx.inputs[0])
        lo = math_('LESS_THAN', sx.outputs[0], math_('SUBTRACT', bst.outputs['Min'], G["Body Depth"]))
        hi = math_('GREATER_THAN', sx.outputs[0], math_('ADD', bst.outputs['Max'], G["Body Depth"]))
        some = math_('GREATER_THAN', bst.outputs['Range'], 0.0)
        return math_('MULTIPLY', math_('MAXIMUM', lo, hi), some)

    def inside_body(p):
        return math_('MAXIMUM', nearest_body(p)[0], past_ends(p))

    # tested at the corners: a face goes if any corner is over the fin (a face tested at its centre could
    # stick out up to half its size), or if all its corners are inside the body (the edge that meets the
    # hull stays, so there's no gap at the join)
    pos = N.new('GeometryNodeInputPosition').outputs[0]
    near_c, over_c, fin_p = cut_at(pos, parts=True)
    fod = N.new('GeometryNodeFieldOnDomain'); fod.data_type = 'FLOAT'; fod.domain = 'POINT'
    L.new(over_c, fod.inputs[0])
    fnr = N.new('GeometryNodeFieldOnDomain'); fnr.data_type = 'FLOAT'; fnr.domain = 'POINT'
    L.new(near_c, fnr.inputs[0])
    fin = N.new('GeometryNodeFieldOnDomain'); fin.data_type = 'FLOAT'; fin.domain = 'POINT'
    # (inside the hull only: what's past the body's ends is flattened onto them below, the end cap with it)
    L.new(math_('MULTIPLY', nearest_body(pos)[0], math_('SUBTRACT', 1.0, past_ends(pos))), fin.inputs[0])
    gone = math_('MAXIMUM', math_('GREATER_THAN', fod.outputs[0], 0.001),
                 math_('MAXIMUM', math_('GREATER_THAN', fin.outputs[0], 0.999), math_('GREATER_THAN', fnr.outputs[0], 0.999)))
    dshell = N.new('GeometryNodeDeleteGeometry'); dshell.domain = 'FACE'
    L.new(st.outputs[0], dshell.inputs['Geometry']); L.new(math_('GREATER_THAN', gone, 0.5), dshell.inputs['Selection'])
    # what's left inside the fin's clearance: out to it (a smooth edge along the fin, not whole faces' steps)
    pos2 = N.new('GeometryNodeInputPosition').outputs[0]
    nc2, _, fp2 = cut_at(pos2, parts=True)
    away = vmath('SUBTRACT', pos2, fp2)
    clr = N.new('GeometryNodeSetPosition'); L.new(dshell.outputs[0], clr.inputs['Geometry']); L.new(nc2, clr.inputs['Selection'])
    L.new(vmath('ADD', fp2, vmath('SCALE', vmath('NORMALIZE', away), scale=G["Cut Radius"])), clr.inputs['Position'])
    dshell = clr
    # what's left still inside (the faces that cross the hull, the end caps): onto the hull, 1 mm out
    ins, near_p, near_n = nearest_body(N.new('GeometryNodeInputPosition').outputs[0])
    shell = N.new('GeometryNodeSetPosition'); L.new(dshell.outputs[0], shell.inputs['Geometry'])
    L.new(math_('MULTIPLY', ins, math_('SUBTRACT', 1.0, past_ends(N.new('GeometryNodeInputPosition').outputs[0]))), shell.inputs['Selection'])
    L.new(vmath('ADD', near_p, vmath('SCALE', vmath('NORMALIZE', near_n), scale=0.001)), shell.inputs['Position'])
    # ... and past the body's ends: onto the end plane (a flat end, flush with the body's)
    epos = N.new('ShaderNodeSeparateXYZ'); L.new(N.new('GeometryNodeInputPosition').outputs[0], epos.inputs[0])
    ex = math_('MINIMUM', math_('MAXIMUM', epos.outputs[0], bst.outputs['Min']), bst.outputs['Max'])
    ec = N.new('ShaderNodeCombineXYZ'); L.new(ex, ec.inputs[0]); L.new(epos.outputs[1], ec.inputs[1]); L.new(epos.outputs[2], ec.inputs[2])
    shell_e = N.new('GeometryNodeSetPosition'); L.new(shell.outputs[0], shell_e.inputs['Geometry'])
    L.new(past_ends(N.new('GeometryNodeInputPosition').outputs[0]), shell_e.inputs['Selection'])
    L.new(ec.outputs[0], shell_e.inputs['Position'])
    shell = shell_e

    # ---- tiles: a hex lattice laid out over the surface (metres round and along), every tile corner
    # carried onto it through the loft's own grid, lifted along its normal ----
    grid = sp.outputs[0]
    clen = N.new('GeometryNodeCurveLength'); L.new(prof, clen.inputs[0])
    perim = math_('DIVIDE', clen.outputs[0], math_('MAXIMUM', K, 1.0))          # mean section perimeter
    length = math_('MAXIMUM', G["Loft Length"], 0.01)
    at = G["Tile Radius"]
    w = math_('MULTIPLY', at, math.sqrt(3.0))
    cols = math_('ADD', math_('CEIL', math_('DIVIDE', perim, w)), 2.0)
    rows_t = math_('ADD', math_('CEIL', math_('DIVIDE', length, math_('MULTIPLY', at, 1.5))), 2.0)
    pts = N.new('GeometryNodePoints'); L.new(math_('MULTIPLY', cols, rows_t), pts.inputs['Count'])
    pidx = N.new('GeometryNodeInputIndex').outputs[0]
    ii = math_('FLOOR', math_('DIVIDE', pidx, cols))
    jj = math_('FLOORED_MODULO', pidx, cols)
    Um = math_('MULTIPLY', math_('ADD', jj, math_('MULTIPLY', math_('FLOORED_MODULO', ii, 2.0), 0.5)), w)
    Vm = math_('MULTIPLY', ii, math_('MULTIPLY', at, 1.5))

    def surface(um, vm, lift=None):
        """The loft surface at (um round, vm along, metres) by its grid: position (lifted along the normal)."""
        a = math_('DIVIDE', math_('MULTIPLY', um, G["Around"]), perim)
        bb = math_('DIVIDE', math_('MULTIPLY', vm, segs), length)
        r0 = math_('MINIMUM', math_('MAXIMUM', math_('FLOOR', bb), 0.0), math_('SUBTRACT', segs, 1.0))
        fb = math_('MINIMUM', math_('MAXIMUM', math_('SUBTRACT', bb, r0), 0.0), 1.0)
        i0 = math_('FLOORED_MODULO', math_('FLOOR', a), G["Around"])
        i1 = math_('FLOORED_MODULO', math_('ADD', i0, 1.0), G["Around"])
        fa = math_('SUBTRACT', a, math_('FLOOR', a))
        r1 = math_('ADD', r0, 1.0)

        def at_grid(r, i, value):
            si = N.new('GeometryNodeSampleIndex'); si.data_type = 'FLOAT_VECTOR'; si.domain = 'POINT'
            L.new(grid, si.inputs['Geometry']); L.new(value, si.inputs['Value'])
            L.new(math_('MULTIPLY_ADD', r, G["Around"], i), si.inputs['Index'])
            return si.outputs[0]

        def bilerp(value_fn):
            p00, p01 = at_grid(r0, i0, value_fn()), at_grid(r0, i1, value_fn())
            p10, p11 = at_grid(r1, i0, value_fn()), at_grid(r1, i1, value_fn())
            mx0 = N.new('ShaderNodeMix'); mx0.data_type = 'VECTOR'; L.new(fa, mx0.inputs[0]); L.new(p00, mx0.inputs[4]); L.new(p01, mx0.inputs[5])
            mx1 = N.new('ShaderNodeMix'); mx1.data_type = 'VECTOR'; L.new(fa, mx1.inputs[0]); L.new(p10, mx1.inputs[4]); L.new(p11, mx1.inputs[5])
            mx = N.new('ShaderNodeMix'); mx.data_type = 'VECTOR'; L.new(fb, mx.inputs[0]); L.new(mx0.outputs[1], mx.inputs[4]); L.new(mx1.outputs[1], mx.inputs[5])
            return mx.outputs[1]

        p = bilerp(lambda: N.new('GeometryNodeInputPosition').outputs[0])
        if lift is None:
            return p
        nrm = vmath('NORMALIZE', bilerp(lambda: N.new('GeometryNodeInputNormal').outputs[0]))
        nrm = vmath('SCALE', nrm, scale=math_('SUBTRACT', 1.0, math_('MULTIPLY', G["Flip"], 2.0)))
        return vmath('ADD', p, vmath('SCALE', nrm, scale=lift))

    centre = surface(Um, Vm)
    # a tile goes if its centre or any corner is cut (like the shell's faces): none hangs over the fin
    # ... or sinks more than Body Depth into the body anywhere
    def cut_or_in(q):
        o_ = N.new('FunctionNodeBooleanMath'); o_.operation = 'OR'
        L.new(cut_at(q), o_.inputs[0]); L.new(inside_body(q), o_.inputs[1])
        return o_.outputs[0]

    cut_any = cut_or_in(centre)
    for k in range(6):
        ang = math.radians(90 + 60 * k)                 # the lattice's hexes: corners along V
        cu = cut_or_in(surface(math_('MULTIPLY_ADD', at, math.cos(ang), Um), math_('MULTIPLY_ADD', at, math.sin(ang), Vm)))
        orb = N.new('FunctionNodeBooleanMath'); orb.operation = 'OR'; L.new(cut_any, orb.inputs[0]); L.new(cu, orb.inputs[1])
        cut_any = orb.outputs[0]
    # ... or would reach past the body's ends (its corners are clamped to the loft, so test a radius out)
    for sx_ in (-1.0, 1.0):
        off = N.new('ShaderNodeCombineXYZ'); L.new(math_('MULTIPLY', at, sx_), off.inputs[0])
        orb = N.new('FunctionNodeBooleanMath'); orb.operation = 'OR'; L.new(cut_any, orb.inputs[0])
        L.new(past_ends(vmath('ADD', centre, off.outputs[0])), orb.inputs[1])
        cut_any = orb.outputs[0]
    keep = N.new('FunctionNodeBooleanMath'); keep.operation = 'NOT'; L.new(cut_any, keep.inputs[0])
    inside = math_('MULTIPLY', math_('LESS_THAN', Um, perim), math_('LESS_THAN', Vm, math_('ADD', length, math_('MULTIPLY', at, 0.5))))
    ok = N.new('FunctionNodeBooleanMath'); ok.operation = 'AND'; L.new(keep.outputs[0], ok.inputs[0]); L.new(inside, ok.inputs[1])
    gpts = N.new('GeometryNodeStoreNamedAttribute'); gpts.data_type = 'BOOLEAN'; gpts.inputs['Name'].default_value = "keep"
    L.new(pts.outputs[0], gpts.inputs['Geometry']); L.new(ok.outputs[0], gpts.inputs['Value'])
    spp = N.new('GeometryNodeSetPosition'); L.new(gpts.outputs[0], spp.inputs['Geometry'])
    cxyz = N.new('ShaderNodeCombineXYZ'); L.new(Um, cxyz.inputs[0]); L.new(Vm, cxyz.inputs[1]); L.new(cxyz.outputs[0], spp.inputs['Position'])
    kn = N.new('GeometryNodeInputNamedAttribute'); kn.data_type = 'BOOLEAN'; kn.inputs['Name'].default_value = "keep"
    nk = N.new('FunctionNodeBooleanMath'); nk.operation = 'NOT'; L.new(kn.outputs[0], nk.inputs[0])
    dk = N.new('GeometryNodeDeleteGeometry'); dk.domain = 'POINT'; L.new(spp.outputs[0], dk.inputs['Geometry']); L.new(nk.outputs[0], dk.inputs['Selection'])
    # one tile: a hexagon with the heat shield tiles' attributes (tile_top, tile_edge, tile_local), subdivided once
    cyl = N.new('GeometryNodeMeshCylinder'); cyl.fill_type = 'TRIANGLE_FAN'
    cyl.inputs['Vertices'].default_value = 6
    if 'Fill Segments' in cyl.inputs:
        cyl.inputs['Fill Segments'].default_value = 2
    L.new(at, cyl.inputs['Radius']); cyl.inputs['Depth'].default_value = 1.0
    cp = N.new('ShaderNodeSeparateXYZ'); L.new(N.new('GeometryNodeInputPosition').outputs[0], cp.inputs[0])

    def store(geo, name, value, dtype='FLOAT', domain='POINT'):
        n = N.new('GeometryNodeStoreNamedAttribute'); n.data_type = dtype; n.domain = domain
        n.inputs['Name'].default_value = name; L.new(geo, n.inputs['Geometry']); link(value, n.inputs['Value'])
        return n.outputs[0]

    c30 = math.cos(math.radians(30))
    d1 = math_('ABSOLUTE', math_('ADD', math_('MULTIPLY', cp.outputs[0], c30), math_('MULTIPLY', cp.outputs[1], 0.5)))
    d2 = math_('ABSOLUTE', cp.outputs[1])
    d3 = math_('ABSOLUTE', math_('SUBTRACT', math_('MULTIPLY', cp.outputs[1], 0.5), math_('MULTIPLY', cp.outputs[0], c30)))
    edge = math_('DIVIDE', math_('MAXIMUM', math_('MAXIMUM', d1, d2), d3), math_('MULTIPLY', at, c30))
    tile = store(cyl.outputs['Mesh'], "tile_top", math_('GREATER_THAN', cp.outputs[2], 0.0))
    tile = store(tile, "tile_edge", edge)
    lc = N.new('ShaderNodeCombineXYZ'); L.new(math_('DIVIDE', cp.outputs[0], at), lc.inputs[0]); L.new(math_('DIVIDE', cp.outputs[1], at), lc.inputs[1])
    tile = store(tile, "tile_local", lc.outputs[0], 'FLOAT_VECTOR')
    # the lattice's hexes have corners along V (rows 1.5 radii apart, columns sqrt 3 radii): the
    # cylinder's are along X, so turn it a quarter (its attributes, stored above, go with its points)
    rot = N.new('GeometryNodeTransform'); L.new(tile, rot.inputs['Geometry'])
    rot.inputs['Rotation'].default_value = (0.0, 0.0, math.pi / 2)
    sub = N.new('GeometryNodeSubdivideMesh'); L.new(rot.outputs[0], sub.inputs['Mesh']); sub.inputs['Level'].default_value = 1
    tri = N.new('GeometryNodeTriangulate'); L.new(sub.outputs[0], tri.inputs['Mesh'])
    inst = N.new('GeometryNodeInstanceOnPoints'); L.new(dk.outputs[0], inst.inputs['Points']); L.new(tri.outputs[0], inst.inputs['Instance'])
    shrink = math_('SUBTRACT', 1.0, math_('DIVIDE', G["Tile Gap"], w))
    sc = N.new('ShaderNodeCombineXYZ'); L.new(shrink, sc.inputs[0]); L.new(shrink, sc.inputs[1]); sc.inputs[2].default_value = 1.0
    L.new(sc.outputs[0], inst.inputs['Scale'])
    rnd = N.new('FunctionNodeRandomValue'); rnd.data_type = 'FLOAT'; rnd.inputs['Seed'].default_value = 31
    ti = store(inst.outputs[0], "tile_random", rnd.outputs[0], domain="INSTANCE")
    real_t = N.new('GeometryNodeRealizeInstances'); L.new(ti, real_t.inputs[0])
    tiles = store(real_t.outputs[0], "tile_a", at)
    tiles = store(tiles, "joint", 1.0)                 # glued round a tight curve: mortar in the joints
    tiles = store(tiles, "smear", 1.0)                 # glued: smears all over, randomised by the material
    vp = N.new('ShaderNodeSeparateXYZ'); L.new(N.new('GeometryNodeInputPosition').outputs[0], vp.inputs[0])
    tnamed = N.new('GeometryNodeInputNamedAttribute'); tnamed.data_type = 'FLOAT'; tnamed.inputs['Name'].default_value = "tile_top"
    lift = math_('MULTIPLY_ADD', tnamed.outputs[0], G["Tile Thickness"], G["Coating"])
    tsp = N.new('GeometryNodeSetPosition'); L.new(tiles, tsp.inputs['Geometry'])
    L.new(surface(vp.outputs[0], vp.outputs[1], lift), tsp.inputs['Position'])
    tfl = N.new('GeometryNodeFlipFaces'); L.new(tsp.outputs[0], tfl.inputs['Mesh'])
    nf = N.new('FunctionNodeBooleanMath'); nf.operation = 'NOT'; L.new(G["Flip"], nf.inputs[0]); L.new(nf.outputs[0], tfl.inputs['Selection'])
    tsm = N.new('GeometryNodeSetMaterial'); L.new(tfl.outputs[0], tsm.inputs['Geometry']); L.new(G["Tile Material"], tsm.inputs['Material'])
    # the under-seal: the (cut) surface, lifted by Coating, matte black: everywhere there are tiles
    csp = N.new('GeometryNodeSetPosition'); L.new(shell.outputs[0], csp.inputs['Geometry'])
    L.new(vmath('SCALE', N.new('GeometryNodeInputNormal').outputs[0], scale=G["Coating"]), csp.inputs['Offset'])
    csm = N.new('GeometryNodeSetMaterial'); L.new(csp.outputs[0], csm.inputs['Geometry']); L.new(G["Coating Material"], csm.inputs['Material'])
    tj = N.new('GeometryNodeJoinGeometry'); L.new(tsm.outputs[0], tj.inputs[0]); L.new(csm.outputs[0], tj.inputs[0])
    # Hull UVs: the bake shell's UVs at the nearest point of it, then up to its tile tops
    uo = N.new('GeometryNodeObjectInfo'); uo.transform_space = 'RELATIVE'; L.new(G["UV Object"], uo.inputs['Object'])
    huv = N.new('GeometryNodeInputNamedAttribute'); huv.data_type = 'FLOAT_VECTOR'; huv.inputs['Name'].default_value = "UVMap"
    snu = N.new('GeometryNodeSampleNearestSurface'); snu.data_type = 'FLOAT_VECTOR'
    L.new(uo.outputs['Geometry'], snu.inputs['Mesh']); L.new(huv.outputs[0], snu.inputs['Value'])
    L.new(N.new('GeometryNodeInputPosition').outputs[0], snu.inputs['Sample Position'])
    suv = N.new('GeometryNodeStoreNamedAttribute'); suv.data_type = 'FLOAT2'; suv.domain = 'CORNER'
    mz = N.new('GeometryNodeTransform'); L.new(shell.outputs[0], mz.inputs['Geometry']); mz.inputs['Scale'].default_value = (1.0, 1.0, -1.0)
    mzf = N.new('GeometryNodeFlipFaces'); L.new(mz.outputs[0], mzf.inputs['Mesh'])
    mzj = N.new('GeometryNodeJoinGeometry'); L.new(shell.outputs[0], mzj.inputs[0]); L.new(mzf.outputs[0], mzj.inputs[0])
    mzs = N.new('GeometryNodeSwitch'); mzs.input_type = 'GEOMETRY'
    L.new(G["Mirror Z"], mzs.inputs['Switch']); L.new(shell.outputs[0], mzs.inputs['False']); L.new(mzj.outputs[0], mzs.inputs['True'])
    suv.inputs['Name'].default_value = "UVMap"; L.new(mzs.outputs[0], suv.inputs['Geometry']); L.new(snu.outputs['Value'], suv.inputs['Value'])
    lsp = N.new('GeometryNodeSetPosition'); L.new(suv.outputs[0], lsp.inputs['Geometry'])
    # along the shell's own normal at that point (the shroud's own turns sideways at its edges and caps):
    # at the join the shroud lands exactly on the shell's tile tops
    snn = N.new('GeometryNodeSampleNearestSurface'); snn.data_type = 'FLOAT_VECTOR'
    L.new(uo.outputs['Geometry'], snn.inputs['Mesh']); L.new(N.new('GeometryNodeInputNormal').outputs[0], snn.inputs['Value'])
    L.new(N.new('GeometryNodeInputPosition').outputs[0], snn.inputs['Sample Position'])
    # by the shell's own height above the hull there (its tile tops where it's tiled, flush in its margins),
    # no more than Lift
    snp = N.new('GeometryNodeSampleNearestSurface'); snp.data_type = 'FLOAT_VECTOR'
    L.new(uo.outputs['Geometry'], snp.inputs['Mesh']); L.new(N.new('GeometryNodeInputPosition').outputs[0], snp.inputs['Value'])
    L.new(N.new('GeometryNodeInputPosition').outputs[0], snp.inputs['Sample Position'])
    _, hull_p, hull_n = nearest_body(N.new('GeometryNodeInputPosition').outputs[0])
    hdot = N.new('ShaderNodeVectorMath'); hdot.operation = 'DOT_PRODUCT'
    L.new(vmath('SUBTRACT', snp.outputs['Value'], hull_p), hdot.inputs[0]); L.new(vmath('NORMALIZE', hull_n), hdot.inputs[1])
    local_lift = math_('MINIMUM', math_('MAXIMUM', hdot.outputs['Value'], 0.0), G["Lift"])
    L.new(vmath('SCALE', vmath('NORMALIZE', snn.outputs['Value']), scale=local_lift), lsp.inputs['Offset'])
    hsw = N.new('GeometryNodeSwitch'); hsw.input_type = 'GEOMETRY'
    L.new(G["Hull UVs"], hsw.inputs['Switch']); L.new(shell.outputs[0], hsw.inputs['False']); L.new(lsp.outputs[0], hsw.inputs['True'])
    solid = _solid_branch(N, L, G, math_, vmath, link, st.outputs[0], oi, inv, bo, bst, uo, snu)
    ssw = N.new('GeometryNodeSwitch'); ssw.input_type = 'GEOMETRY'
    L.new(G["Solid"], ssw.inputs['Switch']); L.new(hsw.outputs[0], ssw.inputs['False']); L.new(solid, ssw.inputs['True'])
    out_sw = N.new('GeometryNodeSwitch'); out_sw.input_type = 'GEOMETRY'
    L.new(G["Tiles"], out_sw.inputs['Switch']); L.new(ssw.outputs[0], out_sw.inputs['False']); L.new(tj.outputs[0], out_sw.inputs['True'])
    L.new(out_sw.outputs[0], go.inputs[0])
    for n_, node in enumerate(N):
        node.location = ((n_ % 10) * 200, -(n_ // 10) * 220)
    return ng


def _solid_branch(N, L, G, math_, vmath, link, loft, oi, inv, bo, bst, uo, snu):
    """The Solid shroud (see the group's inputs): loft (closed, its normals out) -> the cut solid, mirrored
    (Mirror Z) and UV'd (Hull UVs). oi/inv: the fin's Object Info and its inverse transform; bo: the Body
    Object's info, bst: its X statistics; uo: the UV Object's info; snu: Sample Nearest Surface of its UVs."""
    def node(t, **kw):
        n = N.new(t)
        for k, v in kw.items():
            setattr(n, k, v)
        return n

    def store(geo, name, value, domain='FACE'):
        n = node('GeometryNodeStoreNamedAttribute', data_type='FLOAT', domain=domain)
        n.inputs['Name'].default_value = name; L.new(geo, n.inputs['Geometry']); link(value, n.inputs['Value'])
        return n.outputs[0]

    def xyz(x, y, z):
        c = node('ShaderNodeCombineXYZ')
        for k, v in enumerate((x, y, z)):
            link(v, c.inputs[k])
        return c.outputs[0]

    def sep(v):
        n = node('ShaderNodeSeparateXYZ'); L.new(v, n.inputs[0])
        return n.outputs

    def setpos(geo, pos=None, offset=None, sel=None):
        n = node('GeometryNodeSetPosition'); L.new(geo, n.inputs['Geometry'])
        if pos is not None:
            L.new(pos, n.inputs['Position'])
        if offset is not None:
            L.new(offset, n.inputs['Offset'])
        if sel is not None:
            link(sel, n.inputs['Selection'])
        return n.outputs[0]

    def join(*geos):
        j = node('GeometryNodeJoinGeometry')
        for g in reversed(geos):
            L.new(g, j.inputs[0])
        return j.outputs[0]

    def flip(geo):
        n = node('GeometryNodeFlipFaces'); L.new(geo, n.inputs['Mesh'])
        return n.outputs[0]

    def delete(geo, sel, domain='POINT'):
        n = node('GeometryNodeDeleteGeometry', domain=domain); L.new(geo, n.inputs['Geometry']); link(sel, n.inputs['Selection'])
        return n.outputs[0]

    def pos():
        return node('GeometryNodeInputPosition').outputs[0]

    def tpoint(v, m):
        n = node('FunctionNodeTransformPoint'); L.new(v, n.inputs['Vector']); L.new(m, n.inputs['Transform'])
        return n.outputs[0]

    def hull(geo):
        n = node('GeometryNodeConvexHull'); L.new(geo, n.inputs['Geometry'])
        return n.outputs[0]

    sub = node('GeometryNodeSubdivisionSurface'); L.new(loft, sub.inputs['Mesh']); L.new(G["Subdivide"], sub.inputs['Level'])
    loft = sub.outputs[0]
    # the solid: the whole loft (its cut faces go dark below)
    wall = store(loft, "shroud_dark", 0.0)

    bb = node('GeometryNodeBoundBox'); L.new(loft, bb.inputs[0])
    bmin, bmax = sep(bb.outputs['Min']), sep(bb.outputs['Max'])
    xlo, xhi = bst.outputs['Min'], bst.outputs['Max']

    # -- the hull: a closed tube round the hull's axis (X), its surface on the hull's outer skin, or on the
    # UV Object (the heat shield's tile tops) where that's further out, Hull Embed in; over the loft's length
    x0 = math_('SUBTRACT', math_('MAXIMUM', math_('SUBTRACT', bmin[0], 0.1), xlo), 0.05)
    x1 = math_('ADD', math_('MINIMUM', math_('ADD', bmax[0], 0.1), xhi), 0.05)
    rings = math_('MINIMUM', math_('MAXIMUM', math_('CEIL', math_('DIVIDE', math_('SUBTRACT', x1, x0), G["Hull Step"])), 1.0), 3000.0)
    cyl = node('GeometryNodeMeshCylinder', fill_type='NGON')
    L.new(G["Hull Around"], cyl.inputs['Vertices']); L.new(rings, cyl.inputs['Side Segments'])
    cyl.inputs['Radius'].default_value = 1.0; cyl.inputs['Depth'].default_value = 1.0
    if 'Fill Segments' in cyl.inputs:
        cyl.inputs['Fill Segments'].default_value = 1
    cp = sep(pos())
    X = math_('MULTIPLY_ADD', math_('ADD', cp[2], 0.5), math_('SUBTRACT', x1, x0), x0)      # (z, x, y) -> (X, Y, Z): a rotation
    Xc = math_('MINIMUM', math_('MAXIMUM', X, math_('ADD', xlo, 0.002)), math_('SUBTRACT', xhi, 0.002))
    d = vmath('NORMALIZE', xyz(0.0, cp[0], cp[1]))
    far = 30.0
    src = vmath('ADD', xyz(Xc, 0.0, 0.0), vmath('SCALE', d, scale=far))
    dists = []
    for target in (bo, uo):
        ray = node('GeometryNodeRaycast'); L.new(target.outputs['Geometry'], ray.inputs['Target Geometry'])
        L.new(src, ray.inputs['Source Position']); L.new(vmath('SCALE', d, scale=-1.0), ray.inputs['Ray Direction'])
        ray.inputs['Ray Length'].default_value = 2 * far
        miss = math_('SUBTRACT', 1.0, ray.outputs['Is Hit'])
        dists.append(math_('MULTIPLY_ADD', miss, 2 * far, math_('MULTIPLY', ray.outputs['Is Hit'], ray.outputs['Hit Distance'])))
    R = math_('SUBTRACT', math_('SUBTRACT', far, math_('MINIMUM', dists[0], dists[1])), G["Hull Embed"])
    R = math_('MAXIMUM', R, 0.05)
    tube = setpos(cyl.outputs['Mesh'], pos=vmath('ADD', xyz(X, 0.0, 0.0), vmath('SCALE', d, scale=R)))

    # -- past the body's ends: a big box beyond each
    ends = []
    for sgn, xe in ((1.0, xhi), (-1.0, xlo)):
        cube = node('GeometryNodeMeshCube'); cube.inputs['Size'].default_value = (50.0, 60.0, 60.0)
        ends.append(setpos(cube.outputs['Mesh'], offset=xyz(math_('MULTIPLY_ADD', sgn, 25.0, xe), 0.0, 0.0)))

    # -- the fin and its tiles (Flap Tiles: they stand up to ~6 cm proud), their halves on the loft's side
    # (both carry a mirror twin): their convex hull (the flap is convex), Flap Gap out, booleaned away
    side = math_('SIGN', math_('ADD', bmin[2], bmax[2]))
    halves = []
    for info in (oi, None):
        if info is None:
            ti = node('GeometryNodeObjectInfo', transform_space='RELATIVE'); L.new(G["Flap Tiles"], ti.inputs['Object'])
            info = ti
        real = node('GeometryNodeRealizeInstances'); L.new(info.outputs['Geometry'], real.inputs[0])
        half = delete(real.outputs[0], math_('LESS_THAN', math_('MULTIPLY', sep(pos())[2], side), 0.0))
        mp = node('GeometryNodeMeshToPoints'); L.new(half, mp.inputs['Mesh'])
        halves.append(mp.outputs[0])
    clear = setpos(hull(join(*halves)), offset=vmath('SCALE', node('GeometryNodeInputNormal').outputs[0], scale=G["Flap Gap"]))

    # -- the top half, where it sits over the flap: everything on its lee side of Lee Offset (its local +Z;
    # the flap's mid-plane) over its planform, and inboard of its root (local Y below Root Y) over the root's
    # chord. Ahead of the leading edge nothing comes off: the shroud is a hood over the root of the leading
    # edge, the flap and its tiles booleaned out of it
    def lee_copy(geo, z, y=None):
        lq = sep(tpoint(pos(), inv.outputs['Matrix']))
        return setpos(geo, pos=tpoint(xyz(lq[0], lq[1] if y is None else y, z), oi.outputs['Transform']))
    fin_pts = halves[0]
    top = math_('ADD', G["Lee Offset"], 20.0)
    lroot = delete(fin_pts, math_('GREATER_THAN', sep(tpoint(pos(), inv.outputs['Matrix']))[1], math_('ADD', G["Root Y"], 0.05)))
    inboard = math_('SUBTRACT', G["Root Y"], 20.0)
    lee = hull(join(lee_copy(fin_pts, G["Lee Offset"]), lee_copy(fin_pts, top),
                    lee_copy(lroot, G["Lee Offset"], inboard), lee_copy(lroot, top, inboard)))
    gate_c = node('GeometryNodeSwitch', input_type='GEOMETRY')
    L.new(G["Cut"], gate_c.inputs['Switch']); L.new(clear, gate_c.inputs['True'])
    gate_l = node('GeometryNodeSwitch', input_type='GEOMETRY')
    L.new(G["Cut"], gate_l.inputs['Switch']); L.new(lee, gate_l.inputs['True'])
    bo_ = node('GeometryNodeMeshBoolean', operation='DIFFERENCE', solver='MANIFOLD')
    L.new(wall, bo_.inputs['Mesh 1'])
    # each cutter its own link into Mesh 2: joined into one mesh, their overlaps confuse the solver
    # (the lee cut was dropped)
    for c in (tube, ends[0], ends[1], gate_c.outputs[0], gate_l.outputs[0]):
        cm = node('GeometryNodeSetMaterial'); L.new(store(c, "shroud_dark", 1.0), cm.inputs['Geometry'])
        L.new(G["Material"], cm.inputs['Material'])          # (else the result carries an empty material slot)
        L.new(cm.outputs[0], bo_.inputs['Mesh 2'])
    cut = bo_.outputs['Mesh']

    # shading: smooth, sharp where the cuts meet the surface
    ss = node('GeometryNodeSetShadeSmooth', domain='FACE'); L.new(cut, ss.inputs[0]); ss.inputs['Shade Smooth'].default_value = True
    ea = node('GeometryNodeInputMeshEdgeAngle')
    se = node('GeometryNodeSetShadeSmooth', domain='EDGE'); L.new(ss.outputs[0], se.inputs[0])
    L.new(math_('LESS_THAN', ea.outputs['Unsigned Angle'], G["Smooth Angle"]), se.inputs['Shade Smooth'])
    sm = node('GeometryNodeSetMaterial'); L.new(se.outputs[0], sm.inputs['Geometry']); L.new(G["Material"], sm.inputs['Material'])
    geo = sm.outputs[0]

    # Mirror Z: the starboard copy (Z -> -Z, turned the right way out)
    mz = node('GeometryNodeTransform'); L.new(geo, mz.inputs['Geometry']); mz.inputs['Scale'].default_value = (1.0, 1.0, -1.0)
    mzs = node('GeometryNodeSwitch', input_type='GEOMETRY')
    L.new(G["Mirror Z"], mzs.inputs['Switch']); L.new(geo, mzs.inputs['False']); L.new(join(geo, flip(mz.outputs[0])), mzs.inputs['True'])
    geo = mzs.outputs[0]

    # Hull UVs: the outside wears the UV Object's UVs at the nearest point; the cut faces and the inside
    # a spot inside the dark swatch (spread a little so no face's UVs collapse to a point)
    dk = node('GeometryNodeInputNamedAttribute', data_type='FLOAT'); dk.inputs['Name'].default_value = "shroud_dark"
    q = sep(pos())
    du = math_('SUBTRACT', math_('MULTIPLY', math_('FRACT', math_('MULTIPLY', math_('MULTIPLY_ADD', q[2], 0.37, q[0]), 4.0)), 2.0), 1.0)
    dv = math_('SUBTRACT', math_('MULTIPLY', math_('FRACT', math_('MULTIPLY', math_('MULTIPLY_ADD', q[0], 0.61, q[1]), 4.0)), 2.0), 1.0)
    duv = vmath('ADD', G["Dark UV"], vmath('SCALE', xyz(du, dv, 0.0), scale=math_('MULTIPLY', G["Dark Size"], 0.8)))
    uvs = node('GeometryNodeSwitch', input_type='VECTOR')
    L.new(math_('GREATER_THAN', dk.outputs[0], 0.5), uvs.inputs['Switch']); L.new(snu.outputs['Value'], uvs.inputs['False']); L.new(duv, uvs.inputs['True'])
    suv = node('GeometryNodeStoreNamedAttribute', data_type='FLOAT2', domain='CORNER')
    suv.inputs['Name'].default_value = "UVMap"; L.new(geo, suv.inputs['Geometry']); L.new(uvs.outputs[0], suv.inputs['Value'])
    hs = node('GeometryNodeSwitch', input_type='GEOMETRY')
    L.new(G["Hull UVs"], hs.inputs['Switch']); L.new(geo, hs.inputs['False']); L.new(suv.outputs[0], hs.inputs['True'])
    return hs.outputs[0]


# --------------------------------------------------------------------------------------------------
# The starter shroud profiles

def _hull_bvh():
    dg = bpy.context.evaluated_depsgraph_get()
    verts, polys = [], []
    for n in HULL:
        o = bpy.data.objects[n]
        me = o.evaluated_get(dg).to_mesh()
        base = len(verts)
        verts += [o.matrix_world @ v.co for v in me.vertices]
        polys += [tuple(base + j for j in p.vertices) for p in me.polygons]
        o.evaluated_get(dg).to_mesh_clear()
    return BVHTree.FromPolygons(verts, polys)


def _inside_hull(bvh, p):
    r = math.hypot(p.y, p.z)
    if r < 1e-6:
        return True
    d = Vector((0.0, p.y / r, p.z / r))
    hit = bvh.ray_cast(Vector((p.x, 0, 0)) + d * 30.0, -d, 30.0)[0]
    return hit is None or r < math.hypot(hit.y, hit.z)


# profile plane -> the flap's frame: profile X = flap Y (out along the span), Y = flap Z (leeward),
# Z = flap X (along the hinge)
TO_FLAP = Matrix(((0, 0, 1, 0), (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 0, 1)))


def _profile_points_v1(flap, x, R, bvh, z_bottom):
    """A rounded section on the flap's windward side (its local -Z) between the plate's underside and the
    hull, in the profile's plane: from the plate, out round the bulge, onto the hull, and back inside."""
    M = flap.matrix_world
    phi_hull = -math.radians(150)
    for k in range(5, 181):                          # round from the plate's underside to the hull
        a = -math.radians(k)
        if _inside_hull(bvh, M @ Vector((x, R * math.cos(a), R * math.sin(a)))):
            phi_hull = a
            break
    mid = phi_hull * 0.5
    pts = [(0.85 * R, z_bottom + 0.02),                                         # in the plate's underside
           (R * math.cos(mid * 0.55), R * math.sin(mid * 0.55)),               # the bulge, plate side
           (R * math.cos(mid * 1.35), R * math.sin(mid * 1.35)),               # the bulge, hull side
           (0.95 * R * math.cos(phi_hull - 0.12), 0.95 * R * math.sin(phi_hull - 0.12)),   # into the hull
           (0.15 * R * math.cos(mid + math.pi), 0.15 * R * math.sin(mid + math.pi))]       # inside, by the hinge
    return pts


def _hull_point(bvh, flap, x, phi, R):
    """Where the ray from the hinge at angle phi meets the hull, and the hull's tangent there, both in
    the profile's plane (profile coordinates: X = the flap's Y, Y = its Z)."""
    M = flap.matrix_world
    Mi = M.inverted()
    far = M @ Vector((x, 1.6 * R * math.cos(phi), 1.6 * R * math.sin(phi)))
    loc, nrm, _, _ = bvh.find_nearest(far)
    ql = Mi @ loc
    nl = (Mi.to_3x3() @ nrm)
    t = Vector((nl.z, -nl.y))                     # in the plane (profile X, Y = flap Y, Z), along the hull
    t = Vector((t.x, t.y)).normalized() if t.length > 1e-9 else Vector((1.0, 0.0))
    return Vector((ql.y, ql.z)), t


def _profile_points(flap, x, R, bvh, z_bottom):
    """The starter section, filleted: from the plate's underside, out round the bulge and down onto the
    hull, meeting it tangentially (a point on the hull with its handles along the hull), then on inside.
    Returns [(point, left handle or None, right handle or None)] in the profile's plane; None = AUTO."""
    pts = _profile_points_v1(flap, x, R, bvh, z_bottom)
    M = flap.matrix_world
    phi_hull = -math.radians(150)
    for k in range(5, 181):
        a = -math.radians(k)
        if _inside_hull(bvh, M @ Vector((x, R * math.cos(a), R * math.sin(a)))):
            phi_hull = a
            break
    q, t = _hull_point(bvh, flap, x, phi_hull - 0.25, R)
    b2 = Vector(pts[2])
    if t.dot(q - b2) < 0:                               # run on from the bulge, not back to it
        t = -t
    h = 0.35 * R
    inside = q + t * (0.5 * R) - (q.normalized() * 0.15 * R if q.length > 1e-9 else Vector((0, 0)))
    out = [(Vector(pts[0]), None, None), (Vector(pts[1]), None, None), (b2, None, None),
           (q, q - t * h, q + t * h), (inside, None, None), (Vector(pts[4]), None, None)]
    return out


def _untouched(obj, flap, x, R, bvh, z_bottom):
    """Whether this profile is still the first starter shape (so it may be replaced)."""
    sp = obj.data.splines[0] if obj.data.splines else None
    ref = _profile_points_v1(flap, x, R, bvh, z_bottom)
    if sp is None or len(sp.bezier_points) != len(ref):
        return False
    return all(abs(bp.co.x - px) < 1e-4 and abs(bp.co.y - py) < 1e-4 and bp.handle_left_type == 'AUTO'
               for bp, (px, py) in zip(sp.bezier_points, ref))


def _make_profiles(flap, cfg, coll, bvh, only_untouched=False):
    co = np.array([v.co[:] for v in flap.data.vertices])
    root = co[np.abs(co[:, 1]) < 0.35]
    x0, x1 = float(root[:, 0].min()), float(root[:, 0].max())
    z_bottom = float(co[:, 2].min())
    hull_root = bpy.data.objects[cfg["root"]]
    made = []
    for k in range(PROFILES):
        s = k / (PROFILES - 1)
        x = x0 + (x1 - x0) * s
        taper = math.sin(math.pi * s) ** 0.5                       # full in the middle, small at the ends
        R = cfg["radius"] * (cfg["end"] + (1 - cfg["end"]) * taper)
        name = f"{cfg['name']} profile {k + 1:02d}"
        existing = bpy.data.objects.get(name)
        if only_untouched and existing is not None and not _untouched(existing, flap, x, R, bvh, z_bottom):
            made.append(existing)                        # yours: left as it is
            continue
        cu = bpy.data.curves.get(name) or bpy.data.curves.new(name, 'CURVE')
        cu.splines.clear(); cu.dimensions = '3D'
        sp = cu.splines.new('BEZIER')
        pts = _profile_points(flap, x, R, bvh, z_bottom)
        sp.bezier_points.add(len(pts) - 1)
        for bp, (p, hl, hr) in zip(sp.bezier_points, pts):
            bp.co = (p.x, p.y, 0.0)
            if hl is None:
                bp.handle_left_type = bp.handle_right_type = 'AUTO'
            else:
                bp.handle_left_type = bp.handle_right_type = 'ALIGNED'
                bp.handle_left = (hl.x, hl.y, 0.0); bp.handle_right = (hr.x, hr.y, 0.0)
        sp.use_cyclic_u = True
        o = bpy.data.objects.get(name)
        if o is None:
            o = bpy.data.objects.new(name, cu)
            coll.objects.link(o)
        o.parent = hull_root
        o.matrix_parent_inverse.identity()
        o.matrix_world = flap.matrix_world @ Matrix.Translation((x, 0, 0)) @ TO_FLAP
        o.hide_render = True
        made.append(o)
    return made, x1 - x0


EDITING_PROP = "Shroud editing"


def editing_toggle(tiles_obj="Heat shield tiles"):
    """A checkbox on the Scene (Properties > Scene > Custom Properties, "Shroud editing"): on while you edit the
    shroud profiles. The hull's heat shield tiles reference the aft shroud (their mortar blend near it), so
    every profile edit re-evaluated a million tiles (~0.8 s); with it on their modifier is off (they hide) and
    an edit takes ~0.1 s. A plain driver: no script auto-run needed."""
    sc = bpy.context.scene
    if EDITING_PROP not in sc.keys():
        sc[EDITING_PROP] = False
    ui = sc.id_properties_ui(EDITING_PROP)
    ui.update(description="On while editing the shroud profiles: hides the hull's heat shield tiles so edits don't lag")
    o = bpy.data.objects.get(tiles_obj)
    if o is None:
        return None
    m = next((m for m in o.modifiers if m.type == 'NODES'), None)
    if m is None:
        return None
    m.driver_remove("show_viewport")
    fc = m.driver_add("show_viewport")
    d = fc.driver; d.type = 'SCRIPTED'; d.expression = "1 - e"      # a simple expression: no Python needed
    v = d.variables.new(); v.name = "e"; v.type = 'SINGLE_PROP'
    v.targets[0].id_type = 'SCENE'; v.targets[0].id = sc; v.targets[0].data_path = f'["{EDITING_PROP}"]'
    return fc


def setup_shrouds(keep_profiles=True):
    ng = build_group()
    bvh = _hull_bvh()
    body = bpy.data.objects["Body"]
    top = bpy.data.collections.get(EDIT_COLL) or bpy.data.collections.new(EDIT_COLL)
    if top.name not in bpy.context.scene.collection.children:
        bpy.context.scene.collection.children.link(top)
    out = []
    for flap_name, cfg in SHROUDS.items():
        flap = bpy.data.objects[flap_name]
        cname = f"{cfg['name']} profiles"
        coll = bpy.data.collections.get(cname) or bpy.data.collections.new(cname)
        if coll.name not in top.children:
            top.children.link(coll)
        # keep_profiles: profiles you've edited stay; untouched starter ones get the current starter shape
        _, length = _make_profiles(flap, cfg, coll, bvh, only_untouched=keep_profiles and len(coll.objects) > 0)
        co = np.array([v.co[:] for v in flap.data.vertices])
        root_x = co[np.abs(co[:, 1]) < 0.35][:, 0]
        cut_start, cut_end = float(root_x.min()) + CUT_INSET, float(root_x.max()) - CUT_INSET
        root_y = float(co[:, 1].min()) + 0.02            # just inside the fin's root edge
        lee_offset = float(co[:, 2].min() + co[:, 2].max()) / 2      # the flap's mid-plane: the shroud's top face
        root_obj = bpy.data.objects[cfg["root"]]
        o = bpy.data.objects.get(cfg["name"])
        if o is None:
            o = bpy.data.objects.new(cfg["name"], bpy.data.meshes.new(cfg["name"]))
            root_obj.users_collection[0].objects.link(o)
        o.parent = root_obj
        o.matrix_parent_inverse.identity(); o.matrix_basis.identity()
        # the game: the shroud wears the hull heat shield's baked texture (Hull UVs), so it goes into that
        # part's heat shield mesh; without its bake shell it falls back to the steel strip in the hull's set
        shield = bpy.data.objects.get(f"Heat shield bake ({cfg['shield']})")
        o["ksa_join"] = shield.name if shield else cfg["join"]
        mod = next((m for m in o.modifiers if m.type == 'NODES' and m.node_group is ng), None) or o.modifiers.new("KSA Loft", 'NODES')
        mod.node_group = ng
        vals = {"Profiles": coll, "U Start": cfg["u0"],
                "U Width": cfg["width"], "Loft Length": length, "V Length": cfg["v_length"],
                "Cut": True, "Cut Object": flap, "Cut Radius": 0.08, "Lee Offset": lee_offset,
                "Flap Tiles": bpy.data.objects.get(f"Heat shield tiles ({flap_name})"),
                "Cut Start": cut_start, "Cut End": cut_end, "Root Y": root_y,
                "Body Object": bpy.data.objects[cfg["join"]], "Body Depth": 0.005,
                "Coating Material": bpy.data.materials.get("KSAStarship_TileCoating"),
                "Tile Material": bpy.data.materials.get("KSAStarship_HeatTile")}
        svals = dict(vals, Material=bpy.data.materials[f"KSAStarship_HeatShield{cfg['shield']}"] if shield else bpy.data.materials[cfg["material"]])
        if shield:
            svals.update({"Hull UVs": True, "UV Object": shield, "Mirror Z": True,
                          "Dark UV": DARK_SWATCH[cfg["shield"]] + (0.0,), "Dark Size": DARK_SIZE})
        for it in ng.interface.items_tree:
            if getattr(it, 'in_out', '') == 'INPUT' and it.socket_type != 'NodeSocketGeometry':
                target = getattr(mod.properties.inputs, it.identifier)
                if it.name in svals:
                    target.value = svals[it.name]
                    continue
                target.value = vals.get(it.name, getattr(it, "default_value", None)) if (it.name in vals or hasattr(it, "default_value")) else target.value
        mir = next((m for m in o.modifiers if m.type == 'MIRROR'), None) or o.modifiers.new("Mirror (starboard)", 'MIRROR')
        mir.use_axis = (False, False, True); mir.mirror_object = body; mir.use_mirror_merge = False
        mir.offset_u = cfg["pitch"]
        mir.show_viewport = mir.show_render = not shield      # with Hull UVs the group mirrors it
        o.modifiers.move(o.modifiers.find(mir.name), len(o.modifiers) - 1)
        out.append(o.name)
        # its tiles: the same loft in tile mode, on an object of its own outside the exported parts
        tname = cfg["name"] + " tiles"
        t = bpy.data.objects.get(tname)
        if t is None:
            t = bpy.data.objects.new(tname, bpy.data.meshes.new(tname))
            hs = bpy.data.collections.get("Heat shield (not exported)") or bpy.data.collections.new("Heat shield (not exported)")
            if hs.name not in bpy.context.scene.collection.children:
                bpy.context.scene.collection.children.link(hs)
            hs.objects.link(t)
        t.parent = root_obj
        t.matrix_parent_inverse.identity(); t.matrix_basis.identity()
        tm = next((m for m in t.modifiers if m.type == 'NODES' and m.node_group is ng), None) or t.modifiers.new("KSA Loft", 'NODES')
        tm.node_group = ng
        tvals = dict(vals, Tiles=True, Material=bpy.data.materials[cfg["material"]])
        # with the hull's texture on the shroud the tiles are only a reference: hidden
        t.hide_set(bool(shield)); t.hide_render = bool(shield)
        for it in ng.interface.items_tree:
            if getattr(it, 'in_out', '') == 'INPUT' and it.socket_type != 'NodeSocketGeometry':
                target = getattr(tm.properties.inputs, it.identifier)
                if it.name in tvals:
                    target.value = tvals[it.name]
                elif hasattr(it, "default_value"):
                    target.value = it.default_value
        tmir = next((m for m in t.modifiers if m.type == 'MIRROR'), None) or t.modifiers.new("Mirror (starboard)", 'MIRROR')
        tmir.use_axis = (False, False, True); tmir.mirror_object = body; tmir.use_mirror_merge = False
        t.modifiers.move(t.modifiers.find(tmir.name), len(t.modifiers) - 1)
        out.append(t.name)
    return out
