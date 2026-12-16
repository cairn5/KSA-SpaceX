"""Procedural Starship stainless-steel skin (shader node group + material).

Run inside Blender (Text editor or the MCP), e.g.
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/starship_steel.py").read(), ns)
    ns["build_group"](); ns["setup_material"]("Cylinder")

The group takes a "Position" in a hull frame (metres, hull axis along Z) plus the
hull's "Base" and "Length". setup_material() feeds it a test cylinder's own
space; install_on_material() feeds it a reference object's space (the ship's
Body root), so rings run on unbroken from the body into the nose and flaps.

Height (m) goes to a Displacement node (World space, midlevel 0) on the material
output, with the material set to Bump Only, so no extra geometry is needed.

Layers
  * Grid: welded barrel rings (every Ring Height) and internal stringers
    (Stringers around), each a soft Gaussian dip. Each line gets its own
    strength and fades in and out along its length; none vanish entirely.
  * Spot welds: brown rows down each stringer and paired along V3 barrel joints.
  * Large-scale unevenness: low-detail 3D noise, waves over several panels.
  * Segment variants: the skin is cut into tiles (Tile Bays stringer bays x one
    ring). Most are plain; a few carry greebles, mostly small dark crisp marks
    (clips, tabs, bolt heads) as in photos of the real ship:
      - a ladder of dash marks beside a stringer (1-3 columns),
      - a dash pair/triple or dot block repeated in every bay at one height,
      - a round port: dark gasket ring, bolt circle, ring of tabs,
      - a doubler plate with a bolt border (rare).
    Whole rings can carry a dash/dot row in every bay; loose flecks everywhere.
  * Dense rivet rings: the bottom Dense Bottom Rings rings, plus 1-2 adjacent
    rings within Dense Ring Offset Max of the top (rings count up from the
    base), are covered in fasteners in a regular per-ring pattern, with some
    panels plain and some in the other pattern: a staggered
    dot field under dashed verticals, or rows of ticks over a band of tall
    ticks. Chosen per object (Object Info Random + Seed).
  * Vertical spacers: on alternate rings, Spacers per Ring narrow raised strips
    with a fastener row down each long edge.
  * Ridged ring: always the third ring from the base (RIDGED_RING), with close
    vertical ridges over wider-spaced ridges of one length; relief only, no
    colour. It replaces the dense pattern on that ring.
  * Ring welds: a thin dark line on every weld, plus oxidation/dirt mostly
    below the weld, strongly random per weld (Ring Grime Bias: a few are filthy).
  * Streaks: stains running down from spot welds and from grimy ring welds.
  * Per-ring and per-sheet tint, vertical roll streaks in roughness.
  * Heat tint: thermal-cycling oxide colours (straw/bronze/purple/blue) in
    bands along the hull, strongest on a few rings and beside the welds.
"""
import math

import bpy
from mathutils import Matrix

GROUP = "KSA Starship Steel"
MATERIAL = "Starship Steel"

F, V, C = 'NodeSocketFloat', 'NodeSocketVector', 'NodeSocketColor'

INPUTS = [  # (panel, name, type, default, min, max, description)
    (None, "Position", V, (0, 0, 0), None, None, "Point in the hull frame (m): hull axis along Z; linked by the material"),
    (None, "Base", F, -16.5, None, None, "Hull-frame Z of the hull's base (m): rings count up from here"),
    (None, "Length", F, 33.0, 0, 1000, "Hull length (m): the top dense rings sit near Base + Length"),
    (None, "Seed", F, 0.0, None, None, "Reshuffles the per-object randomness (dense rings)"),
    ("Layout", "Planar", F, 0.0, 0, 1, "1 = a flat grid in the frame's X (across) and Z (along): flaps. 0 = round the hull"),
    ("Layout", "Bay Width", F, 0.3, 0.01, 10, "Planar: column width across (m)"),
    ("Layout", "Grid Warp", F, 0.0, 0, 1, "Grid lines wander off straight by up to this (m)"),
    ("Layout", "Grid Warp Scale", F, 0.5, 0, 20, "Wander frequency per metre"),
    ("Layout", "Nose Sections", F, 0.0, 0, 1, "1 = the nose: rings up to Section 1 End, one tall ring to Section 2 End, square panels above"),
    ("Layout", "Section 1 End", F, 21.08, None, None, "Hull-frame Z where the ringed bottom section ends (m)"),
    ("Layout", "Section 2 End", F, 24.6, None, None, "Hull-frame Z where the tall ring ends and the square panels start (m)"),
    ("Layout", "Middle Panel Bays", F, 1, 1, 50, "Nose: stringer bays per panel in the tall ring (its seams every this many bays)"),
    ("Layout", "Top Panel Bays", F, 4, 1, 50, "Nose: stringer bays per square panel in the top section"),
    ("Layout", "Top Panel Height", F, 1.3, 0.05, 5, "Height of the top section's panels (m): about their width, so they're square"),
    ("Layout", "Top Panel Offset", F, 0.25, 0, 1, "Top panels' sideways offset from the tall ring's seams, as a fraction of a top panel"),
    ("Grid", "Ring Height", F, 1.83, 0.05, 100, "Height of each welded barrel ring (m); planar: row height"),
    ("Grid", "Stringers", F, 72, 1, 2000, "Internal stringers around the circumference (whole number)"),
    ("Grid", "Ring Groove Width", F, 0.09, 0, 1, "Soft width of the ring weld indentation (m)"),
    ("Grid", "Ring Groove Depth", F, 0.0015, 0, 0.1, "Deepest ring weld indentation (m)"),
    ("Grid", "Stringer Groove Width", F, 0.07, 0, 1, "Soft width of the stringer indentation (m)"),
    ("Grid", "Stringer Groove Depth", F, 0.0015, 0, 0.1, "Deepest stringer indentation (m)"),
    ("Grid", "Groove Variation", F, 0.7, 0, 1, "How much grid lines differ from each other (0 = all equal)"),
    ("Grid", "Groove Along Variation", F, 0.6, 0, 1, "How much a line fades in and out along its length"),
    ("Grid", "Pillow", F, 0.003, 0, 0.1, "Oil-canning: each panel bulges out or dishes in, and leans a little, by up to this (m)"),
    ("Grid", "Oil-can Rows", F, 1, 1, 10, "Oil-canning cells per ring (whole number): tall rings bulge as several sheets"),
    ("Grid", "Nose Panel Pillow", F, 0.012, 0, 0.1, "Nose: the tall ring's and the top's panels are each one oil-canning sheet, bulging by up to this (m)"),
    ("Grid", "Tall Ring Ripples", F, 1, 0, 10, "Nose: waves up each tall-ring panel, within its one sheet (no cell edges)"),
    ("Spot Welds", "Weld Pitch", F, 0.05, 0.005, 1, "Spacing of spot welds down a stringer (m)"),
    ("Spot Welds", "Weld Radius", F, 0.006, 0.001, 0.05, "(m)"),
    ("Spot Welds", "Spot Colour", F, 0, 0, 1, "Brown spot welds on the bare sheets"),
    ("Spot Welds", "Weld Depth", F, 0.00015, 0, 0.005, "Dimple depth (m); keep faint"),
    ("Unevenness", "Unevenness", F, 0.02, 0, 0.3, "Amplitude of large-scale skin waviness (m)"),
    ("Unevenness", "Unevenness Scale", F, 0.22, 0, 10, "Noise frequency per metre (0.22 = waves over several panels)"),
    ("Unevenness", "Unevenness Detail", F, 0.8, 0, 15, "Noise octaves; keep low or every panel ripples"),
    ("Unevenness", "Dents", F, 0.0, 0, 2, "Optional smaller dents, as a fraction of Unevenness"),
    ("Segments", "Tile Bays", F, 6, 1, 100, "Stringer bays per tile; should divide Stringers"),
    ("Segments", "Doubler Chance", F, 0.03, 0, 1, "Tiles with a doubler plate and bolt border"),
    ("Segments", "Port Chance", F, 0.015, 0, 1, "Tiles with a round port (gasket, bolt circle, tab ring)"),
    ("Segments", "Ladder Chance", F, 0.08, 0, 1, "Tiles with a ladder of dash marks beside a stringer"),
    ("Segments", "Bay Group Chance", F, 0.1, 0, 1, "Tiles with a dash/dot group in every bay at one height"),
    ("Segments", "Dash Row Chance", F, 0.25, 0, 1, "Rings with a dash/dot group in every bay round the ring"),
    ("Segments", "Group Skip", F, 0.25, 0, 1, "Fraction of bays missing their group"),
    ("Segments", "Fleck Density", F, 0.0, 0, 1, "Loose dark flecks: chance per 30 cm cell"),
    ("Segments", "Fastener Radius", F, 0.015, 0.001, 0.05, "Bolt head radius (m)"),
    ("Segments", "Mark Relief", F, 0.0002, 0, 0.01, "How far marks stand proud (m); more and their"
     " edges catch the sky as a pale outline"),
    ("Segments", "Plate Thickness", F, 0.0012, 0, 0.02, "Doubler plate thickness (m)"),
    ("Segments", "Greebles On Hull", F, 1.0, 0, 1, "0 = the hull draws no greebles at all (no marks, colour, dirt or relief): they're real geometry (greebles.py), coloured by Mark Paint / Port Paint"),
    ("Segments", "Mark Paint", F, 0.0, 0, 1, "Greeble geometry: a fastener/clip/dash mark (Mark Color, or Mark Brown with Mark Rust). The materials feed it the mesh attribute ksa_mark"),
    ("Segments", "Mark Rust", F, 0.0, 0, 1, "With Mark Paint: 1 = rust-coloured (ksa_rust)"),
    ("Segments", "Port Paint", F, 0.0, 0, 1, "Greeble geometry: port gasket black (Port Color). The materials feed it ksa_port"),
    ("Segments", "Greeble Relief", F, 1.0, 0, 1, "0 = the greebles are real geometry (greebles.py): the shader draws their marks' colour but none of their relief"),
    ("Segments", "Greeble Dirt", F, 0.5, 0, 1, "Grime round doubler edges (random per tile)"),
    ("Dense Rings", "Dense Ring Chance", F, 1.0, 0, 1, "Chance this object has its 1-2 densely riveted rings"),
    ("Dense Rings", "Dense Ring Offset Max", F, 4, 1, 50, "They start within this many rings of the top"),
    ("Dense Rings", "Dense Bottom Rings", F, 3, 0, 50, "Rings at the base that are always dense"),
    ("Dense Rings", "Dense Panel Bays", F, 2, 1, 100, "Stringer bays per panel inside a dense ring"),
    ("Dense Rings", "Dense Smooth Panels", F, 0.15, 0, 1, "Panels left plain inside a dense ring"),
    ("Dense Rings", "Dense Odd Panels", F, 0.15, 0, 1, "Panels using the other pattern inside a dense ring"),
    ("Spacers", "Spacers per Ring", F, 4, 0, 72, "Vertical spacer strips round each spacer ring"),
    ("Spacers", "Spacer Width", F, 0.1, 0.01, 1, "(m)"),
    ("Spacers", "Spacer Length", F, 0.7, 0.1, 1, "Fraction of the ring height"),
    ("Spacers", "Spacer Thickness", F, 0.001, 0, 0.02, "How far the strip stands proud (m)"),
    ("Ridged Ring", "Ridged Ring", F, 1, 0, 1, "1 = third ring from the base is ridged; 0 = off (flaps)"),
    ("Ridged Ring", "Ridges per Bay", F, 9, 1, 100, "Close upper ridges per stringer bay (whole number)"),
    ("Ridged Ring", "Ridge Height", F, 0.004, 0, 0.05, "Upper ridge height (m)"),
    ("Ridged Ring", "Wide Ridges per Bay", F, 3, 1, 100, "Wider-spaced lower ridges per bay (whole number)"),
    ("Ridged Ring", "Wide Ridge Height", F, 0.009, 0, 0.05, "Lower ridge height (m)"),
    ("Ring Grime", "Weld Line", F, 0.3, 0, 1, "Thin dark line on every ring weld"),
    ("Ring Grime", "Weld Line Width", F, 0.006, 0.0005, 0.05, "(m)"),
    ("Ring Grime", "Ring Grime", F, 0.5, 0, 3, "Grime on the dirtiest ring welds (clamped to 1)"),
    ("Ring Grime", "Ring Grime Bias", F, 4.0, 0.1, 20, "Higher = fewer welds carry heavy grime"),
    ("Ring Grime", "Grime Width Above", F, 0.05, 0, 1, "Band width above the weld (m)"),
    ("Ring Grime", "Grime Width Below", F, 0.15, 0, 2, "Band width below the weld (m)"),
    ("Ring Grime", "Oxidation Color", C, (0.16, 0.11, 0.07, 1), None, None, "Heat tint / oxidation"),
    ("Ring Grime", "Grime Patch Chance", F, 0.4, 0, 1, "Weld grime comes in patches: the share of each weld's stretches that have one"),
    ("Ring Grime", "Grime Patch Length", F, 1.5, 0.05, 10, "The stretches a weld is cut into, each with at most one patch (m)"),
    ("Ring Grime", "Weld Grime Color", C, (0.40, 0.37, 0.31, 1), None, None, "Weld residue: off-white with a brown tinge"),
    ("Ring Grime", "Seam Grime", F, 0.0, 0, 3, "Nose: weld grime on the vertical seams between the tall ring's and top section's panels too (x Ring Grime)"),
    ("Dirt", "Groove Dirt", F, 0.1, 0, 1, "Grime along the stringer seams"),
    ("Dirt", "Plain", F, 0.0, 0, 1, "1 = no greebles (doublers, ports, ladders, dash groups, flecks, spacers, dense and ridged rings). The materials feed it the mesh attribute ksa_plain (the trunking)"),
    ("Dirt", "Paint", F, 0.0, 0, 1, "1 = painted matte black like the heat shield's tiles (the catch pins). The materials feed it the mesh attribute ksa_paint"),
    ("Dirt", "Paint Color", C, (0.022, 0.022, 0.024, 1), None, None, "The heat shield tiles' colour"),
    ("Dirt", "Paint Roughness", F, 0.75, 0, 1, ""),
    ("Dirt", "Decal", F, 0.0, 0, 1, "Painted decals (the logos): the materials feed it the decal images' alpha (DECALS)"),
    ("Dirt", "Decal Color", C, (0.022, 0.022, 0.024, 1), None, None, "The decals' paint: matte black"),
    ("Dirt", "Decal Roughness", F, 0.7, 0, 1, ""),
    ("Dirt", "AO Dirt", F, 0.0, 0, 1, "Grime where the surface is tucked in, 0..1: the materials feed it the mesh attribute ksa_ao_dirt (the trunking works it out from how close it is to the hull)"),
    ("Streaks", "Streak Chance", F, 0.1, 0, 1, "Chance a stretch of stringer leaks a streak"),
    ("Streaks", "Ring Streak Chance", F, 0.15, 0, 1, "Chance a spot on a ring weld leaks (x that weld's grime)"),
    ("Streaks", "Streak Length", F, 1.2, 0, 5, "Typical streak length (m); capped near Ring Height"),
    ("Streaks", "Streak Width", F, 0.03, 0.001, 0.5, "Width at the source (m); widens downwards"),
    ("Streaks", "Streak Opacity", F, 0.4, 0, 1, "Strongest a streak gets"),
    ("Streaks", "Streak Color", C, (0.18, 0.13, 0.08, 1), None, None, "Stain colour"),
    ("Heat Tint", "Heat Tint", F, 0.0, 0, 2, "Thermal-cycling oxide colours (straw, bronze, purple, blue)"),
    ("Heat Tint", "Heat Tint Bias", F, 2.0, 0.1, 10, "Higher = fewer rings carry strong tint"),
    ("Heat Tint", "Heat Band Scale", F, 1.0, 0.1, 10, "Band frequency along the hull"),
    ("Heat Tint", "Weld Heat Tint", F, 0.0, 0, 2, "Extra tint in the heat-affected zone either side of welds"),
    ("Surface", "Steel Color", C, (0.62, 0.62, 0.60, 1), None, None, "Clean steel"),
    ("Surface", "Ring Tint Random", F, 0.025, 0, 0.5, "Brightness variation between rings / sheets"),
    ("Surface", "Roughness", F, 0.28, 0, 1, "Clean steel roughness"),
    ("Surface", "Roughness Streaks", F, 0.03, 0, 0.5, "Vertical roll streaks"),
    ("Surface", "Panel Roughness Random", F, 0.0, 0, 0.3, "Each oil-canning cell a little rougher or smoother (+-), so neighbouring sheets reflect differently"),
    ("Surface", "Dirt Color", C, (0.10, 0.08, 0.06, 1), None, None, "Grime"),
    ("Surface", "Dirt Roughness", F, 0.9, 0, 1, "Roughness where dirt is thick"),
    ("Surface", "Mark Color", C, (0.06, 0.036, 0.024, 1), None, None, "Darker marks: manufacturing quirks (weld/fixture spots), brown-grey, not black"),
    ("Surface", "Mark Brown", C, (0.14, 0.07, 0.032, 1), None, None, "Rust-coloured marks"),
    ("Surface", "Rust Frequency", F, 0.65, 0, 1, "Share of marks that are rust-coloured (picked per mark)"),
    ("Surface", "Port Color", C, (0.015, 0.015, 0.015, 1), None, None, "Port gasket, bolts and tabs: real parts"),
    ("Surface", "Mark Roughness", F, 0.55, 0, 1, ""),
]
OUTPUTS = [("Base Color", C), ("Metallic", F), ("Roughness", F), ("Specular", F), ("Height", F),
           ("Dirt", F), ("Ring Grime", F), ("Streaks", F), ("Marks", F), ("Variant", F), ("Panel Random", F),
           ("Cavity", F)]
STREAK_CELLS_PER_RING = 4  # streak sources down a stringer: one possible source per quarter ring
STREAK_REACH = 4  # source cells above a point that can stain it (4 x 0.46 m = 1.8 m)
RIDGED_RING = 2  # the ridged ring is always the third ring up from the base (0 = bottom ring)


GREEBLES = {"Doubler Chance", "Port Chance", "Ladder Chance", "Bay Group Chance", "Dash Row Chance", "Fleck Density",
            "Greeble Dirt", "Dense Ring Chance", "Dense Bottom Rings", "Spacers per Ring", "Ridged Ring"}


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

    local = {}   # values the layout computes in place of an input ("Ring Height": the local ring height)

    def G(name, raw=False):
        if not raw and name in local:
            return local[name]
        if sec["cur"] not in gins:
            gins[sec["cur"]] = new('NodeGroupInput')
        if not raw and name in GREEBLES:                # Plain, or Greebles On Hull 0: the greebles off
            m_ = new('ShaderNodeMath', operation='MULTIPLY')
            L.new(gins[sec["cur"]].outputs[name], m_.inputs[0])
            inv_ = new('ShaderNodeMath', operation='SUBTRACT'); inv_.inputs[0].default_value = 1.0
            L.new(gins[sec["cur"]].outputs["Plain"], inv_.inputs[1])
            on_ = new('ShaderNodeMath', operation='MULTIPLY')
            L.new(inv_.outputs[0], on_.inputs[0]); L.new(gins[sec["cur"]].outputs["Greebles On Hull"], on_.inputs[1])
            L.new(on_.outputs[0], m_.inputs[1])
            return m_.outputs[0]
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

    # ---------------- coordinates ----------------
    sec["cur"] = "Coordinates (metres, cylindrical)"
    P = G("Position")
    sp = new('ShaderNodeSeparateXYZ'); L.new(P, sp.inputs[0])
    x, y, z = sp.outputs
    R = M('SQRT', add(sq(x), sq(y)), label="radius")
    ang = M('ARCTAN2', y, x, label="angle")
    # round the hull: stringers by angle; planar (flaps): columns Bay Width apart across X
    planar = G("Planar")
    s_cyl = mul(add(ang, math.pi), div(G("Stringers"), 2 * math.pi))
    bw_cyl = div(mul(R, 2 * math.pi), G("Stringers"))
    s0 = madd(planar, sub(div(x, G("Bay Width")), s_cyl), s_cyl)
    bayW = lbl(madd(planar, sub(G("Bay Width"), bw_cyl), bw_cyl), "bay width m")
    # the nose's sections: rings to Section 1 End, then one tall ring to Section 2 End, then square
    # panels (a Top Panel Height tall, a bay wide) offset a fraction of a bay from the stringers below
    RH0 = G("Ring Height", raw=True)
    nose = G("Nose Sections")
    S1, S2 = G("Section 1 End"), G("Section 2 End")
    in2 = mul(nose, mul(M('GREATER_THAN', z, S1), lt(z, S2)))
    in3 = mul(nose, M('GREATER_THAN', z, S2))
    H2, H3 = mx(sub(S2, S1), 0.01), G("Top Panel Height")
    RH = lbl(add(RH0, add(mul(in2, sub(H2, RH0)), mul(in3, sub(H3, RH0)))), "ring height here m")
    r_b = div(sub(z, G("Base")), RH0)                          # rings count up from the base
    r_2 = add(1000.0, div(sub(z, S1), H2))
    r_3 = add(2000.0, div(sub(z, S2), H3))
    r0 = add(r_b, add(mul(in2, sub(r_2, r_b)), mul(in3, sub(r_3, r_b))))
    # the tall ring's seams every Middle Panel Bays; the top's square panels Top Panel Bays wide, offset
    # a fraction of a panel from the seams below. "Stringer" lines are then these seams, a panel apart.
    MB, TB = G("Middle Panel Bays"), G("Top Panel Bays")
    s_mid = div(s0, MB)
    s_top = add(div(s0, TB), G("Top Panel Offset"))
    s0 = add(s0, add(mul(in2, sub(s_mid, s0)), mul(in3, sub(s_top, s0))))
    bayW = lbl(mul(bayW, add(1.0, add(mul(in2, sub(MB, 1.0)), mul(in3, sub(TB, 1.0))))), "panel width m")
    # grid lines wander a little (Grid Warp m): a smooth offset of both coordinates
    ws = rand_pm(noise(vadd(P, (11.0, 3.0, 0.0)), G("Grid Warp Scale"), 1.0, 0.5, "warp across"))
    wr = rand_pm(noise(vadd(P, (0.0, 17.0, 5.0)), G("Grid Warp Scale"), 1.0, 0.5, "warp along"))
    s = lbl(add(s0, mul(ws, div(G("Grid Warp"), bayW))), "s: stringer coord")
    r = lbl(add(r0, mul(wr, div(G("Grid Warp"), RH))), "r: ring coord")
    local["Ring Height"] = RH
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
    # oil-canning: every sheet between the grid lines bulges out or dishes in, and leans a little across
    # and along, its own way, so neighbouring panels catch the light differently. All of it fades to
    # nothing at the grid lines (sin and sin^2 shapes), so it never creases there.
    rows = M('ROUND', mx(G("Oil-can Rows"), 1.0))
    big = add(in2, in3)                                     # the nose's tall ring and top panels:
    rows = add(rows, mul(big, sub(1.0, rows)))              # each panel one sheet
    rr = mul(r, rows)                                       # oil-canning cells: Oil-can Rows per ring
    iC = M('FLOOR', rr)
    panC = white(xyz(iS, iC, 4.0), "oil-can cell random").outputs['Value']
    pan2 = white(xyz(iS, iC, 5.0), "panel random 2").outputs['Value']
    pan3 = white(xyz(iS, iC, 6.0), "panel random 3").outputs['Value']
    fs, fr = M('FRACT', s), M('FRACT', rr)
    pil = mul(sq(M('SINE', mul(fs, math.pi))), sq(M('SINE', mul(fr, math.pi))))
    tiltS = mul(mul(M('SINE', mul(fs, 2 * math.pi)), sq(M('SINE', mul(fr, math.pi)))), rand_pm(pan2))
    tiltR = mul(mul(sq(M('SINE', mul(fs, math.pi))), M('SINE', mul(fr, 2 * math.pi))), rand_pm(pan3))
    oil = add(mul(pil, rand_pm(panC)), add(mul(tiltS, 0.6), mul(tiltR, 0.4)))
    # the tall ring's sheets also wave up their height (Tall Ring Ripples), still one sheet: the waves
    # run smoothly into each other and only the panel's own edges hold flat
    pan4 = white(xyz(iS, iC, 7.0), "panel wave phase").outputs['Value']
    wave = M('SINE', madd(fr, mul(G("Tall Ring Ripples"), math.pi), mul(pan4, 2 * math.pi)))
    oil = add(oil, mul(mul(in2, mul(pil, wave)), 0.8))
    amp = add(G("Pillow"), mul(big, sub(G("Nose Panel Pillow"), G("Pillow"))))   # big sheets bulge more
    pillow = lbl(mul(oil, amp), "oil-canning")

    # ---------------- spot welds ----------------
    sec["cur"] = "Spot welds down the stringers"
    nW = M('ROUND', div(G("Ring Height"), G("Weld Pitch")))  # whole number per ring: no seam at the welds
    wv = mul(r, nW)
    wdv = mul(sub(M('FRACT', wv), 0.5), div(G("Ring Height"), nW))
    spotDistance = length2(mul(es, bayW), wdv)
    # Paired rows beside barrel joints. Use an integral count so they close around the hull.
    around = mul(es, 5.0)
    across = mul(sub(around, M('ROUND', around)), div(bayW, 5.0))
    beside = length2(across, sub(dR, 0.049))
    spotDistance = mn(spotDistance, add(beside, mx(planar, mx(in2, in3))))
    spot = mul(smooth(div(spotDistance, G("Weld Radius")), 0.65, 1.15, 1.0, 0.0),
               mul(G("Spot Colour"), sub(1.0, G("Plain"))))
    welds = lbl(mul(mul(gauss(spotDistance, G("Weld Radius")), G("Weld Depth")),
                    madd(strS, 0.6, 0.4)), "spot weld depth")

    # ---------------- unevenness ----------------
    sec["cur"] = "Large-scale unevenness"
    n1 = noise(P, G("Unevenness Scale"), 0.0, 0.45, "large waviness")
    L.new(G("Unevenness Detail"), n1.node.inputs['Detail'])
    n2 = noise(P, mul(G("Unevenness Scale"), 9.0), 2.0, 0.5, "dents")
    unev = lbl(mul(add(rand_pm(n1), mul(rand_pm(n2), G("Dents"))), G("Unevenness")), "unevenness m")

    # ---------------- segment variants ----------------
    # Marks are what the photos show most: small dark clips/tabs/bolts, crisp-edged so there is no
    # half-dark fringe (a part-dark diffuse fringe lights up pale under the sun).
    def mark(d, soft=0.0012):
        """Signed distance -> 0..1 mark coverage with a crisp, slightly soft edge."""
        return smooth(d, soft, -soft)

    sec["cur"] = "Segment variants (tiles)"
    tS = div(s, G("Tile Bays"))
    tile = M('FLOOR', tS, label="tile index")
    tileW = mul(bayW, G("Tile Bays"))
    px = lbl(mul(sub(M('FRACT', tS), 0.5), tileW), "tile x m")
    py = lbl(mul(sub(M('FRACT', r), 0.5), G("Ring Height")), "tile y m (also ring y)")
    bx = lbl(mul(sub(M('FRACT', s), 0.5), bayW), "bay x m")
    pick = white(xyz(tile, iR, 41.0), "variant pick").outputs['Value']
    a = rgb(white(xyz(tile, iR, 43.0), "tile random A").outputs['Color'])
    b = rgb(white(xyz(tile, iR, 47.0), "tile random B").outputs['Color'])
    c1 = G("Doubler Chance")
    c2 = add(c1, G("Port Chance"))
    c3 = add(c2, G("Ladder Chance"))
    c4 = add(c3, G("Bay Group Chance"))
    isD = lbl(lt(pick, c1), "doubler?")
    isO = lbl(sub(lt(pick, c2), isD), "port?")
    isL = lbl(sub(lt(pick, c3), lt(pick, c2)), "ladder?")
    isB = lbl(sub(lt(pick, c4), lt(pick, c3)), "bay groups?")
    variant = lbl(add(add(isD, mul(isO, 2.0)), add(mul(isL, 3.0), mul(isB, 4.0))), "variant 0-4")

    def dots_border(qx, qy, hx, hy, pitch):
        """Square bolt heads round the border of a rectangle (half sizes hx, hy)."""
        nx = add(M('ROUND', div(mul(hx, 2.0), pitch)), 1.0)
        ny = add(M('ROUND', div(mul(hy, 2.0), pitch)), 1.0)
        dx, ix = grid_axis(qx, nx, div(mul(hx, 2.0), sub(nx, 1.0)))
        dy, iy = grid_axis(qy, ny, div(mul(hy, 2.0), sub(ny, 1.0)))
        edge = mx(mx(lt(ix, 0.5), M('GREATER_THAN', ix, sub(nx, 1.5))),
                  mx(lt(iy, 0.5), M('GREATER_THAN', iy, sub(ny, 1.5))))
        return mul(mark(sub(length2(dx, dy), G("Fastener Radius"))), edge)

    sec["cur"] = "Doubler plate"
    hx = madd(a[0], 0.35, 0.25); hy = madd(a[1], 0.3, 0.25)
    qx = sub(px, mul(rand_pm(a[2]), 0.3)); qy = sub(py, mul(rand_pm(b[0]), 0.2))
    plate = mul(smooth(rrect(qx, qy, hx, hy, 0.02), 0.003, -0.003, label="plate"), isD)
    dblM = mul(dots_border(qx, qy, sub(hx, 0.04), sub(hy, 0.04), 0.1), isD)

    sec["cur"] = "Round port"
    # sized from photos: ~1 m dark gasket ring, bolt ring inside it, hexagon of bolt pairs ~1.5 m across
    ox = sub(px, mul(rand_pm(a[2]), 0.25)); oy = sub(py, mul(rand_pm(b[0]), 0.08))
    rho = length2(ox, oy)
    th = M('ARCTAN2', oy, ox)
    R1 = madd(a[0], 0.06, 0.44)  # outer radius of the dark ring
    ringM = mark(sub(absv(sub(rho, sub(R1, 0.055))), 0.055))  # dark gasket ring 11 cm wide

    def polar_marks(n, radius, half_rad, half_tan):
        """n marks evenly round a circle; each a small rect (radial x tangential half sizes)."""
        step = 2 * math.pi / n
        dth = sub(th, mul(M('ROUND', div(th, step)), step))
        rad = sub(mul(rho, M('COSINE', dth)), radius)
        tan = mul(rho, M('SINE', dth))
        return mark(rrect(rad, tan, half_rad, half_tan, mn(half_rad, half_tan)))

    boltsM = polar_marks(20, sub(R1, 0.16), 0.012, 0.012)
    # flat-topped hexagon of bolt pairs: sectors centred on 30 deg + k*60 deg
    step = math.pi / 3
    th6 = sub(th, math.pi / 6)
    dth = sub(th6, mul(M('ROUND', div(th6, step)), step))
    apo = add(R1, 0.3)
    hr = sub(mul(rho, M('COSINE', dth)), apo)
    ht = mul(rho, M('SINE', dth))
    hdt = mul(sub(M('FRACT', div(ht, 0.09)), 0.5), 0.09)
    hdr = sub(absv(hr), 0.028)  # two rows either side of the hexagon edge
    alongEdge = lt(absv(ht), sub(mul(apo, math.tan(math.pi / 6)), 0.03))
    hexM = mul(mark(sub(length2(hdt, hdr), 0.013)), alongEdge)
    portM = mul(mx(mx(ringM, boltsM), hexM), isO)
    portH = mul(mul(smooth(sub(rho, sub(R1, 0.11)), 0.002, -0.002), isO), 0.0008)  # cover plate

    sec["cur"] = "Dash ladder"
    ks = add(M('FLOOR', mul(a[0], sub(G("Tile Bays"), 1.0))), 1.0)  # an interior stringer of the tile
    lx = sub(sub(px, mul(sub(ks, mul(G("Tile Bays"), 0.5)), bayW)), mul(rand_pm(a[1]), 0.08))
    ly = sub(py, mul(rand_pm(b[0]), 0.2))
    half = madd(b[1], 0.4, 0.3)  # ladder half length 0.3..0.7 m
    cols = add(M('FLOOR', mul(b[2], 2.0)), 1.0)  # 1..2 columns
    rung = madd(a[2], 0.03, 0.09)  # rung pitch 9..12 cm
    ldx, _ = grid_axis(lx, cols, 0.14)
    ldy = mul(sub(M('FRACT', div(ly, rung)), 0.5), rung)
    inside = lt(absv(ly), half)
    ladM = mul(mul(mark(rrect(ldx, ldy, 0.055, 0.018, 0.005)), inside), isL)

    def bay_group(gy, kind, count, seed, label):
        """In every bay: a group at height gy, either 2-3 dashes (kind < 0.5) or a 2-3 x 1-2 dot block."""
        skip = lt(white(xyz(M('FLOOR', s), iR, seed), label + " bay skip").outputs['Value'], G("Group Skip"))
        gx = sub(bx, mul(rand_pm(count), 0.03))
        dy = sub(py, gy)
        nd = add(M('FLOOR', mul(count, 2.0)), 2.0)  # 2..3
        ddx, _ = grid_axis(gx, nd, 0.145)
        dash = mark(rrect(ddx, dy, 0.06, 0.022, 0.005))
        nx = add(M('FLOOR', mul(count, 2.0)), 2.0)
        ny = add(M('FLOOR', mul(M('FRACT', mul(count, 7.0)), 2.0)), 1.0)  # 1..2
        pdx, _ = grid_axis(gx, nx, 0.065)
        pdy, _ = grid_axis(dy, ny, 0.065)
        dot = mark(rrect(pdx, pdy, 0.02, 0.02, 0.006))
        isDash = lt(kind, 0.5)
        return lbl(mul(madd(isDash, sub(dash, dot), dot), sub(1.0, skip)), label)

    sec["cur"] = "Bay groups (tile) and dash rows (whole ring)"
    grpT = mul(bay_group(mul(rand_pm(b[0]), 0.6), a[1], a[2], 61.0, "tile bay group"), isB)
    wr = rgb(white(xyz(iR, 0.0, 53.0), "ring variant").outputs['Color'])
    isRow = lbl(lt(wr[0], G("Dash Row Chance")), "dash row?")
    wr2 = rgb(white(xyz(iR, 0.0, 59.0), "ring variant B").outputs['Color'])
    grpR = mul(bay_group(mul(rand_pm(wr[1]), 0.65), wr[2], wr2[0], 67.0, "ring dash row"), isRow)

    sec["cur"] = "Flecks"
    fu = mul(s, bayW)  # arc length round the hull (m)
    cell = 0.3
    cu, cv = M('FLOOR', div(fu, cell)), M('FLOOR', div(z, cell))
    fr = rgb(white(xyz(cu, cv, 71.0), "fleck random").outputs['Color'])
    fv = white(xyz(cu, cv, 73.0), "fleck pick").outputs['Value']
    fdx = sub(mul(sub(M('FRACT', div(fu, cell)), 0.5), cell), mul(rand_pm(fr[0]), cell * 0.35))
    fdy = sub(mul(sub(M('FRACT', div(z, cell)), 0.5), cell), mul(rand_pm(fr[1]), cell * 0.35))
    frad = madd(fr[2], 0.012, 0.008)
    fleckM = mul(mark(sub(length2(fdx, fdy), frad), 0.0015), lt(fv, G("Fleck Density")))

    sec["cur"] = "Dense rivet rings (1-2 per object, near the top)"
    # From photos: one or two adjacent rings near the top are covered in fasteners, either a staggered
    # dot field (lower part) under dashed verticals, or rows of vertical ticks over a band of tall ticks.
    # the material's Seed alone (not the object's random number): the bake's copies and greebles.py's
    # geometry then see the same dense rings and spacers as the .blend
    seedV = xyz(G("Seed"), 0.0, 91.0)
    sd = rgb(white(seedV, "object seed").outputs['Color'])
    present = lt(white(vadd(seedV, (0.0, 0.0, 2.0)), "object seed B").outputs['Value'], G("Dense Ring Chance"))
    topFull = sub(M('FLOOR', div(G("Length"), G("Ring Height"))), 1.0)  # highest whole ring
    start = sub(topFull, M('FLOOR', mul(sd[0], G("Dense Ring Offset Max"))))
    count = add(lt(sd[1], 0.5), 1.0)  # 1 or 2
    isTop = mul(mul(lt(iR, add(start, 0.5)), M('GREATER_THAN', iR, sub(start, sub(count, 0.5)))), present)
    isBottom = mul(lt(iR, sub(G("Dense Bottom Rings"), 0.5)), M('GREATER_THAN', iR, -0.5))
    isDense = lbl(mx(isTop, isBottom), "dense ring?")
    styleA = lt(white(xyz(iR, G("Seed"), 95.0), "dense style").outputs['Value'], 0.5)
    yb = add(py, mul(G("Ring Height"), 0.5))  # 0 at the bottom weld of this ring
    lowerH = mul(G("Ring Height"), 0.55)
    # style A: staggered dot field low down, dashed verticals every half bay above it
    row = M('FLOOR', div(yb, 0.1))
    shift = mul(M('FLOORED_MODULO', row, 2.0), 0.5)
    fx = mul(sub(M('FRACT', add(mul(s, 4.0), shift)), 0.5), div(bayW, 4.0))
    fy = mul(sub(M('FRACT', div(yb, 0.1)), 0.5), 0.1)
    inLow = mul(M('GREATER_THAN', yb, 0.08), lt(yb, sub(lowerH, 0.04)))
    dotsA = mul(mark(sub(length2(fx, fy), 0.024)), inLow)
    vx = mul(sub(M('FRACT', mul(s, 2.0)), 0.5), div(bayW, 2.0))
    vy = mul(sub(M('FRACT', div(yb, 0.12)), 0.5), 0.12)
    inHigh = mul(M('GREATER_THAN', yb, lowerH), lt(yb, sub(G("Ring Height"), 0.08)))
    dashA = mul(mark(rrect(vx, vy, 0.011, 0.04, 0.004)), inHigh)
    denseA = mx(dotsA, dashA)
    # style B: rows of vertical ticks, and a band of tall dense ticks along the bottom
    tx = mul(sub(M('FRACT', mul(s, 3.0)), 0.5), div(bayW, 3.0))
    ty = mul(sub(M('FRACT', div(yb, 0.24)), 0.5), 0.24)
    inRows = mul(M('GREATER_THAN', yb, 0.4), lt(yb, sub(G("Ring Height"), 0.1)))
    ticksB = mul(mark(rrect(tx, ty, 0.012, 0.035, 0.004)), inRows)
    bx6 = mul(sub(M('FRACT', mul(s, 6.0)), 0.5), div(bayW, 6.0))
    bandB = mark(rrect(bx6, sub(yb, 0.2), 0.011, 0.075, 0.004))
    denseB = mx(ticksB, bandB)
    # a regular pattern per ring, but some panels plain and some using the other pattern
    pv = white(xyz(M('FLOOR', div(s, G("Dense Panel Bays"))), iR, 97.0), "dense panel pick").outputs['Value']
    plain = lt(pv, G("Dense Smooth Panels"))
    odd = sub(lt(pv, add(G("Dense Smooth Panels"), G("Dense Odd Panels"))), plain)
    styleP = madd(odd, madd(styleA, -2.0, 1.0), styleA)  # flip the ring's style on odd panels
    denseM = lbl(mul(mul(madd(styleP, sub(denseA, denseB), denseB), isDense), sub(1.0, plain)),
                 "dense ring marks")

    sec["cur"] = "Ridged ring (relief only)"
    # From photos: a band of close vertical ridges over a band of wider-spaced ridges of uneven length.
    # Pure relief, no colour: the light does the work.
    isRidged = lbl(mul(lt(absv(sub(iR, float(RIDGED_RING))), 0.5), G("Ridged Ring")), "ridged ring?")  # always the third from the base
    H = G("Ring Height")
    inUp = mul(smooth(yb, mul(H, 0.5), mul(H, 0.52)), smooth(yb, mul(H, 0.94), mul(H, 0.92)))
    ux = mul(sub(M('FRACT', mul(s, G("Ridges per Bay"))), 0.5), div(bayW, G("Ridges per Bay")))
    ridgeU = mul(mul(gauss(ux, 0.011), inUp), G("Ridge Height"))
    bandU = mul(inUp, 0.0015)  # the ridged strip stands slightly proud
    wpb = G("Wide Ridges per Bay")
    lx = mul(sub(M('FRACT', mul(s, wpb)), 0.5), div(bayW, wpb))
    barTop = mul(H, 0.42)  # all the lower bars end at the same height
    inLow = mul(smooth(yb, mul(H, 0.08), mul(H, 0.1)), smooth(yb, barTop, sub(barTop, 0.02)))
    # rounded, so the light shades across the whole bar (flat tops only light up at their edges)
    ridgeL = mul(mul(M('SQRT', gauss(lx, 0.03)), inLow), G("Wide Ridge Height"))
    ridgedH = lbl(mul(add(add(ridgeU, bandU), ridgeL), isRidged), "ridged ring height")
    plainRing = mul(sub(1.0, isDense), sub(1.0, isRidged))

    sec["cur"] = "Vertical spacers (every other ring)"
    # From photos: a tall narrow strip mid-ring with a row of fasteners down each long edge.
    onRing = M('FLOORED_MODULO', add(iR, M('FLOOR', mul(sd[2], 2.0))), 2.0)  # alternate rings, phase per object
    per = div(G("Stringers"), mx(G("Spacers per Ring"), 1.0))  # stringer bays between spacers
    phase = add(M('FLOOR', mul(sd[2], per)), 0.5)  # centred in a bay
    q = div(sub(s, phase), per)
    spx = mul(mul(sub(M('FRACT', add(q, 0.5)), 0.5), per), bayW)
    spy = sub(yb, mul(H, 0.5))
    shx = mul(G("Spacer Width"), 0.5); shy = mul(mul(H, G("Spacer Length")), 0.5)
    isSp = mul(mul(lt(onRing, 0.5), plainRing), M('GREATER_THAN', G("Spacers per Ring"), 0.5))
    strip = mul(smooth(rrect(spx, spy, shx, shy, 0.01), 0.002, -0.002), isSp)
    spEdge = sub(absv(spx), sub(shx, 0.018))  # fastener rows 1.8 cm in from each long edge
    spDy = mul(sub(M('FRACT', div(spy, 0.04)), 0.5), 0.04)
    spF = mul(mul(mark(sub(length2(spEdge, spDy), 0.009)), lt(absv(spy), sub(shy, 0.02))), isSp)
    spOutline = mul(mul(gauss(rrect(spx, spy, shx, shy, 0.01), 0.006), isSp), 0.9)
    spacerM = lbl(mx(spF, spOutline), "spacer marks")
    spacerH = lbl(mul(strip, G("Spacer Thickness")), "spacer height")

    sec["cur"] = "Greebles combined"
    usual = mul(mx(mx(dblM, portM), mx(mx(ladM, grpT), grpR)), plainRing)  # off in dense/ridged rings
    marks = lbl(mn(mx(mx(mx(usual, spacerM), mul(denseM, sub(1.0, isRidged))), fleckM), 1.0), "MARKS")
    gRel = G("Greeble Relief")
    greebleH = lbl(add(add(mul(mul(add(mul(plate, G("Plate Thickness")), portH), plainRing), gRel),
                           mul(mul(marks, G("Mark Relief")), gRel)), mul(add(ridgedH, spacerH), gRel)),
                   "greeble height")
    greebleDirt = lbl(mul(mul(gauss(rrect(qx, qy, hx, hy, 0.02), 0.012), isD), mul(G("Greeble Dirt"), sq(b[1]))),
                      "doubler edge dirt")

    # ---------------- ring grime ----------------
    def ring_weight(line_id, label):
        return M('POWER', white(xyz(line_id, 2.0, 77.0), label).outputs['Value'], G("Ring Grime Bias"))

    sec["cur"] = "Ring weld grime"
    # residue from welding, in patches here and there along each weld, spreading both ways off it
    # (like the heat shield's mortar smears): each weld cut into Grime Patch Length stretches, a share
    # of them (Grime Patch Chance) with a patch: its own place and length in the stretch, its own reach
    # above and below, its own strength (heavy ones rarer: Ring Grime Bias)
    blot = smooth(noise(P, 1.5, 3.0, 0.6, "grime blotches"), 0.3, 0.7, 0.45, 1.0)

    def patches(a, d, line_id, seed, tag, aniso):
        """Grime along a weld: a = metres along it, d = metres off it (+ one side, - the other); aniso
        stretches the texture along the weld. Each patch is a lens: widest mid-way, tapering to soft
        points, its edge ragged, reaching each side by its own amount; inside, soft mottling and fine
        smears along the weld, never quite covering the steel."""
        pl = mx(G("Grime Patch Length"), 0.05)
        ca = div(a, pl)
        ic = M('FLOOR', ca)
        f = M('FRACT', ca)
        w = white(xyz(line_id, ic, seed), tag + " patch random")
        c = rgb(w.outputs['Color'])
        c2 = rgb(white(xyz(line_id, ic, seed + 1.0), tag + " patch random B").outputs['Color'])
        here = lt(w.outputs['Value'], G("Grime Patch Chance"))
        mid = madd(c[0], 0.5, 0.25)                                    # centre 0.25..0.75 of the stretch
        mid = madd(c[0], 0.2, 0.4)                                     # centre 0.4..0.6: long patches
        half = mn(madd(c[1], 0.22, 0.25), mn(mid, sub(1.0, mid)))      # half length, inside the stretch
        t = div(sub(f, mid), mx(half, 1e-3))
        lens = M('SQRT', mx(sub(1.0, sq(t)), 0.0))                     # 1 mid-way, 0 at the ends
        Pa = vmul(P, aniso)
        ragged = noise(vadd(Pa, (seed, 0.0, 0.0)), 5.0, 3.0, 0.6, tag + " grime edge")
        wobble = noise(vadd(Pa, (0.0, seed, 0.0)), 9.0, 2.0, 0.5, tag + " grime wobble")
        # both ways off the weld: each side a random share of the wider of the two reaches
        wmax = mx(G("Grime Width Above"), G("Grime Width Below"))
        wa = mul(wmax, madd(c2[0], 0.7, 0.3))
        wb = mul(wmax, madd(c2[1], 0.7, 0.3))
        side = mx(mul(mul(madd(lt(d, 0.0), sub(wb, wa), wa), lens), madd(ragged, 0.9, 0.55)), 1e-4)
        dd = add(d, mul(sub(wobble, 0.5), mul(side, 0.5)))
        # densest on the weld, thinning out away from it
        prof = mul(gauss(dd, mul(side, 0.4)), smooth(lens, 0.0, 0.2))
        strength = mul(madd(M('POWER', c[2], G("Ring Grime Bias")), 0.6, 0.4), G("Ring Grime"))
        # broken up: gaps where the steel shows through, mottled, faint smears along the weld
        cover = smooth(noise(Pa, 9.0, 5.0, 0.6, tag + " grime cover"), 0.42, 0.62, 0.0, 1.0)
        mott = smooth(noise(Pa, 4.0, 3.0, 0.55, tag + " grime mottle"), 0.3, 0.7, 0.5, 1.0)
        smear = smooth(noise(Pa, 30.0, 2.0, 0.5, tag + " grime smears"), 0.3, 0.7, 0.75, 1.0)
        return mn(mul(mul(mul(prof, strength), here), mul(mul(cover, mott), mul(smear, blot))), 0.4)

    dvR = mul(er, G("Ring Height"))  # + above the nearest weld, - below
    gRing = patches(fu, dvR, lineR, 79.0, "ring", (1.0, 1.0, 6.0))     # round the ring: long around, short up
    # the nose's big panels: their vertical seams too (Seam Grime), metres along = height
    gSeam = mul(patches(z, mul(es, bayW), add(lineS, mul(in3, 500.0)), 83.0, "seam", (6.0, 6.0, 1.0)),
                mul(big, G("Seam Grime")))
    grime = lbl(mn(mx(gRing, gSeam), 1.0), "RING GRIME")
    weldLine = lbl(mul(mul(gauss(dR, G("Weld Line Width")), G("Weld Line")), madd(blot, 0.5, 0.5)), "WELD LINE")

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
    # how deep in a groove this is, 0..1 (the game bakes it into ambient occlusion: bump-only grooves
    # cast no occlusion of their own)
    cavity = lbl(mn(div(groove, mx(mx(G("Ring Groove Depth"), G("Stringer Groove Depth")), 1e-6)), 1.0), "cavity")
    blotch = smooth(noise(P, 7.0, 3.0, 0.6, "dirt breakup"), 0.3, 0.7, 0.35, 1.0)
    # AO dirt: grime where the surface is tucked in (the trunking's foot against the hull), as the mesh
    # says (an occlusion amount it stores; Cycles' AO node gave nothing usable here)
    aoD = G("AO Dirt")
    dirt = lbl(mn(mul(mx(mx(mul(gS, G("Groove Dirt")), greebleDirt), aoD), blotch), 1.0), "DIRT")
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
    ringSheen = madd(planar, sub(0.03, G("Roughness Streaks")), G("Roughness Streaks"))
    rough = add(G("Roughness"), add(mul(rand_pm(roll), G("Roughness Streaks")), mul(rand_pm(ringRand), ringSheen)))
    rough = add(rough, mul(rand_pm(panC), G("Panel Roughness Random")))
    # a stain tints and dims the reflection; much roughness and it catches the sky and goes white
    rough = lbl(madd(streaks, 0.04, rough), "steel roughness")

    def mixc(fac, a_col, b_col, label):  # Mix inputs: 0 Factor_Float, 6 A_Color, 7 B_Color; output 2
        n = new('ShaderNodeMix', data_type='RGBA', label=label)
        L.new(fac, n.inputs[0]); L.new(a_col, n.inputs[6]); L.new(b_col, n.inputs[7])
        return n.outputs[2]

    # Heat tint: thin oxide films from thermal cycling colour the reflection itself (metal stays metal):
    # straw -> bronze -> purple -> blue, in bands along the hull, strongest on a few rings and either
    # side of the welds.
    hueN = noise(vmul(P, (0.25, 0.25, 1.2)), G("Heat Band Scale"), 2.0, 0.5, "heat bands")
    hue = M('FRACT', madd(hueN, 1.6, mul(r, 0.13)))
    ramp = new('ShaderNodeValToRGB', label="oxide colours")
    els = ramp.color_ramp.elements
    stops = [(0.0, (1.0, 0.86, 0.55)), (0.25, (0.95, 0.66, 0.42)), (0.5, (0.72, 0.5, 0.85)),
             (0.75, (0.5, 0.68, 1.0)), (1.0, (1.0, 0.86, 0.55))]
    els[0].position, els[0].color = stops[0][0], stops[0][1] + (1.0,)
    els[1].position, els[1].color = stops[-1][0], stops[-1][1] + (1.0,)
    for pos, c in stops[1:-1]:
        e = els.new(pos); e.color = c + (1.0,)
    L.new(hue, ramp.inputs[0])
    ringHeat = M('POWER', white(xyz(iR, 7.0, 101.0), "ring heat").outputs['Value'], G("Heat Tint Bias"))
    patch = smooth(noise(P, 0.35, 2.0, 0.5, "heat patches"), 0.3, 0.7, 0.2, 1.0)
    haz = mul(gauss(dR, 0.12), G("Weld Heat Tint"))  # heat-affected zone of the ring welds
    heat = lbl(mn(mul(add(mul(mul(ringHeat, patch), G("Heat Tint")), haz), 1.0), 1.0), "HEAT TINT")
    tinted = new('ShaderNodeMix', data_type='RGBA', blend_type='MULTIPLY', label="heat tinted steel")
    L.new(heat, tinted.inputs[0]); L.new(steel.outputs[0], tinted.inputs[6]); L.new(ramp.outputs['Color'], tinted.inputs[7])
    col = mixc(streaks, tinted.outputs[2], G("Streak Color"), "streak stain")
    # the residue: off-white, here and there a little browner
    gtint = smooth(noise(P, 3.0, 3.0, 0.6, "weld grime tint"), 0.35, 0.75, 0.0, 0.45)
    gcol = mixc(gtint, G("Weld Grime Color"), G("Oxidation Color"), "weld grime colour")
    col = mixc(grime, col, gcol, "weld grime")
    col = mixc(weldLine, col, G("Oxidation Color"), "weld line")
    col = mixc(dirt, col, G("Dirt Color"), "dirt")
    # Heat marks in steel stay metallic. Diffuse dots turn white when lit against black space.
    col = mixc(spot, col, G("Mark Brown"), "brown spot welds")
    # rust or darker, picked per 12 cm cell so each mark mostly gets one colour
    pickR = white(xyz(M('FLOOR', div(fu, 0.12)), M('FLOOR', div(z, 0.12)), 83.0), "mark rust pick").outputs['Value']
    cut = sub(1.0, G("Rust Frequency"))
    rusty = smooth(pickR, sub(cut, 0.08), add(cut, 0.08))
    markCol = mixc(rusty, G("Mark Color"), G("Mark Brown"), "mark colour")
    col = mixc(marks, col, markCol, "marks")
    col = lbl(mixc(mul(portM, plainRing), col, G("Port Color"), "port black"), "BASE COLOR")
    roughF = madd(thick, sub(G("Dirt Roughness"), rough), rough)
    roughF = mn(madd(grime, 0.35, roughF), 1.0)                  # weld residue is matte
    # Anything part-dark and part-diffuse lights up pale in sun (pale rims round marks and dirt), so
    # metallic/roughness only switch where a mark is fully on; streaks stay metallic throughout.
    markCore = M('POWER', marks, 4.0, label="mark core")
    roughF = lbl(madd(markCore, sub(G("Mark Roughness"), roughF), roughF), "ROUGHNESS")
    metal = lbl(mul(mul(sub(1.0, thick), mul(sub(1.0, markCore), sub(1.0, mul(weldLine, 0.5)))),
                    sub(1.0, mul(grime, 0.6))), "METALLIC")
    # marks are near-black and nearly spec-free: any sky sheen on them makes them look hollow and grey
    spec = lbl(madd(marks, -0.42, madd(soil, -0.3, 0.5)), "SPECULAR")
    # Paint: matte black like the heat shield (the catch pins)
    paint = G("Paint")
    col = mixc(paint, col, G("Paint Color"), "paint")
    roughF = madd(paint, sub(G("Paint Roughness"), roughF), roughF)
    metal = mul(metal, sub(1.0, paint))
    # Greeble geometry's own colour: marks dark or rust, gaskets black; matte, flat
    mp, pp = G("Mark Paint"), G("Port Paint")
    gmark = mixc(G("Mark Rust"), G("Mark Color"), G("Mark Brown"), "greeble mark colour")
    col = mixc(mp, col, gmark, "greeble mark")
    col = mixc(pp, col, G("Port Color"), "greeble port")
    gp = mx(mp, pp)
    roughF = madd(gp, sub(G("Mark Roughness"), roughF), roughF)
    metal = mul(metal, sub(1.0, gp))
    height = mul(height, sub(1.0, gp))
    cavity = mul(cavity, sub(1.0, gp))           # no groove occlusion on the greebles' colour either
    # Decal: painted logos, white (or Decal Color)
    # The (feathered) edge: the outer half only darkens the paint (dark steel), the inner half then swaps the
    # steel's metal/roughness for the paint's, so the edge never shows a light-grey dielectric ring (a white
    # halo around the logo in game). The painted shape stays the decal's half-alpha contour.
    decal = G("Decal")
    decal_c = mn(mul(decal, 2.0), 1.0)
    decal_m = mx(sub(mul(decal, 2.0), 1.0), 0.0)
    col = mixc(decal_c, col, G("Decal Color"), "decal")
    roughF = madd(decal_m, sub(G("Decal Roughness"), roughF), roughF)
    metal = mul(metal, sub(1.0, decal_m))

    out = new('NodeGroupOutput')
    for name, sock in [("Base Color", col), ("Metallic", metal), ("Roughness", roughF), ("Specular", spec),
                       ("Height", height), ("Cavity", cavity), ("Dirt", dirt), ("Ring Grime", grime), ("Streaks", streaks),
                       ("Marks", marks), ("Variant", variant), ("Panel Random", pan)]:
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


def _feed(nt, g, ref, axis, scale_from=None):
    """Hull-frame position into the group: ref's object space, hull axis swizzled to Z, in metres."""
    tc = nt.nodes.new('ShaderNodeTexCoord'); tc.name = "SS coords"; tc.object = ref
    sep = nt.nodes.new('ShaderNodeSeparateXYZ'); sep.name = "SS split"
    comb = nt.nodes.new('ShaderNodeCombineXYZ'); comb.name = "SS hull frame"
    nt.links.new(tc.outputs['Object'], sep.inputs[0])
    order = {'X': ('Y', 'Z', 'X'), 'Y': ('Z', 'X', 'Y'), 'Z': ('X', 'Y', 'Z')}[axis]
    for i, c in enumerate(order):
        nt.links.new(sep.outputs[c], comb.inputs[i])
    src = comb.outputs[0]
    nodes = [tc, sep, comb]
    if scale_from is not None:  # object space -> metres, driven from the object's signed scale
        vm = nt.nodes.new('ShaderNodeVectorMath'); vm.name = "SS to metres"; vm.operation = 'MULTIPLY'
        nt.links.new(src, vm.inputs[0])
        for i in range(3):
            drv = vm.inputs[1].driver_add("default_value", i).driver
            drv.type = 'SCRIPTED'
            v = drv.variables.new()
            v.name, v.type = "s", 'SINGLE_PROP'
            v.targets[0].id_type, v.targets[0].id = 'OBJECT', scale_from
            v.targets[0].data_path = "scale[%d]" % 'XYZ'.index(order[i])
            drv.expression = "s"
        src = vm.outputs[0]
        nodes.append(vm)
    nt.links.new(src, g.inputs['Position'])
    for i, n in enumerate(nodes):
        n.location = (g.location.x - 800 + i * 200, g.location.y - 200)


def setup_material(obj_name, material=MATERIAL):
    """Test-scene material for a Z-up cylinder: its own space in metres, Base/Length from its scale."""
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
    _feed(nt, g, o, 'Z', scale_from=o)
    half = abs(o.scale.z)
    g.inputs['Base'].default_value, g.inputs['Length'].default_value = -half, 2 * half
    if o.material_slots:
        o.material_slots[0].material = m
    else:
        o.data.materials.append(m)
    return m


# Painted decals (matte black, the steel's Decal input): each an image empty (DECAL_COLL, parented to the Body
# root) that shows its image in the viewport and projects it onto the hull along its local Z, so it bakes
# into the texture sets. Move, turn and scale the empty to place it: the image is 1 empty unit wide.
# material: [(empty name, image, default (x, y, z) in the Body frame, default width m)]. The SpaceX logo
# on the nose's lee side (+Y), upright with the ship stood up (image up = forward along the ship), centred.
LOGO = "//decals/logo-white-6000px.png"
DECAL_FEATHER = 0.010   # m between the decal's alpha taps (the nose's baked texel is ~7.5 mm): its soft edge
DECAL_COLL = "Decals"
DECALS = {
    "KSAStarship_Nose": [("Logo nose", LOGO, (19.2, 4.6, 0.0), 3.0)],
}


def decal_empty(name, path, loc, width):
    """The decal's projector: made once at its default place; afterwards yours to move."""
    o = bpy.data.objects.get(name)
    img = bpy.data.images.load(bpy.path.abspath(path), check_existing=True)
    if o is None:
        from mathutils import Matrix, Vector
        o = bpy.data.objects.new(name, None)
        coll = bpy.data.collections.get(DECAL_COLL) or bpy.data.collections.new(DECAL_COLL)
        if coll.name not in bpy.context.scene.collection.children:
            bpy.context.scene.collection.children.link(coll)
        coll.objects.link(o)
        body = bpy.data.objects["Body"]
        o.parent = body; o.matrix_parent_inverse.identity()
        # image across = round the hull (+Z), up = forward (+X), facing out (+Y)
        rot = Matrix(((0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)))
        o.matrix_basis = Matrix.LocRotScale(Vector(loc), rot.to_quaternion(), Vector((width, width, width)))
    o.empty_display_type = 'IMAGE'
    o.data = img
    o.empty_display_size = 1.0
    o.empty_image_offset = (-0.5, -0.5)
    o.empty_image_side = 'FRONT'
    o.use_empty_image_alpha = True
    o.color[3] = 0.6
    o.hide_render = True
    return o, img


def _decals(nt, g, decals):
    """Each decal's image alpha where its empty projects it (0 elsewhere), maxed: what to paint."""
    N, L = nt.nodes, nt.links
    out = None
    for k, (name, path, loc, width) in enumerate(decals):
        emp, img = decal_empty(name, path, loc, width)
        aspect = img.size[0] / max(img.size[1], 1)

        def math_(op, a, b, nm):
            n = N.new('ShaderNodeMath'); n.name = f"SS decal {k} {nm}"; n.operation = op
            for i, v in enumerate((a, b)):
                if isinstance(v, (int, float)):
                    n.inputs[i].default_value = v
                else:
                    L.new(v, n.inputs[i])
            return n.outputs[0]
        tc = N.new('ShaderNodeTexCoord'); tc.name = f"SS decal {k} coords"; tc.object = emp
        sep = N.new('ShaderNodeSeparateXYZ'); sep.name = f"SS decal {k} split"; L.new(tc.outputs['Object'], sep.inputs[0])
        u = math_('ADD', sep.outputs[0], 0.5, "u")
        v = math_('MULTIPLY_ADD', sep.outputs[1], aspect, "v"); N[f"SS decal {k} v"].inputs[2].default_value = 0.5
        uv = N.new('ShaderNodeCombineXYZ'); uv.name = f"SS decal {k} uv"; L.new(u, uv.inputs[0]); L.new(v, uv.inputs[1])
        # Feathered alpha: a 3x3 box of taps DECAL_FEATHER apart. The logo image is far finer than a baked
        # texel, so its own edge is hard and the bake's averaging mixes colour and metal linearly (a light
        # dielectric ring in game); a soft edge lets the steel's decal block darken the paint first.
        du = DECAL_FEATHER / width
        acc = None
        for j, (ox, oy) in enumerate((x, y) for x in (-1, 0, 1) for y in (-1, 0, 1)):
            off = N.new('ShaderNodeVectorMath'); off.name = f"SS decal {k} off {j}"; off.operation = 'ADD'
            L.new(uv.outputs[0], off.inputs[0]); off.inputs[1].default_value = (ox * du, oy * du * aspect, 0.0)
            tex = N.new('ShaderNodeTexImage'); tex.name = f"SS decal {k} tap {j}"; tex.image = img
            tex.extension, tex.interpolation = 'CLIP', 'Cubic'
            L.new(off.outputs[0], tex.inputs['Vector'])
            tex.location = (g.location.x - 600, g.location.y - 1100 - 300 * k - 40 * j)
            acc = tex.outputs['Alpha'] if acc is None else math_('ADD', acc, tex.outputs['Alpha'], f"sum {j}")
        # only near the empty along its Z (not through to the far side of the hull)
        near = math_('LESS_THAN', math_('ABSOLUTE', sep.outputs[2], 0.0, "absz"), 0.5, "near")
        a = math_('MULTIPLY', math_('MULTIPLY', acc, 1.0 / 9.0, "mean"), near, "alpha")
        out = a if out is None else math_('MAXIMUM', out, a, "max")
    return out


def install_on_material(mat, ref, axis='X', base=-16.5, length=33.0, overrides=None, decals=()):
    """Put the procedural steel into an existing material, keeping its name, custom properties and
    texture-set nodes (the export and Bundle rely on those). A Mix Shader picks between the material's
    own surface (the game's texture set) and the procedural steel: the "SS switch" value node is
    1 for procedural, 0 for the texture set. Re-running replaces the previous install."""
    nt = mat.node_tree
    out = next(n for n in nt.nodes if n.type == 'OUTPUT_MATERIAL' and n.is_active_output)
    original = None
    if out.inputs['Surface'].is_linked:
        src = out.inputs['Surface'].links[0].from_node
        if src.name == "SS mix":
            original = src.inputs[1].links[0].from_socket if src.inputs[1].is_linked else None
        else:
            original = out.inputs['Surface'].links[0].from_socket
    if original is None:            # unhooked texture set (it happened to the nose): its own BSDF
        bsdf = next((n for n in nt.nodes if n.type == 'BSDF_PRINCIPLED' and not n.name.startswith("SS ")), None)
        original = bsdf.outputs[0] if bsdf is not None else None
    if nt.animation_data:
        for fc in list(nt.animation_data.drivers):
            if fc.data_path.startswith('nodes["SS '):
                nt.animation_data.drivers.remove(fc)
    for n in [n for n in nt.nodes if n.name.startswith("SS ")]:
        nt.nodes.remove(n)
    g = nt.nodes.new('ShaderNodeGroup'); g.name = "SS Starship Steel"
    g.node_tree, g.label, g.location, g.width = bpy.data.node_groups[GROUP], "Starship Steel", (-700, -400), 260
    for k, v in (overrides or {}).items():
        g.inputs[k].default_value = v
    g.inputs['Base'].default_value, g.inputs['Length'].default_value = base, length
    _feed(nt, g, ref, axis)
    # per-mesh switches: the trunking stores these (trunking.py); everything else has none (0)
    for k, (attr, inp) in enumerate((("ksa_plain", "Plain"), ("ksa_ao_dirt", "AO Dirt"), ("ksa_paint", "Paint"),
                                     ("ksa_mark", "Mark Paint"), ("ksa_rust", "Mark Rust"), ("ksa_port", "Port Paint"))):
        at = nt.nodes.new('ShaderNodeAttribute'); at.name = f"SS {attr}"; at.attribute_type = 'GEOMETRY'
        at.attribute_name = attr; at.location = (g.location.x - 300, g.location.y - 600 - 160 * k)
        nt.links.new(at.outputs['Fac'], g.inputs[inp])
    if decals:
        nt.links.new(_decals(nt, g, decals), g.inputs["Decal"])
    b = nt.nodes.new('ShaderNodeBsdfPrincipled'); b.name = "SS bsdf"; b.location = (-300, -400)
    for a, bb in [("Base Color", "Base Color"), ("Metallic", "Metallic"), ("Roughness", "Roughness"),
                  ("Specular", "Specular IOR Level")]:
        nt.links.new(g.outputs[a], b.inputs[bb])
    sw = nt.nodes.new('ShaderNodeValue'); sw.name = "SS switch"; sw.label = "Procedural 1 / texture set 0"
    sw.outputs[0].default_value = 1.0; sw.location = (-300, 250)
    mix = nt.nodes.new('ShaderNodeMixShader'); mix.name = "SS mix"
    mix.location = (out.location.x - 200, out.location.y)
    out.location.x += 100
    nt.links.new(sw.outputs[0], mix.inputs[0])
    if original is not None:
        nt.links.new(original, mix.inputs[1])
    nt.links.new(b.outputs[0], mix.inputs[2])
    nt.links.new(mix.outputs[0], out.inputs['Surface'])
    # EEVEE draws the baked texture set (what the game shows) and never compiles the procedural steel,
    # which is far too big for its shader compiler; Cycles (and the bakes) use the procedural output
    out.target = 'CYCLES'
    if original is not None:
        ev = nt.nodes.new('ShaderNodeOutputMaterial'); ev.name = "SS eevee out"; ev.label = "EEVEE: baked set"
        ev.target = 'EEVEE'; ev.location = (out.location.x, out.location.y - 180)
        nt.links.new(original, ev.inputs['Surface'])
    out.is_active_output = True
    hm = nt.nodes.new('ShaderNodeMath'); hm.name = "SS height switch"; hm.operation = 'MULTIPLY'
    nt.links.new(g.outputs['Height'], hm.inputs[0]); nt.links.new(sw.outputs[0], hm.inputs[1])
    dsp = nt.nodes.new('ShaderNodeDisplacement'); dsp.name = "SS bump"; dsp.space = 'WORLD'
    dsp.inputs['Midlevel'].default_value, dsp.inputs['Scale'].default_value = 0.0, 1.0
    nt.links.new(hm.outputs[0], dsp.inputs['Height'])
    if not out.inputs['Displacement'].is_linked:
        nt.links.new(dsp.outputs[0], out.inputs['Displacement'])
    hm.location, dsp.location = (-300, -1000), (-100, -1000)
    mat.displacement_method = 'BUMP'
    return g


FLAP_OVERRIDES = {  # flaps: a flat grid in the flap's own plane, smaller cells taller (along the ship)
    # than wide, wandering grid lines and noticeably wavy sheets; no barrel features or greebles
    "Planar": 1, "Bay Width": 0.25, "Ring Height": 0.55, "Grid Warp": 0.03, "Grid Warp Scale": 0.8,
    "Ring Groove Width": 0.05, "Stringer Groove Width": 0.04,
    "Unevenness": 0.03, "Unevenness Scale": 0.6, "Pillow": 0.004,
    "Ridged Ring": 0, "Dense Bottom Rings": 0, "Dense Ring Chance": 0, "Spacers per Ring": 0,
    "Weld Line": 0.15, "Ring Grime": 0.15, "Groove Dirt": 0.05, "Ring Streak Chance": 0.05, "Streak Chance": 0.03,
    "Dash Row Chance": 0, "Weld Heat Tint": 0,
    "Doubler Chance": 0, "Port Chance": 0, "Ladder Chance": 0, "Bay Group Chance": 0, "Fleck Density": 0.05,
}


# Continuous reflections over the V3 barrel. Keep colour and relief independent so
# the rows remain visible when the grazing highlight passes over the welds.
V3_STEEL = {
    "Pillow": 0, "Nose Panel Pillow": 0, "Unevenness": 0.002, "Panel Roughness Random": 0,
    "Stringer Groove Depth": 0.00006, "Ring Groove Width": 0.032, "Ring Groove Depth": 0.00045,
    "Weld Depth": 0.00004, "Spot Colour": 1, "Weld Pitch": 0.078, "Weld Radius": 0.013,
    "Weld Line": 1, "Weld Line Width": 0.011, "Oxidation Color": (0.075, 0.045, 0.028, 1),
    "Mark Brown": (0.070, 0.026, 0.012, 1), "Ring Grime": 0.18, "Groove Dirt": 0.025,
    "Roughness": 0.235, "Roughness Streaks": 0.009, "Ring Tint Random": 0.012,
}


NOSE_OVERRIDES = {  # the nose: same finish across its three sections, greebles off
    # bottom: the constant-radius part, the body's rings carried on (3 rings, ending where the taper
    # starts); then the rest up to the heat shield's hoop (x 29.84) split 2 : 1 along the surface:
    # the tall ring, then a short band of square panels disappearing under the shield
    # (from the photo: the tall ring's seams four bays apart; the top a couple of rows of big
    # square panels, four bays wide, their seams a quarter panel off the tall ring's)
    "Nose Sections": 1, "Section 1 End": 21.93, "Section 2 End": 27.25,
    "Middle Panel Bays": 4, "Top Panel Bays": 4, "Top Panel Height": 1.3, "Top Panel Offset": 0.25,
    **V3_STEEL, "Seam Grime": 1.0,
    "Doubler Chance": 0, "Port Chance": 0, "Ladder Chance": 0, "Bay Group Chance": 0, "Dash Row Chance": 0,
    "Fleck Density": 0, "Spacers per Ring": 0, "Dense Ring Chance": 0, "Dense Bottom Rings": 0, "Ridged Ring": 0,
}
# The nose's rings carry on the body's (a weld closes the bottom section at Section 1 End).
NOSE_BASE = NOSE_OVERRIDES["Section 1 End"] - 3 * 1.83


BODY_OVERRIDES = {
    **V3_STEEL,
    "Greeble Relief": 0, "Greebles On Hull": 0,   # its greebles are geometry (greebles.py)
}


def install_ship(ref_name="Body", base=-16.5, length=33.0):
    """KSAStarship.blend: the steel on the body, nose and flap texture-set materials. The body and nose
    in one hull frame (the Body root, hull axis X); each flap in its own (planar grid: X along the
    ship, Y out along the span). Re-run after build_group(): rebuilding the group resets the
    per-material overrides."""
    ref = bpy.data.objects[ref_name]
    install_on_material(bpy.data.materials["KSAStarship_Body"], ref, 'X', base, length, BODY_OVERRIDES,
                        DECALS.get("KSAStarship_Body", ()))
    install_on_material(bpy.data.materials["KSAStarship_Nose"], ref, 'X', NOSE_BASE, length, NOSE_OVERRIDES,
                        DECALS.get("KSAStarship_Nose", ()))
    for kind, obj in (("Aft", "Flap aft"), ("Forward", "Flap forward")):
        flap = bpy.data.objects[obj]
        xs = [v.co.x for v in flap.data.vertices]
        for side in ("Port", "Starboard"):
            frame = flap if side == "Port" else mirror_frame(flap)
            install_on_material(bpy.data.materials[f"KSAStarship_Flap{kind}{side}"], frame, 'X',
                                min(xs), max(xs) - min(xs), FLAP_OVERRIDES)
        starboard_material(flap, bpy.data.materials[f"KSAStarship_Flap{kind}Starboard"])


FRAMES = "Steel frames (not exported)"


def mirror_frame(flap, ref_name="Body"):
    """The starboard flap is the port one mirrored across the ship's centre plane (its Mirror modifier,
    about the Body root's XY plane), but a flap's frame is turned (the forward ones are swept too), so
    reading the starboard copy in the port flap's frame turns its grid. This empty is the port frame's
    mirror image: the starboard copy reads in it exactly what its port twin reads in the flap's own,
    so its panels are the mirror of the port's. Re-made from the flap's pose by install_ship()."""
    name = f"{flap.name} (starboard steel frame)"
    coll = bpy.data.collections.get(FRAMES) or bpy.data.collections.new(FRAMES)
    if coll.name not in bpy.context.scene.collection.children:
        bpy.context.scene.collection.children.link(coll)
    e = bpy.data.objects.get(name)
    if e is None:
        e = bpy.data.objects.new(name, None)
        coll.objects.link(e)
    ref = bpy.data.objects[ref_name].matrix_world
    mirror = ref @ Matrix.Scale(-1.0, 4, (0.0, 0.0, 1.0)) @ ref.inverted()      # across the ref's XY plane
    e.matrix_world = mirror @ flap.matrix_world
    e.hide_viewport = e.hide_render = True
    return e


def starboard_material(flap, mat):
    """In the .blend the starboard flap is the port one's Mirror modifier copy, faces and material
    alike, so it drew with the port material. A last geometry-nodes step gives the mirrored half (the
    faces across the ship's centre plane, world Z > 0) the starboard material. The export bakes the
    flap without its Mirror and builds the starboard part itself, so this only changes what Blender
    shows."""
    name = "KSA Starboard Material"
    ng = bpy.data.node_groups.get(name)
    if ng is None:
        ng = bpy.data.node_groups.new(name, 'GeometryNodeTree')
        ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
        ng.interface.new_socket("Material", in_out='INPUT', socket_type='NodeSocketMaterial')
        ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
        N, L = ng.nodes, ng.links
        gi, go = N.new('NodeGroupInput'), N.new('NodeGroupOutput')
        selfo = N.new('GeometryNodeSelfObject')
        oi = N.new('GeometryNodeObjectInfo'); oi.transform_space = 'ORIGINAL'
        L.new(selfo.outputs[0], oi.inputs['Object'])
        tp = N.new('FunctionNodeTransformPoint')
        L.new(N.new('GeometryNodeInputPosition').outputs[0], tp.inputs['Vector']); L.new(oi.outputs['Transform'], tp.inputs['Transform'])
        sep = N.new('ShaderNodeSeparateXYZ'); L.new(tp.outputs[0], sep.inputs[0])
        cmp = N.new('FunctionNodeCompare'); cmp.data_type = 'FLOAT'; cmp.operation = 'GREATER_THAN'
        L.new(sep.outputs[2], cmp.inputs['A']); cmp.inputs['B'].default_value = 0.0
        sm = N.new('GeometryNodeSetMaterial')
        L.new(gi.outputs['Geometry'], sm.inputs['Geometry']); L.new(cmp.outputs[0], sm.inputs['Selection'])
        L.new(gi.outputs['Material'], sm.inputs['Material'])
        L.new(sm.outputs[0], go.inputs[0])
    mod = next((m for m in flap.modifiers if m.type == 'NODES' and m.node_group is ng), None)
    if mod is None:
        mod = flap.modifiers.new("Starboard material", 'NODES'); mod.node_group = ng
    for it in ng.interface.items_tree:
        if getattr(it, 'in_out', '') == 'INPUT' and it.name == "Material":
            getattr(mod.properties.inputs, it.identifier).value = mat
    flap.modifiers.move(flap.modifiers.find(mod.name), len(flap.modifiers) - 1)     # after the Mirror
    return mod
