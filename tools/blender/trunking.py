"""The trunking along the body (the cable/pipe raceways): the user's "Trunking" object (a profile spun
round its own X axis by a Screw modifier), mirrored to the other side and joined into the body's mesh
for the game.

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/trunking.py").read(), ns)
    ns["setup"]()

  * "KSA Trunk UV" (geometry nodes, after the Screw): UVs in a strip of the Body texture set, U round
    the trunk (seam on the side facing the hull), V along it at the hull's texel density.
  * A Mirror modifier across the ship's centre plane (the Body root's XY plane) makes the other side;
    its UVs go in the next strip over (Offset U), so the two are baked separately.
  * The Body shell's U is squeezed to UV_BODY_U, leaving those strips free.
  * It stores ksa_plain = 1 (the Body steel draws no greebles on it) and ksa_ao_dirt (grime where
    it's tucked in, by ambient occlusion).
  * Custom property ksa_join = "Body shell": export_glb.py joins it into the body shell's subpart mesh,
    and bake_textures.py bakes it with the body shell into the Body set.
"""
import math

import bpy

NAME = "Trunking"
UV_BODY_U = 0.84                 # the hull keeps U 0 .. this (0.845-0.879: the aft flap shrouds, loft.py)
STRIP = 0.05                     # each trunk's width in U
STRIP_START = 0.885              # the first trunk's strip; the mirror's is STRIP_PITCH further on
STRIP_PITCH = 0.058
AO_DIRT = 0.8                    # grime where it's tucked in (its foot on the hull), via the steel's AO Dirt
AO_REACH = 0.15                  # ... fading out this far from the hull (m)
BODY_LENGTH = 33.0               # the hull's V covers this length (ship X), m: V per metre along the trunk


def _uv_group():
    name = "KSA Trunk UV"
    ng = bpy.data.node_groups.get(name) or bpy.data.node_groups.new(name, 'GeometryNodeTree')
    ng.nodes.clear(); ng.interface.clear()
    ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for nm, v in (("U Start", STRIP_START), ("U Width", STRIP), ("V Per Metre", 1.0 / BODY_LENGTH), ("AO Dirt", AO_DIRT),
                  ("AO Reach", AO_REACH)):
        s = ng.interface.new_socket(nm, in_out='INPUT', socket_type='NodeSocketFloat'); s.default_value = v
    N, L = ng.nodes, ng.links
    gi, go = N.new('NodeGroupInput'), N.new('NodeGroupOutput')

    def math_(op, a, b=None):
        n = N.new('ShaderNodeMath'); n.operation = op
        for k, x in enumerate((a, b)):
            if x is None:
                continue
            if isinstance(x, (int, float)):
                n.inputs[k].default_value = x
            else:
                L.new(x, n.inputs[k])
        return n.outputs[0]

    pos = N.new('GeometryNodeInputPosition').outputs[0]
    sep = N.new('ShaderNodeSeparateXYZ'); L.new(pos, sep.inputs[0])
    ang = math_('ARCTAN2', sep.outputs[2], sep.outputs[1])                  # round the trunk (local X axis)
    onf = N.new('GeometryNodeFieldOnDomain'); onf.data_type = 'FLOAT'; onf.domain = 'FACE'
    L.new(ang, onf.inputs[0])                                               # the face's own angle (its centre)
    d = math_('SUBTRACT', ang, onf.outputs[0])
    # corners of a face that straddles the seam come round to the face's side of it
    ang = math_('ADD', ang, math_('MULTIPLY', math_('SUBTRACT', math_('LESS_THAN', d, -math.pi), math_('GREATER_THAN', d, math.pi)), 2 * math.pi))
    u = math_('MULTIPLY', math_('DIVIDE', math_('ADD', ang, math.pi), 2 * math.pi), gi.outputs["U Width"])
    u = math_('ADD', u, gi.outputs["U Start"])
    st = N.new('GeometryNodeAttributeStatistic'); st.data_type = 'FLOAT'; st.domain = 'POINT'
    L.new(gi.outputs["Geometry"], st.inputs['Geometry']); L.new(sep.outputs[0], st.inputs['Attribute'])
    v = math_('MULTIPLY', math_('SUBTRACT', sep.outputs[0], st.outputs['Min']), gi.outputs["V Per Metre"])
    uv = N.new('ShaderNodeCombineXYZ'); L.new(u, uv.inputs[0]); L.new(v, uv.inputs[1])
    store = N.new('GeometryNodeStoreNamedAttribute'); store.data_type = 'FLOAT2'; store.domain = 'CORNER'
    store.inputs['Name'].default_value = "UVMap"
    L.new(gi.outputs["Geometry"], store.inputs['Geometry']); L.new(uv.outputs[0], store.inputs['Value'])
    # the Body steel reads these (starship_steel.py): no greebles on the trunking, AO dirt instead
    geo = store.outputs[0]
    # occlusion from the hull: 1 against it, fading to 0 at AO Reach (Body shell, in this object's space)
    hull = N.new('GeometryNodeObjectInfo'); hull.transform_space = 'RELATIVE'
    hull.inputs['Object'].default_value = bpy.data.objects["Body shell"]
    prox = N.new('GeometryNodeProximity'); prox.target_element = 'FACES'
    L.new(hull.outputs['Geometry'], prox.inputs['Target'])
    fade = N.new('ShaderNodeMapRange'); fade.interpolation_type = 'SMOOTHSTEP'
    L.new(prox.outputs['Distance'], fade.inputs[0]); fade.inputs[1].default_value = 0.0
    L.new(gi.outputs["AO Reach"], fade.inputs[2]); fade.inputs[3].default_value = 1.0; fade.inputs[4].default_value = 0.0
    occl = math_('MULTIPLY', fade.outputs[0], gi.outputs["AO Dirt"])
    for nm, val in (("ksa_plain", 1.0), ("ksa_ao_dirt", occl)):
        a = N.new('GeometryNodeStoreNamedAttribute'); a.data_type = 'FLOAT'; a.domain = 'POINT'
        a.inputs['Name'].default_value = nm; L.new(geo, a.inputs['Geometry'])
        if isinstance(val, float):
            a.inputs['Value'].default_value = val
        else:
            L.new(val, a.inputs['Value'])
        geo = a.outputs[0]
    L.new(geo, go.inputs[0])
    return ng


def setup():
    o = bpy.data.objects[NAME]
    body = bpy.data.objects["Body"]
    o["ksa_join"] = "Body shell"
    uvm = next((m for m in o.modifiers if m.type == 'NODES' and m.node_group and m.node_group.name == "KSA Trunk UV"), None)
    if uvm is None:
        uvm = o.modifiers.new("KSA Trunk UV", 'NODES')
    uvm.node_group = _uv_group()
    # a modifier keeps zeros when its group's sockets are rebuilt under it: push the values in
    for it in uvm.node_group.interface.items_tree:
        if getattr(it, 'in_out', '') == 'INPUT' and hasattr(it, "default_value"):
            getattr(uvm.properties.inputs, it.identifier).value = it.default_value
    mir = next((m for m in o.modifiers if m.type == 'MIRROR'), None) or o.modifiers.new("Mirror (starboard)", 'MIRROR')
    mir.use_axis = (False, False, True)                 # across the Body root's XY plane: port <-> starboard
    mir.mirror_object = body
    mir.use_mirror_merge = False
    mir.offset_u = STRIP_PITCH                           # the other trunk's UVs in the next strip
    # order: the Screw and its smoothing, then the UVs, then the mirror, last
    for want in (uvm.name, mir.name):
        o.modifiers.move(o.modifiers.find(want), len(o.modifiers) - 1)
    # the hull leaves the strips free
    shell = bpy.data.objects["Body shell"]
    rev = shell.modifiers[0]
    for it in rev.node_group.interface.items_tree:
        if getattr(it, 'in_out', '') == 'INPUT' and it.name == "UV Scale":
            getattr(rev.properties.inputs, it.identifier).value = (UV_BODY_U, 1.0, 0.0)
    return [m.name for m in o.modifiers]
