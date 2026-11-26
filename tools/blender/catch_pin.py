"""The catch pins: the cone you model on the port side (the booster/tower catches the ship by them),
mirrored to starboard and joined into the nose's mesh for the game.

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/catch_pin.py").read(), ns)
    ns["setup"]()

  * The object (NAME; the first run takes the loose "Cylinder" it was modelled from) is parented to the
    Nose root, keeping where it is: it sits on the nose's straight section, so it moves with that part.
  * "KSA Strip UV" (geometry nodes): UVs in a free strip of the Nose texture set (U round the cone's own
    Z axis, V along it at the nose's texel density), so the bake gives it the nose's steel.
  * A Mirror modifier across the ship's centre plane (the Body root's XY plane) makes the starboard pin;
    its UVs go in the next strip over.
  * Custom property ksa_join = "Nose shell": export_glb.py joins it into the nose shell's subpart mesh,
    and bake_textures.py bakes it with the nose shell into the Nose set.
Edit the port pin freely (shape, place): the starboard one and the UVs follow.
"""
import math

import bpy

NAME = "Catch pin"
FIRST_NAME = "Cylinder"          # what it was modelled as
ROOT = "Nose"
JOIN = "Nose shell"
MATERIAL = "KSAStarship_Nose"
U_START = 0.965                  # the Nose shell's U is 0 .. 0.96 (heat_shield / revolve UV Scale)
U_WIDTH = 0.012
U_PITCH = 0.016                  # the starboard pin's strip
V_PER_METRE = 1.0 / 17.8         # the Nose shell's V covers 17.8 m


def _uv_group():
    name = "KSA Strip UV"
    ng = bpy.data.node_groups.get(name) or bpy.data.node_groups.new(name, 'GeometryNodeTree')
    ng.nodes.clear(); ng.interface.clear()
    ng.interface.new_socket("Geometry", in_out='INPUT', socket_type='NodeSocketGeometry')
    ng.interface.new_socket("Geometry", in_out='OUTPUT', socket_type='NodeSocketGeometry')
    for nm, v in (("U Start", U_START), ("U Width", U_WIDTH), ("V Per Metre", V_PER_METRE)):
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
    ang = math_('ARCTAN2', sep.outputs[1], sep.outputs[0])                  # round the object's Z axis
    onf = N.new('GeometryNodeFieldOnDomain'); onf.data_type = 'FLOAT'; onf.domain = 'FACE'
    L.new(ang, onf.inputs[0])
    d = math_('SUBTRACT', ang, onf.outputs[0])
    # corners of a face that straddles the seam come round to the face's side of it
    ang = math_('ADD', ang, math_('MULTIPLY', math_('SUBTRACT', math_('LESS_THAN', d, -math.pi), math_('GREATER_THAN', d, math.pi)), 2 * math.pi))
    f = math_('DIVIDE', math_('ADD', ang, math.pi), 2 * math.pi)
    f = math_('MINIMUM', math_('MAXIMUM', f, 0.0), 1.0)                  # the end caps' corners wrap: keep in the strip
    u = math_('ADD', math_('MULTIPLY', f, gi.outputs["U Width"]), gi.outputs["U Start"])
    st = N.new('GeometryNodeAttributeStatistic'); st.data_type = 'FLOAT'; st.domain = 'POINT'
    L.new(gi.outputs["Geometry"], st.inputs['Geometry']); L.new(sep.outputs[2], st.inputs['Attribute'])
    v = math_('MULTIPLY', math_('SUBTRACT', sep.outputs[2], st.outputs['Min']), gi.outputs["V Per Metre"])
    uv = N.new('ShaderNodeCombineXYZ'); L.new(u, uv.inputs[0]); L.new(v, uv.inputs[1])
    store = N.new('GeometryNodeStoreNamedAttribute'); store.data_type = 'FLOAT2'; store.domain = 'CORNER'
    store.inputs['Name'].default_value = "UVMap"
    L.new(gi.outputs["Geometry"], store.inputs['Geometry']); L.new(uv.outputs[0], store.inputs['Value'])
    L.new(store.outputs[0], go.inputs[0])
    return ng


def setup():
    o = bpy.data.objects.get(NAME) or bpy.data.objects[FIRST_NAME]
    o.name = NAME
    if o.data.users == 1:
        o.data.name = NAME
    root = bpy.data.objects[ROOT]
    if o.parent is not root:
        w = o.matrix_world.copy()
        o.parent = root
        o.matrix_parent_inverse = root.matrix_world.inverted()
        o.matrix_world = w
    # into the nose's collection (the part's), out of the scene's root
    coll = root.users_collection[0]
    if coll not in o.users_collection:
        coll.objects.link(o)
    for c in list(o.users_collection):
        if c is not coll:
            c.objects.unlink(o)
    o["ksa_join"] = JOIN
    mat = bpy.data.materials[MATERIAL]
    o.data.materials.clear(); o.data.materials.append(mat)
    for p in o.data.polygons:
        p.material_index = 0
    uvm = next((m for m in o.modifiers if m.type == 'NODES' and m.node_group and m.node_group.name == "KSA Strip UV"), None)
    if uvm is None:
        uvm = o.modifiers.new("KSA Strip UV", 'NODES')
    uvm.node_group = _uv_group()
    for it in uvm.node_group.interface.items_tree:       # a rebuilt group leaves the modifier zeros
        if getattr(it, 'in_out', '') == 'INPUT' and hasattr(it, "default_value"):
            getattr(uvm.properties.inputs, it.identifier).value = it.default_value
    mir = next((m for m in o.modifiers if m.type == 'MIRROR'), None) or o.modifiers.new("Mirror (starboard)", 'MIRROR')
    mir.use_axis = (False, False, True)                  # across the Body root's XY plane: port <-> starboard
    mir.mirror_object = bpy.data.objects["Body"]
    mir.use_mirror_merge = False
    mir.offset_u = U_PITCH
    for want in (uvm.name, mir.name):
        o.modifiers.move(o.modifiers.find(want), len(o.modifiers) - 1)
    return [m.name for m in o.modifiers]
