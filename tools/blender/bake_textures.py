"""Bake the procedural materials (starship_steel.py's steel on the body, nose and flaps) into the game's
texture sets: model/textures/KSAStarship_<set>_Diffuse.png (base colour), _PBR.png (R ambient
occlusion = 1, G roughness, B metallic) and _Normal.png (tangent space, from the material's bump:
weld grooves, waviness, greeble relief).

Run inside Blender with the ship open (Cycles; uses the GPU when one is set up):
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/bake_textures.py").read(), ns)
    ns["bake"](["Body", "Nose"])          # or bake() for every steel set

Each set is baked from copies of the subparts that draw with it, placed where they are on the ship
(the steel reads its position from the Body root, so a copy must sit where its part does). A
starboard flap set is baked from the port flap with the starboard material, as its UVs are the
same. The copies go again afterwards; the .blend is left as it was (not saved).

The game's raster shading is not Cycles: stock KSA metal sits at roughness ~0.4-0.7 (median 0.5) and its
normal maps tilt up to ~0.6 at panel edges, where the steel's true-to-scale grooves (2 mm deep, 9 cm
wide) tilt 0.04 and read flat, and roughness 0.28 reads as polished chrome under the sun. So the bake
sets GAME_PBR on the steel for the PBR pass and scales the RELIEF inputs by RELIEF_GAIN for the normal
pass. With metallic 1 the base colour is the mirror reflectance: stock metal's is ~0.23 (linear,
median), true steel's ~0.6, and at 0.6 the hull reads as chrome in KSA's lighting; the diffuse pass
scales it by GAME_BASE_SCALE. The material in the .blend (and Cycles renders) keep their own values.
"""
import os

import bpy

STEM = "KSAStarship"
STEEL_SETS = ("Body", "Nose", "FlapAftPort", "FlapAftStarboard", "FlapForwardPort", "FlapForwardStarboard")
SIZES = {"Body": 4096, "Nose": 4096}          # raised from 2048 so the greebles survive
GAME_PBR = {"Roughness": 0.42, "Roughness Streaks": 0.08}
RELIEF_GAIN = 3.0
OIL_CAN_GAIN = 0.6                # oil-canning (Pillow, Nose Panel Pillow) in the game's normal maps
GAME_BASE_SCALE = 0.6
GAME_CAVITY_AO = 0.4             # ambient occlusion at the bottom of a groove: 1 - this
RELIEF = {"Ring Groove Depth": RELIEF_GAIN, "Stringer Groove Depth": RELIEF_GAIN, "Weld Depth": RELIEF_GAIN,
          "Mark Relief": RELIEF_GAIN, "Plate Thickness": RELIEF_GAIN, "Spacer Thickness": RELIEF_GAIN,
          "Ridge Height": RELIEF_GAIN, "Wide Ridge Height": RELIEF_GAIN, "Unevenness": 1.5,
          # oil-canning: in KSA x2 read far too strong; 30 % of that
          "Pillow": OIL_CAN_GAIN, "Nose Panel Pillow": OIL_CAN_GAIN}
SOURCES = {"Body": "Body shell", "Nose": "Nose shell", "FlapAftPort": "Flap aft", "FlapAftStarboard": "Flap aft",
           "FlapForwardPort": "Flap forward", "FlapForwardStarboard": "Flap forward"}


def _copy(obj, mat):
    """The evaluated mesh of obj, its Mirror modifiers off, as a new object where obj is, drawing with mat."""
    mirrors = [m for m in obj.modifiers if m.type == 'MIRROR']
    for m in mirrors:
        m.show_viewport = False
    dg = bpy.context.evaluated_depsgraph_get()
    me = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
    for m in mirrors:
        m.show_viewport = True
    me.materials.clear(); me.materials.append(mat)
    for p in me.polygons:
        p.material_index = 0
    # what export_glb.py joins into this object (ksa_join: the trunking), joined here too, so it's baked
    # into the same texture set
    # (not those wearing the hull's own UVs, ksa_no_bake: the greebles; they'd paint over the hull's texels)
    for extra in [o for o in bpy.data.objects if o.get("ksa_join") == obj.name and not o.get("ksa_no_bake")]:
        em = bpy.data.meshes.new_from_object(extra.evaluated_get(dg))
        em.transform(obj.matrix_world.inverted() @ extra.matrix_world)
        for p in em.polygons:
            p.material_index = 0
        import bmesh
        bm = bmesh.new(); bm.from_mesh(me); bm.from_mesh(em); bm.to_mesh(me); bm.free()
        bpy.data.meshes.remove(em)
    me.uv_layers.active = me.uv_layers["UVMap"]
    copy = bpy.data.objects.new(obj.name + " (bake)", me)
    copy.matrix_world = obj.matrix_world.copy()
    bpy.context.scene.collection.objects.link(copy)
    return copy


def _image(name, size, colourspace):
    img = bpy.data.images.new(name, size, size, alpha=False, float_buffer=False)
    img.colorspace_settings.name = colourspace
    return img


def _bake(obj, mat, img, kind, socket=None):
    """kind 'EMIT' (socket's colour) or 'NORMAL' (tangent space, the material as it shades)."""
    nt = mat.node_tree
    out = next(n for n in nt.nodes if n.type == 'OUTPUT_MATERIAL' and n.is_active_output)
    was = out.inputs['Surface'].links[0].from_socket if out.inputs['Surface'].is_linked else None
    temp = []
    if kind == 'EMIT':
        emit = nt.nodes.new('ShaderNodeEmission'); temp.append(emit)
        nt.links.new(socket, emit.inputs['Color'])
        nt.links.new(emit.outputs[0], out.inputs['Surface'])
    target = nt.nodes.new('ShaderNodeTexImage'); target.image = img; temp.append(target)
    for n in nt.nodes:
        n.select = False
    target.select = True; nt.nodes.active = target
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True); bpy.context.view_layer.objects.active = obj
    sc = bpy.context.scene
    sc.render.bake.margin = 16
    sc.render.bake.use_clear = True
    if kind == 'NORMAL':
        sc.render.bake.normal_space = 'TANGENT'
        bpy.ops.object.bake(type='NORMAL')
    else:
        bpy.ops.object.bake(type='EMIT')
    for n in temp:
        nt.nodes.remove(n)
    if was is not None:
        nt.links.new(was, out.inputs['Surface'])


class _Inputs:
    """Sets the steel node's unlinked inputs for one pass: values from `values`, or scaled by `gains`."""
    def __init__(self, node, values=None, gains=None):
        self.node, self.values, self.gains, self.kept = node, values or {}, gains or {}, {}

    def __enter__(self):
        for name in set(self.values) | set(self.gains):
            sock = self.node.inputs.get(name)
            if sock is None or sock.is_linked:
                continue
            self.kept[name] = sock.default_value
            sock.default_value = self.values[name] if name in self.values else sock.default_value * self.gains[name]
        return self

    def __exit__(self, *exc):
        for name, v in self.kept.items():
            self.node.inputs[name].default_value = v


def _pbr_socket(nt, g):
    """(ambient occlusion, roughness, metallic) as a colour from the steel group's outputs: occlusion
    from how deep in a groove the point is (the grooves are bump-only, so nothing else occludes them)."""
    c = nt.nodes.new('ShaderNodeCombineColor')
    ao = nt.nodes.new('ShaderNodeMath'); ao.operation = 'MULTIPLY_ADD'; ao.name = "_game_ao"
    nt.links.new(g.outputs['Cavity'], ao.inputs[0]); ao.inputs[1].default_value = -GAME_CAVITY_AO; ao.inputs[2].default_value = 1.0
    nt.links.new(ao.outputs[0], c.inputs[0])
    nt.links.new(g.outputs['Roughness'], c.inputs[1])
    nt.links.new(g.outputs['Metallic'], c.inputs[2])
    return c


def bake(sets=STEEL_SETS, samples=8):
    sc = bpy.context.scene
    keep = (sc.render.engine, sc.cycles.samples, sc.cycles.device, sc.cycles.use_denoising)
    sc.render.engine = 'CYCLES'; sc.cycles.samples = samples; sc.cycles.use_denoising = False
    prefs = bpy.context.preferences.addons['cycles'].preferences
    try:
        prefs.compute_device_type = 'OPTIX'; prefs.get_devices()
        sc.cycles.device = 'GPU'
    except Exception:
        sc.cycles.device = 'CPU'
    textures = bpy.path.abspath("//textures")
    done = []
    try:
        for set_name in sets:
            mat = bpy.data.materials[f"{STEM}_{set_name}"]
            if set_name in SIZES:
                mat["ksa_texture_size"] = SIZES[set_name]
            size = int(mat["ksa_texture_size"])
            nt = mat.node_tree
            g = nt.nodes["SS Starship Steel"]
            sw = nt.nodes["SS switch"]; sw_was = sw.outputs[0].default_value
            sw.outputs[0].default_value = 1.0                       # bake the procedural, not the old set
            # a starboard flap set is baked onto the port flap (same UVs): read it in the port flap's own
            # frame, which is what the starboard copy reads in its mirrored frame
            tc = nt.nodes.get("SS coords"); tc_was = tc.object if tc else None
            if tc is not None and set_name.endswith("Starboard"):
                tc.object = bpy.data.objects[SOURCES[set_name]]
            obj = _copy(bpy.data.objects[SOURCES[set_name]], mat)
            try:
                for kind, cs, how, sock in (("Diffuse", 'sRGB', 'EMIT', g.outputs['Base Color']),
                                            ("PBR", 'Non-Color', 'EMIT', None),
                                            ("Normal", 'Non-Color', 'NORMAL', None)):
                    img = _image(f"{STEM}_{set_name}_{kind}_bake", size, cs)
                    extra = None
                    if kind == "PBR":
                        extra = _pbr_socket(nt, g); sock = extra.outputs[0]
                    elif kind == "Diffuse":
                        extra = nt.nodes.new('ShaderNodeVectorMath'); extra.operation = 'SCALE'
                        nt.links.new(g.outputs['Base Color'], extra.inputs[0])
                        extra.inputs['Scale'].default_value = GAME_BASE_SCALE
                        sock = extra.outputs[0]
                    with _Inputs(g, values=GAME_PBR if kind == "PBR" else None,
                                 gains=RELIEF if kind == "Normal" else None):
                        _bake(obj, mat, img, how, sock)
                    if extra is not None:
                        nt.nodes.remove(extra)
                        for n in [n for n in nt.nodes if n.name.startswith("_game_ao")]:
                            nt.nodes.remove(n)
                    path = os.path.join(textures, f"{STEM}_{set_name}_{kind}.png")
                    img.filepath_raw = path; img.file_format = 'PNG'; img.save()
                    bpy.data.images.remove(img)
                    done.append(os.path.basename(path))
            finally:
                me = obj.data
                bpy.data.objects.remove(obj); bpy.data.meshes.remove(me)
                sw.outputs[0].default_value = sw_was
                if tc is not None:
                    tc.object = tc_was
    finally:
        sc.render.engine, sc.cycles.samples, sc.cycles.device, sc.cycles.use_denoising = keep
    return done
