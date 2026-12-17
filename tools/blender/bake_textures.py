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
wide) tilt 0.04 and read flat, and roughness 0.28 reads as polished chrome under the sun. The older flap bake
sets GAME_PBR for the PBR pass and scales the RELIEF inputs for the normal pass. V3 steel instead
keeps the authored sheen and narrow seam slopes. With metallic 1 the base colour is the mirror reflectance: stock metal's is ~0.23 (linear,
median), true steel's ~0.6, and at 0.6 the hull reads as chrome in KSA's lighting; the diffuse pass
scales it by GAME_BASE_SCALE. The material in the .blend (and Cycles renders) keep their own values.
"""
import os

import bpy
import numpy as np

STEM = "KSAStarship"
# (BoosterTank, BoosterBay: the Super Heavy's tank and skirt, on the ship's steel material: booster_steel.py)
STEEL_SETS = ("Body", "Nose", "FlapAftPort", "FlapAftStarboard", "FlapForwardPort", "FlapForwardStarboard",
              "BoosterTank", "BoosterBay")
SIZES = {"Body": 4096, "Nose": 4096}          # raised from 2048 so the greebles survive
# Near-mirror like the real ship (KSA's space lighting reflects only the sun, so a rough steel read as plastic
# there); streaks read far stronger in KSA than in Cycles
GAME_PBR = {"Roughness": 0.25, "Roughness Streaks": 0.015}
RELIEF_GAIN = 3.0
# Ambient occlusion from the greeble geometry (greebles.py, port.py: ksa_no_bake objects joined into a set's
# shell) baked into that set's skin: its PBR's AO channel, and the colour a little darker, so the skin
# carries the contact shadows round each greeble (at their game height) but not the greebles themselves.
GREEBLE_AO_DISTANCE = 0.12        # m
GREEBLE_AO_SAMPLES = 64
GREEBLE_AO_COLOUR = 0.5           # how much of the occlusion goes into the colour too
OIL_CAN_GAIN = 0.6                # oil-canning (Pillow, Nose Panel Pillow) in the game's normal maps
GAME_BASE_SCALE = 0.9             # the metal's reflectance (base colour) in the game; paint and marks keep theirs
GAME_CAVITY_AO = 0.4             # ambient occlusion at the bottom of a groove: 1 - this
RELIEF = {"Ring Groove Depth": RELIEF_GAIN, "Stringer Groove Depth": RELIEF_GAIN, "Weld Depth": RELIEF_GAIN,
          "Mark Relief": RELIEF_GAIN, "Plate Thickness": RELIEF_GAIN, "Spacer Thickness": RELIEF_GAIN,
          "Ridge Height": RELIEF_GAIN, "Wide Ridge Height": RELIEF_GAIN, "Unevenness": 1.5,
          # oil-canning: in KSA x2 read far too strong; 30 % of that
          "Pillow": OIL_CAN_GAIN, "Nose Panel Pillow": OIL_CAN_GAIN}
SOURCES = {"Body": "Body shell", "Nose": "Nose shell", "FlapAftPort": "Flap aft", "FlapAftStarboard": "Flap aft",
           "FlapForwardPort": "Flap forward", "FlapForwardStarboard": "Flap forward",
           "BoosterTank": "Booster tank shell", "BoosterBay": "Booster engine bay"}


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


def _image(name, size, colourspace, float_buffer=False):
    img = bpy.data.images.new(name, size, size, alpha=False, float_buffer=float_buffer)
    img.colorspace_settings.name = colourspace
    return img


def _dither_to_bytes(img, size):
    """A float image as an 8-bit one, with triangular dither of one step: no flat steps on gentle slopes."""
    px = np.empty(size * size * 4, np.float32); img.pixels.foreach_get(px)
    px = px.reshape(-1, 4)
    rng = np.random.default_rng(1)
    noise = (rng.random((px.shape[0], 3), np.float32) - rng.random((px.shape[0], 3), np.float32)) / 255.0
    px[:, :3] = np.clip(px[:, :3] + noise, 0.0, 1.0)
    out = _image(img.name + "_8bit", size, img.colorspace_settings.name)
    out.pixels.foreach_set(px.ravel())
    bpy.data.images.remove(img)
    return out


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
    for o_ in bpy.context.view_layer.objects:      # (the operator needs Object mode and a viewport)
        o_.select_set(False)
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


class GameHeights:
    """While open, every object with ksa_game_height has its geometry-nodes "Height Scale" input times that:
    the greebles and ports stand taller in the game than in the .blend (export and bake use this)."""
    def __enter__(self):
        self.kept = []
        for o in bpy.data.objects:
            f = o.get("ksa_game_height")
            if not f:
                continue
            for m in o.modifiers:
                if m.type != 'NODES' or m.node_group is None:
                    continue
                for it in m.node_group.interface.items_tree:
                    if getattr(it, 'in_out', '') == 'INPUT' and it.name == "Height Scale":
                        sock = getattr(m.properties.inputs, it.identifier)
                        self.kept.append((sock, sock.value))
                        sock.value = sock.value * float(f)
        bpy.context.view_layer.update()
        return self

    def __exit__(self, *exc):
        for sock, v in self.kept:
            sock.value = v
        bpy.context.view_layer.update()


def _greeble_ao(obj, size, occluders):
    """Ambient occlusion on obj's UVs from itself and the occluders only (everything else hidden)."""
    sc = bpy.context.scene
    keep = {o: o.hide_render for o in bpy.data.objects}
    for o in bpy.data.objects:
        o.hide_render = not (o is obj or o in occluders)
    kept_dist = sc.world.light_settings.distance
    kept_samples = sc.cycles.samples
    sc.world.light_settings.distance = GREEBLE_AO_DISTANCE
    sc.cycles.samples = GREEBLE_AO_SAMPLES
    img = _image("_greeble_ao", size, 'Non-Color')
    mat = obj.data.materials[0]; nt = mat.node_tree
    target = nt.nodes.new('ShaderNodeTexImage'); target.image = img
    for n in nt.nodes:
        n.select = False
    target.select = True; nt.nodes.active = target
    for o_ in bpy.context.view_layer.objects:      # (the operator needs Object mode and a viewport)
        o_.select_set(False)
    obj.select_set(True); bpy.context.view_layer.objects.active = obj
    try:
        bpy.ops.object.bake(type='AO')
        px = np.empty(size * size * 4, np.float32); img.pixels.foreach_get(px)
        return px.reshape(-1, 4)[:, 0].copy()
    finally:
        nt.nodes.remove(target); bpy.data.images.remove(img)
        sc.world.light_settings.distance = kept_dist
        sc.cycles.samples = kept_samples
        for o, h in keep.items():
            o.hide_render = h


def bake(sets=STEEL_SETS, samples=8):
    # the .blend may have been saved mid-edit (a profile in Edit mode): baking needs Object mode
    act = bpy.context.view_layer.objects.active
    if act is not None and act.mode != 'OBJECT':
        bpy.ops.object.mode_set(mode='OBJECT')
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
            occluders = [o for o in bpy.data.objects
                         if o.get("ksa_join") == SOURCES[set_name] and o.get("ksa_no_bake")]
            ao = None
            if occluders:
                with GameHeights():
                    ao = _greeble_ao(obj, size, occluders)
            try:
                # The V3 barrel finish has narrow welds. Preserve the authored slopes
                # and sheen instead of amplifying them like the older flap material.
                v3 = set_name in ("Body", "Nose", "BoosterTank", "BoosterBay")
                for kind, cs, how, sock in (("Diffuse", 'sRGB', 'EMIT', g.outputs['Base Color']),
                                            ("PBR", 'Non-Color', 'EMIT', None),
                                            ("Normal", 'Non-Color', 'NORMAL', None)):
                    # the normals in float, dithered down to 8 bits on saving: gentle slopes stored straight in 8
                    # bits come out in flat steps, which a near-mirror surface shows as hard-edged patches
                    img = _image(f"{STEM}_{set_name}_{kind}_bake", size, cs, float_buffer=(kind == "Normal"))
                    extra = None
                    if kind == "PBR":
                        extra = _pbr_socket(nt, g); sock = extra.outputs[0]
                    elif kind == "Diffuse":
                        extra = nt.nodes.new('ShaderNodeVectorMath'); extra.operation = 'SCALE'
                        nt.links.new(g.outputs['Base Color'], extra.inputs[0])
                        # only the metal: x GAME_BASE_SCALE where metallic, x 1 where painted / marked
                        f = nt.nodes.new('ShaderNodeMath'); f.operation = 'MULTIPLY_ADD'; f.name = "_game_ao_basescale"
                        nt.links.new(g.outputs['Metallic'], f.inputs[0])
                        f.inputs[1].default_value = -(1.0 - GAME_BASE_SCALE); f.inputs[2].default_value = 1.0
                        nt.links.new(f.outputs[0], extra.inputs['Scale'])
                        sock = extra.outputs[0]
                    with _Inputs(g, values=GAME_PBR if kind == "PBR" and not v3 else None,
                                 gains=RELIEF if kind == "Normal" and not v3 else None):
                        _bake(obj, mat, img, how, sock)
                    if extra is not None:
                        nt.nodes.remove(extra)
                        for n in [n for n in nt.nodes if n.name.startswith("_game_ao")]:
                            nt.nodes.remove(n)
                    if ao is not None and kind in ("PBR", "Diffuse"):
                        px = np.empty(size * size * 4, np.float32); img.pixels.foreach_get(px)
                        px = px.reshape(-1, 4)
                        if kind == "PBR":
                            px[:, 0] *= ao
                        else:
                            px[:, :3] *= (1.0 - GREEBLE_AO_COLOUR * (1.0 - ao))[:, None]
                        img.pixels.foreach_set(px.ravel())
                    path = os.path.join(textures, f"{STEM}_{set_name}_{kind}.png")
                    if kind == "Normal":
                        img = _dither_to_bytes(img, size)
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
