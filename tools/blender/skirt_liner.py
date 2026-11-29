"""The aft skirt's inside: a thin wall with a closed lip at the bottom edge, and a matte black liner on the
inside (the inner wall and the engine bay's ceiling) as a subpart of its own.

    blender -b model/KSAStarship.blend --python tools/blender/skirt_liner.py -- [--wall-mm 40] [--no-save] [--dry]
    blender -b model/KSAStarship.blend --python tools/blender/init_textures.py -- --only SkirtLiner

  * The Body profile used to run on round the skirt's bottom edge (a 15 cm lip), up the inside (steel, in the
    Body texture set) and across the engine bay's ceiling. Now it stops at the lip, WALL in from the outer
    radius; the inner wall (at the outer radius less WALL) and the ceiling are "Skirt liner profile", spun by
    its own KSA Revolve into "Skirt liner" (mesh KSAStarship_Subpart_SkirtLiner): one more subpart of the Body
    part, with the same faces the Body shell had there (the triangle count only moves between subparts).
  * The Body shell keeps its UV layout exactly, so its baked steel, frost map (_TFI) and everything painted on
    it stay where they are: KSA Revolve's "V Length" input (0, the profile's own length, everywhere else)
    holds V's divisor at the old profile's length. Only the lip's own V strip gets shorter.
  * Material KSAStarship_SkirtLiner, texture set SkirtLiner (SIZE px): flat matte black (ksa_flat_diffuse,
    ksa_flat_pbr), which init_textures.py fills in instead of baking; no _TFI map, so it never frosts.
  * Re-run with another --wall-mm to change the thickness: it finds what the first run made.
  * Checks before saving: the Body shell's UVs on the outside are unchanged, and so are the shapes built on it
    (greebles, port, flap shroud, heat shield tiles, the aft flap mount).
  * Saves the ship (Blender keeps the previous save as .blend1), unless --dry (nothing is touched) or
    --no-save (everything is done and checked in memory, and the file is left as it was).
"""
import hashlib
import math
import sys

import bpy
import numpy as np

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []


def opt(name, default=None):
    return argv[argv.index(name) + 1] if name in argv else default


WALL = float(opt("--wall-mm", "40")) / 1000.0
DRY = "--dry" in argv
SAVE = not DRY and "--no-save" not in argv

ROOT = "Body"
SHELL = "Body shell"
PROFILE = "Body profile"
LINER = "Skirt liner"
LINER_PROFILE = "Skirt liner profile"
MESH = "KSAStarship_Subpart_SkirtLiner"
MATERIAL = "KSAStarship_SkirtLiner"
SET = "SkirtLiner"
SIZE = 256
DIFFUSE_SRGB = (20, 20, 22)          # 8-bit sRGB: matte black (the tiles are 22, 22, 24)
PBR = (1.0, 0.9, 0.0)                # AO, roughness, metal
GAP = 0.15                           # KSA Revolve's V gap between splines (its "Math" node)
DEPENDENTS = ("Greebles", "Port", "Flap shroud aft", "Heat shield tiles")


def log(msg):
    print("[skirt] " + msg)


def segments(curve):
    """Each spline of a profile as its (start, end) points, (x, radius): the profiles are 2-point polylines."""
    out = []
    for s in curve.splines:
        if s.type != 'POLY' or len(s.points) != 2:
            raise SystemExit(f"[skirt] {curve.name}: expected 2-point POLY splines, found {s.type} with {len(s.points)}")
        out.append(tuple((p.co.x, p.co.y) for p in s.points))
    return out


def v_length(segs):
    return sum(math.dist(a, b) + GAP for a, b in segs)


def revolve_inputs(mod):
    return {it.name: it.identifier for it in mod.node_group.interface.items_tree if getattr(it, 'in_out', '') == 'INPUT'}


def set_input(mod, name, value):
    getattr(mod.properties.inputs, revolve_inputs(mod)[name]).value = value


def get_input(mod, name):
    return getattr(mod.properties.inputs, revolve_inputs(mod)[name]).value


def add_v_length(ng):
    """KSA Revolve: an optional fixed divisor for V (the profile's length, 0 = its own). Shared by every
    revolved part; at 0 nothing changes."""
    if any(getattr(it, 'in_out', '') == 'INPUT' and it.name == "V Length" for it in ng.interface.items_tree):
        return False
    s = ng.interface.new_socket("V Length", in_out='INPUT', socket_type='NodeSocketFloat')
    s.default_value = 0.0
    s.min_value = 0.0
    s.description = "V's divisor, metres of profile (0: the profile's own length, gaps included)"
    N, L = ng.nodes, ng.links
    gi = next(n for n in N if n.bl_idname == 'NodeGroupInput')
    div = next(n for n in N if n.bl_idname == 'ShaderNodeMath' and n.operation == 'DIVIDE'
               and n.inputs[1].is_linked and n.inputs[1].links[0].from_node.bl_idname == 'GeometryNodeAccumulateField')
    total = div.inputs[1].links[0].from_socket
    on = N.new('ShaderNodeMath'); on.operation = 'GREATER_THAN'; on.name = on.label = "V Length set"
    L.new(gi.outputs["V Length"], on.inputs[0]); on.inputs[1].default_value = 0.0
    sw = N.new('GeometryNodeSwitch'); sw.input_type = 'FLOAT'; sw.name = sw.label = "V divisor"
    L.new(on.outputs[0], sw.inputs['Switch'])
    L.new(total, sw.inputs['False'])
    L.new(gi.outputs["V Length"], sw.inputs['True'])
    L.new(sw.outputs[0], div.inputs[1])
    on.location = (div.location.x - 360, div.location.y - 220)
    sw.location = (div.location.x - 180, div.location.y - 160)
    return True


def material():
    mat = bpy.data.materials.get(MATERIAL)
    if mat is None:
        mat = bpy.data.materials["KSAStarship_Rcs"].copy()         # a plain texture-set material: images -> BSDF
        mat.name = MATERIAL
    for k in [k for k in mat.keys() if k.startswith("ksa_")]:
        del mat[k]
    mat["ksa_texture_set"] = SET
    mat["ksa_texture_size"] = SIZE
    mat["ksa_tile_grid"] = "none"
    mat["ksa_flat_diffuse"] = list(DIFFUSE_SRGB)
    mat["ksa_flat_pbr"] = list(PBR)
    mat.diffuse_color = (*(((c / 255 + 0.055) / 1.055) ** 2.4 for c in DIFFUSE_SRGB), 1.0)   # the viewport's solid colour
    mat.roughness, mat.metallic = PBR[1], PBR[2]
    for kind in ("Diffuse", "Normal", "PBR"):
        node = mat.node_tree.nodes[kind]
        name = f"KSAStarship_{SET}_{kind}.png"
        img = bpy.data.images.get(name)
        if img is None:
            img = bpy.data.images.new(name, 4, 4)          # file-backed once init_textures.py has written it
            img.source = 'FILE'
            img.filepath = f"//textures\\{name}"
        img.colorspace_settings.name = 'sRGB' if kind == "Diffuse" else 'Non-Color'
        node.image = img
    return mat


def shape(o):
    """A hash of an object's evaluated shape (positions, rounded to 0.1 mm), and its vertex count."""
    off = [m for m in o.modifiers if not m.show_viewport]          # (the heat shield's are kept off: slow)
    hidden = o.hide_viewport
    for m in off:
        m.show_viewport = True
    o.hide_viewport = False
    dg = bpy.context.evaluated_depsgraph_get()
    ev = o.evaluated_get(dg)
    me = ev.to_mesh()
    v = np.empty(len(me.vertices) * 3)
    me.vertices.foreach_get("co", v)
    ev.to_mesh_clear()
    for m in off:
        m.show_viewport = False
    o.hide_viewport = hidden
    return len(v) // 3, hashlib.sha1(np.round(v, 4).tobytes()).hexdigest()[:12]


def outside_uvs():
    """The Body shell's (position, UV) per corner on its cap and outer wall."""
    dg = bpy.context.evaluated_depsgraph_get()
    ev = bpy.data.objects[SHELL].evaluated_get(dg)
    me = ev.to_mesh()
    uv = me.uv_layers["UVMap"].data
    rows = []
    for p in me.polygons:
        c = p.center
        # the cap and the outer wall; not the lip, the inner wall or the ceiling
        if not (c.x > FLOOR_X + 1e-3 or (c.x > AFT_X + 1e-4 and math.hypot(c.y, c.z) > R_OUT - 0.01)):
            continue
        for li in p.loop_indices:
            co = me.vertices[me.loops[li].vertex_index].co
            rows.append((round(co.x, 4), round(co.y, 4), round(co.z, 4), round(uv[li].uv.x, 6), round(uv[li].uv.y, 6)))
    ev.to_mesh_clear()
    return sorted(set(rows))


shell = bpy.data.objects[SHELL]
prof = bpy.data.objects[PROFILE]
root = bpy.data.objects[ROOT]
rev_ng = bpy.data.node_groups["KSA Revolve"]
segs = segments(prof.data)
liner_prof = bpy.data.objects.get(LINER_PROFILE)

if liner_prof is None:
    # first run: cap, outer wall, lip, inner wall, ceiling
    if len(segs) != 5:
        raise SystemExit(f"[skirt] {PROFILE}: expected 5 splines (cap, wall, lip, inner wall, ceiling), found {len(segs)}")
    (_, (_, R_OUT)), _, ((AFT_X, _), (_, r_in)), (_, (FLOOR_X, _)), _ = segs
    V_LENGTH = v_length(segs)
else:
    # re-run: the body ends at the lip; the liner's first spline is the inner wall
    lsegs = segments(liner_prof.data)
    (_, (_, R_OUT)), _, ((AFT_X, _), (_, r_in)) = segs[:3]
    FLOOR_X = lsegs[0][1][0]
    V_LENGTH = get_input(shell.modifiers["KSA Revolve"], "V Length")
log(f"skirt: outer radius {R_OUT} m, aft edge x {AFT_X}, ceiling x {FLOOR_X}, inner radius {r_in} -> {R_OUT - WALL:.4f} "
    f"(wall {WALL * 1000:.0f} mm); Body V length {V_LENGTH:.4f} m")
if DRY:
    sys.exit(0)

before = {name: shape(bpy.data.objects[name]) for name in DEPENDENTS}
mount = bpy.data.objects["Flap aft mount"]
mount_before = mount.matrix_world.copy()
uv_before = outside_uvs()

# KSA Revolve's V divisor, held on the Body shell
if add_v_length(rev_ng):
    log("KSA Revolve: added the V Length input (0 everywhere but the Body shell)")
set_input(shell.modifiers["KSA Revolve"], "V Length", V_LENGTH)

# the Body profile stops at the lip
r_wall = R_OUT - WALL
curve = prof.data
while len(curve.splines) > 3:
    curve.splines.remove(curve.splines[3])
curve.splines[2].points[1].co = (AFT_X, r_wall, 0.0, 1.0)

# the liner's profile: up the inner wall, across the ceiling to the axis (the same direction the Body's ran, so
# its faces look into the skirt)
if liner_prof is None:
    cd = bpy.data.curves.new("Profile SkirtLiner", 'CURVE')
    cd.dimensions = prof.data.dimensions
    liner_prof = bpy.data.objects.new(LINER_PROFILE, cd)
    for c in prof.users_collection:
        c.objects.link(liner_prof)
    liner_prof.parent = root
    liner_prof.matrix_parent_inverse = prof.matrix_parent_inverse.copy()
    liner_prof.matrix_basis = prof.matrix_basis.copy()
    liner_prof.hide_render = prof.hide_render
    liner_prof["ksa_steps"] = prof.get("ksa_steps", 64)
cd = liner_prof.data
cd.splines.clear()
for a, b in (((AFT_X, r_wall), (FLOOR_X, r_wall)), ((FLOOR_X, r_wall), (FLOOR_X, 0.0))):
    s = cd.splines.new('POLY')
    s.points.add(1)
    s.points[0].co = (*a, 0.0, 1.0)
    s.points[1].co = (*b, 0.0, 1.0)

# the liner itself: its own KSA Revolve, steps as the Body shell's
mat = material()
liner = bpy.data.objects.get(LINER)
if liner is None:
    me = bpy.data.meshes.new(MESH)
    liner = bpy.data.objects.new(LINER, me)
    for c in shell.users_collection:
        c.objects.link(liner)
    liner.parent = root
    liner.matrix_parent_inverse = shell.matrix_parent_inverse.copy()
    liner.matrix_basis = shell.matrix_basis.copy()
    mod = liner.modifiers.new("KSA Revolve", 'NODES')
    mod.node_group = rev_ng
if not liner.data.materials:
    liner.data.materials.append(mat)
mod = liner.modifiers["KSA Revolve"]
src = shell.modifiers["KSA Revolve"]
set_input(mod, "Profile", liner_prof)
set_input(mod, "Steps", get_input(src, "Steps"))
set_input(mod, "Mode", get_input(src, "Mode"))
set_input(mod, "UV Offset", (0.0, 0.0, 0.0))
set_input(mod, "UV Scale", (1.0, 1.0, 0.0))
set_input(mod, "Material", mat)
set_input(mod, "V Length", 0.0)
liner.data.update()
bpy.context.view_layer.update()

# checks
problems = []
uv_after = outside_uvs()
if uv_after != uv_before:
    problems.append(f"the Body shell's outside UVs changed ({len(uv_before)} corners before, {len(uv_after)} after, "
                    f"{len(set(uv_before) ^ set(uv_after))} differ)")
for name in DEPENDENTS:
    after = shape(bpy.data.objects[name])
    log(f"{name}: {before[name][0]} verts {before[name][1]} -> {after[0]} verts {after[1]}")
    if after != before[name]:
        problems.append(f"{name} changed shape")
if max(abs(a - b) for ra, rb in zip(mount.matrix_world, mount_before) for a, b in zip(ra, rb)) > 1e-6:
    problems.append("the aft flap mount moved")
dg = bpy.context.evaluated_depsgraph_get()
for o in (shell, liner):
    ev = o.evaluated_get(dg)
    me = ev.to_mesh()
    me.calc_loop_triangles()
    v = np.empty(len(me.vertices) * 3); me.vertices.foreach_get("co", v); v = v.reshape(-1, 3)
    r = np.hypot(v[:, 1], v[:, 2])
    mats = sorted({m.name for m in me.materials if m})
    log(f"{o.name}: {len(me.loop_triangles)} tris, {len(me.vertices)} verts, x {v[:, 0].min():.3f}..{v[:, 0].max():.3f}, "
        f"r {r.min():.3f}..{r.max():.3f}, materials {mats}")
    if o is liner:
        # faces look into the skirt: the inner wall's normals point at the axis, the ceiling's aft (-x)
        inward = 0
        for p in me.polygons:
            c, n = p.center, p.normal
            rc = math.hypot(c.y, c.z)
            if rc > r_wall - 0.01:
                inward += (n.y * c.y + n.z * c.z) / rc < -0.9
            else:
                inward += n.x < -0.9
        log(f"{o.name}: {inward} of {len(me.polygons)} faces look into the skirt")
        if inward != len(me.polygons):
            problems.append(f"{o.name}: {len(me.polygons) - inward} faces look out of the skirt")
    ev.to_mesh_clear()
for p in problems:
    log("PROBLEM " + p)
if problems:
    raise SystemExit("[skirt] not saved")
if SAVE:
    bpy.ops.wm.save_mainfile()
    log(f"saved {bpy.data.filepath}")
else:
    log("not saved (--no-save)")
