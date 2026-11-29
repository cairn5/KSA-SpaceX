"""Writes model/source/KSAStarbase*_*.glb (and the palette texture sets, and the actuator declarations) from
model/KSAStarbase.blend. tools/Bundle runs it; it doesn't save the .blend.

    blender -b model/KSAStarbase.blend --python tools/blender/starbase/export_starbase_glb.py -- <out dir>

The .blend has the site assembled in place (build_starbase.py): a root empty per prefab with every object of it
parented under it. A root with custom property ksa_part is a vehicle part (stem KSAStarbase: the tower and the
launch mount); one with ksa_static is a static object (stem KSAStarbasePad: the concrete base, a launch pad
prefab). Each stem gets its own
glb set, as KSA's converters want (PartAssetBundler / StaticObjectAssetBundler). This compiles KSA's layout in this
session only, as export_glb.py does for the ship:
  * <stem>_MeshAtlas: one object per subpart mesh (mesh data named KSAStarbase_Subpart_<Id>, renamed
    <stem>_Subpart_<Id> for the pad; linked duplicates share one); a part's subparts get <id>_VM view meshes.
    A collider marker (_ColPrim_*) parented to a subpart object becomes that SUBPART's collider, so it moves with
    it (the carriage, the arms); one parented to the root is the prefab's.
  * <stem>_Prefab_<Name>A: the subparts placed, the connectors and colliders, in the root's frame (+X up,
    +Y east, +Z north: sb_common.ROOT_ROT).
  * Moving subparts (custom property ksa_actuator) are written at their rest pose (ksa_rest: arms open, QD arm
    back), and listed with the tower records (ksa_tower) and the site records (ksa_site: the launch mount, a part
    of the site that does not move) in model/source/KSAStarbase_Actuators.json for tools/Bundle
    (StarbaseActuators.cs) to turn into mod/KSAStarbaseTowers.toml, which KSAStarbase.dll reads.
  * A subpart with a baked texture set of its own (sb_textures.py: model/textures/<stem>_<Id>_*.png and
    <stem>_<Id>_Bake.json, whose uv_hash still matches sb_uv's unwrap of this mesh) gets that unwrap's UVs
    and draws with set <Id>. Any other subpart falls back to the palette: every face's palette material
    (sb_common.PALETTE) becomes UVs inside that swatch of one small palette texture set per stem,
    model/textures/<stem>_Palette_{Diffuse,Normal,PBR}.png. model/textures/<stem>_TextureSets.json names
    each subpart's set (tools/Bundle/TextureSets.cs).
  * model/source/KSAStarbase_Stems.json: each stem and its kind, for tools/Bundle.
Objects with ksa_reference (the Super Heavy stand-in) are left out.
"""
import json
import math
import os
import re
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import sb_common as sb  # noqa: E402
import sb_uv  # noqa: E402

STEM = sb.STEM
GRID = 8                       # palette: GRID x GRID swatches
SWATCH_PX = 32
UV_FILL = 0.6                  # a face's UVs span this share of its swatch (mips bleed less)

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if not argv:
    sys.exit("usage: blender -b KSAStarbase.blend --python export_starbase_glb.py -- <out dir>")
out_dir = os.path.abspath(argv[0])
textures_dir = os.path.join(os.path.dirname(out_dir), "textures")
problems = []
subpart_sets = {}              # (stem, subpart id) -> texture set


def base(name):
    return re.sub(r"\.\d{3}$", "", name)


def claim(datablocks, thing, name):
    if thing.name == name:
        return
    other = datablocks.get(name)
    if other is not None and other != thing:
        other.name = name + "~moved"
    thing.name = name
    if thing.name != name:
        problems.append(f"could not name {thing.name} '{name}'")


def unit(m):
    loc, rot, _ = m.decompose()
    return Matrix.LocRotScale(loc, rot, None)


def is_marker(name):
    return name.startswith(("_connector", "_Col", "_pivot"))


SWATCHES = list(sb.PALETTE)


def swatch_uv(i):
    col, row = i % GRID, i // GRID
    return Vector(((col + 0.5) / GRID, (row + 0.5) / GRID))


def palette_images(stem):
    """One stem's palette texture set: one GRID x GRID swatch image per kind, raw values (Non-Color)."""
    os.makedirs(textures_dir, exist_ok=True)
    size = GRID * SWATCH_PX
    kinds = {}
    for kind in ("Diffuse", "Normal", "PBR"):
        px = [0.0] * (size * size * 4)
        for y in range(size):
            for x in range(size):
                i = (y // SWATCH_PX) * GRID + (x // SWATCH_PX)
                if i < len(SWATCHES):
                    rgb, rough, metal = sb.PALETTE[SWATCHES[i]]
                else:
                    rgb, rough, metal = (1.0, 0.0, 1.0), 0.5, 0.0
                if kind == "Diffuse":
                    c = (*rgb, 1.0)                    # sRGB values: the game linearises diffuse
                elif kind == "Normal":
                    c = (0.5, 0.5, 1.0, 1.0)
                else:
                    c = (1.0, rough, metal, 1.0)       # R AO, G roughness, B metallic
                k = (y * size + x) * 4
                px[k:k + 4] = c
        name = f"{stem}_Palette_{kind}"
        img = bpy.data.images.get(name) or bpy.data.images.new(name, size, size, alpha=True)
        img.colorspace_settings.name = 'Non-Color'
        img.pixels = px
        img.filepath_raw = os.path.join(textures_dir, name + ".png")
        img.file_format = 'PNG'
        img.save()
        kinds[kind] = img.filepath_raw
    with open(os.path.join(textures_dir, stem + "_Palette.json"), "w", encoding="utf-8") as f:
        json.dump({"grid": GRID, "swatches": SWATCHES}, f, indent=2)
        f.write("\n")
    return kinds


def palette_uvs(mesh):
    """UVs: every face inside its material's swatch (a small planar projection of the face)."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    uv = bm.loops.layers.uv.get("UVMap") or bm.loops.layers.uv.new("UVMap")
    half = 0.5 / GRID * UV_FILL
    for f in bm.faces:
        m = mesh.materials[f.material_index] if f.material_index < len(mesh.materials) else None
        name = m.get("ksa_swatch") if m is not None else None
        if name not in SWATCHES:
            problems.append(f"{mesh.name}: face material {m.name if m else None} is no palette swatch")
            name = SWATCHES[0]
        c = swatch_uv(SWATCHES.index(name))
        n = f.normal
        axis = max(range(3), key=lambda k: abs(n[k]))
        a, b = [k for k in range(3) if k != axis]
        pts = [(l.vert.co[a], l.vert.co[b]) for l in f.loops]
        lo = (min(p[0] for p in pts), min(p[1] for p in pts))
        span = max(max(p[0] for p in pts) - lo[0], max(p[1] for p in pts) - lo[1], 1e-6)
        for l, p in zip(f.loops, pts):
            l[uv].uv = (c.x + ((p[0] - lo[0]) / span - 0.5) * 2 * half, c.y + ((p[1] - lo[1]) / span - 0.5) * 2 * half)
    bm.to_mesh(mesh)
    bm.free()
    mesh.uv_layers.active = mesh.uv_layers["UVMap"]
    mesh.uv_layers["UVMap"].active_render = True


def baked_uvs(mesh, stem, short):
    """Give `mesh` its baked set's UVs if that bake still fits it: -> the set name, or None (then the
    caller falls back to the palette; a note, not a problem: an unbaked set still bundles)."""
    if short not in sb_uv.SETS:
        return None
    base = os.path.join(textures_dir, f"{stem}_{short}")
    side = base + "_Bake.json"
    if not os.path.exists(side) or not all(os.path.exists(f"{base}_{k}.png") for k in ("Diffuse", "Normal", "PBR")):
        print(f"[export] note: {stem}_{short} has no baked texture set (sb_textures.py): palette")
        return None
    with open(side, encoding="utf-8") as f:
        bake = json.load(f)
    work = mesh.copy()
    info = sb_uv.unwrap(work, int(bake["size"]))
    if info["uv_hash"] != bake.get("uv_hash"):
        bpy.data.meshes.remove(work)
        print(f"[export] note: {stem}_{short}'s bake no longer fits the mesh (re-run sb_textures.py): palette")
        return None
    # the unwrapped copy's geometry (long members cut) and UVs replace the mesh's. Its n-gons become
    # triangles (their loops keep their UVs, so the bake still fits): Blender computes no tangent space for
    # n-gons, and the glTF exporter would then drop the whole mesh's TANGENTs without a word.
    b = bmesh.new()
    b.from_mesh(work)
    ngons = [f for f in b.faces if len(f.verts) > 4]
    if ngons:
        bmesh.ops.triangulate(b, faces=ngons)
    b.to_mesh(mesh)
    b.free()
    bpy.data.meshes.remove(work)
    mesh.uv_layers.active = mesh.uv_layers["UVMap"]
    mesh.uv_layers["UVMap"].active_render = True
    return short


def bake_placement_notes():
    """Note each baked set whose source object no longer stands where it was baked (sidecar xform): the
    recipes shade at world points (height bands, soot about the mount's axis), so its look is stale even
    though its UVs fit. Run before pose_rest (the bake sees the modelled pose)."""
    for short in sb_uv.SETS:
        o = sb_uv.bake_source(bpy.data.objects, sb.SUB, short)
        if o is None:
            continue
        r = root_of(o)
        if r is None:
            continue
        side = os.path.join(textures_dir, f"{stem_of(r)}_{short}_Bake.json")
        if not os.path.exists(side):
            continue
        with open(side, encoding="utf-8") as f:
            old = json.load(f).get("xform")
        if old != sb_uv.xform_hash(o.matrix_world):
            print(f"[export] note: {stem_of(r)}_{short} was baked with {o.name} elsewhere "
                  f"(re-run sb_textures.py: it bakes stale sets again)")


def root_of(o):
    while o is not None and "ksa_part" not in o and "ksa_static" not in o:
        o = o.parent
    return o


def prefab_id(root):
    return root.get("ksa_part") or root.get("ksa_static")


def stem_of(root):
    return prefab_id(root).split("_Prefab_")[0]


# ---------------------------------------------------------------------------------------------------------
# Rest pose. A moving subpart is modelled at actuator value 0; the prefab is written at its ksa_rest value
# (arms open, QD arm retracted: what a save shows when nothing poses the tower). Its pivot and axis are
# written in that rest pose too, so the declaration's values are offsets from the prefab (0 = as loaded).
# ---------------------------------------------------------------------------------------------------------
def own_motion(o, value):
    """World-space displacement of actuator object o at `value` (its modelled pivot and axis)."""
    axis = Vector(o["ksa_axis"]).normalized()
    if o["ksa_actuator"] == "translate":
        return Matrix.Translation(axis * value)
    p = Vector(o["ksa_pivot"])
    return Matrix.Translation(p) @ Matrix.Rotation(math.radians(value), 4, axis) @ Matrix.Translation(-p)


def pose_rest():
    acts = [o for o in bpy.data.objects if o.get("ksa_actuator") and not o.get("ksa_reference")]
    by_name = {o.name: o for o in acts}
    order, seen = [], set()

    def visit(o, depth=0):
        if o.name in seen:
            return
        if depth > len(acts):
            problems.append(f"{o.name}: ksa_rides makes a cycle")
            return
        r = by_name.get(o.get("ksa_rides") or "")
        if r is not None:
            visit(r, depth + 1)
        seen.add(o.name)
        order.append(o)
    for o in sorted(acts, key=lambda o: o.name):
        visit(o)
    bpy.context.view_layer.update()
    w0 = {o.name: o.matrix_world.copy() for o in acts}
    total = {}
    for o in order:
        r = by_name.get(o.get("ksa_rides") or "")
        parent_d = total[r.name] if r is not None else Matrix.Identity(4)
        total[o.name] = parent_d @ own_motion(o, float(o.get("ksa_rest", 0.0)))
        o["ksa_pivot_rest"] = list(parent_d @ Vector(o["ksa_pivot"]))
        o["ksa_axis_rest"] = list((parent_d.to_3x3() @ Vector(o["ksa_axis"])).normalized())
    for o in order:
        o.matrix_world = total[o.name] @ w0[o.name]
        bpy.context.view_layer.update()
    for o in order:
        err = (o.matrix_world - total[o.name] @ w0[o.name])
        if max(abs(x) for row in err for x in row) > 1e-4:
            problems.append(f"{o.name}: rest pose did not take (Blender parenting?)")


def compile_layout():
    scene = bpy.context.scene
    for o in bpy.data.objects:
        o.hide_viewport = False
    pose_rest()
    bpy.context.view_layer.update()
    dg = bpy.context.evaluated_depsgraph_get()
    roots = [o for o in scene.objects if "ksa_part" in o or "ksa_static" in o]
    stems = sorted({stem_of(r) for r in roots})
    atlases = {}
    for stem in stems:
        atlases[stem] = bpy.data.collections.new(stem + "_MeshAtlas")
        scene.collection.children.link(atlases[stem])
    subparts = {}            # (stem, subpart id) -> atlas object
    prefabs = {}             # prefab id -> collection
    kinds = {}               # stem -> "part" | "static"
    actuators = []
    # The modelled meshes step aside so the compiled ones can take the names.
    for me in list(bpy.data.meshes):
        if me.name.startswith(sb.SUB):
            me["ksa_sid"] = me.name
            me.name = me.name + "~modelled"

    def place(name, data, matrix, coll, display=None, size=None):
        o = bpy.data.objects.new(name, data)
        if data is None:
            o.empty_display_type = display or 'PLAIN_AXES'
            o.empty_display_size = size or 1.0
        coll.objects.link(o)
        o.matrix_world = matrix
        return o

    def sid_of(obj, stem):
        sid = obj.data.get("ksa_sid", obj.data.name)
        if sid.startswith(sb.SUB) and stem != sb.STEM:
            sid = stem + "_Subpart_" + sid[len(sb.SUB):]
        if re.search(r"[.\d]$", sid):
            problems.append(f"{obj.name}: subpart id {sid} ends in a digit (the static bundler strips those)")
        return sid

    def subpart(obj, stem):
        sid = sid_of(obj, stem)
        if (stem, sid) not in subparts:
            mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
            short = sid.split("_Subpart_", 1)[1]
            tset = baked_uvs(mesh, stem, short)
            if tset is None:
                palette_uvs(mesh)
                tset = "Palette"
            subpart_sets[(stem, sid)] = tset
            claim(bpy.data.meshes, mesh, sid)
            a = bpy.data.objects.new(sid, mesh)
            atlases[stem].objects.link(a)
            claim(bpy.data.objects, a, sid)
            subparts[(stem, sid)] = a
            # its colliders, in its own frame (only the first object showing a shared mesh brings them)
            for c in obj.children:
                if c.name.startswith("_Col"):
                    m = obj.matrix_world.inverted() @ c.matrix_world
                    e = place(base(c.name), None, Matrix.Identity(4), atlases[stem], 'CUBE', 0.5)
                    e.parent = a
                    e.matrix_world = m
        return sid, subparts[(stem, sid)]

    for root in roots:
        pid, stem = prefab_id(root), stem_of(root)
        kind = "part" if "ksa_part" in root else "static"
        if kinds.setdefault(stem, kind) != kind:
            problems.append(f"{pid}: stem {stem} mixes vehicle parts and static objects")
        pc = bpy.data.collections.new(pid)
        scene.collection.children.link(pc)
        prefabs[pid] = pc
        to_part = unit(root.matrix_world).inverted()
        members = [o for o in scene.objects if o is not root and root_of(o) is root and not o.get("ksa_reference")]
        for o in sorted(members, key=lambda o: o.name):
            world = to_part @ o.matrix_world
            if o.type == 'EMPTY' and is_marker(o.name):
                if o.name.startswith("_Col") and o.parent is not None and o.parent.type == 'MESH':
                    continue                                   # a subpart's collider (above)
                if kind == "static" and not o.name.startswith("_Col"):
                    problems.append(f"{o.name}: a static object has colliders only (no connectors or pivots)")
                    continue
                m = place(base(o.name), None, world, pc, o.empty_display_type, o.empty_display_size)
                if o.name.startswith("_connector"):
                    claim(bpy.data.objects, m, base(o.name))      # the connector's key is its node name
            elif o.type == 'MESH':
                sid, a = subpart(o, stem)
                place(sid, a.data, world, pc)
                if o.get("ksa_actuator"):
                    if kind == "static":
                        problems.append(f"{o.name}: a static object cannot move (ksa_actuator)")
                    else:
                        actuators.append((pid, stem, o, to_part))
    # A prefab with no meshes (a component whose build failed) would bundle as an empty pad or tower.
    for pid, pc in prefabs.items():
        if not any(o.type == 'MESH' for o in pc.objects):
            problems.append(f"{pid}: no subpart meshes (did a component fail to build?)")
    # Actuators: the subpart key is its mesh name (a moving subpart must not share its mesh).
    out = []
    for pid, stem, o, to_part in actuators:
        sid = sid_of(o, stem)
        users = [x for x in scene.objects if x.type == 'MESH' and x.data == o.data]
        if len(users) > 1:
            problems.append(f"{o.name}: a moving subpart shares its mesh with {len(users) - 1} other object(s)")
        rides = o.get("ksa_rides")
        rides_name = None
        if rides:
            r = bpy.data.objects.get(rides)
            rides_name = r.get("ksa_name") if r is not None and r.get("ksa_actuator") else None
            if rides_name is None:
                problems.append(f"{o.name}: rides {rides!r}, which is no named actuator")
        if not o.get("ksa_name"):
            problems.append(f"{o.name}: actuator has no ksa_name")
        rot = to_part.to_3x3()
        out.append({
            "part": pid,
            "subpart": sid,
            "name": o.get("ksa_name"),
            "label": o.get("ksa_label", o.get("ksa_name")),
            "kind": o["ksa_actuator"],
            # Blender part-frame (root-local) values; tools/Bundle maps them to KSA's frame (glTF y-up)
            "axis": [round(x, 6) for x in (rot @ Vector(o["ksa_axis_rest"])).normalized()],
            "pivot": [round(x, 4) for x in (to_part @ Vector(o["ksa_pivot_rest"]))],
            "position": [round(x, 4) for x in (to_part @ o.matrix_world).translation],
            # modelled values (0 = as modelled); rest = the prefab's pose
            "min": o["ksa_min"], "max": o["ksa_max"], "rate": o["ksa_rate"], "rest": o.get("ksa_rest", 0.0),
            "accel": o.get("ksa_accel", o["ksa_rate"]),
            "contactRate": o.get("ksa_contact_rate", 0.0),
            "unit": "m" if o["ksa_actuator"] == "translate" else "deg",
            "displayBase": o.get("ksa_display_base", 0.0),
            "rides": rides_name,
            # back to rest by itself whenever nothing drives it (a catch strip: KSAStarbase's ActuatorSpec.Returns)
            "returns": bool(o.get("ksa_returns", False)),
        })
    return atlases, prefabs, kinds, sorted(out, key=lambda a: (a["part"], a["subpart"]))


def tower_records(key="ksa_tower"):
    """Per-part tower records (booster axis, pad, presets, interlocks) from the part roots' ksa_tower JSON (or
    the site records from ksa_site), with points in the part frame (Blender root-local; Bundle maps them)."""
    out = []
    for root in [o for o in bpy.context.scene.objects if "ksa_part" in o and key in o]:
        t = json.loads(root[key])
        to_part = unit(root.matrix_world).inverted()
        if "boosterAxis" in t:
            t["boosterAxis"] = [round(x, 4) for x in (to_part @ Vector(t["boosterAxis"]))]
        t["part"] = root["ksa_part"]
        out.append(t)
    return out


bake_placement_notes()
atlases, prefabs, kinds, actuators = compile_layout()
os.makedirs(out_dir, exist_ok=True)
with open(os.path.join(out_dir, STEM + "_Actuators.json"), "w", encoding="utf-8") as f:
    json.dump({"actuators": actuators, "towers": tower_records(), "sites": tower_records("ksa_site")}, f, indent=2)
    f.write("\n")
for stem, atlas in atlases.items():
    palette_images(stem)
    names = [o.name for o in atlas.objects if o.type == 'MESH' and not o.name.startswith("_")]
    chosen = {n: subpart_sets.get((stem, n), "Palette") for n in names}
    sizes = {}
    for tset in sorted(set(chosen.values())):
        if tset == "Palette":
            sizes[tset] = GRID * SWATCH_PX
        else:
            with open(os.path.join(textures_dir, f"{stem}_{tset}_Bake.json"), encoding="utf-8") as f:
                sizes[tset] = json.load(f)["size"]
    texture_sets = {"sets": sizes, "subparts": chosen}
    print(f"[export] {stem}: texture sets " + ", ".join(f"{k} {v}" for k, v in sorted(sizes.items())))
    with open(os.path.join(textures_dir, stem + "_TextureSets.json"), "w", encoding="utf-8") as f:
        json.dump(texture_sets, f, indent=2, sort_keys=True)
        f.write("\n")
    # view meshes: the shape itself (the editor picks and attaches by it); a static object needs none
    if kinds[stem] == "part":
        for o in list(atlas.objects):
            if o.type == 'MESH' and not o.name.startswith("_") and not o.name.endswith("_VM"):
                vm = bpy.data.objects.new(o.name + "_VM", o.data.copy())
                claim(bpy.data.meshes, vm.data, o.name + "_VM")
                atlas.objects.link(vm)
                claim(bpy.data.objects, vm, o.name + "_VM")
with open(os.path.join(out_dir, STEM + "_Stems.json"), "w", encoding="utf-8") as f:
    json.dump(kinds, f, indent=2, sort_keys=True)
    f.write("\n")

for coll in list(atlases.values()) + list(prefabs.values()):
    path = os.path.join(out_dir, coll.name + ".glb")
    bpy.ops.export_scene.gltf(
        filepath=path, collection=coll.name, export_format='GLB',
        export_tangents=True, export_normals=True, export_texcoords=True,
        export_materials='NONE', export_vertex_color='NONE', export_attributes=False,
        export_apply=True, export_yup=True, export_extras=False,
        export_animations=False, export_skins=False, export_morph=False,
        export_cameras=False, export_lights=False,
        use_visible=False, use_renderable=False, use_selection=False)
    print(f"[export] {coll.name}.glb: {len(coll.all_objects)} objects")

for a in actuators:
    print(f"[export] actuator {a['name']} {a['subpart']}: {a['kind']} axis {a['axis']} pivot {a['pivot']} "
          f"{a['min']}..{a['max']} rest {a['rest']} @ {a['rate']}/s rides {a['rides']}")
for p in problems:
    print("[export] PROBLEM " + p)
sys.exit(1 if problems else 0)
