# Writes model/source/*.glb from model/KSAStarship.blend: each collection named KSAStarship_* to the
# .glb of the same name. tools/Bundle runs it before converting; it doesn't save the .blend.
#
#   blender -b model/KSAStarship.blend --python tools/blender/export_glb.py -- <out dir>
#
# The converter reads names, and Blender can't give two objects one name, so names are put right
# here, in this session only:
#   * a name's Blender suffix (.001) is dropped from connectors, colliders, pivots and atlas objects,
#     after moving aside whatever else holds the name;
#   * an atlas subpart's mesh data takes the object's name (the game finds atlas meshes by it), and a
#     hull collider's mesh data its marker's name (the converter requires it);
#   * each atlas subpart without its own <id>_VM object gets one, a copy of its shape: the view mesh
#     the editor picks and attaches to.
# It also writes model/textures/KSAStarship_TextureSets.json: each subpart's texture set (from its
# material), which tools/Bundle turns into one PbrMaterial per set.
import json
import os
import re
import sys

import bpy

STEM = "KSAStarship"
ATLAS = STEM + "_MeshAtlas"

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if not argv:
    sys.exit("usage: blender -b KSAStarship.blend --python export_glb.py -- <out dir>")
out_dir = os.path.abspath(argv[0])
problems = []


def base(name):
    return re.sub(r"\.\d{3}$", "", name)


def claim(datablocks, thing, name):
    """Give thing the exact name, moving aside anything else of that name."""
    if thing.name == name:
        return
    other = datablocks.get(name)
    if other is not None and other != thing:
        other.name = name + "~moved"
    thing.name = name
    if thing.name != name:
        problems.append(f"could not name {thing.name} '{name}'")


def is_marker(name):
    return name.startswith(("_connector", "_Col", "_pivot"))


collections = sorted((c for c in bpy.data.collections
                      if c.name == ATLAS or c.name.startswith(STEM + "_Prefab_")), key=lambda c: c.name)
atlas_shapes = set()

# Bake: most shapes are built by modifiers (geometry nodes), and the glTF exporter names a mesh made
# by geometry nodes "Mesh". So every modified object gets its evaluated shape as a plain mesh under
# its own mesh's name; prefab objects that show an atlas subpart share that subpart's bake. Driven
# transforms (flap boxes, aft hard points) are fixed where they are first: their drivers read
# modifier inputs. None of this is saved.
exported = [o for c in collections for o in c.all_objects]

# Flaps: the KSAero boxes and aft hard points from the flap shapes as they are now, their
# measurements for tools/Bundle (model/source/KSAStarship_Flaps.json), and the shapes as text
# (tools/blender/flap_shapes.json).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flap_fit  # noqa: E402
flaps = flap_fit.fit_all()
with open(os.path.join(out_dir, STEM + "_Flaps.json"), "w", encoding="utf-8") as f:
    json.dump(flaps, f, indent=2, sort_keys=True)
    f.write("\n")
flap_fit.shapes_to_json(os.path.join(os.path.dirname(os.path.abspath(__file__)), "flap_shapes.json"))
for kind, m in flaps.items():
    print(f"[export] flap {kind}: {m['area_m2']} m2, {m['mass_kg']} kg")
depsgraph = bpy.context.evaluated_depsgraph_get()

# Which texture set each atlas subpart draws with (its material, from KSA Part UV), for tools/Bundle:
# model/textures/KSAStarship_TextureSets.json.
texture_sets = {"sets": {}, "subparts": {}}
for o in bpy.data.collections[ATLAS].all_objects:
    if o.type != 'MESH' or o.name.startswith("_") or o.name.endswith("_VM"):
        continue
    ev = o.evaluated_get(depsgraph)
    mesh = ev.to_mesh()
    sets = {m["ksa_texture_set"]: int(m["ksa_texture_size"]) for m in mesh.materials if m and m.get("ksa_texture_set")}
    ev.to_mesh_clear()
    if len(sets) != 1:
        problems.append(f"{o.name}: {len(sets)} texture sets (wants one: set its KSA Part UV material)")
        continue
    (set_name, size), = sets.items()
    texture_sets["sets"][set_name] = size
    texture_sets["subparts"][base(o.name)] = set_name
textures_dir = os.path.join(os.path.dirname(out_dir), "textures")
os.makedirs(textures_dir, exist_ok=True)
with open(os.path.join(textures_dir, STEM + "_TextureSets.json"), "w", encoding="utf-8") as f:
    json.dump(texture_sets, f, indent=2, sort_keys=True)
    f.write("\n")
for o in exported:
    if o.animation_data and o.animation_data.drivers:
        basis = o.matrix_basis.copy()
        o.animation_data_clear()
        o.matrix_basis = basis
baked = {}
plan = []
for o in sorted(exported, key=lambda o: (o.users_collection[0].name != ATLAS, o.name)):
    if o.type == 'MESH' and o.modifiers:
        key = o.data.name
        if key not in baked:
            mesh = bpy.data.meshes.new_from_object(o.evaluated_get(depsgraph))
            # A UV map made by geometry nodes may not be the active one, and without an active UV
            # map the exporter quietly leaves out the tangents.
            uv_map = mesh.uv_layers.get("UVMap")
            if uv_map is not None:
                mesh.uv_layers.active = uv_map
                uv_map.active_render = True
            baked[key] = mesh
        plan.append((o, key))
for o, key in plan:
    o.modifiers.clear()
    o.data = baked[key]
for key, mesh in baked.items():
    claim(bpy.data.meshes, mesh, key)
for coll in collections:
    atlas = coll.name == ATLAS
    objects = list(coll.all_objects)
    seen = set()
    for o in objects:
        want = base(o.name)
        if (atlas and not want.startswith("_")) or is_marker(want):
            if want in seen:
                problems.append(f"{coll.name}: two objects named {want}")
                continue
            seen.add(want)
            claim(bpy.data.objects, o, want)
        if o.type != 'MESH':
            continue
        if atlas and not o.name.startswith("_"):
            if o.data.users > 1 and o.data.name != o.name and base(o.data.name) != o.name:
                problems.append(f"{coll.name}: {o.name} shares mesh data '{o.data.name}' with another subpart")
            claim(bpy.data.meshes, o.data, o.name)
            if not o.name.endswith("_VM"):
                atlas_shapes.add(o.name)
        elif o.name.startswith(("_ColPrim_Hull", "_ColMesh")):
            if o.data.users > 1:
                o.data = o.data.copy()
            claim(bpy.data.meshes, o.data, o.name)

    if atlas:
        names = {o.name for o in coll.all_objects}
        depsgraph = bpy.context.evaluated_depsgraph_get()
        for o in list(coll.all_objects):
            if o.type == 'MESH' and not o.name.startswith("_") and not o.name.endswith("_VM") \
                    and o.name + "_VM" not in names:
                # The shape as it shows, modifiers and all (most subparts are built by them).
                view = bpy.data.objects.new(o.name + "_VM", bpy.data.meshes.new_from_object(o.evaluated_get(depsgraph)))
                claim(bpy.data.objects, view, o.name + "_VM")
                claim(bpy.data.meshes, view.data, o.name + "_VM")
                view.matrix_world = o.matrix_world
                coll.objects.link(view)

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

# Prefab subparts must be atlas shapes (the converter matches them by mesh data name).
for coll in collections:
    if coll.name == ATLAS:
        continue
    for o in coll.all_objects:
        if o.type == 'MESH' and not o.name.startswith("_") and base(o.data.name) not in atlas_shapes:
            problems.append(f"{coll.name}: {o.name} uses mesh '{o.data.name}', which is no subpart in the atlas")

for p in problems:
    print("[export] PROBLEM " + p)
sys.exit(1 if problems else 0)
