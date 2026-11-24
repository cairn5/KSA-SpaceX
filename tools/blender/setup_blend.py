# Builds model/KSAStarship.blend from the .glb files in model/source, once. After that the .blend is
# the source and tools/blender/export_glb.py writes the .glb files back from it.
#
#   blender -b --factory-startup --python tools/blender/setup_blend.py -- <repo> [--force]
#
# One collection per .glb, named as the file (KSAStarship_MeshAtlas, KSAStarship_Prefab_BodyA, ...).
# The prefabs' subpart objects share the atlas's mesh data, so a shape edited anywhere is edited
# everywhere. The atlas's _VM view meshes are dropped: the export makes each from its subpart unless
# the atlas has an object of that name. "Ship preview" holds the parts assembled on their
# connectors, as the editor mates them; it is not exported.
import math
import os
import re
import sys

import bpy
from mathutils import Matrix

STEM = "KSAStarship"
ATLAS = STEM + "_MeshAtlas"
PREVIEW = "Ship preview (not exported)"

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if not argv:
    sys.exit("usage: blender -b --factory-startup --python setup_blend.py -- <repo> [--force]")
repo = os.path.abspath(argv[0])
source = os.path.join(repo, "model", "source")
blend = os.path.join(repo, "model", STEM + ".blend")
if os.path.exists(blend) and "--force" not in argv:
    sys.exit(f"{blend} exists and is the source now; pass --force to rebuild it from model/source (its edits are lost)")


def base(name):
    return re.sub(r"\.\d{3}$", "", name)


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.name = STEM
view_layer = bpy.context.view_layer


def import_glb(stem):
    coll = bpy.data.collections.new(stem)
    scene.collection.children.link(coll)
    view_layer.active_layer_collection = view_layer.layer_collection.children[stem]
    before = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=os.path.join(source, stem + ".glb"), import_scene_as_collection=False,
                              merge_vertices=False, import_shading='NORMALS', import_scene_extras=False,
                              import_select_created_objects=False)
    new = [o for o in bpy.data.objects if o not in before]
    for o in new:
        for c in list(o.users_collection):
            if c != coll:
                c.objects.unlink(o)
        if coll not in o.users_collection:
            coll.objects.link(o)
    return coll


def style_markers(coll):
    for o in coll.objects:
        n = o.name
        if o.type == 'EMPTY':
            if n.startswith("_connector"):
                o.empty_display_type = 'ARROWS'
                o.empty_display_size = 0.12   # connector empties are scaled 1-9
            elif n.startswith("_pivot"):
                o.empty_display_type = 'SPHERE'
                o.empty_display_size = 0.3
            elif n.startswith("_ColPrim_Sphere"):
                o.empty_display_type = 'SPHERE'
                o.empty_display_size = 0.5
            elif n.startswith("_Col"):
                o.empty_display_type = 'CUBE'   # box: size = scale; cylinder: its bounding box
                o.empty_display_size = 0.5
        elif n.startswith("_Col"):
            o.display_type = 'WIRE'
            o.hide_render = True


def preview_material():
    mat = bpy.data.materials.new(STEM + "_Preview")
    mat.use_nodes = True
    nt = mat.node_tree
    bsdf = nt.nodes["Principled BSDF"]

    def image(kind, colour):
        node = nt.nodes.new("ShaderNodeTexImage")
        node.image = bpy.data.images.load(os.path.join(source, f"{STEM}_TextureAtlas_{kind}.png"), check_existing=True)
        node.image.colorspace_settings.name = 'sRGB' if colour else 'Non-Color'
        return node

    diffuse = image("Diffuse", True)
    nt.links.new(diffuse.outputs["Color"], bsdf.inputs["Base Color"])
    normal = image("Normal", False)
    normal_map = nt.nodes.new("ShaderNodeNormalMap")
    nt.links.new(normal.outputs["Color"], normal_map.inputs["Color"])
    nt.links.new(normal_map.outputs["Normal"], bsdf.inputs["Normal"])
    pbr = image("PBR", False)   # R ambient occlusion, G roughness, B metal
    split = nt.nodes.new("ShaderNodeSeparateColor")
    nt.links.new(pbr.outputs["Color"], split.inputs["Color"])
    nt.links.new(split.outputs["Green"], bsdf.inputs["Roughness"])
    nt.links.new(split.outputs["Blue"], bsdf.inputs["Metallic"])
    return mat


# The atlas: one object per subpart, its mesh data named as it (the game finds meshes by that name).
atlas = import_glb(ATLAS)
for o in list(atlas.objects):
    if o.name.endswith("_VM"):
        mesh = o.data
        bpy.data.objects.remove(o)
        if mesh is not None and mesh.users == 0:
            bpy.data.meshes.remove(mesh)
material = preview_material()
shapes = {}
for o in atlas.objects:
    if o.type == 'MESH' and not o.name.startswith("_"):
        o.data.name = o.name
        o.data.materials.clear()
        o.data.materials.append(material)
        shapes[o.name] = o.data
style_markers(atlas)

# The prefabs: their subpart objects only place subparts, so they take the atlas's mesh data.
prefabs = sorted(f[:-4] for f in os.listdir(source) if f.startswith(STEM + "_Prefab_") and f.endswith(".glb"))
for stem in prefabs:
    coll = import_glb(stem)
    for o in coll.objects:
        if o.type == 'MESH' and not o.name.startswith("_"):
            shape = shapes.get(base(o.data.name))
            if shape is None:
                print(f"[setup] {stem}: {o.name} has mesh '{o.data.name}', not a subpart in the atlas")
                continue
            old = o.data
            o.data = shape
            if old.users == 0:
                bpy.data.meshes.remove(old)
        elif o.type == 'MESH':
            o.data.name = base(o.name)   # a hull's mesh data shares the marker's name
    style_markers(coll)


# The ship assembled: each part placed so its connector meets its parent's, turned half a turn
# about the connector's glTF Z (Blender local -Y), as KSA mates connectors.
def connector(stem, name):
    for o in bpy.data.collections[stem].objects:
        if base(o.name) == name:
            loc, rot, _ = o.matrix_world.decompose()
            return Matrix.LocRotScale(loc, rot, None)
    raise KeyError(f"{stem} has no {name}")


preview = bpy.data.collections.new(PREVIEW)
scene.collection.children.link(preview)


def place(stem, at, parent_world=Matrix.Identity(4), parent=None, parent_connector=None, own_connector=None):
    world = parent_world
    if parent is not None:
        mated = parent_world @ connector(parent, parent_connector) @ Matrix.Rotation(math.pi, 4, 'Y')
        world = mated @ connector(stem, own_connector).inverted()
    inst = bpy.data.objects.new(at, None)
    inst.instance_type = 'COLLECTION'
    inst.instance_collection = bpy.data.collections[stem]
    inst.matrix_world = world
    preview.objects.link(inst)
    return world


P = STEM + "_Prefab_"
body = place(P + "BodyA", "Body")
nose = place(P + "NoseA", "Nose", body, P + "BodyA", "_connectorTop", "_connectorBottom")
for side in ("Port", "Starboard"):
    place(P + f"FlapAft{side}A", f"Flap aft {side.lower()}", body, P + "BodyA", f"_connectorFlapAft{side}", "_connectorRoot")
    place(P + f"FlapForward{side}A", f"Flap forward {side.lower()}", nose, P + "NoseA", f"_connectorFlapForward{side}", "_connectorRoot")
for kind in ("Sea", "Vac"):
    for mount in "ABC":
        place(P + f"Raptor{kind}A", f"Raptor {kind} {mount}", body, P + "BodyA", f"_connector{kind}{mount}", "_connectorTop")

# Show the assembled ship; the part collections are there to edit (tick their eye to see one).
for lc in view_layer.layer_collection.children:
    lc.hide_viewport = lc.name != PREVIEW

notes = bpy.data.texts.new("README")
notes.write(
    "KSAStarship source. Each collection named KSAStarship_* is one .glb in model/source:\n"
    "  KSAStarship_MeshAtlas         the subparts' shapes, one object each at the origin\n"
    "  KSAStarship_Prefab_<Part>A    one part: subparts placed, connectors, colliders\n"
    "Prefab subpart objects share the atlas's mesh data: edit a shape in either.\n"
    "Names are what the game reads; Blender's .001 suffixes are dropped on export.\n"
    "'Ship preview' is the ship assembled from the parts and is not exported.\n"
    "Build: dotnet run --project tools/Bundle   (exports this file first; save it before)\n")

bpy.ops.wm.save_as_mainfile(filepath=blend, relative_remap=True)
print(f"[setup] wrote {blend}: atlas {len(shapes)} subparts, {len(prefabs)} prefabs")
