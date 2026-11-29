"""A workbench .blend for reshaping an engine away from the ship file, then swapping it back.

Make it (headless; model/KSAStarship.blend is only read, never saved):
    blender -b --factory-startup --python tools/blender/engine_workbench.py -- --engine "Raptor SL"
writes model/raptor_sl_workbench.blend:
  * "Raptor SL engine" and its "Raptor SL profile" appended from KSAStarship.blend (the KSA Revolve
    geometry nodes, the materials), moved so the engine's mount sits at the origin; nothing else of the ship.
  * "References (not exported)": two image empties behind the engine in its side plane (looking along +Y):
    "Reference photo" and "SEP reference". Each loads model/references/<file> when the file is there;
    otherwise pick or drag an image onto it (Object Data properties > Image). Scale the empty so the
    engine's length matches the photo; the engine is 3.1 m from mount to nozzle exit.
  * "SEP <engine> (linked, reference only)": the Starship Expansion Project's matching engine, linked live
    from the local tracing scratch (../KSAStarship-scratch/RaptorSea.blend or RaptorVac.blend) when it's there.
    Linked, never copied: SEP's art is All Rights Reserved, so only a path to it is stored in this repo.
  * A side orthographic camera ("Side view", numpad 0) and a README text block.
Edit the profile curve (and the revolve's inputs) there; then put it back into the ship with
tools/blender/engine_swap.py, run inside KSAStarship.blend.
"""
import os
import sys

import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
SHIP = os.path.join(REPO, "model", "KSAStarship.blend")
REFS = os.path.join(REPO, "model", "references")

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
ENGINE = argv[argv.index("--engine") + 1] if "--engine" in argv else "Raptor SL"
SLUG = ENGINE.lower().replace(" ", "_")
OUT = os.path.join(REPO, "model", f"{SLUG}_workbench.blend")
OBJECTS = (f"{ENGINE} engine", f"{ENGINE} profile")
SLOTS = (("Reference photo", f"{SLUG}_reference"), ("SEP reference", f"sep_{SLUG}_reference"))

for o in list(bpy.data.objects):
    bpy.data.objects.remove(o, do_unlink=True)

with bpy.data.libraries.load(SHIP, link=False) as (src, dst):
    missing = [n for n in OBJECTS if n not in src.objects]
    if missing:
        sys.exit(f"not in {SHIP}: {missing}")
    dst.objects = list(OBJECTS)

work = bpy.data.collections.new(f"{ENGINE} (edit me)")
bpy.context.scene.collection.children.link(work)
engine = bpy.data.objects[OBJECTS[0]]
profile = bpy.data.objects[OBJECTS[1]]
for o in (engine, profile):
    work.objects.link(o)
bpy.context.view_layer.update()
# the engine's mount to the origin; both keep their world shape (the revolve reads the profile relatively)
shift = Matrix.Translation(-engine.matrix_world.translation)
for o in (engine, profile):
    w = o.matrix_world.copy()
    o.parent = None
    o.matrix_world = shift @ w
bpy.context.view_layer.update()
engine["ksa_workbench_of"] = engine.name
profile["ksa_workbench_of"] = profile.name

# engine extent along its axis (world X), to frame the references and camera
dg = bpy.context.evaluated_depsgraph_get()
ev = engine.evaluated_get(dg)
me = ev.to_mesh()
xs = [(engine.matrix_world @ v.co).x for v in me.vertices] or [0.0, -3.1]
rs = [abs((engine.matrix_world @ v.co).y) for v in me.vertices] or [0.65]
ev.to_mesh_clear()
x0, x1, rmax = min(xs), max(xs), max(rs)
length = x1 - x0
mid = 0.5 * (x0 + x1)

refs = bpy.data.collections.new("References (not exported)")
bpy.context.scene.collection.children.link(refs)
os.makedirs(REFS, exist_ok=True)
for k, (label, stem) in enumerate(SLOTS):
    e = bpy.data.objects.new(label, None)
    e.empty_display_type = 'IMAGE'
    e.empty_display_size = length * 1.4
    e.empty_image_offset = (-0.5, -0.5)
    e.color[3] = 0.5                                   # half see-through over the model
    e.use_empty_image_alpha = True
    e.show_empty_image_perspective = True
    e.show_empty_image_orthographic = True
    # side plane: the image's local XY in world XZ, behind the engine (+Y), facing -Y (the side camera)
    e.matrix_world = Matrix.Translation((mid, rmax + 1.0 + 0.5 * k, 0.0)) @ Matrix.Rotation(1.5707963, 4, 'X')
    for ext in (".png", ".jpg", ".jpeg", ".webp"):
        p = os.path.join(REFS, stem + ext)
        if os.path.exists(p):
            e.data = bpy.data.images.load(p)
            break
    refs.objects.link(e)
    e.hide_set(k > 0)                                  # the SEP slot starts hidden

# SEP's matching engine, LINKED (not copied) from the local tracing scratch (..\KSAStarship-scratch, built by its
# tools\build_scratch.py, already scaled to 9 m and placed in our ship frame). SEP's art is All Rights Reserved: the
# workbench only stores a path to it, so nothing of SEP's goes into this repo; without the scratch it's just missing.
SCRATCH = os.path.join(os.path.dirname(REPO), "KSAStarship-scratch", {"Raptor SL": "RaptorSea", "Raptor Vac": "RaptorVac"}.get(ENGINE, "") + ".blend")
SEP_COLL = "SEP reference (All Rights Reserved: reference only)"
if os.path.exists(SCRATCH):
    with bpy.data.libraries.load(SCRATCH, link=True, relative=True) as (src, dst):
        dst.collections = [SEP_COLL] if SEP_COLL in src.collections else []
    if dst.collections:
        inst = bpy.data.objects.new(f"SEP {ENGINE} (linked, reference only)", None)
        inst.instance_type = 'COLLECTION'
        inst.instance_collection = dst.collections[0]
        inst.matrix_world = shift                      # the same move that put our engine's mount at the origin
        refs.objects.link(inst)

cam = bpy.data.objects.new("Side view", bpy.data.cameras.new("Side view"))
cam.data.type = 'ORTHO'
cam.data.ortho_scale = length * 1.6
cam.matrix_world = Matrix.Translation((mid, -20.0, 0.0)) @ Matrix.Rotation(1.5707963, 4, 'X')
refs.objects.link(cam)
bpy.context.scene.camera = cam

txt = bpy.data.texts.new("README")
txt.write(__doc__ + f"""
This file: {os.path.basename(OUT)} (engine {ENGINE}: {length:.3f} m long, {2 * rmax:.3f} m across).
Drop photos into model/references/ as {SLOTS[0][1]}.png (and {SLOTS[1][1]}.png for SEP screenshots), then
re-run this script, or set each empty's image by hand. The SEP slot is reference only: never copy SEP geometry.
""")
bpy.context.preferences.filepaths.use_relative_paths = True
bpy.ops.wm.save_as_mainfile(filepath=OUT, relative_remap=True)
print(f"[workbench] {OUT}: {ENGINE} {length:.3f} m x {2 * rmax:.3f} m; references in {REFS}")
