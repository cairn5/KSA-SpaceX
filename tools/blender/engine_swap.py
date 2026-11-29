"""Put an engine reshaped in its workbench (tools/blender/engine_workbench.py) back into the ship.

Run inside Blender with model/KSAStarship.blend open (Text editor or the MCP), then save:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/engine_swap.py").read(), ns)
    ns["swap"]("Raptor SL")            # dry=True reports what would change without changing it

What moves across: the profile curve's shape (its splines, as the workbench has them, in the profile's own
local frame, so the ship's placement is untouched) and the engine's KSA Revolve inputs (Steps, Mode, UV, ...),
except its Profile and Material, which stay the ship's. The ship's copies (B, C) share the engine's mesh and
modifier group, so they follow. The workbench file is only read. Export with tools/Bundle afterwards.
"""
import os

import bpy

REPO = r"C:/Users/Oliver/Code/KSAStarship"


def swap(engine="Raptor SL", dry=False):
    slug = engine.lower().replace(" ", "_")
    path = os.path.join(REPO, "model", f"{slug}_workbench.blend")
    eng_name, prof_name = f"{engine} engine", f"{engine} profile"
    ship_eng, ship_prof = bpy.data.objects[eng_name], bpy.data.objects[prof_name]
    if ship_prof.type != 'CURVE':
        raise RuntimeError(f"{prof_name} is a {ship_prof.type}, expected a curve")
    with bpy.data.libraries.load(path, link=False) as (src, dst):
        dst.objects = [eng_name, prof_name]
    wb_eng, wb_prof = dst.objects
    report = {"workbench": path, "splines_before": len(ship_prof.data.splines),
              "splines_after": len(wb_prof.data.splines), "inputs": {}}
    try:
        # the profile: copy the workbench curve's data in, keep the ship object's transform
        if not dry:
            old = ship_prof.data
            ship_prof.data = wb_prof.data.copy()
            ship_prof.data.name = old.name
            if old.users == 0:
                bpy.data.curves.remove(old)
        # the revolve's inputs, except the object/material references
        wb_mod = next(m for m in wb_eng.modifiers if m.type == 'NODES')
        ship_mod = next(m for m in ship_eng.modifiers if m.type == 'NODES')
        for it in ship_mod.node_group.interface.items_tree:
            if getattr(it, 'in_out', '') != 'INPUT' or it.socket_type in ('NodeSocketGeometry', 'NodeSocketObject',
                                                                         'NodeSocketMaterial', 'NodeSocketCollection'):
                continue
            try:
                new = getattr(wb_mod.properties.inputs, it.identifier).value
                cur = getattr(ship_mod.properties.inputs, it.identifier).value
            except Exception:
                continue
            new_v = tuple(new) if hasattr(new, "__len__") and not isinstance(new, str) else new
            cur_v = tuple(cur) if hasattr(cur, "__len__") and not isinstance(cur, str) else cur
            if new_v != cur_v:
                report["inputs"][it.name] = (cur_v, new_v)
                if not dry:
                    getattr(ship_mod.properties.inputs, it.identifier).value = new
    finally:
        # drop the appended workbench objects (their data stays only if now used by the ship)
        for o in (wb_eng, wb_prof):
            data = o.data
            bpy.data.objects.remove(o, do_unlink=True)
            if data is not None and data.users == 0:
                if isinstance(data, bpy.types.Curve):
                    bpy.data.curves.remove(data)
                elif isinstance(data, bpy.types.Mesh):
                    bpy.data.meshes.remove(data)
    bpy.context.view_layer.update()
    report["dry_run"] = dry
    return report
