"""Super Heavy's RCS: 8 roll ports under the hot stage ring, placed from tools/rcs_check.py's booster_layout().

    blender -b model/KSAStarship.blend --python tools/blender/booster_rcs.py -- --save

or, with the .blend open: exec(open(r"<repo>/tools/blender/booster_rcs.py").read()) and save.

Built as the ship's ports are: each is an invisible 6 mm flush port (a quad) that thrusts along its local +X, a linked
duplicate of one mesh. The booster's mesh is its own data block, KSAStarship_Subpart_BoosterRcsThruster (a copy of the
ship's KSAStarship_Subpart_RcsThruster), so it is its own subpart: the same hot-gas thruster in KSAStarshipGameData.xml,
with a ControlMap that keeps stock's per-axis RCS from using it to translate. The ports are children of the "Booster tank"
root in its collection, so the export puts them in the tank part and tools/Bundle wires them to its MainTank
(RcsWiring.FeedsOf). Re-running replaces the "RCS thruster booster ..." objects; the layout itself (station, azimuths, pair
spacing, tilt) is edited in rcs_check.py, which also checks it.
"""
import importlib.util
import os
import sys

import bpy
from mathutils import Matrix, Vector

SHIP_MESH = "KSAStarship_Subpart_RcsThruster"
MESH = "KSAStarship_Subpart_BoosterRcsThruster"
ROOT = "Booster tank"
COLLECTION = "Booster tank"
PREFIX = "RCS thruster booster "


def _layout():
    here = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else bpy.path.abspath("//../tools/blender")
    path = os.path.join(here, "..", "rcs_check.py")
    spec = importlib.util.spec_from_file_location("rcs_check", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.booster_layout()


def build():
    root = bpy.data.objects[ROOT]
    coll = bpy.data.collections[COLLECTION]
    for o in [o for o in bpy.data.objects if o.name.startswith(PREFIX)]:
        bpy.data.objects.remove(o)
    me = bpy.data.meshes.get(MESH)
    if me is None:
        me = bpy.data.meshes[SHIP_MESH].copy()
        me.name = MESH
    made = []
    for name, p, d in _layout():
        # "booster 45 +roll" -> "RCS thruster booster 045 ccw": +roll is right-handed about +X, up the stack, so
        # counter-clockwise seen from above
        _, az, sense = name.split()
        x = Vector(d).normalized()                                   # thrust along local +X, as the ship's ports
        radial = Vector((0.0, p[1], p[2])).normalized()
        y = (radial - x * radial.dot(x)).normalized()                # local Y out of the skin
        z = x.cross(y)
        m = Matrix((x, y, z)).transposed().to_4x4()
        m.translation = Vector(p)
        o = bpy.data.objects.new(f"{PREFIX}{float(az):03.0f} {'ccw' if sense == '+roll' else 'cw'}", me)
        coll.objects.link(o)
        o.parent = root
        o.matrix_parent_inverse = Matrix.Identity(4)
        o.matrix_world = m
        made.append(o.name)
    print(f"[booster_rcs] {len(made)} ports on {ROOT}: " + ", ".join(made))
    return made


if __name__ == "__main__":
    build()
    if "--save" in (sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []):
        bpy.ops.wm.save_mainfile()
        print(f"[booster_rcs] saved {bpy.data.filepath}")
