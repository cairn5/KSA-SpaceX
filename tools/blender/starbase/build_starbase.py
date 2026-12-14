"""Builds the Starbase launch tower scene from the component scripts beside this file.

Headless (what the checks and the build agents run):
    blender -b --factory-startup --python tools/blender/starbase/build_starbase.py -- [options]
Inside Blender (Text editor or the MCP) -- only in an empty scene or KSAStarbase.blend: build() clears the
whole scene, and refuses in any other saved file unless force=True:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/starbase/build_starbase.py").read(), ns)
    ns["build"](only=None)

Options:
    --only tower,chopsticks,mount,qd_arm,base   build only these components (default all; the tower is always
                                           built when the chopsticks or the QD arm are, as they hang on it)
    --render <dir>                         render the standard views (sb_render.STANDARD_VIEWS) there
    --views overview,side,...              which standard views (default all)
    --save <path.blend>                    save the result
    --stats                                print per-object triangle counts and colliders

Each component module has build(sb, ctx) -> dict of named objects; ctx carries the roots (the tower and the
launch mount: vehicle parts; the concrete base: a static object) and the collections, and what earlier components
made (ctx["made"]).

The mount and the tower are ONE vehicle: the mount part is the root, the tower part hangs on its _connectorTower
by its own _connectorMount (_connect below), 32 m west, corner-on, exactly as modelled; a booster stack goes on the
mount's _connectorBooster. The base is the launch pad prefab of "Starbase OLM A" that the vehicle stands on.
"""
import importlib
import os
import sys

import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else \
    r"C:/Users/Oliver/Code/KSAStarship/tools/blender/starbase"
if HERE not in sys.path:
    sys.path.insert(0, HERE)

ORDER = ["tower", "chopsticks", "qd_arm", "mount", "base"]
NEEDS = {"chopsticks": ["tower"], "qd_arm": ["tower"]}


def _clear():
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o, do_unlink=True)
    for c in list(bpy.data.collections):
        bpy.data.collections.remove(c)
    for me in list(bpy.data.meshes):
        bpy.data.meshes.remove(me)


FAILED = []      # components whose build raised in the last build(); _main refuses to --save then


def build(only=None, force=False):
    """Clears the WHOLE scene and builds the site. Refuses in any saved .blend but KSAStarbase.blend (the ship's
    KSAStarship.blend open in the MCP would lose everything) unless force=True."""
    path = bpy.data.filepath
    if path and not os.path.basename(path).lower().startswith("ksastarbase") and not force:
        raise RuntimeError(f"build_starbase.build() clears the scene; refusing in {path} (pass force=True)")
    print(f"[build] clearing {path or 'the unsaved scene'}")
    FAILED.clear()
    import sb_common as sb
    importlib.reload(sb)
    want = set(only or ORDER)
    for k in list(want):
        want.update(NEEDS.get(k, []))
    _clear()
    scene = bpy.context.scene
    scene.unit_settings.system = 'METRIC'
    top = sb.collection("Starbase")
    ctx = {"made": {}}
    ctx["coll_tower"] = sb.collection("Tower", top)
    ctx["coll_mount"] = sb.collection("Mount", top)
    ctx["coll_base"] = sb.collection("Base", top)
    ctx["coll_ref"] = sb.collection("Reference (not exported)", top)
    cx, cy = sb.SPEC["tower_centre"]
    ctx["tower_root"] = sb.part_root(sb.STEM + "_Prefab_TowerA", "Tower", ctx["coll_tower"], (cx, cy, 0))
    # The launch mount is a vehicle part again, the root of the site vehicle (the tower hangs on it); the stock
    # pad at "Starbase OLM A" gives way to a static object that holds only the floodlights; the vehicle stands on the
    # ground, which EarthStream levels there.
    ctx["mount_root"] = sb.part_root(sb.STEM + "_Prefab_MountA", "Mount", ctx["coll_mount"], (0, 0, 0))
    # The base's own frame has grade at 0, as the scene does (base.py).
    ctx["base_root"] = sb.static_root(sb.PAD_STEM + "_Prefab_BaseA", "Base", ctx["coll_base"], (0, 0, 0))

    # Reference Super Heavy + Starship on the mount (not exported)
    S = sb.SPEC
    z0 = S["booster_seat_z"]

    def stack(mb):
        mb.tube((0, 0, z0), (0, 0, z0 + S["booster_h"]), S["booster_d"] / 2, seg=48, mat="ref")
        mb.tube((0, 0, z0 + S["booster_h"]), (0, 0, z0 + S["booster_h"] + 50.0), S["booster_d"] / 2, seg=48, mat="white")
        pz = z0 + S["booster_pin_above_base"]
        for s in (-1, 1):                                   # catch pins at 90 deg to the tower direction
            mb.beam((0, s * 4.5, pz), (0, s * 5.7, pz), 0.8, 0.8, mat="black")
    ctx["made"]["reference_stack"] = sb.reference("Reference stack", ctx["coll_ref"], stack)

    for name in ORDER:
        if name not in want:
            continue
        try:
            mod = importlib.import_module(name)
            importlib.reload(mod)
            made = mod.build(sb, ctx) or {}
        except Exception:
            # one component mid-edit mustn't stop the others being checked
            import traceback
            traceback.print_exc()
            print(f"[build] FAILED {name}")
            FAILED.append(name)
            continue
        ctx["made"].update(made)
        print(f"[build] {name}: {len(made)} objects")
    _connect(sb, ctx)
    _declare(sb, ctx)
    return ctx


def _connect(sb, ctx):
    """The site vehicle's connectors (KSA part frame: +X up, +Y east, +Z north; the editor mates two connectors
    with their X axes opposed and their Z axes equal):
      * mount _connectorBooster: on the axis at the clamp seats' top, X up (a stack's bottom connector, X down,
        mates there with no roll: its Y and Z stay east and north), size 9;
      * mount _connectorTower and tower _connectorMount: at SPEC tower_joint (grade, just off the tower's front
        corner), the mount's X west and the tower's X east, both Z up. Mated, the tower part's frame is the
        mount's (no turn) and its origin 32 m west: the tower stands exactly as modelled."""
    S = sb.SPEC
    up, east, north = Vector((1, 0, 0)), Vector((0, 1, 0)), Vector((0, 0, 1))
    mount, tower = ctx["mount_root"], ctx["tower_root"]
    sb.connector("Booster", mount, (0.0, 0.0, S["booster_seat_z"]), sb.ksa_axes(up, east, north), 9.0)
    j = S["tower_joint"]
    sb.connector("Tower", mount, j, sb.ksa_axes(-east, -north, up), 3.0)
    sb.connector("Mount", tower, j, sb.ksa_axes(east, north, up), 3.0)


# The actuators' names, rest pose and the tower record KSAStarbase.dll reads (through
# export_starbase_glb.py -> model/source/KSAStarbase_Actuators.json -> tools/Bundle -> mod/KSAStarbaseTowers.toml).
# Values here are as modelled (0 = the pose the component scripts build); the exporter writes the prefab at
# each actuator's rest, so a tower nothing poses stands open: arms out, QD arm swung back.
ACTUATORS = {
    # object: (name, label, rest, display base, contact rate)
    "Carriage":           ("CARRIAGE", "CARRIAGE",      0.0, None, 1.2),   # display: datum height (m)
    "Chopstick port":     ("PORT",     "PORT ARM",     60.0, 0.0,  3.0),
    "Chopstick starboard": ("STBD",     "STARBOARD ARM", 60.0, 0.0, 3.0),
    "QdArm":              ("QD",       "QD ARM",      -80.0, 0.0,  2.0),
    # the arms' rail caps (chopsticks.py): the whole catch rail on its struts, the shock absorber; mesh only, posed
    # under the pins by the catch, back up by themselves; no contact rate
    "Rail cap port":      ("RAILCAP-PORT", "PORT RAIL CAP",      0.0, 0.0, 0.0),
    "Rail cap starboard": ("RAILCAP-STBD", "STARBOARD RAIL CAP", 0.0, 0.0, 0.0),
}
PRESETS = [   # modelled values (CARRIAGE: metres from the park datum, SPEC carriage_rest_z = 120); Bundle writes
              # them as offsets from rest
    ("PARK",        "CARRIAGE=0;PORT=60;STBD=60;QD=-80"),
    ("PRE-LAUNCH",  "CARRIAGE=0;PORT=60;STBD=60;QD=0"),      # arms parked above the QD arm, QD arm at the ship
    ("LAUNCH",      "CARRIAGE=0;PORT=60;STBD=60;QD=-80"),
    # datum 107 m: one carriage height (the 23.5 m frame, chopsticks.py CAR_BELOW + CAR_ABOVE) below the top of the
    # carriage rails (tower.py RAIL_Z1, 137.0 m), so the hull below the arms stays clear of the mount and the lower
    # tower (user, 2026-11-29; it was datum 100). Inside the QD band, so QD retracts first.
    # PORT/STBD 29: the old 25 deg pose's distance from the ship with the beams parallel when closed (rail faces 15 m out)
    ("CATCH-READY", "QD=-80;CARRIAGE=-13;PORT=29;STBD=29"),
    ("CLOSE",       "PORT=0;STBD=0"),         # parallel and snug on the 9 m ship (chopsticks.py rail_face_closed)
]


def _declare(sb, ctx):
    import json
    S = sb.SPEC
    for obj, (name, label, rest, display, contact) in ACTUATORS.items():
        o = bpy.data.objects.get(obj)
        if o is None or not o.get("ksa_actuator"):
            print(f"[build] FAILED no actuator object {obj}")
            FAILED.append(f"actuator {obj}")
            continue
        o["ksa_name"], o["ksa_label"], o["ksa_rest"] = name, label, rest
        o["ksa_display_base"] = S["carriage_rest_z"] if display is None else display
        o["ksa_contact_rate"] = contact
    car, qd = bpy.data.objects.get("Carriage"), bpy.data.objects.get("QdArm")
    interlocks = []
    if car is not None and qd is not None:
        # The clash sweep (carriage and both arms at any yaw against the QD arm and its mount, 0.5 m steps):
        # with the QD arm anywhere from 0 to -70 deg something hits for datums 86.0..109.5 m; from -75 deg
        # back nothing does at any datum. So the carriage parks above the QD arm (120 m) or below it, and
        # passes it only with the QD arm swung back. Band with 0.5 / 1 m margins.
        # (-77, not -75: the sweep sampled every 5 deg here, so keep a 2 deg margin on the first clear sample)
        interlocks.append({"guard": "QD", "guardClearMax": -77.0, "blocks": "CARRIAGE",
                           "from": 85.5 - S["carriage_rest_z"], "to": 110.5 - S["carriage_rest_z"]})
    # The launch mount: a site part. SEAT TOWER puts its axis (the point at grade on the booster axis, in its
    # own frame) on the pad landmark, and the aero patch treats it as part of the site.
    ctx["mount_root"]["ksa_site"] = json.dumps({
        "name": "OLM-A",
        "boosterAxis": [0.0, 0.0, 0.0],          # world: the mount's axis at grade
        "pad": "Starbase OLM A",
        # Where AFC lands a ship the catch waves off (Bundle writes it to AfcLandingSites.toml, and names it as
        # the catch's divertSite in AfcCatchPoints.toml): on the ground east of the mount, out along the open end
        # of the chopsticks (the tower is to the west, the arms reach about 14 m east of the axis when closed). The
        # mount's deluge plate and feed lines reach 13 m east, so 38 m east leaves 20 m beside a 9 m ship. World
        # metres from the mount axis (x east, y north). TODO: 38 m east sits on the real pad's edge step (about
        # 1.4 m); move it onto the levelled Pad A once its outline is settled (EarthStream flatten polygon).
        "divertPad": {"id": "KSAStarship.Starbase.OLMA.Apron", "name": "Starbase OLM A apron",
                      "group": "Starbase", "at": [38.0, 0.0], "usableRadius": 15.0},
    })
    ctx["tower_root"]["ksa_tower"] = json.dumps({
        "name": "OLIT-1",
        "boosterAxis": [0.0, 0.0, 0.0],          # world: the mount's axis at grade
        "pad": "Starbase OLM A",
        "padClearM": 150.0,
        "presets": [{"name": n, "values": v} for n, v in PRESETS],
        "interlocks": interlocks,
        # The ship catch (KSAStarbase.dll's [[catchArms]], Bundle StarbaseActuators.cs): the two arm hinges, and
        # the catch settings the user chose. Bundle measures the arm geometry (rail face, catch pad, the arm's
        # inner-face extent) from the bundled colliders; the drive and the clamp keep the DLL's defaults.
        "catchArms": {"port": "PORT", "starboard": "STBD",
                      "standoffM": 12.0,          # ARMED waits wide: the pads 12 m from the ship axis (7.5 m off the hull), then each arm closes on the time to go
                      "closeSlope": 0.25,         # the old closing line by height (no longer flown by the arms; still read)
                      "catchRate": 12.0,          # deg/s, catch arm speed (manual moves keep the actuator rate)
                      "clampN": 100000.0,         # N per arm, held on contact
                      # the pair rule (chopsticks.py, the DLL's CatchGeometry.PairGap and the tower limiter): each arm
                      # closes past yaw 0 as far as its own limit (ARM_YAW_MIN, for a swing of the pair), but the two
                      # rail faces (root, tip, the pads) never come nearer each other than this. A margin: the catch's
                      # 12 deg/s with the drive's 0.05 s lag carries a 35 m tip 0.37 m past its command; 1 m covers both
                      # tips (pair_sweep.py finds no contact anywhere inside it)
                      "pairClearM": 1.0,
                      # the sprung rail caps (chopsticks.py; the spring as reports/catch-shock-strips-design.md): a
                      # spring force on the ship from a pure function wherever a pin is over its rail, the caps posed
                      # under the pins; Held and the cut need both bearing
                      "railCapPort": "RAILCAP-PORT", "railCapStbd": "RAILCAP-STBD",
                      "railCapStrokeM": 0.40,       # 0.4 m above the datum at rest (chopsticks.RAIL_CAP_STROKE): the most AFC's drop rule takes unchanged
                      "railCapSupport": 0.95,       # fully pressed they carry 0.95 W, so she settles onto the hard stop
                      "railCapDampingRatio": 1.0,   # critically damped: about 0.08 m/s onto the stop
                      "railCapRampM": 0.05,         # the damper ramps in over 5 cm: no force step at first touch
                      "railCapFriction": 0.95,      # a sliding pin's drag on the cap, at most mu Fn
                      "railCapFadeS": 1.0},         # once both rails carry the pins the spring hands them the weight in 1 s
    })


def stats():
    import sb_common as sb
    dg = bpy.context.evaluated_depsgraph_get()
    total = 0
    rows = []
    for o in bpy.data.objects:
        if o.type == 'MESH' and not o.get("ksa_reference"):
            me = o.evaluated_get(dg).to_mesh()
            me.calc_loop_triangles()
            n = len(me.loop_triangles)
            o.evaluated_get(dg).to_mesh_clear()
            total += n
            rows.append((o.name, o.data.name, n))
    for r in sorted(rows):
        print(f"[stats] {r[0]:40s} {r[1]:45s} {r[2]:7d} tris")
    print(f"[stats] total {total} tris")
    cols = [o for o in bpy.data.objects if o.name.startswith("_ColPrim_")]
    for c in cols:
        print(f"[stats] collider {c.name:40s} parent={c.parent.name if c.parent else None} "
              f"size={tuple(round(x, 2) for x in c.matrix_world.to_scale())}")
    acts = [o for o in bpy.data.objects if o.get("ksa_actuator")]
    for a in acts:
        print(f"[stats] actuator {a.name}: {a['ksa_actuator']} axis={list(a['ksa_axis'])} "
              f"{a['ksa_min']}..{a['ksa_max']} @ {a['ksa_rate']}/s pivot={[round(x, 2) for x in a['ksa_pivot']]} "
              f"rides={a.get('ksa_rides')}")


def _main():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    opts = {}
    i = 0
    while i < len(argv):
        k = argv[i]
        if k in ("--only", "--render", "--save", "--views"):
            opts[k] = argv[i + 1]
            i += 2
        else:
            opts[k] = True
            i += 1
    only = opts["--only"].split(",") if "--only" in opts else None
    build(only)
    if "--stats" in opts:
        stats()
    if "--render" in opts:
        import sb_render
        importlib.reload(sb_render)
        views = opts["--views"].split(",") if "--views" in opts else None
        sb_render.render_standard(opts["--render"], views)
    if "--save" in opts:
        if FAILED:
            print(f"[build] NOT saving: failed {', '.join(FAILED)}")
            sys.exit(1)
        bpy.ops.wm.save_as_mainfile(filepath=os.path.abspath(opts["--save"]))
    if FAILED:
        sys.exit(1)


if __name__ == "__main__" and bpy.app.background:
    _main()
