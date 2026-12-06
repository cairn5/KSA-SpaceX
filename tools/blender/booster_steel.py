# Puts the Super Heavy booster's tank and engine skirt on the ship's steel, as the ship's body has it, and the
# booster's modelled pieces into the parts they belong to. Run once on the .blend (it saves); the shapes are
# not touched (it checks every vertex and face is as it was):
#
#   blender -b model/KSAStarship.blend --python tools/blender/booster_steel.py
#
# * Material: the tank ("Booster tank shell") and the skirt ("Booster engine bay") each get a copy of the
#   ship's own steel material (KSAStarship_Body: the same "KSA Starship Steel" node group and inputs) with a
#   texture set of its own, KSAStarship_BoosterTank (4096) and KSAStarship_BoosterBay (2048), which
#   bake_textures.py bakes from the steel as it does the body's (and frost_map.py the tank's frost map).
#   Until now the tank and skirt drew with the body's own images through their placeholder UVs, which
#   overlapped (the dome on the barrel) and put the body's frost map and strips on them at random.
# * UVs: the ship's layout for a revolved shell (KSA Part UV, mode 1): U round the X axis (seam on the port
#   side), V along the profile by length, each profile segment a strip of its own with a 0.15 m gap, so
#   nothing overlaps and each texel is baked once.
# * The skirt's flare is a single sheet wound inward: Blender draws both sides, the game only the front.
#   ksa_two_sided on the object has export_glb.py add the other side, so it shows from outside as modelled.
# * "Cube.004" (the four chines on the lower tank, modelled in the Decals collection, so never exported) goes
#   to the Booster tank collection, its mesh named KSAStarship_Subpart_BoosterChines (the export keys subparts
#   by mesh name).
import math

import bpy
from mathutils import Vector

STEM = "KSAStarship"
STRIP_GAP = 0.15                    # metres of texture between strips, as KSA Revolve
SETS = {"Booster tank shell": ("BoosterTank", 4096), "Booster engine bay": ("BoosterBay", 2048)}
CHINES, CHINES_MESH, TANK_COLL = "Cube.004", STEM + "_Subpart_BoosterChines", "Booster tank"


def log(msg):
    print("[booster_steel] " + msg)


def shape(me):
    return ([tuple(round(c, 6) for c in v.co) for v in me.vertices], [tuple(p.vertices) for p in me.polygons])


def revolved_uv(obj):
    """Writes obj's UVMap: U round the X axis, V along the profile, one strip per profile segment."""
    me = obj.data
    mw = obj.matrix_world
    world = [mw @ v.co for v in me.vertices]
    # connected pieces (a piece's profile is its own, even where it touches another's)
    parent = list(range(len(me.vertices)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for e in me.edges:
        a, b = find(e.vertices[0]), find(e.vertices[1])
        if a != b:
            parent[a] = b
    # each vertex's profile point (x, r), within a millimetre (the lathe's rings aren't exact to the last digit)
    points, key = {}, []
    for i, p in enumerate(world):
        piece, x, r = find(i), p.x, math.hypot(p.y, p.z)
        near = next((k for k in points.setdefault(piece, []) if abs(k[1] - x) < 1e-3 and abs(k[2] - r) < 1e-3), None)
        if near is None:
            near = (piece, round(x, 4), round(r, 4))
            points[piece].append(near)
        key.append(near)
    # each face spans one profile segment: its two profile points
    seg_of = {}
    for p in me.polygons:
        ks = sorted({key[i] for i in p.vertices})
        if len(ks) != 2:
            raise RuntimeError(f"{obj.name}: face {p.index} spans {len(ks)} profile points, not one segment")
        seg_of[p.index] = tuple(ks)
    segs = sorted(set(seg_of.values()), key=lambda s: (s[0][0], min(s[0][1], s[1][1]), min(s[0][2], s[1][2])))
    length = {s: math.hypot(s[0][1] - s[1][1], s[0][2] - s[1][2]) for s in segs}
    total = sum(length.values()) + STRIP_GAP * (len(segs) + 1)
    start, v = {}, STRIP_GAP
    for s in segs:
        start[s] = v
        v += length[s] + STRIP_GAP
    uv = me.uv_layers.get("UVMap") or me.uv_layers.new(name="UVMap")
    me.uv_layers.active = uv
    uv.active_render = True
    for p in me.polygons:
        s = seg_of[p.index]
        lo = min(s, key=lambda k: (k[1], k[2]))             # the strip runs up the stack (then outward)
        c = sum((world[i] for i in p.vertices), Vector()) / len(p.vertices)
        theta_face = math.atan2(-c.y, c.z)                  # as KSA Part UV: glTF's angle, seam on the port side
        for li in p.loop_indices:
            vi = me.loops[li].vertex_index
            q = world[vi]
            if math.hypot(q.y, q.z) < 1e-4:
                d = 0.0                                     # on the axis: the face's own angle
            else:
                d = math.atan2(-q.y, q.z) - theta_face
                d -= round(d / (2 * math.pi)) * 2 * math.pi
            u = (theta_face + d + math.pi) / (2 * math.pi)
            along = 0.0 if key[vi] == lo else length[s]
            uv.data[li].uv = (u, (start[s] + along) / total)
    log(f"{obj.name}: {len(segs)} strips over {total:.2f} m of V")


def steel_material(set_name, size, reuse=None):
    """A copy of the ship's steel material with its own texture set (or `reuse`, already one, renamed)."""
    body = bpy.data.materials[STEM + "_Body"]
    name = f"{STEM}_{set_name}"
    mat = bpy.data.materials.get(name)
    if mat is None:
        if reuse is not None:
            mat = reuse
            mat.name = name
        else:
            mat = body.copy()
            mat.name = name
    g, gb = mat.node_tree.nodes["SS Starship Steel"], body.node_tree.nodes["SS Starship Steel"]
    if g.node_tree != gb.node_tree:
        raise RuntimeError(f"{name}: not the ship's steel group")
    for a, b in zip(g.inputs, gb.inputs):
        if not a.is_linked and hasattr(a, "default_value") and a.default_value != b.default_value \
                and not (hasattr(a.default_value, "__len__") and tuple(a.default_value) == tuple(b.default_value)):
            raise RuntimeError(f"{name}: steel input {a.name} differs from the body's")
    mat["ksa_texture_set"] = set_name
    mat["ksa_texture_size"] = size
    mat["ksa_tile_grid"] = body.get("ksa_tile_grid", "revolved")
    for kind in ("Diffuse", "Normal", "PBR"):
        file = f"{name}_{kind}.png"
        img = bpy.data.images.get(file)
        if img is None:
            img = bpy.data.images.new(file, 4, 4)
            img.source = 'FILE'
            img.filepath = f"//textures\\{file}"
        img.colorspace_settings.name = 'sRGB' if kind == "Diffuse" else 'Non-Color'
        mat.node_tree.nodes[kind].image = img
    return mat


before = {}
for n in list(SETS) + [CHINES]:
    o = bpy.data.objects[n]
    before[n] = shape(o.data)

for obj_name, (set_name, size) in SETS.items():
    o = bpy.data.objects[obj_name]
    current = o.data.materials[0]
    reuse = current if current.name != STEM + "_Body" and current.get("ksa_texture_set") == "Body" else None
    mat = steel_material(set_name, size, reuse)
    o.data.materials.clear()
    o.data.materials.append(mat)
    revolved_uv(o)
    log(f"{obj_name}: {mat.name} ({size})")

bay = bpy.data.objects["Booster engine bay"]
bay["ksa_two_sided"] = True
log("Booster engine bay: two-sided in the export")

ch = bpy.data.objects[CHINES]
tank_coll = bpy.data.collections[TANK_COLL]
if ch.name not in tank_coll.objects:
    tank_coll.objects.link(ch)
for c in list(ch.users_collection):
    if c is not tank_coll:
        c.objects.unlink(ch)
ch.data.name = CHINES_MESH
log(f"{CHINES}: in {TANK_COLL}, mesh {ch.data.name}")

for n, was in before.items():
    if shape(bpy.data.objects[n].data) != was:
        raise RuntimeError(f"{n}: its shape changed")
log("shapes unchanged")
bpy.ops.wm.save_mainfile()
log("saved " + bpy.data.filepath)
