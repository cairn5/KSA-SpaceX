# Writes model/source/*.glb from model/KSAStarship.blend. tools/Bundle runs it before converting; it
# doesn't save the .blend.
#
#   blender -b model/KSAStarship.blend --python tools/blender/export_glb.py -- <out dir>
#
# The .blend has the ship assembled in place (see its README text): a root empty per part (custom
# property ksa_part: the prefab id) with the part's objects in its collection, and a mount per flap
# pair (ksa_flap). First this compiles that into KSA's layout, in this session only: a mesh atlas
# collection (one object per subpart, each mesh data block being a subpart: linked duplicates share
# one) and a collection per prefab (subparts placed, connectors, colliders, in the part's frame). A
# flap pair becomes two parts, port as modelled and starboard its mirror, and both hard points on the
# hull. Then each collection named KSAStarship_* goes to the .glb of the same name.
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

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flap_fit  # noqa: E402

STEM = "KSAStarship"
ATLAS = STEM + "_MeshAtlas"
P = STEM + "_Prefab_"

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if not argv:
    sys.exit("usage: blender -b KSAStarship.blend --python export_glb.py -- <out dir>")
out_dir = os.path.abspath(argv[0])
problems = []


def base(name):
    return re.sub(r"\.\d{3}$", "", name)


def turn_out_inward_pieces(mesh):
    """Reverse each connected piece of mesh that is wound inward: a closed piece that encloses
    negative volume, or an open piece whose area-weighted face normals mostly point toward its
    centroid. Some Raptor profiles are drawn the other way round, so their revolved rings face in
    and backface culling shows their insides. Returns how many pieces were reversed."""
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.faces.ensure_lookup_table()
    seen = set()
    flipped = 0
    for start in bm.faces:
        if start.index in seen:
            continue
        piece = []
        stack = [start]
        seen.add(start.index)
        while stack:
            f = stack.pop()
            piece.append(f)
            for e in f.edges:
                for g in e.link_faces:
                    if g.index not in seen:
                        seen.add(g.index)
                        stack.append(g)
        edges = {e for f in piece for e in f.edges}
        closed = all(len(e.link_faces) == 2 for e in edges)
        if closed:
            volume = 0.0
            for f in piece:
                v = [l.vert.co for l in f.loops]
                for i in range(1, len(v) - 1):
                    volume += v[0].dot(v[i].cross(v[i + 1])) / 6.0
            inward = volume < 0.0
        else:
            area = sum(f.calc_area() for f in piece)
            if area <= 0.0:
                continue
            centroid = sum((f.calc_center_median() * f.calc_area() for f in piece), Vector()) / area
            outness = sum(f.normal.dot(f.calc_center_median() - centroid) * f.calc_area() for f in piece)
            inward = outness < 0.0
        if inward:
            bmesh.ops.reverse_faces(bm, faces=piece, flip_multires=True)
            flipped += 1
    if flipped:
        bm.to_mesh(mesh)
        mesh.update()
    bm.free()
    return flipped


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


def unit(m):
    loc, rot, _ = m.decompose()
    return Matrix.LocRotScale(loc, rot, None)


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


def compile_layout():
    """The ship as assembled -> KSA's layout (see the top of this file). Returns the flaps' measurements."""
    with GameHeights():
        return _compile_layout()


def _compile_layout():
    scene = bpy.context.scene
    for o in bpy.data.objects:                       # hidden objects' matrices aren't kept up to date
        o.hide_viewport = False
    bpy.context.view_layer.update()
    for c in [c for c in bpy.data.collections if c.name == ATLAS or c.name.startswith(P)]:
        problems.append(f"the .blend already has a collection {c.name}: it should be assembled in place")
    atlas = bpy.data.collections.new(ATLAS)
    scene.collection.children.link(atlas)
    subparts = {}
    # A mesh data block named KSAStarship_Subpart_<id> is that subpart (linked duplicates share it).
    # The modelled meshes step aside so the compiled ones can take the names.
    sid_of = {}
    for me in list(bpy.data.meshes):
        if me.name.startswith(STEM + "_Subpart_"):
            sid_of[me] = me.name
            me.name = me.name + "~modelled"

    def bake(obj, without=()):
        # without its Mirror, a flap also goes without the step that gives the mirrored half the
        # starboard material in the .blend (starship_steel.starboard_material): it would leave that
        # material on the port mesh, unused
        mods = [m for m in obj.modifiers if m.type in without
                or ('MIRROR' in without and m.type == 'NODES' and m.node_group is not None
                    and m.node_group.name == "KSA Starboard Material")]
        for m in mods:
            m.show_viewport = False
        dg = bpy.context.evaluated_depsgraph_get()
        mesh = bpy.data.meshes.new_from_object(obj.evaluated_get(dg))
        for m in mods:
            m.show_viewport = True
        uv_map = mesh.uv_layers.get("UVMap")
        if uv_map is not None:           # without an active UV map the exporter leaves out tangents
            mesh.uv_layers.active = uv_map
            uv_map.active_render = True
        if obj.get("ksa_two_sided"):
            # Blender draws a sheet from both sides, the game only from the front: an object marked
            # ksa_two_sided (the booster's skirt, a single sheet) gets its back as faces of their own
            bm = bmesh.new()
            bm.from_mesh(mesh)
            dup = bmesh.ops.duplicate(bm, geom=list(bm.verts) + list(bm.edges) + list(bm.faces))
            bmesh.ops.reverse_faces(bm, faces=[g for g in dup["geom"] if isinstance(g, bmesh.types.BMFace)])
            bm.to_mesh(mesh)
            bm.free()
            mesh.update()
            print(f"[export] {obj.name}: two-sided ({len(mesh.polygons)} faces)")
        return mesh

    # Objects with ksa_join = "<object name>" (the trunking; the flap shrouds into the heat shield's baked
    # shell, whose texture they wear) aren't subparts of their own: they're
    # joined into that object's mesh (same frame, materials matched by name), so the body's subpart
    # carries them.
    joins = {}
    for o in scene.objects:
        if o.get("ksa_join") and not o.get("ksa_bake_only"):    # (bake-only: the greebles' colour swatches)
            joins.setdefault(o["ksa_join"], []).append(o)

    def bake_joined(obj, mesh=None):
        mesh = bake(obj) if mesh is None else mesh
        for extra in joins.get(obj.name, []):
            em = bake(extra)
            em.transform(obj.matrix_world.inverted() @ extra.matrix_world)
            remap = []
            for m in em.materials:
                idx = next((i for i, mm in enumerate(mesh.materials) if mm == m), None)
                if idx is None:
                    mesh.materials.append(m)
                    idx = len(mesh.materials) - 1
                remap.append(idx)
            for poly in em.polygons:
                poly.material_index = remap[poly.material_index] if remap else 0
            bm = bmesh.new()
            bm.from_mesh(mesh)
            bm.from_mesh(em)
            bm.to_mesh(mesh)
            bm.free()
            bpy.data.meshes.remove(em)
            print(f"[export] {extra.name} joined into {obj.name}")
        return mesh

    def subpart(sid, mesh_fn):
        if sid not in subparts:
            mesh = mesh_fn()
            claim(bpy.data.meshes, mesh, sid)        # the game finds atlas meshes by name
            o = bpy.data.objects.new(sid, mesh)
            atlas.objects.link(o)
            subparts[sid] = o
        return subparts[sid]

    def prefab(pid):
        c = bpy.data.collections.get(pid) or bpy.data.collections.new(pid)
        if c.name not in scene.collection.children:
            scene.collection.children.link(c)
        return c

    def place(obj_name, data, matrix, coll, display=None, size=None):
        o = bpy.data.objects.new(obj_name, data)
        if data is None:
            o.empty_display_type = display or 'PLAIN_AXES'
            o.empty_display_size = size or 1.0
        coll.objects.link(o)
        o.matrix_world = matrix
        return o

    # An "Array" geometry-nodes modifier that leaves its copies as instances (Realize Instances off, as the
    # booster's outer engine ring) is placements, not geometry: each copy goes in as its own placement of
    # the object's subpart (the shape without the array), so e.g. ClusterWiring sees 33 engines.
    dg = bpy.context.evaluated_depsgraph_get()
    instances_of = {}
    for inst in dg.object_instances:
        if inst.is_instance and inst.parent is not None:
            instances_of.setdefault(inst.parent.original.name, []).append(inst.matrix_world.copy())

    def arrays(obj):
        return [m for m in obj.modifiers if m.type == 'NODES' and m.node_group is not None
                and m.node_group.name == "Array" and m.show_viewport]

    roots = [o for o in scene.objects if "ksa_part" in o]
    doors_out.clear()
    root_of = {}
    for root in roots:
        pc = prefab(root["ksa_part"])
        root_of[root["ksa_part"]] = root
        to_part = unit(root.matrix_world).inverted()
        made = {}
        # a snapshot: the loop links new objects into other collections, which can invalidate a live
        # all_objects iterator (it crashed Blender once the lofts were added)
        for o in list(root.users_collection[0].all_objects):
            if o is root or o.get("ksa_copy") or o.get("ksa_join") or o.type not in ('MESH', 'EMPTY') or "ksa_flap" in o:
                continue
            world = to_part @ o.matrix_world
            if o.type == 'EMPTY' and o.get("ksa_door"):
                # A door's hinge (payload_bay.py): KSAStarbase.dll swings the door's subparts about it. Written to
                # KSAStarship_Doors.json in the part root's frame; Bundle turns it into mod/KSAStarshipDoors.toml.
                axis = (world.to_3x3() @ Vector((1.0, 0.0, 0.0))).normalized() * float(o.get("ksa_door_sense", 1.0))
                doors_out.append({
                    "part": root["ksa_part"], "name": o["ksa_door"], "group": o.get("ksa_door_group", ""),
                    "subparts": [s.strip() for s in o["ksa_door_subparts"].split(",") if s.strip()],
                    "pivot": [round(c, 5) for c in world.translation], "axis": [round(c, 6) for c in axis],
                    "open": float(o.get("ksa_door_open_deg", 90.0)), "rate": float(o.get("ksa_door_rate_dps", 5.0))})
                continue
            if is_marker(o.name) and o.type == 'EMPTY' and o.get("ksa_on_subpart") and o.parent is not None \
                    and o.parent.type == 'MESH':
                # A marker that rides a subpart (a payload-bay door's box colliders): it goes in the atlas under that
                # subpart, as the flaps' boxes do, so the game moves it with the subpart. Its frame is the subpart
                # mesh's own (the frame its placement carries). Taken from the parent link, not matrix_world: a hidden
                # object is not re-evaluated, so its matrix_world goes stale when its door is swung (pose_doors).
                host = o.parent
                hsid = sid_of.get(host.data, host.data.name)
                atlas_obj = subpart(hsid, lambda host=host: bake_joined(host))
                marker = place(base(o.name), None, o.matrix_parent_inverse @ o.matrix_basis, atlas,
                               o.empty_display_type, o.empty_display_size)
                marker.parent = atlas_obj
                continue
            if is_marker(o.name):
                data = bake(o) if o.type == 'MESH' else None        # a hull collider is a mesh
                made[o] = place(base(o.name), data, world, pc,
                                o.empty_display_type if o.type == 'EMPTY' else None,
                                o.empty_display_size if o.type == 'EMPTY' else None)
            elif o.type == 'MESH':
                sid = sid_of.get(o.data, o.data.name)
                copies = instances_of.get(o.name) if arrays(o) else None
                if copies:
                    mods = arrays(o)
                    for m in mods:
                        m.show_viewport = False
                    try:
                        data = subpart(sid, lambda: bake_joined(o)).data
                    finally:
                        for m in mods:
                            m.show_viewport = True
                    for mw in copies:
                        place(sid, data, to_part @ mw, pc)
                    print(f"[export] {o.name}: {len(copies)} arrayed placements of {sid}")
                    continue
                made[o] = place(sid, subpart(sid, lambda: bake_joined(o)).data, world, pc)
        for o, e in made.items():                                    # a _pivot rides its engine
            if o.parent in made:
                w = e.matrix_world.copy()
                e.parent = made[o.parent]
                e.matrix_world = w

    # The heat shield goes in as a subpart of the part it covers: the baked shell (heat_shield_bake.py:
    # "Heat shield bake (<part>)", the tiles and mortar baked onto a light mesh with its own texture
    # set), not the full tile geometry. Its view mesh is a speck: the editor picks the part by its shell.
    shield = {}
    for key, part in (("Body", "Body"), ("Nose", "Nose"), ("Flap aft", "FlapAft"), ("Flap forward", "FlapForward")):
        baked_shell = bpy.data.objects.get(f"Heat shield bake ({part})")
        if baked_shell is not None:
            # Body/Nose: ship frame; flaps: the flap's own frame. The flap shrouds join their part's shell
            shield[key] = bake_joined(baked_shell, baked_shell.data.copy())

    def shield_subpart(sid, mesh, pc):
        atlas_obj = subpart(sid, lambda: mesh)
        if sid + "_VM" not in atlas.objects:
            vm = bpy.data.meshes.new(sid + "_VM")
            vm.from_pydata([(0, 0, 0), (0.001, 0, 0), (0, 0.001, 0)], [], [(0, 1, 2)])
            atlas.objects.link(bpy.data.objects.new(sid + "_VM", vm))
        place(sid, atlas_obj.data, Matrix.Identity(4), pc)

    for pid, root in root_of.items():
        key = "Body" if pid.endswith("BodyA") else "Nose" if pid.endswith("NoseA") else None
        if key in shield:
            shield[key].transform(unit(root.matrix_world).inverted())         # ship -> part frame
            shield_subpart(f"{STEM}_Subpart_HeatShield{key}", shield[key], prefab(pid))

    # A variant of a part (its root's ksa_variant_of names that part: the payload-bay nose, payload_bay.py) is built in
    # that part's frame, beside the ship: it gets the same heat shield here and the same flap hard points below.
    variants = {}
    for pid, root in root_of.items():
        of = root.get("ksa_variant_of")
        if not of:
            continue
        if of not in root_of:
            problems.append(f"{pid}: ksa_variant_of names {of}, which is no part in the .blend")
            continue
        variants.setdefault(of, []).append(pid)
    for of, pids in variants.items():
        for o in list(prefab(of).objects):
            if o.type == 'MESH' and sid_of.get(o.data, o.data.name).startswith(f"{STEM}_Subpart_HeatShield"):
                for pid in pids:
                    place(o.name, o.data, o.matrix_world.copy(), prefab(pid))

    flaps = {}
    body = next(r for r in roots if r["ksa_part"].endswith("BodyA"))
    mirror = unit(body.matrix_world) @ Matrix.Diagonal((1.0, 1.0, -1.0, 1.0)) @ unit(body.matrix_world).inverted()
    for mount in [o for o in scene.objects if o.get("ksa_flap") and o.type == 'EMPTY']:
        kind = mount["ksa_flap"]
        flap = next(o for o in mount.children if o.get("ksa_flap") and o.type == 'MESH')
        hull_pid = mount["ksa_hull"]
        to_hull = unit(root_of[hull_pid].matrix_world).inverted()
        part = {"Port": unit(mount.matrix_world) @ flap_fit.MATE}
        part["Starboard"] = mirror @ part["Port"] @ flap_fit.MIRROR_PART
        mesh = bake(flap, without=('MIRROR',))
        mesh.transform(part["Port"].inverted() @ flap.matrix_world)            # port part frame
        flat = mesh.copy()                                                     # measured hinge-flat
        flat.transform(flap_fit.FLAT.inverted())
        flat.calc_loop_triangles()
        v = np.array([x.co[:] for x in flat.vertices])
        tris = np.array([[flat.loops[i].vertex_index for i in t.loops] for t in flat.loop_triangles])
        m = flap_fit.measure(v, tris)
        bpy.data.meshes.remove(flat)
        m["hinge_ship_x"] = round(mount.matrix_world.translation.x, 4)
        flaps[kind] = m
        hs = shield.get(flap.name)                                             # flap's own frame
        if hs is not None:
            hs.transform(part["Port"].inverted() @ flap.matrix_world)          # port part frame
        for side in ("Port", "Starboard"):
            if hs is not None:
                hs_side = hs if side == "Port" else hs.copy()
                if side == "Starboard":
                    hs_side.transform(flap_fit.MIRROR_PART)
                    hs_side.flip_normals()
                shield_subpart(f"{STEM}_Subpart_HeatShieldFlap{kind}{side}", hs_side, prefab(f"{P}Flap{kind}{side}A"))
            sid = f"{STEM}_Subpart_Flap{kind}{side}"
            if side == "Port":
                side_mesh = mesh
            else:
                side_mesh = mesh.copy()
                side_mesh.transform(flap_fit.MIRROR_PART)
                side_mesh.flip_normals()
                starboard = bpy.data.materials.get(f"{STEM}_Flap{kind}Starboard")
                if starboard is not None:
                    side_mesh.materials.clear()
                    side_mesh.materials.append(starboard)
            atlas_obj = subpart(sid, lambda: side_mesh)
            box = place(f"_ColPrim_BoxFlap{kind}{side}", None, flap_fit.box_matrix(m, side), atlas, 'CUBE', 1.0)
            box.parent = atlas_obj
            pc = prefab(f"{P}Flap{kind}{side}A")
            place(sid, atlas_obj.data, Matrix.Identity(4), pc)
            size = Matrix.Diagonal((flap_fit.HARDPOINT_SCALE,) * 3 + (1.0,))
            place("_connectorRoot", None, size, pc, 'ARROWS', 1.0)
            for pid in [hull_pid] + variants.get(hull_pid, []):
                place(f"_connectorFlap{kind}{side}", None, to_hull @ part[side] @ flap_fit.MATE.inverted() @ size,
                      prefab(pid), 'ARROWS', 1.0)
    return flaps


doors_out = []      # the doors' hinges, filled by compile_layout
flaps = compile_layout()
with open(os.path.join(out_dir, STEM + "_Doors.json"), "w", encoding="utf-8") as f:
    json.dump({"frame": "part root, Blender axes", "doors": doors_out}, f, indent=2, sort_keys=True)
    f.write("\n")
print(f"[export] {len(doors_out)} doors written to {STEM}_Doors.json")
with open(os.path.join(out_dir, STEM + "_Flaps.json"), "w", encoding="utf-8") as f:
    json.dump(flaps, f, indent=2, sort_keys=True)
    f.write("\n")
for kind, m in flaps.items():
    print(f"[export] flap {kind}: {m['area_m2']} m2, {m['mass_kg']} kg, mounted at ship x {m['hinge_ship_x']}")

collections = sorted((c for c in bpy.data.collections
                      if c.name == ATLAS or c.name.startswith(STEM + "_Prefab_")), key=lambda c: c.name)
atlas_shapes = set()

# Bake: most shapes are built by modifiers (geometry nodes), and the glTF exporter names a mesh made
# by geometry nodes "Mesh". So every modified object gets its evaluated shape as a plain mesh under
# its own mesh's name; prefab objects that show an atlas subpart share that subpart's bake. Driven
# transforms (flap boxes, aft hard points) are fixed where they are first: their drivers read
# modifier inputs. None of this is saved.
exported = [o for c in collections for o in c.all_objects]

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
            if base(o.name).startswith("Raptor") or key.startswith("Raptor"):
                flipped = turn_out_inward_pieces(mesh)
                print(f"[export] {base(o.name)}: turned {flipped} inward-wound piece(s) outward")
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
