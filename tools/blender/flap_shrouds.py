"""Aero shrouds over the flap hinges: fixed fairings on the hull's leeward side, over each flap's root,
joined into the hull part's mesh for the game (like the trunking, tools/blender/trunking.py).

Run inside Blender with the ship open:
    ns = {}; exec(open(r"C:/Users/Oliver/Code/KSAStarship/tools/blender/flap_shrouds.py").read(), ns)
    ns["build"]()

Each shroud's outer surface is an arc round its flap's hinge (the flap mesh object's local X axis, the
hinge-flat frame of flap_fit.py: Y out along the span, Z leeward), filling the wedge between the
flap's leeward face and the hull. Its radius stays outside the flap root's swing, so the root turns
inside it through the fold; the plate itself passes through it (as through the real cover's slot).
The arc's edges run a few degrees into the plate and into the hull, so its seams hide; along the hinge
the radius tapers at both ends until the arc closes up where plate meets hull.

The port shroud is modelled from the port flap; a Mirror modifier across the ship's centre plane makes
the starboard one, its UVs in the next strip. Aft: under the Body root, joined into "Body shell"; forward:
under the Nose root, joined into "Nose shell" (ksa_join). Their UVs are strips of the Body / Nose texture
sets, beside the hull (whose U is squeezed to leave them free).
"""
import math

import bmesh
import bpy
import numpy as np
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

SHROUDS = {  # flap object: settings
    "Flap aft": dict(name="Flap shroud aft", root="Body", join="Body shell", material="KSAStarship_Body",
                     radius=0.80, end_radius=0.42, taper=1.6, set_length=33.0,
                     u0=0.845, width=0.016, pitch=0.018, hull_u=None),
    "Flap forward": dict(name="Flap shroud forward", root="Nose", join="Nose shell", material="KSAStarship_Nose",
                         radius=0.62, end_radius=0.30, taper=1.2, set_length=17.8,
                         u0=0.963, width=0.016, pitch=0.018, hull_u=0.96),
}
INTO_PLATE = math.radians(4.0)     # the arc starts this far inside the plate's leeward face
INTO_HULL = math.radians(8.0)      # and ends this far inside the hull
STATIONS = 72                      # along the hinge
ARC = 14                           # round the arc
HULL = ("Body shell", "Nose shell")


def _hull_bvh():
    dg = bpy.context.evaluated_depsgraph_get()
    verts, polys = [], []
    for n in HULL:
        o = bpy.data.objects[n]
        me = o.evaluated_get(dg).to_mesh()
        base = len(verts)
        verts += [o.matrix_world @ v.co for v in me.vertices]
        polys += [tuple(base + i for i in p.vertices) for p in me.polygons]
        o.evaluated_get(dg).to_mesh_clear()
    return BVHTree.FromPolygons(verts, polys)


def _inside_hull(bvh, p):
    """Whether world point p is inside the hull: closer to the ship's axis than the hull is there."""
    r = math.hypot(p.y, p.z)
    if r < 1e-6:
        return True
    d = Vector((0.0, p.y / r, p.z / r))
    hit = bvh.ray_cast(Vector((p.x, 0, 0)) + d * 30.0, -d, 30.0)[0]
    return hit is None or r < math.hypot(hit.y, hit.z)


def _profile(flap):
    """The flap's root along its hinge (x range of the mesh near the hinge) and the plate's leeward face (z)."""
    co = np.array([v.co[:] for v in flap.data.vertices])
    root = co[np.abs(co[:, 1]) < 0.35]
    return float(root[:, 0].min()), float(root[:, 0].max()), float(co[:, 2].max())


def _mesh(flap, cfg, bvh):
    x0, x1, z_top = _profile(flap)
    M = flap.matrix_world
    to_root = bpy.data.objects[cfg["root"]].matrix_world.inverted()
    bm = bmesh.new()
    uv = bm.loops.layers.uv.new("UVMap")
    rows = []
    for i in range(STATIONS + 1):
        x = x0 + (x1 - x0) * i / STATIONS
        e = min(x - x0, x1 - x) / cfg["taper"]
        e = 0.0 if e <= 0 else 1.0 if e >= 1 else e * e * (3 - 2 * e)
        R = cfg["end_radius"] + (cfg["radius"] - cfg["end_radius"]) * e
        a0 = math.asin(min(z_top / R, 1.0)) - INTO_PLATE              # into the plate's leeward face
        # where the circle meets the hull, searched round from the plate
        a1 = None
        for k in range(10, 181):
            a = math.radians(k)
            p = M @ Vector((x, R * math.cos(a), R * math.sin(a)))
            if _inside_hull(bvh, p):
                a1 = a + INTO_HULL
                break
        if a1 is None:
            a1 = math.radians(90.0)
        a1 = max(a1, a0 + 1e-3)
        ring = []
        for j in range(ARC + 1):
            a = a0 + (a1 - a0) * j / ARC
            ring.append((bm.verts.new(to_root @ (M @ Vector((x, R * math.cos(a), R * math.sin(a))))), j / ARC))
        rows.append((ring, (x - x0) / cfg["set_length"]))
    for (ra, va), (rb, vb) in zip(rows, rows[1:]):
        for j in range(ARC):
            f = bm.faces.new((ra[j][0], ra[j + 1][0], rb[j + 1][0], rb[j][0]))
            for loop, (uu, vv) in zip(f.loops, ((ra[j][1], va), (ra[j + 1][1], va), (rb[j + 1][1], vb), (rb[j][1], vb))):
                loop[uv].uv = (cfg["u0"] + cfg["width"] * uu, vv)
    # end caps: closed back to the hinge line (inside the plate and hull)
    for (ring, vv), x in ((rows[0], x0), (rows[-1], x1)):
        hinge = bm.verts.new(to_root @ (M @ Vector((x, 0.0, 0.0))))
        f = bm.faces.new([hinge] + [v for v, _ in ring])
        for loop in f.loops:
            loop[uv].uv = (cfg["u0"], vv)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    me = bpy.data.meshes.new(cfg["name"])
    bm.to_mesh(me); bm.free()
    me.materials.append(bpy.data.materials[cfg["material"]])
    for p in me.polygons:
        p.use_smooth = True
    return me


def build():
    bvh = _hull_bvh()
    body = bpy.data.objects["Body"]
    out = []
    for flap_name, cfg in SHROUDS.items():
        flap = bpy.data.objects[flap_name]
        root = bpy.data.objects[cfg["root"]]
        me = _mesh(flap, cfg, bvh)
        o = bpy.data.objects.get(cfg["name"])
        if o is None:
            o = bpy.data.objects.new(cfg["name"], me)
            root.users_collection[0].objects.link(o)
        else:
            old = o.data; o.data = me
            if old.users == 0:
                bpy.data.meshes.remove(old)
        me.name = cfg["name"]
        o.parent = root
        o.matrix_parent_inverse.identity(); o.matrix_basis.identity()     # vertices are in the root's frame
        o["ksa_join"] = cfg["join"]
        mir = next((m for m in o.modifiers if m.type == 'MIRROR'), None) or o.modifiers.new("Mirror (starboard)", 'MIRROR')
        mir.use_axis = (False, False, True); mir.mirror_object = body; mir.use_mirror_merge = False
        mir.offset_u = cfg["pitch"]
        if cfg["hull_u"] is not None:                       # leave the hull's texture strip free
            shell = bpy.data.objects[cfg["join"]]
            rev = shell.modifiers[0]
            for it in rev.node_group.interface.items_tree:
                if getattr(it, 'in_out', '') == 'INPUT' and it.name == "UV Scale":
                    getattr(rev.properties.inputs, it.identifier).value = (cfg["hull_u"], 1.0, 0.0)
        out.append((o.name, len(me.vertices)))
    return out
