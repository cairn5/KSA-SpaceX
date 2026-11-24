"""Render the assembled ship from model/source to preview.png, to eyeball the geometry without the
game: nose, 30 m tank, skirt with its six engines, and four flaps seated as the editor would (root
on their hard points, leaning to the leeward -Z side; the belly, tiled, is +Z).
Run: python tools/preview.py"""
import json, math, os, struct
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.join(HERE, "model", "source")
R = 4.5


def load(path):
    b = open(path, "rb").read()
    jl = struct.unpack("<I", b[12:16])[0]
    j = json.loads(b[20:20 + jl])
    blob = b[20 + jl + 8:]

    def acc(i):
        a = j["accessors"][i]; v = j["bufferViews"][a["bufferView"]]
        dt = {5126: np.float32, 5123: np.uint16, 5125: np.uint32}[a["componentType"]]
        n = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[a["type"]]
        arr = np.frombuffer(blob, dt, a["count"] * n, v.get("byteOffset", 0) + a.get("byteOffset", 0))
        return arr.reshape(a["count"], n) if n > 1 else arr

    out = {}
    for m in j["meshes"]:
        p = m["primitives"][0]
        out[m["name"]] = (acc(p["attributes"]["POSITION"]).astype(float), acc(p["indices"]).reshape(-1, 3),
                          acc(p["attributes"]["TEXCOORD_0"]) if "TEXCOORD_0" in p["attributes"] else None)
    return out, j


def sub(name):
    return f"KSAStarship_Subpart_{name}"


def quat_matrix(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def prefab_subparts(part, pos):
    """Every subpart a prefab places (mesh nodes not starting with "_"), moved to `pos`."""
    _, j = load(os.path.join(SRC, f"KSAStarship_Prefab_{part}.glb"))
    out = []
    for n in j["nodes"]:
        if "mesh" in n and not n["name"].startswith("_"):
            t = np.array(n.get("translation", [0, 0, 0]), float)
            rot = quat_matrix(n.get("rotation", [0, 0, 0, 1]))
            out.append((j["meshes"][n["mesh"]]["name"], pos + t, rot))
    return out, j


meshes, _ = load(os.path.join(SRC, "KSAStarship_MeshAtlas.glb"))
I = np.eye(3)
# (subpart, part position, part rotation: columns are the part's axes in the ship frame)
body, body_j = prefab_subparts("BodyA", np.zeros(3))
body_top = next(n["translation"][0] for n in body_j["nodes"] if n["name"] == "_connectorTop")
body_base = next(n["translation"][0] for n in body_j["nodes"] if n["name"] == "_connectorBottom")
nose, _ = prefab_subparts("NoseA", np.array([body_top, 0, 0]))
place = body + nose
for n in body_j["nodes"]:
    if n["name"].startswith(("_connectorSea", "_connectorVac")):
        place.append((sub("RaptorSea" if "Sea" in n["name"] else "RaptorVac"), np.array(n["translation"]), I))


def hard_point_flaps(prefab_json, offset):
    """Flaps seated on a hull prefab's hard points as the editor mates them: the flap's
    _connectorRoot (identity, at its origin) takes the hard point's frame turned half a turn about
    the hard point's own Z (VehicleEditor.ComputeMatedConnectorRotation)."""
    out = []
    for n in prefab_json["nodes"]:
        name = n["name"]
        if name.startswith("_connectorFlap"):
            c = quat_matrix(n.get("rotation", [0, 0, 0, 1]))
            mated = c @ np.diag([-1.0, -1.0, 1.0])
            out.append((sub(name.removeprefix("_connector")), offset + np.array(n["translation"]), mated))
    return out


_, nose_j = load(os.path.join(SRC, "KSAStarship_Prefab_NoseA.glb"))
place += hard_point_flaps(body_j, np.zeros(3)) + hard_point_flaps(nose_j, np.array([body_top, 0, 0]))


def view(toward, up_hint=np.array([1.0, 0, 0])):
    t = np.array(toward, float); t /= np.linalg.norm(t)
    up = up_hint - (up_hint @ t) * t; up /= np.linalg.norm(up)
    return np.cross(up, t), up, t


VIEWS = [("belly, tiles (from +Z)",) + view([0, 0, 1]),
         ("flap line (from +Y, starboard)",) + view([0, 1, 0]),
         ("oblique, from below",) + view([-0.35, 0.55, 0.75]),
         ("from below, back (-Z) up",) + view([-1, 0, 0], np.array([0, 0, -1.0]))]

light = np.array([0.45, 0.35, 0.6]); light /= np.linalg.norm(light)
tris = []
for name, pos, rot in place:
    p, tri, uv = meshes[name]
    P = (p @ rot.T + pos)[tri]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
    u = uv[tri][:, :, 0].mean(axis=1)
    base = np.where(u[:, None] < 1 / 3, [0.78, 0.80, 0.83], np.where(u[:, None] < 2 / 3, [0.10, 0.10, 0.11], [0.40, 0.37, 0.34]))
    tris.append((P, n, base))

fig, axes = plt.subplots(1, 4, figsize=(17, 9), gridspec_kw={"width_ratios": [1, 1, 1.3, 1.1]})
for ax, (title, right, up, toward) in zip(axes, VIEWS):
    polys, colours, depth = [], [], []
    key = 0.6 * toward + 0.4 * light; key /= np.linalg.norm(key)
    for P, n, base in tris:
        facing = n @ toward > 0
        shade = 0.30 + 0.70 * np.clip(n @ key, 0, 1)
        polys.append(np.stack([P @ right, P @ up], axis=-1)[facing])
        colours.append(np.clip(base * shade[:, None], 0, 1)[facing])
        depth.append((P @ toward).mean(axis=1)[facing])
    polys = np.concatenate(polys); colours = np.concatenate(colours); depth = np.concatenate(depth)
    order = np.argsort(depth)
    ax.add_collection(PolyCollection(polys[order], facecolors=colours[order], edgecolors=colours[order], linewidths=0.2))
    ax.autoscale(); ax.set_aspect("equal"); ax.set_title(title); ax.set_axis_off()
out = os.path.join(HERE, "preview.png")
fig.tight_layout(); fig.savefig(out, dpi=100)
print(out)
