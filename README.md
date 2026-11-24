# KSAStarship

A simple 9 m Starship for testing AdvancedFlightComputer in Kitten Space Agency: parts only, no DLL.

| Part | Size | What it is |
|---|---|---|
| Starship Nose | 9 m × 17 m ogive | about 16 t; the flight computer (the stock large probe core's control, avionics and power, with a 10 MJ battery, about ten days); methalox header tank (about 14 t); forward RCS |
| Starship Body | 9 m × 33 m | one barrel to the base: 28 m methalox tank (steel 304L, 4 mm, true 4.5 m radius, about 1,400 t), and below it the 6 m skirt with the thrust puck and six internal engine mounts up inside; aft RCS |
| Starship Stretch Tank 10 m | 9 m | optional, between nose and body |
| Raptor | 1.3 m exit | Raptor 2 size; methalox 3.6, 300 bar, AR 34, gimbals 15° at 20°/s, 40 % min throttle |
| Raptor Vacuum | 2.3 m exit | Raptor 2 size; as above with AR 90, fixed |
| Starship Aft Flap (Port / Starboard) | 10 → 6 m chord, 4.8 m span, 38 m² | flown by KSAero with its 10 m flap's travel and rate |
| Starship Forward Flap (Port / Starboard) | 7 → 2.6 m chord, 3.8 m span, 18 m² | flown by KSAero with its 7 m flap's travel and rate |

With the nose the ship is 50 m. The engines hang from the puck inside the skirt: the RVac bells
end just above the base and the Raptors sit higher. Each engine is its own part with its own engine
controller, so each lights, throttles and shuts down separately.

**Belly is +Z.** KSA's helm frame (the control part's, here the nose's) is aerospace-style: X
forward, Y right, Z down. The navball draws helm −Z at its top. So the tiled belly is +Z, and flown
belly-down the navball shows sky up. AFC's orbital entry also takes a craft's own belly as +Z
(BELLY AXIS 0). With the belly down and the nose forward, starboard is +Y and port −Y.

The engine layout is symmetric about the ship's mirror plane, the one through the belly (+Z, tiles)
and the back (−Z). One RVac sits on the back centreline and two either side of the belly. The
sea-level engines are the other way round, staggered between them. The mounts are the
`_connectorSea*` / `_connectorVac*` empties in the Body prefab.

**RCS** is integrated as on the real ship: gas thrusters on the main propellant, flush in the skin,
with no separate RCS system.
- **Clusters.** There are three in the nose (9 m up it) and three in the body (2.5 m above the
  base): one on the back centreline and two on the belly side. They're symmetric about the mirror
  plane and clear of the flaps when they tuck.
- **Ports.** Each cluster is a low housing set into the skin, tiled or steel to match it, with four
  flush ports: one firing out from the hull, two round it (roll), one along the ship.
- **Hot gas.** Each port is a methalox combustor burning methane and LOX at 3.6, the Raptors' mix,
  so every tank keeps its ratio. SpaceX planned hot-gas thrusters; the flown ships use cold gas on
  tank gas.
  - Each runs at 6 bar (about tank pressure) through a 0.35 m exit at area ratio 6: about 16 kN /
    293 s in vacuum and 6.3 kN at sea level, 6.0 kg/s, exiting at 15 kPa.
  - The first version was a methane-only gas thruster (KSA's `ThermalCH4` at 700 K). On the first
    entry flights it pushed 6–15 t through the RCS and stripped the methane out of both tanks,
    leaving only LOX, so nothing was left for the landing burn.
- **Plume.** KSA draws a vacuum plume out to the drawn exit radius × (exit pressure / 1e-4 Pa)^(1/2γ).
  So the ports exit at 15 kPa and draw their plume from a 0.03 m exit, as stock RCS blocks do (the
  RD-4 draws 0.071 m from 0.4 m). That gives a ~41 m spread, close to the RD-4's ~31 m, in the
  stock `RCS` flame. An earlier version (52 kPa, drawn at 0.25 m) filled the sky.
- **Feed.** The thrusters run on the main tank, crossfed through the BulkFluid connectors: the
  body's from its main tank and then, through its top connector, the header; the nose's only through
  its bottom connector, so the body's main tank is the nearest tank they reach. KSA drains nearest
  first, so the main tank goes first and the header, kept for the landing burn, last. Fed from the
  header first, the forward RCS spent the landing propellant and ran dry with the main tank full.
- **Wiring.** `tools/Bundle` writes `mod/KSAStarshipRcsWiring.xml` from the converter's output,
  wiring every `KSAStarship_Subpart_RcsThruster` a prefab places. Ports added or removed in Blender
  are picked up on the next bundle; a new part with ports needs its feeds in `RcsWiring.FeedsOf`.

**Propellant** is one methalox system at 3.6, set per vehicle in the editor as for stock tanks.
- **Shared tanks.** The body's main tank and the nose's header tank both serve the Engine and
  Thruster roles.
- **Headers feed the engines.** The header connects down to the engines through the nose's bottom
  connector, as the real headers feed the landing burn.
- **One mixed fill.** LOX and methane share each tank: KSA stores a bipropellant as one mixed fill,
  so mass is spread evenly along the tank. On the real ship the heavy LOX tank is aft.

**Flaps** look like the real ship's: trailing edge square to the hull, outer edge parallel to it,
leading edge swept back from the root, thickest at the root, tiles on the windward face, and a hinge
fairing along the root.
- **Mirror pairs.** A real port flap mirrors the starboard one, and a KSAero flap always leans the
  same way in its own frame, so each comes as a port and a starboard part.
- **Moved by KSAero.** `mod/KSAeroSurfaces.xml` declares the four flap subparts as flaps. KSAero reads
  it from this mod's folder once every mod has loaded, then poses the flaps and hands them to AFC's
  aero controller. KSAero itself names none of KSAStarship's parts, and without KSAero the flaps are
  fixed plates.
- **Flying shape.** Each flap flies as its collider box: a rectangle from the hinge to the tip with
  the planform's area, centred on its centroid along the hinge, and turned like KSAero's own flaps.
- **Checks.** `tools/Bundle -- check` checks the surfaces file against the parts. Every flap subpart
  must be listed, and each listed box must lie as its entry says KSAero will hinge it. KSAero.Tests
  reads this file when KSAStarship is checked out beside it, and meshes the boxes with stock aero.
  On a 9 m hull stock keeps about 59 % of the aft flap and 83 % of the forward one; KSAero's 10 m
  flap keeps 46 %.

**Hard points.** Each flap attaches only at its own place, like an engine on its mount. Drag it
onto its hard point and it snaps into position, leaning leeward with its leading edge forward:
- **Aft pair:** on the body, `_connectorFlapAftPort` and `_connectorFlapAftStarboard`, with the
  trailing edges just above the base.
- **Forward pair:** on the nose, `_connectorFlapForwardPort` and `_connectorFlapForwardStarboard`.
- **Sides:** port is the left (−Y) and starboard the right (+Y), with the ship belly (tiles, +Z) down
  and nose forward.

The flap's `_connectorRoot` is a plain stack connector at its hinge, facing into the hull. Mating
turns the flap to the hard point's frame turned half a turn about the hard point's Z, so each hard
point faces out of the hull (X), towards the belly (Y) and along the hinge (Z: aft for port, forward
for starboard).

There's no symmetry group, because symmetry would mirror a port flap onto the starboard point.
`tools/Bundle -- check` seats each flap on its hard point in KSA's maths and checks the result.

`python tools/engine_estimate.py` estimates the engines from KSA's own reaction tables. It gives
the Raptor about 2.07 MN / 325 s at sea level, and the RVac 2.71 MN / 361 s in vacuum. The game's
numbers are the ones to trust.

![preview](preview.png)

## Layout

```
model/KSAStarship.blend  the source model (edit this)
model/source/            .glb exported from the .blend by tools/Bundle, + the texture .png (edit these)
model/make_model.py      the procedural model the .blend started from (retired; --force to run)
tools/blender/           setup_blend.py (glb -> .blend, once), export_glb.py (.blend -> glb)
tools/Bundle/            exports the .blend, runs KSA's own part converter -> mod/KSAStarshipAssets.xml, Meshes, Textures
tools/engine_estimate.py thrust/Isp estimate from KSA's reaction tables
tools/preview.py         renders preview.png from model/source
mod/                     the mod folder the game loads
  KSAStarshipAssets.xml    generated, don't edit
  KSAStarshipGameData.xml  by hand: tanks, engines, gimbals, RCS, masses, connectors
  KSAStarshipRcsWiring.xml generated by tools/Bundle: each RCS port's propellant feed
  KSAeroSurfaces.xml       by hand: the flaps, for KSAero to move (not in mod.toml)
```

## Build

```powershell
dotnet run --project tools/Bundle   # model/KSAStarship.blend -> model/source -> mod/  (--no-blend: skip the export)
dotnet run --project tools/Bundle -- check   # parse mod XML with the game's serializer; lists anything it would drop
```

**Saved craft and saves after a part change.** The game keeps a craft's links (which connector each
part hangs from) but stores every part's pose. So when mounts or hard points move, re-seat the parts
as the editor's stack mating would, with the same links. The same command takes a `vehicle.xml` or a
save's `universe.xml`. Back them up first; the game must not be running.

```powershell
dotnet run --project tools/Bundle -- fit "<path>\vehicle.xml"
dotnet run --project tools/Bundle -- entry "<path>\universe.xml" 60
```

`entry` turns a save's vehicle belly first into the air at that angle of attack, wings level, as AFC's
orbital entry flies it: the air arrives from cos(aoa)·x + sin(aoa)·z, belly +Z. It writes both the
physics-frame and the analytic attitude, and zeroes the body rates. `fit` first checks its
conventions against a pose the editor saved (`selfcheck`).

Install: copy `mod` to `<profile>\mods\KSAStarship` and add it to that profile's `manifest.toml`:

```toml
[[mods]]
id = "KSAStarship"
enabled = true
```

## Editing in Blender

Open `model/KSAStarship.blend` (Blender 4.2 or later; built with 5.3). Edit, **save**, then run
`dotnet run --project tools/Bundle`: it runs Blender headless on the saved file to write
`model/source/*.glb` (`tools/blender/export_glb.py`), then converts them. Don't export by hand. Bundle
finds Blender under Program Files, or set `BLENDER` to `blender.exe`.

The converter is the game's own (`KSA.GlbImport.PartAssetBundler`, the GlbToXmlUtility that
writes stock `*Assets.xml`). It reads names, so keep them.

**Axes.** KSA's stack axis is X (top at +X, engines fire toward −X), and the ship lies along Blender's
X. glTF is Y-up, so in Blender the belly (part +Z) faces −Y: Front view (numpad 1) looks at the
tiles, and the back (part −Z) faces +Y.

**Collections.** Each `KSAStarship_*` collection is one .glb of the same name:
- **`KSAStarship_MeshAtlas`** holds the shapes: one object per subpart, at the origin, transforms
  applied. The object name is the subpart id, and subpart ids must not end in a digit.
- **`KSAStarship_Prefab_<Part>A`** is one part (the name is the part id). Its subpart objects place
  subparts and **share the atlas's mesh data**, so editing a shape in a prefab edits it everywhere.
  A new subpart instance is Alt+D of one, or any object given an atlas mesh in Object Data. The
  export names each by its mesh data.
- **Ship preview (not exported)** is the whole ship, each part on its parent's connector as the
  editor mates them (collection instances). It is the one shown; tick a part collection's eye to see
  and edit it, and use local view (numpad /) to work on one object. The preview updates as you edit.

Blender can't give two objects one name, so a second `_connectorTop` shows as `_connectorTop.001`.
That's fine: the export drops `.001` suffixes from connectors, colliders, pivots and atlas objects.

**View meshes.** The export makes each subpart's `<id>_VM` view mesh, a copy of its shape: the
editor raycasts it to pick a part and to seat a surface-attached part on it. For a simpler view mesh,
add an object named `<id>_VM` to the atlas, and that one is used.

**Markers** in a prefab are empties, named by prefix:
- `_connector…` are attach points. They face local +X in glTF, and their uniform scale is the size
  (9 for the stack, 1 for engine mounts, 0.5 for flap hard points).
- `_ColPrim_Cylinder` / `_Box` / `_Sphere` / `_Capsule` are colliders. A cylinder is diameter
  scale.X, height scale.Y, along glTF local Y (Blender local Z). Stock aero is built from colliders,
  so these are the shape that flies; the visible mesh is only looks.
- A `_ColPrim_Hull` mesh is a convex-hull collider. Keep it closed and in one material. The export
  names its mesh data after it.
- A `_pivot` empty parented to an engine's object makes that subpart gimbal about it.
- A `_Col…` empty parented to an **atlas** object is that subpart's own collider and moves with it.
  The flaps' `_ColPrim_Box…` boxes work this way: KSAero turns them about the hinge given in
  `mod/KSAeroSurfaces.xml`, and `check` tells you if one no longer lies on it.

**Modifiers** (bevel, mirror, subdivision) are applied on export, so they can stay live.

**Textures** are `model/source/KSAStarship_TextureAtlas_Diffuse/Normal/PBR.png` (PBR: R = AO,
G = roughness, B = metal). The .blend's preview material shows them (Material Preview shading), and
texture painting in Blender saves to them (Image › Save). Materials aren't exported: every subpart uses
the one atlas material. UVs are in regions: steel u 0–⅓, tiles ⅓–⅔, engine ⅔–1. The game reads PNG
directly. Stock ships KTX2 with mipmaps, so distant PNGs may shimmer.

After a build, read Bundle's warnings: unapplied transforms, flat shading on hulls, non-uniform
scales, bad hulls, and anything the export reports as a PROBLEM.

To rebuild the .blend from `model/source` (losing its edits):
`blender -b --factory-startup --python tools/blender/setup_blend.py -- . --force`.

New parts need entries in `KSAStarshipGameData.xml` too: mass, tanks, engines, connector
capabilities.
