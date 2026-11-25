# KSAStarship

A simple 9 m Starship for testing AdvancedFlightComputer in Kitten Space Agency: parts only, no DLL.

| Part | Size | What it is |
|---|---|---|
| Starship Nose | 9 m × 17.8 m, blunt | about 16 t; the flight computer (the stock large probe core's control, avionics and power, with a 10 MJ battery, about ten days); methalox header tank (about 14 t); forward RCS |
| Starship Body | 9 m × 33 m | one barrel to the base: 28 m methalox tank (steel 304L, 4 mm, true 4.5 m radius, about 1,400 t), and below it the 6 m skirt with the thrust puck and six internal engine mounts up inside; aft RCS |
| Starship Stretch Tank 10 m | 9 m | optional, between nose and body |
| Raptor | 1.3 m exit | Raptor 2 size; methalox 3.6, 300 bar, AR 34, gimbals 15° at 20°/s, 40 % min throttle |
| Raptor Vacuum | 2.3 m exit | Raptor 2 size; as above with AR 90, fixed |
| Starship Aft Flap (Port / Starboard) | 13 → 10 m chord, 4.8 m span, 55 m², 2.9 t | flown by KSAero with its 10 m flap's travel and rate |
| Starship Forward Flap (Port / Starboard) | 7.8 → 4.4 m chord, 3.8 m span, 23 m², 1.2 t | flown by KSAero with its 7 m flap's travel and rate |

With the nose the ship is 50 m. The nose and flaps follow a photo of a flown ship: the nose is
round-tipped and reaches full width 12 m below the tip, and the flaps run long down the hull (the
first version's were a shorter estimate, 10 → 6 m and 7 → 2.6 m). The flap masses keep the first
flaps' kg per m². The engines hang from the puck inside the skirt: the RVac bells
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
  For the first, shorter flaps on a 9 m hull, stock kept about 59 % of the aft flap and 83 % of
  the forward one (KSAero's 10 m flap keeps 46 %); the longer flaps haven't been measured yet.

**Hard points.** Each flap attaches only at its own place, like an engine on its mount. Drag it
onto its hard point and it snaps into position, leaning leeward with its leading edge forward:
- **Aft pair:** on the body, `_connectorFlapAftPort` and `_connectorFlapAftStarboard`, with the
  trailing edges just above the base.
- **Forward pair:** on the nose, `_connectorFlapForwardPort` and `_connectorFlapForwardStarboard`,
  7 m above the nose's base.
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
model/source/            .glb exported from the .blend by tools/Bundle (generated; the old atlas PNGs there are read by the converter but no longer used by the mod)
model/textures/          each part's texture set, KSAStarship_<set>_Diffuse/Normal/PBR.png (paint these)
model/make_model.py      the script the first model came from (retired; --force to run)
tools/blender/           setup_blend.py (glb -> .blend), build_procedural.py (the non-destructive remodel),
                         init_textures.py (fills missing texture sets), export_glb.py (.blend -> glb)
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
  subparts. Each shows its atlas subpart live (a "KSA Show Subpart" geometry-nodes modifier naming
  it) and shares its mesh data, which is what the export names it by. For another copy of a
  subpart, Alt+D one.
- **Profiles (not exported)** holds the profile curves (below).
- **Ship preview (not exported)** is the whole ship, each part on its parent's connector as the
  editor mates them (collection instances). It is the one shown; tick a collection's eye to see and
  edit it, and use local view (numpad /) to work on one object. Shapes update in the preview as you
  edit them. Moving a connector doesn't move the preview's parts: run `build_procedural.py`'s
  placement again, or move them by hand.

**The shapes are non-destructive** (`tools/blender/build_procedural.py` built them):
- **Nose, body, stretch tank, Raptors, RCS port**: a 2D profile curve each in *Profiles*, in the
  XY plane with X up the stack and Y the radius. The atlas object turns it about X ("KSA Revolve"
  geometry nodes; Steps is how many sides). Curved stretches are Bezier (the nose's blunt tip and
  shoulder, the bells), straight ones poly. Edit the curve (Tab, move points and handles) and the
  subpart follows. Each separate spline is a hard edge where it meets the next.
- **Flaps**: hand-modelled, one shape per pair, in the **Flap shapes (edit these)** scene (the scene
  menu, top right): `Flap Aft shape` and `Flap Forward shape`. Each is the **port** flap laid flat,
  its origin on the hinge: X along the hinge (leading edge +X), Y out along the span, Z leeward (up is
  the steel side; the down-facing side is tiled). Model it as you like (its Bevel modifier stays
  live). **Move the shape along X to move where that pair is mounted**: its X location is the hinge's
  X along the ship (body base −16.5, nose base +16.5, so the aft pair sits near −10.6 and the forward
  pair near 24.3). Leave its other location, rotation and scale alone. All four flap subparts show the
  shapes through "KSA Flap From Shape": folded 60° onto the hinge, where KSAero turns it, and
  **mirrored** for starboard, so the two sides always match, mounts included. UVs are unwrapped
  automatically (a seam where the up and down halves meet). From the shapes, every export puts both
  hard points of each pair where its shape sits, on the hull's surface and square to it (the nose's
  slope too), places each flap's KSAero box (span × mean chord, on the chordwise centroid), writes
  the measurements to `model/source/KSAStarship_Flaps.json` and the shapes as text to
  `tools/blender/flap_shapes.json` (which also seeds a rebuilt .blend). The flap masses in
  `KSAStarshipGameData.xml` are by hand: `tools/Bundle -- check` says if they no longer match the
  shapes (52 kg/m² of planform, at the planform's centroid) and what they should be, and if an aft
  flap's trailing edge hangs below the base. The ship preview's flaps follow the hard points the
  next time `build_procedural.py` runs (or the game, after a bundle).
- **RCS housings**: a box with a Bevel modifier on the top edges' bevel weights.
- **Nose hull collider** (`_ColPrim_Hull` in the Nose prefab): "KSA Hull From Shape", the convex hull
  of the nose subpart. It follows the nose, so the nose flies as it looks. It is hidden in the viewport
  (its wireframe otherwise shows over the nose); the monitor icon in the outliner shows it.
- **UVs**: "KSA Part UV", last on every subpart, gives it a layout of its own in its part's texture
  set, with nothing overlapping, and so paintable:
  - revolved parts: U round the axis, V along the profile (by length, a little gap between strips).
    The seam is on the port side, where tiles meet steel: the back is U 0–0.5, the belly 0.5–1.
  - flaps: leeward face U 0–0.5 and windward face 0.5–1 (chord across, span up, V 0–0.85), the four
    plate edges in a strip above, the hinge fairing and its caps along the top.
  - RCS housings and ports share the "Rcs" set: steel housing bottom left, tile housing bottom right,
    port across the top.
  The layouts follow the shapes: lengthen the body and its texture stretches with it. It also marks
  each face steel, tile or engine (for `init_textures.py`) and triangulates faces of more than four
  corners, which glTF tangents need.

Hard points and RCS clusters on the nose were placed on the nose's surface when it was built. They
don't follow the profile, so after reshaping the nose, move them or run the builder again.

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

**Modifiers** of any kind (geometry nodes, bevel, mirror) stay live: the export bakes each modified
object to a plain mesh under its own name (the glTF exporter would name a geometry-nodes mesh
"Mesh"), fixes driven transforms where they are, and doesn't save the .blend.

**Textures: one set per part.** Each part has its own Diffuse, Normal and PBR images (PBR: R = AO,
G = roughness, B = metal) in `model/textures`, named `KSAStarship_<set>_<kind>.png`, and its own
material in the game. The sets and their sizes are `TEXTURE_SETS` in `build_procedural.py`: Body and
Nose 2048, the stretch tank, each flap and each Raptor 1024, Rcs 512. In the .blend each set is a
material of the same name (`KSAStarship_Body`, ...) showing its images (Material Preview shading).
Paint them in Blender (Texture Paint, then Image › Save) or in Substance Painter on an exported mesh,
and save over the same PNGs. tools/Bundle writes one PbrMaterial per set (`tools/Bundle/TextureSets.cs`,
from `model/textures/KSAStarship_TextureSets.json`, which the export writes) and puts the images in the
mod as KTX2.

**KTX2.** The PNGs are the source; the mod gets `.ktx2` (`tools/Bundle/Ktx2Textures.cs`), made with
the game's own libraries: a full mip chain (box filtered; normal maps renormalised), Basis UASTC,
Zstandard. Beside each goes a `.toml` (KSA's texture manifest) that has the game transcode it on load
to the GPU formats stock parts ship in: BC7 for Diffuse and PBR (`scblockformatfamily = 6`), BC5 for
Normal (`5`, X and Y from R and G). Bundle re-encodes an image only when its PNG is newer, and reports
for each one what the game's loader makes of it and how close the decoded image is to the PNG.

A set with no images yet gets the plain look (steel, black tiles on a 1.5 m grid, engine metal, a flat
normal map) from `init_textures.py`. It leaves sets that are already there alone, since they may be
painted; `--force` redoes them all, `--only Body Nose` just those:

```powershell
blender -b model/KSAStarship.blend --python tools/blender/init_textures.py -- --only Body
```

A new set: add it to `TEXTURE_SETS`, run `build_procedural.py`, then `init_textures.py`.

In video memory a 2048 set is about 16 MB as BC7/BC5 with mips (64 MB as uncompressed RGBA), the
whole ship about 60 MB.

After a build, read Bundle's warnings: unapplied transforms, flat shading on hulls, non-uniform
scales, bad hulls, and anything the export reports as a PROBLEM.

To rebuild the .blend from the game's files (`model/source`, losing its edits), then remodel it
(the textures in `model/textures` are kept):

```powershell
blender -b --factory-startup --python tools/blender/setup_blend.py -- . --force
blender -b model/KSAStarship.blend --python tools/blender/build_procedural.py
```

The project is a git repository, so earlier versions of the .blend are in its history.

New parts need entries in `KSAStarshipGameData.xml` too: mass, tanks, engines, connector
capabilities.
