# KSA-SpaceX: developer notes

The technical reference for the Starship parts, how they are built and how to build the mod from source.
For installing and playing, see the [README](../README.md).

## The Starship parts

| Part | Size | What it is |
|---|---|---|
| Starship Nose | 9 m × 17.8 m, blunt | about 16 t; the flight computer (the stock large probe core's control, avionics and power, with a 10 MJ battery, about ten days); methalox header tank (about 14 t); forward RCS |
| Starship Body | 9 m × 33 m | one barrel to the base: 28 m methalox tank (steel 304L, 4 mm, true 4.5 m radius, about 1,400 t), and below it the 6 m skirt with the thrust puck and six internal engine mounts up inside; aft RCS |
| Starship Stretch Tank 10 m | 9 m | optional, between nose and body |
| Raptor | 1.3 m exit | Raptor 3-like; methalox 3.6, 350 bar, AR 34, gimbals 15° at 20°/s, 40 % min throttle |
| Raptor Vacuum | 2.3 m exit | as above with the same throat (AR 106.4), fixed |
| Starship Aft Flap (Port / Starboard) | 13 → 10 m chord, 4.8 m span, 55 m², 2.9 t | flown by KSAero with its 10 m flap's travel and rate |
| Starship Forward Flap (Port / Starboard) | 7.8 → 4.4 m chord, 3.8 m span, 23 m², 1.2 t | flown by KSAero with its 7 m flap's travel and rate |

**Super Heavy (placeholder)**, first built by `tools/blender/super_heavy.py` into the .blend (the
"Super Heavy" collections, stacked under the ship). It has been modelled by hand since (the hot stage's
struts, the tank's forward dome, the skirt's flare, the chines): don't run the script again, it would
rebuild over that.

| Part | Size | What it is |
|---|---|---|
| Super Heavy Hot Stage Ring | 9 m × 1.8 m | vented ring, about 8 t; the decoupler the ship stands on (`_connectorTop`) |
| Super Heavy Tank | 9 m × 70 m | 68 m methalox tank (true radius, about 3,400 t), 70 t of structure, a flight computer (control, battery, avionics) so it flies alone after staging; three grid fin hard points `_connectorGridFinA`-`C` (one symmetry group; A starboard and B port are the lateral pair, C on the back), placed where the fins sit in the .blend; the catch pins (two sphere colliders) under A and B's root arms, so the tower's arms catch the booster under its lateral fins (`-- starbase` declares them beside the ship's) |
| Super Heavy Engines (33 Raptors) | 9 m × 4 m | aft skirt, 33 sea-level Raptors in one part: 3 centre + 10 inner gimbal (15° at 20°/s), 20 outer fixed (in the .blend the outer ring is an Array modifier on one engine; the export places each copy as its own engine); about 68 t; `_connectorBottom` at the skirt's foot is a decoupler, for the launch mount |
| Super Heavy Grid Fin | 3.25 m span | KSAero all-moving fin, 3 t: flies as a 3 × 2 m flat plate collider (GameData), the lattice (the "KSA Grid Fin" geometry nodes, `tools/blender/grid_fin.py`, Segments 20: about 61k triangles a fin) is only its look |

The tank and the skirt ("Booster engine bay") wear the ship's own steel: `tools/blender/booster_steel.py`
gave each a copy of the body's material with a texture set of its own (`BoosterTank` 4096, with a frost
map like the body's; `BoosterBay` 2048), baked by `bake_textures.py` and `frost_map.py`
(`build(set_name="BoosterTank")`), and laid their UVs out as the ship's revolved shells are. The skirt's
flare is a single sheet: `ksa_two_sided` on it has the export give it a back, as Blender draws it.

Each cluster Raptor is its own engine controller (`RaptorCentre1`-`3`, `RaptorInner01`-`10`,
`RaptorOuter01`-`20`), so each lights and shuts down on its own, as in Maximilian's Prisma engine bay.
The converter keys the 33 placements of `KSAStarship_Subpart_RaptorCluster` in its own order, so
`tools/Bundle/ClusterWiring.cs` writes the controllers, feeds and the inner 13's gimbals into the
assets from its output. The cluster engine is the Raptor's own profile at Bezier resolution 1 and 16
steps (about 2.3k triangles against the full engine's 36k); the whole booster is about 80k.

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
- **Layout.** 12 single thrusters, no pods; each is a 6 mm flush port, invisible in practice
  (`RCS thruster …` objects in the .blend, thrust along their local +X). `tools/rcs_check.py` holds
  the layout and checks it: full 6-DOF for a centre of mass anywhere from x = −8 to +10 m.
  - Stern, 4: on the base rim at the diagonals, nozzles aft and inward at 45°: forward thrust,
    pitch and yaw.
  - Roll, 6: a pair at each of x = 19.5, 13.9 and −4 m (the last just ahead of the aft flaps),
    one port 50° either side of the back centreline, each exhausting 45° toward the belly (5° off
    the hull, room for the nozzle). One alone rolls the ship and pushes it up; a pair together
    pushes it straight up, the way the Shuttle's canted jets translated.
  - Nose, 2: on the back either side of the centreline, nozzles up and forward: push down and back.
  - No ports in the forward flap shrouds: those fired forward into the entry flow from the tiles.
    Without them aft translation is about 18 kN (from 42), and up translation about 63 kN (from 33).
  - The old six pods of four ports are kept, unexported, in "Old RCS (not exported)".
  - It's off-axis by design, so it needs an allocator that solves for the whole wrench (AFC's
    `KsaRcsTorqueControl`); stock's per-axis RCS cross-couples on it.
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
the Raptor about 2.43 MN / 329 s at sea level, and the RVac 2.69 MN / 363 s in vacuum, both on one
754 kg/s throat. The RVac falls ~17 s short of the real ~380 s because KSA expands the exhaust at
the chamber's fixed gamma (no recombination in the nozzle); the mod doesn't fudge that. The game's
numbers are the ones to trust.

![preview](../preview.png)

## Building from source

Git holds only source: the .blend files, the scripts, the hand-written mod files and the craft. Everything
the export, the bakes and Bundle write is ignored (`.gitignore`): `model/source`, `model/textures`,
`mod/Meshes`, `mod/Textures`, `mod/*Assets.xml`, `mod/KSAStarshipRcsWiring.xml` and `mod/*.dll`.
`mod/KSAStarbaseTowers.toml` is written by Bundle too but stays tracked, since the tests compile it in.

From a fresh clone, with the game and Blender installed:

1. Bake the texture sets into `model/textures` (minutes of Cycles each):
   - ship, inside Blender with `model/KSAStarship.blend` open: `tools/blender/bake_textures.py` (the steel
     sets), `heat_shield_bake.py`, `frost_map.py`, then `init_textures.py` headless for any set still missing;
   - Starbase: `blender -b model/KSAStarbase.blend --factory-startup --python tools/blender/starbase/sb_textures.py --`.
2. `dotnet run --project tools/Bundle` and `dotnet run --project tools/Bundle -- starbase`.
3. `dotnet build src/KSAStarbase -c Release` (copies KSAStarbase.dll into `mod/`) and
   `dotnet run --project src/KSAStarbase.Tests`.

`mod/` is then the complete mod folder.

**CI** (`.github/workflows/ci.yml`) builds KSAStarbase.dll and tools/Bundle against KSA reference
assemblies from the private `ksarefs` B2 bucket (for `TestedGameVersion` in `src/KSAStarbase/Mod.cs`; secrets
`KSAREFS_ID` and `KSAREFS_KEY`), runs KSAStarbase.Tests and compiles the Python. The reference assemblies
cannot run, so the converter, `-- check` and `-- merge` run only on a machine with the game.

**Releases** are built on that machine: `./tools/release.ps1 -Version 0.1.0` builds HEAD in a clean worktree
(with this checkout's baked textures), runs the checks, packs `artifacts/release/KSA-SpaceX-0.1.0.zip` (one
`KSAStarship/` folder: the built `mod/` and `LICENSE`), tags `v0.1.0`, pushes the tag and creates a draft
GitHub release with the zip. `-NoPublish` stops after the zip. No game is launched and nothing is deployed.

## Layout

```
model/KSAStarship.blend  the source model (edit this)
model/source/            .glb exported from the .blend by tools/Bundle (generated; the old atlas PNGs there are read by the converter but no longer used by the mod)
model/textures/          each part's texture set, KSAStarship_<set>_Diffuse/Normal/PBR.png (Blender bakes; not in git)
model/make_model.py      the script the first model came from (retired; --force to run)
tools/blender/           export_glb.py (the in-place .blend -> KSA's layout -> glb), flap_fit.py (flap
                         measurements), init_textures.py (fills missing texture sets); legacy/ (retired)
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

Open `model/KSAStarship.blend` (Blender 4.2 or later; built with 5.3). **The ship is assembled in
place: edit what you see.** Save, then run `dotnet run --project tools/Bundle`: it runs Blender
headless on the saved file (`tools/blender/export_glb.py`), which compiles the ship into KSA's part
files, then converts them. Don't export by hand. Bundle finds Blender under Program Files, or set
`BLENDER` to `blender.exe`.

**Axes.** KSA's stack axis is X (top at +X, engines fire toward −X), and the ship lies along Blender's
X. The belly (part +Z) faces Blender −Y: Front view (numpad 1) looks at the tiles, the back faces +Y.
Port is −Z, starboard +Z.

### How the file is laid out

The outliner's **Ship** collection has one collection per part:

| Collection | Root empty | What's in it |
|---|---|---|
| Body | `Body` | shell, profile curve, RCS pods and ports, connectors, collider |
| Nose | `Nose` (on the body's `_connectorTop`) | shell, profile curve, RCS pods and ports, hull collider, bottom connector |
| Raptor sea level | `Raptor SL` (on `_connectorSeaA`) | engine, its profile, `_pivot`, collider, top connector |
| Raptor vacuum | `Raptor Vac` (on `_connectorVacA`) | engine, its profile, collider, top connector |
| Flaps aft / Flaps forward | `Flap aft mount` / `Flap forward mount` | the port flap (the starboard one is its mirror) |
| Copies (not exported) | | the other engines, linked to the first |

The **Stretch tank** sits beside the ship (it isn't on the stack).

- **A part's root empty is its origin** (where the game puts the part's frame). Roots are locked:
  move the **connector** a part hangs from instead, and the part follows (the nose follows
  `_connectorTop`, the engines their mounts), as the game's editor mates them.
- **Markers keep KSA's names**: `_connector…` attach points (they face local +X; their scale is the
  size: 9 stack, 1 engine mount), `_ColPrim_…` colliders (hidden: Alt+H shows them; stock aero is
  built from colliders, so they are the shape that flies), `_pivot` (an engine gimbals about it), the
  nose's `_ColPrim_Hull` (its convex hull, from the shell; hidden in the viewport, the monitor icon
  shows it). Blender writes a second `_connectorTop` as `_connectorTop.001`; the export drops the suffix.
- **Shapes are meshes named by their mesh data**: the data block `KSAStarship_Subpart_<id>` is the
  subpart the game loads; the object's name is just for you. Objects sharing one data block (linked
  duplicates, Alt+D) are one subpart placed several times, like the RCS pods.

### Editing shapes

- **Nose, body, stretch tank, Raptors, RCS port**: each shell is a profile curve turned about X
  ("KSA Revolve" geometry nodes; Steps is how many sides). Select the **profile** (it sits on its
  part: `Nose profile`, `Body profile`, …), Tab, and move points and handles; the shell follows.
  Curved stretches are Bezier, straight ones poly; each separate spline is a hard edge where it meets
  the next. The RCS port profile shapes all 24 ports.
- **RCS pods**: linked duplicates; edit one and they all change. Move or add one (Alt+D) where you
  like; the export takes them as placed.
- **Flaps**: one pair at a time, the port flap in place on the ship; the **Mirror modifier** shows the
  starboard flap, and the export makes that one from it.
  - **Mount**: `Flap aft mount` / `Flap forward mount` is the port hinge point. Grab it (G) and it
    slides over the hull, kept on the surface and square to it by its Shrinkwrap constraint (on the
    nose too). Both sides' hard points go where it is.
  - **Shape**: the flap mesh is parented to the mount. Its local axes are the flap laid flat: X along
    the hinge (leading edge +X), Y out along the span, Z leeward (up is the steel side, the
    down-facing side is tiled). Set the Transform Orientation to **Local** (or numpad / for local view
    and Shift+numpad 7 to look square onto it) and edit as you like; the Bevel modifier stays live.
    Move the flap object off its mount to set how it sits on the hinge (flush with the hull, say).
  - KSAero turns the flap about its hinge line (the mount's Z, through the mount), from 60° out from
    tucked as built.
  - Every export measures the flaps: KSAero's box (span × mean chord, on the chordwise centroid), the
    planform (`model/source/KSAStarship_Flaps.json`). The flap masses in `KSAStarshipGameData.xml` are
    by hand: `tools/Bundle -- check` says if they no longer match the flaps (52 kg/m² of planform, at
    the planform's centroid) and what they should be, and if an aft flap's trailing edge hangs below
    the base.
- **Modifiers** of any kind stay live: the export bakes each subpart to a plain mesh, in its own
  frame. A flap's Mirror modifier is left off (the starboard flap is the mirror, made separately).

**UVs**: "KSA Part UV", last on every shell and pod, gives each subpart a layout of its own in its
part's texture set, nothing overlapping, so it can be painted:
- revolved parts: U round the axis, V along the profile (by length, a little gap between strips). The
  seam is on the port side, where tiles meet steel: the back is U 0–0.5, the belly 0.5–1.
- flaps ("KSA Flap UV"): unwrapped and packed, with a seam where the up- and down-facing halves meet.
- RCS pods and ports share the "Rcs" set: steel pod bottom left, tile pod bottom right, port across
  the top.
The layouts follow the shapes: lengthen the body and its texture stretches with it. It also marks each
face steel, tile or engine (for `init_textures.py`) and triangulates faces of more than four corners,
which glTF tangents need.

**View meshes.** The export makes each subpart's `<id>_VM` view mesh, a copy of its shape: the editor
raycasts it to pick a part and to seat a surface-attached part on it.

### Textures: one set per part

Each part has its own Diffuse, Normal and PBR images (PBR: R = AO, G = roughness, B = metal) in
`model/textures`, named `KSAStarship_<set>_<kind>.png`, and its own material in the game: Body and Nose
2048, the stretch tank, each flap and each Raptor 1024, Rcs 512. In the .blend each set is a material
of the same name (`KSAStarship_Body`, …) showing its images (Material Preview shading). Paint them in
Blender (Texture Paint, then Image › Save) or in Substance Painter on an exported mesh, and save over
the same PNGs. The starboard flaps have sets of their own (`…Starboard`), laid out like the port ones.
tools/Bundle writes one PbrMaterial per set (`tools/Bundle/TextureSets.cs`, from
`model/textures/KSAStarship_TextureSets.json`, which the export writes) and puts the images in the mod
as KTX2.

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

A new set: a material whose custom properties say `ksa_texture_set` (its name) and
`ksa_texture_size`, set as the "KSA Part UV" material on what it covers; then `init_textures.py`.
A flat set (one colour, nothing baked) also says `ksa_flat_diffuse` (8-bit sRGB) and `ksa_flat_pbr`
(AO, roughness, metal), and `init_textures.py` fills it in: `SkirtLiner` (256, matte black) is one, on
the inside of the aft skirt (`tools/blender/skirt_liner.py`: a 4 cm lip at the skirt's bottom edge, the
inner wall and the engine bay's ceiling a subpart of their own).

In video memory a 2048 set is about 16 MB as BC7/BC5 with mips (64 MB as uncompressed RGBA), the
whole ship about 60 MB.

After a build, read Bundle's warnings: unapplied transforms, flat shading on hulls, non-uniform
scales, bad hulls, and anything the export reports as a PROBLEM.

The project is a git repository, so earlier versions of the .blend are in its history. The scripts
that built the earlier layouts are in `tools/blender/legacy`.

New parts need entries in `KSAStarshipGameData.xml` too: mass, tanks, engines, connector
capabilities. A new part in the .blend: a collection under Ship with a root empty whose custom
property `ksa_part` is its prefab id (`KSAStarship_Prefab_<Name>A`).
