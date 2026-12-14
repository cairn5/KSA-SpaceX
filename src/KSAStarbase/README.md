# KSAStarbase

A small StarMap mod that moves the Starbase launch tower's carriage, chopstick arms and QD arm. They are subparts of
the tower part `KSAStarbase_Prefab_TowerA`, which the KSAStarship mod folder ships. It depends on the game alone, not
on AdvancedFlightComputer or KSAero, and it leaves every part that no declaration names as it is.

What moves, and how far and how fast, comes from `KSAStarbaseTowers.toml`. Bundle writes that file into `mod/` from
`model/KSAStarbase.blend` (`tools/Bundle/StarbaseActuators.cs`). At load the mod reads the file from every enabled
mod's folder, so the KSAStarship folder is found whatever it is called. In that file:

- Values are offsets from the prefab's rest pose, so 0 is the pose as loaded.
- A translate moves metres along its axis. A hinge turns degrees right-handed about its axis, through its pivot.
- Frames are the full part's assembly frame: KSA +X up, metres.
- An interlock keeps the blocked actuator out of its band while the guard is not clear. While the blocked actuator is
  inside the band, the guard may only move toward clear.
- A `[[site]]` table declares a site part: a part of the launch site that does not move. KSAStarship's is the launch
  mount `KSAStarbase_Prefab_MountA`, with its booster axis (the point at grade on its axis, in its own frame) and its
  pad landmark. A part is a tower or a site, never both.

## The site vehicle

The mount and the tower are one craft: the mount is the root, the tower hangs on the mount's `_connectorTower` by its
`_connectorMount`, 32 m west, corner-on, as modelled (KSAStarship `vehicles/starbase/vehicle.xml`). It stands on the
ground at "Starbase OLM A", which EarthStream levels at the real Pad A; a static object that holds only the floodlights
replaces the stock pad there (`mod/KSAStarbaseLaunchSite.xml`). A stack goes
on the mount's `_connectorBooster`, whose decoupler is the release.

- **Launch.** Launch the site craft at "Starbase OLM A". A launch puts its centre of mass over the landmark, so with
  nothing on the mount its axis stands about 21 m east of the landmark (the tower's 8,400 t pull the centre of mass
  west). Then press SEAT TOWER.
- **SEAT TOWER** puts the mount's booster axis on the landmark. With a site part on the craft its axis is the one
  seated; a tower on its own uses its own declared axis.
- **A stack on the mount** is part of the site craft until the decoupler fires: its mass, inertia and staging are the
  whole site's (12,800 t of mount and tower). The aero patch gives it the stock aero source without the site parts.
- **The release.** KSA splits the child side of the decoupler's connection off as a new craft and keeps control
  where it was. With the mount as the root, the stack leaves; a postfix on `Decoupler.Decouple` then hands control
  (and the camera, if it followed the site) to the stack. With the stack as the root, the site leaves and nothing
  changes.

## The pad's floodlights

A lamp mast stands at each corner of the site (where the old concrete slab's corners were) (`model/KSAStarbase.blend`, built by `build_floodlights` in
`tools/blender/starbase/base.py`), its lamps 25 m up and turned to the tower. A static object cannot hold lights, so
the DLL adds them when the game draws the base (`Lights/PadLightFeature.cs`), the way Maximilian Neßlauer's Andoya
Spaceport lights its pad. They need no craft on the pad. They start to come on with the sun 8° above the horizon
there and are full at sunset. They cast no shadows.

`mod/KSAStarbaseLights.toml` (by hand) sets each lamp's place, aim, brightness, beam and colour, and is read at game
start. A mast moved in Blender must be moved there too.

## How it works in the game

With no declaration in any enabled mod, nothing is patched. Otherwise:

- **Tick.** A postfix on `Universe.ApplyVehicleSolvers` steps every declared tower once a frame on the main thread,
  between solves. The limiter moves each actuator toward its command within its rate, acceleration and interlocks.
  The subparts are then posed from their rest pose, the part's bounds are updated and its colliders flagged for the
  compound refit.
- **Time warp and pause.** While the sim is not at 1x, nothing moves and the commands wait.
- **Near other craft.** While another craft is near the tower, each actuator keeps to its `contactRate`.
- **Wake.** A postfix on `KeyframeAnimationModule.AnyAnimating` keeps a tower craft off rails while it moves, and
  for 0.5 s after. Then it can settle and sleep.
- **Aero.** A postfix on `AeroMeshSource.Gather` gives a craft made only of tower and site parts an aero source of
  one small fixed collider, so waking the site never builds a mesh of the whole lattice. A craft of site parts with a
  stack on them gets the stock source without the site parts' colliders. Every other craft keeps the stock source.
  The `aero` key of a `[[tower]]` or `[[site]]` table is read and kept, but nothing uses it yet: tower and site
  parts are left out of the aero mesh whatever it says.
- **Release.** A postfix on `Decoupler.Decouple` hands control to a stack released from a site part (above).
- **Save.** The poses are written to `ksastarbase-towers.toml` beside each save and put back when it loads, before
  the first step. Only positions are kept, so a load starts nothing.
- **Window.** The STARBASE TOWER window opens by itself while a tower is within 20 km of the controlled craft.
  **Alt+T** shows or hides it anywhere. Closed, it stays closed for the session until Alt+T opens it again; nothing
  is remembered across sessions. If the player has bound Alt+T to a stock action, the stock action keeps the key.
  - It shows the nearest tower craft: name, distance, landed or not, awake or asleep. With none loaded, it says to
    launch the site vehicle at "Starbase OLM A".
  - It has a row per actuator: value now, a command slider in display units (displayBase + value), and a MOVING,
    HELD or WAITS FOR marker.
  - It has the presets, STOP and SEAT TOWER. SEAT TOWER is greyed out, with the reason, while it may not run.
  - Status lines: HELD: TIME WARP, an interlock that holds an actuator now (for example "QD ARM OUT: CARRIAGE KEPT
    OUT OF 85.5-110.5 m"), and TOWER HOOKS OFF when the patches did not load.
  - SEAT TOWER moves the craft so its booster axis (the mount's, when the craft has one) stands on its pad. It runs
    only while the craft stands still on the ground, within 150 m of the pad, with no other craft within 60 m; a
    tower in a craft without its mount is refused.
- **API.** `LaunchTowers` lets later code, such as a catch tracker, claim a tower with an owner token and set its
  commands. A manual move takes the tower back.

The patches are narrow and do nothing for craft that hold no declared tower, so the mod can run beside
AdvancedFlightComputer and KSAero.

## Vent plume

The same DLL draws a propellant vent plume from an imaginary vent on the aft lee side of the Starship body
(`KSAStarship_Prefab_BodyA`), tuned live from **Mods > KSAStarship > Vent plume**. The code is in `Vent/` (game side)
and `Core/Vent*.cs` (pure, checked offline). It loads ahead of the tower code, under its own Harmony id
`ksastarbase.vent`, so it works with no tower declared, and a failure in one leaves the other alone.

- **Templates.** `mod/KSAStarshipVents.xml` (hand-written; Bundle neither writes nor deletes it) holds two
  emitters, `KSAStarship_VentPlume` (the wisp strands) and `KSAStarship_VentCore` (the core jet): Volumetric
  spheres, Endless, a Fountain cone. It must be in `mod.toml`'s assets. The XML fixes the renderer, updaters, mesh
  and spawn logic. Its live values are the shipped look: read at load, they are where the window starts when there
  is no settings file, and what its Defaults button goes back to. The window then overrides them on the emitters
  every frame. A check holds both blocks to exactly what "Copy XML" writes. Without the core block (an old file) the
  core spawns from the strands' template.
- **Layers.** A volumetric particle is a lumpy sphere at any size (its noise is measured in its own radius), so a
  continuous, wispy plume only comes from many faint particles overlapping. Each vent is therefore a short-lived,
  dense core jet plus up to four longer-lived, faint strands, each strand on its own emitter. The DLL wraps the
  stock Fountain spawn so each frame's particles are spread back through the frame step (no clumps v/fps apart),
  their sizes skew small and they get a small sideways kick; and every frame it swings each layer's axis and speed
  on its own slow noise, so the strands bend into ribbons and part.
- **The renderer's caps.** The volumetric renderer keeps at most 63 particles per screen tile (8x8 pixels of its
  quarter-resolution target, so 32x32 screen pixels; each particle's rectangle is widened by its sun shadow) and
  marches at most 16 spheres per ray. Past them it drops the least important particles, by alpha x density x R^3,
  so a big sphere outranks a small one even after the erosion has hidden it (from about 0.61 of its life): the
  small core particles go first, in 32-pixel blocks that flicker as the plume moves. So "many more, much smaller"
  stops working at a few hundred particles a vent; more flow or more strands past that makes the look worse. The
  defaults are faint, mid-sized particles that barely grow after they fade (grow end close to the peak), about 330
  a vent, and spawn balls narrower than the particles. The window's **Renderer** line estimates the busiest tile,
  the share of the visible particles past the cap (and of the core's) and the spheres per ray, side-on at the camera
  distance (`Core/VentScreen.cs`), and warns over 5 %.
- **Distance LOD.** Particle Quality and the camera distance trade rate for size: rate / q, size x sqrt q; past the
  LOD distance (both layers, 25 m by default) size x sqrt(d/ref), and more where the typical particle would be under
  one quarter-resolution pixel (it would sparkle between the rays), at most x6, with the rate / size^2 (at least
  x0.1), so the coverage stays even and the particles per tile fall once the plume is a few tiles across.
- **Per frame.** A postfix on `Vehicle.SpawnParticles` gives each vent its emitters from the game's shared pool (at
  most 24 vent emitters in all, out of 128), attached to the body part like the stock thruster sparks, and writes
  the settings into them. Other craft in the every-Starship mode get the core and one strand. A layer past the cap,
  or refused by a full pool, is left out (and retried) while the rest of the vent runs; the window counts both. An
  emitter not seen for three frames is stopped; stopping lets the plume trail out. If the hook ever stops firing,
  the GUI callback runs the same update and the window says so.
- **Which craft.** The controlled craft by default; or every Starship within 20 km of the camera, at most 8 vents.
- **On and off.** Enabled starts off every session and is never saved. Stop lets the puffs live out, Kill clears them,
  including layers already stopped and still trailing out (a preset that dropped a strand, the mirror switched off).
  The status line's particle count is an estimate (rate x mean life): the game's own count is a high-water mark of
  ring slots used, shown as such.
- **Placement.** Station along the body, azimuth from the back centreline, standoff, aft cant; a mirror pair (the
  "Chill vents" button sets the real ship's pair at 35 deg); auto lee follows the side away from the air flow.
- **Presets.** Wispy boil-off (the default: a core and two strands, about 330 particles on 3 emitters per vent),
  Belly-flop (short lives, high rates, drag 3, so the vapour peels into the wake; it fits the renderer in flight,
  where the wind strings it out, and overflows it in still air on the pad), Pad cloud (three slow, heavy strands),
  Vacuum (one fast wide strand, no core), Classic puffs (the first release's single emitter, to compare) and
  Defaults (the templates' look). Presets keep the placement and the LOD distance.
- **Settings.** Every other value is saved to `ksastarship-vent.toml` in the loaded mod folder, a second after the
  last change, and while that file exists it wins over the templates. A redeploy that replaces the folder loses it.
  The file is format 2; a format 1 file (the single emitter of puffs) keeps its placement and modes but not its
  look, so the wispy default shows. To keep a look, paste the whole "Copy XML" over both blocks in
  `mod/KSAStarshipVents.xml`: it becomes the shipped look, which the window starts from with no settings file.
  Delete the settings file (or press Defaults) to see it. The strand count and turbulence are in no template; Copy
  XML notes them in a comment.

The menu also has **Starbase tower**, the same toggle as Alt+T, while a tower is declared.

## Build

```
dotnet build src/KSAStarbase/KSAStarbase.csproj -c Debug
```

The build copies `KSAStarbase.dll` into `mod/` beside `mod.toml`. That is the only place it goes: nothing is deployed
into the game or a profile. Copy `mod/` into a profile yourself. Harmony and StarMap.API come with StarMap, so the DLL
is the only file to add.

**The DLL is on as shipped.** StarMap loads it from the `[StarMap]` table at the end of `mod/mod.toml`, and the
launch site file is listed there too. The repo's `mod.toml` is the only switch for both: deploy it as it is and do
not hand-edit the deployed copy, which the next copy of `mod/` would undo without a word. To turn the DLL off,
comment out the two lines:

```
[StarMap]
EntryAssembly = "KSAStarbase"
```

Without the DLL the tower parts still load but nothing moves, no poses are saved and there is no window, with no log
line to say so. The vent plume needs the DLL as well: without it `KSAStarshipVents.xml` loads but nothing spawns it.
Before taking `KSAStarbaseLaunchSite.xml` out of `mod.toml`, recover any craft standing at Starbase OLM A: it was
saved on the ground where the stock pad stands and would load inside the stock pad's colliders. Updating from a
build with the 0.3 m slab: recover craft at Starbase OLM A first. There is no save migration; a craft saved on the
slab (65 m above the sea before EarthStream) loads about 62 m up, asleep, until woken.

For the vent alone, leave `KSAStarbaseTowers.toml` out of the deployed folder: then no tower patches load.

The game's DLLs are read from `C:\Program Files\Ahwoo\Games\Kitten Space Agency`. Pass `-p:KsaDir=...` to build
against another install.

## Checks

```
dotnet run --project src/KSAStarbase.Tests
```

The checks run offline and launch no game. The checks project compiles `Core/*.cs` in, so it never builds or copies
the DLL. What they cover:

- The declaration parser, against `Fixtures/KSAStarbaseTowers.toml`, a copy of `mod/KSAStarbaseTowers.toml`. Refresh
  the copy, and the exact numbers in `DeclarationChecks`, when Bundle changes the file.
- The live file, with checks that hold whatever its numbers are.
- The limiter, with long random runs.
- The save text and the registry's folder read.
- The vent plume: the settings and their clamps, the settings file (and a format 1 file), the copy forms,
  `mod/KSAStarshipVents.xml` against what Copy XML writes for its own look, the template look read back, the
  presets and their per-emitter caps, the placement maths, the auto-lee azimuth and smoothing, the stale rule, the
  every-Starship selection, the layer plan and emitter budget, the quality and distance LOD with its pixel floor,
  the meander, the spawn stagger, size skew and sideways kick, the overlap (spawn ball included) and optical-depth
  read-outs, and the renderer estimate (the defaults and the pad cloud fit the 63-per-tile cap on the pad, the
  belly-flop in flight; the first wispy build's look did not).

The run prints `PASS n checks`, or one line per failure and exit code 1.
