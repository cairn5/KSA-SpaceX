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
plain concrete base that replaces the stock pad at "Starbase OLM A" (`mod/KSAStarbaseLaunchSite.xml`). A stack goes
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
(`KSAStarship_Prefab_BodyA`), tuned live from **KSAStarship menu > Vent plume**. The code is in `Vent/` (game side)
and `Core/Vent*.cs` (pure, checked offline). It loads ahead of the tower code, under its own Harmony id
`ksastarbase.vent`, so it works with no tower declared, and a failure in one leaves the other alone.

- **Template.** `mod/KSAStarshipVents.xml` (hand-written; Bundle neither writes nor deletes it) holds the
  `KSAStarship_VentPlume` emitter: Volumetric spheres, Endless, a Fountain cone. It must be in `mod.toml`'s assets.
  The XML fixes the renderer, updaters, mesh and spawn logic. Its live values are the shipped look: read at load,
  they are where the window starts when there is no settings file, and what its Defaults button goes back to. The
  window then overrides them on the emitter every frame. A check holds the block to exactly what "Copy XML" writes.
- **Per frame.** A postfix on `Vehicle.SpawnParticles` gives each vent one emitter from the game's shared pool,
  attached to the body part like the stock thruster sparks, and writes the settings into it. A vent not seen for
  three frames is stopped; stopping lets the plume trail out. If the hook ever stops firing, the GUI callback runs
  the same update and the window says so.
- **Which craft.** The controlled craft by default; or every Starship within 20 km of the camera, at most 8 vents.
- **On and off.** Enabled starts off every session and is never saved. Stop lets the puffs live out, Kill clears them.
- **Placement.** Station along the body, azimuth from the back centreline, standoff, aft cant; a mirror pair (the
  "Chill vents" button sets the real ship's pair at 35 deg); auto lee follows the side away from the air flow.
- **Settings.** Every other value is saved to `ksastarship-vent.toml` in the loaded mod folder, a second after the
  last change, and while that file exists it wins over the template. A redeploy that replaces the folder loses it.
  To keep a look, paste "Copy XML" over the block in `mod/KSAStarshipVents.xml`: it becomes the shipped look, which
  the window starts from with no settings file. Delete the settings file (or press Defaults) to see it.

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
saved on the 0.3 m slab and would load inside the stock pad's colliders.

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
- The vent plume: the settings and their clamps, the settings file, the copy forms, `mod/KSAStarshipVents.xml`
  against what Copy XML writes for its own look, the template look read back, the placement maths, the auto-lee azimuth and smoothing, the stale rule and the
  every-Starship selection.

The run prints `PASS n checks`, or one line per failure and exit code 1.
