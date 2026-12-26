# KSA-SpaceX

A Starship and the Starbase launch tower for [Kitten Space Agency](https://ahwoo.com/app/100000/kitten-space-agency),
including a tower that can catch the ship with its "chopstick" arms.

![Starship coming down between the tower's chopsticks](docs/images/tower-catch.webp)

> Fan-made. Not affiliated with or endorsed by SpaceX. MIT licensed (see [LICENSE](LICENSE)).

## How to use

Install it first (see [Install](#install) below), then:

- **Set up the tower (once per save).** Launch the `Starbase_PadA_Site` craft at the
  **Starbase OLM A** launch site, open the tower window (**Alt+T**) and press **SEAT TOWER**. That
  stands the launch mount and tower exactly on the pad.
- **Build the ship** in the editor, or start from the `starship` craft. The flaps only fit their own
  hard points: drag each flap onto its spot on the hull and it snaps into place. Port is left and
  starboard is right, with the belly (the tiles) down and the nose forward.
- **The tower window** (**Alt+T**, and it opens by itself near the tower) moves the arms, carriage
  and QD arm, with presets, and shows a catch as it happens.
- **Catching the ship** needs AdvancedFlightComputer:
  1. Choose the tower's catch as the landing target. Either nose works: both carry the catch pins.
  2. Fly the entry and the bellyflop.
  3. AFC lights the engines, flips the ship upright and flies her down between the arms. The tower
     closes the arms when she arrives, and holds her once she's settled.
- **Cameras:** open them from Mods > KSAStarship > Cameras. They use the game's picture-in-picture windows.
- **Fuel:** Mods > KSAStarship > Fuel lists the craft's tanks. Move propellant between any two
  (methalox moves CH4 and LOX together, in the mix ratio), dump a tank down to a reserve you set, and
  see where the centre of mass and the belly-flop trim end up if the ticked tanks were dumped.
  **Set trim for entry** finds the one transfer that puts the centre of mass where the ship trims
  at the entry angle of attack you set (55° by default, AFC's ENTRY AoA) with the flaps at rest.

## What's in it

**Starship**
- A 9 m Starship: nose, body and an optional 10 m stretch tank, about 50 m tall.
- Three sea-level Raptors and three Raptor Vacuums. Each lights, throttles and gimbals on its own,
  and the bells glow as they heat up.
- Four flaps (two forward, two aft) that really move in flight with [KSAero](https://github.com/cairn5/KSAero).
  Without KSAero they're fixed plates.
- A tiled heat shield, and hot-gas RCS thrusters built flush into the skin, as on the real ship.
- One methalox propellant system: the header tank in the nose is kept for the landing burn.

**Starbase**
- The launch tower, the orbital launch mount and the pad floodlights. They replace the stock pad at the
  **Starbase OLM A** launch site and stand on the real Pad A ground that EarthStream provides. Updating
  from a build with the concrete slab: recover craft at Starbase OLM A first (there is no save migration).
- Working tower machinery: the carriage, the quick-disconnect arm, and the chopsticks.
- **Tower catches.** The chopsticks swing together to meet an incoming ship and close on her lifting
  pins. The rails on top of the arms are spring-loaded shock absorbers. Then the arms clamp and hold
  her. Catches are flown by [AdvancedFlightComputer](https://github.com/Maximilian-Nesslauer/KSA-AdvancedFlightComputer)
  (see below).
- Picture-in-picture cameras (tower top, skirt, flap) in **Mods → KSAStarship → Cameras**.

## Requirements

| What | Needed for |
|---|---|
| Kitten Space Agency v2026.12.16.6121 | everything |
| [StarMap](https://github.com/StarMapLoader/StarMap) | the tower's moving parts, catches, cameras and orbital steel reflections (KSAStarbase.dll) |
| [KSAero](https://github.com/cairn5/KSAero) | moving flaps (optional) |
| [AdvancedFlightComputer](https://github.com/Maximilian-Nesslauer/KSA-AdvancedFlightComputer) | flying the ship's entry, bellyflop, landing and tower catch (optional) |

The parts work without StarMap: you get the ship and a static tower. Tower catches need an
AdvancedFlightComputer build with catch support, which isn't in a released AFC version yet.

## Install

1. Download `KSA-SpaceX-<version>.zip` from [Releases](../../releases).
2. Open your game profile, usually `Documents\My Games\Kitten Space Agency`. Copy the zip's
   `KSAStarship` folder into the profile's `mods` folder, and the two craft in the zip's `Vehicles`
   folder (`starship` and `Starbase_PadA_Site`) into the profile's `Vehicles` folder.
3. Add the mod to the profile's `manifest.toml`:

   ```toml
   [[mods]]
   id = "KSAStarship"
   enabled = true
   ```

4. Start the game. The Starship parts are in the editor, and the `starship` craft is a ready-built ship.

To uninstall, delete `mods\KSAStarship` and its lines in `manifest.toml`. First move any craft standing
at Starbase OLM A: it was saved on the new pad and would load inside the stock one.

## Known issues

- Catches don't always work yet. A ship that hands over to the landing burn too high can light too
  early or drift off the axis. In that case the tower waves her off and she diverts to the ground
  beside the tower. Work on this is ongoing in AdvancedFlightComputer.
- Fuel in a tank is stored as one mixed fill, so the ship's centre of mass isn't quite where it is on
  the real ship.
- The Raptor Vacuum's Isp comes out about 17 s below the real engine's, because the game models the
  nozzle simply.

## Building from source and editing the model

See [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) for:
- the parts in detail (RCS layout, propellant feeds, flaps and hard points);
- building the mod from the Blender files with `tools/Bundle`;
- editing the ship in Blender, and the texture sets.

## Credits

Made by Oliver Cairns, with tower-catch guidance in AdvancedFlightComputer by Maximilian Neßlauer and
Oliver Cairns. Thanks to the Kitten Space Agency community.
