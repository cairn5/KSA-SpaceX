using Brutal.Logging;
using HarmonyLib;
using KSA;
using StarMap.API;

namespace KSAStarbase;

/// <summary>
/// KSAStarbase moves the Starbase launch tower's carriage, chopstick arms and QD arm: the subparts of a tower part
/// that a mod declares in its KSAStarbaseTowers.toml (<see cref="TowerDeclarationFile"/>). It depends on the game
/// alone, and leaves every part that no declaration names as it is.
///
/// At load it reads the declarations of every enabled mod. With none, it patches nothing. Otherwise it patches the
/// per-frame tick, the save sidecar and the wake as one block (<see cref="TowerPatches.ApplyCore"/>), the site craft's
/// cheap aero source as a second (<see cref="TowerPatches.ApplyAero"/>), the hand-over of control at a release from
/// the launch mount as a third (<see cref="TowerPatches.ApplyRelease"/>), and draws the tower window after the game's
/// UI.
///
/// The same DLL carries the Starship vent plume (<see cref="Vent.VentFeature"/>), with its own Harmony id. It loads,
/// draws and unloads ahead of the tower code, so it works whether or not a tower is declared.
/// </summary>
[StarMapMod]
public sealed class Mod
{
    private const string TestedGameVersion = "v2026.11.16.5901";

    /// <summary>The Harmony id, kept apart from KSAero's "ksaero" and AFC's own, so each mod unpatches only its own.</summary>
    internal const string HarmonyId = "ksastarbase";

    private static Harmony? _harmony;

    [StarMapAllModsLoaded]
    public void OnFullyLoaded()
    {
        // The vent plume first: it does not need a tower, so the tower's early returns below must not skip it.
        // It catches its own exceptions.
        Vent.VentFeature.Load();

        string gameVersion = VersionInfo.Current.VersionString;
        if (gameVersion != TestedGameVersion)
            DefaultCategory.Log.Warning($"[KSAStarbase] Tested against {TestedGameVersion}, current is {gameVersion}.");

        try
        {
            TowerRegistry.LoadFromMods();
        }
        catch (Exception ex)
        {
            TowerRegistry.Reset();
            DefaultCategory.Log.Warning($"[KSAStarbase] Could not read the mods' {TowerDeclarationFile.FileName} files, no tower will move: {ex}");
        }
        if (!TowerRegistry.Any)
            return;

        var harmony = new Harmony(HarmonyId);
        try
        {
            TowerPatches.ApplyCore(harmony);
        }
        catch (Exception ex)
        {
            harmony.UnpatchAll(HarmonyId);
            TowerPatches.Reset();
            DefaultCategory.Log.Warning($"[KSAStarbase] Patching failed, so no tower will move or keep its pose in a save: {ex}");
            return;
        }
        _harmony = harmony;
        try
        {
            TowerPatches.ApplyAero(harmony);
        }
        catch (Exception ex)
        {
            DefaultCategory.Log.Warning($"[KSAStarbase] The tower aero patch failed, so a tower craft builds its full aero mesh when it wakes. The towers still move: {ex.Message}");
        }
        try
        {
            TowerPatches.ApplyRelease(harmony);
        }
        catch (Exception ex)
        {
            DefaultCategory.Log.Warning($"[KSAStarbase] The release patch failed, so a stack released from the launch mount does not take control. The towers still move: {ex.Message}");
        }
        DefaultCategory.Log.Info($"[KSAStarbase] Loaded: launch towers move{(TowerPatches.AeroApplied ? ", with their one-collider aero source" : "")}"
            + $"{(TowerPatches.ReleaseApplied ? ", and a stack released from the launch mount takes control" : "")}.");
    }

    [StarMapAfterGui]
    public void DrawGui(double dt)
    {
        Vent.VentFeature.AfterGui();
        if (TowerRegistry.Any)
            TowerWindow.Draw(dt);
    }

    [StarMapUnload]
    public void Unload()
    {
        Vent.VentFeature.Unload();
        _harmony?.UnpatchAll(HarmonyId);
        _harmony = null;
        TowerPatches.Reset();
        TowerActuators.Reset();
        TowerWindow.Reset();
        TowerRegistry.Reset();
        Log.Reset();
        DefaultCategory.Log.Info("[KSAStarbase] Unloaded.");
    }
}
