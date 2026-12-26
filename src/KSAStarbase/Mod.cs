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
/// draws and unloads ahead of the tower code, so it works whether or not a tower is declared. So do the part cameras
/// (<see cref="Cameras.CameraFeature"/>), the fuel page (<see cref="Fuel.FuelFeature"/>) and the payload bay doors
/// (<see cref="Doors.DoorFeature"/>); all of them sit under the
/// menu bar's Mods > KSAStarship (<see cref="StarshipMenu"/>). The pad's floodlights
/// (<see cref="Lights.PadLightFeature"/>) load the same way and have no window: they follow the sun.
/// </summary>
[StarMapMod]
public sealed class Mod
{
    private const string TestedGameVersion = "v2026.12.16.6121";

    /// <summary>The Harmony id, kept apart from KSAero's "ksaero" and AFC's own, so each mod unpatches only its own.</summary>
    internal const string HarmonyId = "ksastarbase";

    private static Harmony? _harmony;

    [StarMapImmediateLoad]
    public void OnImmediateLoad(KSA.Mod mod) => SteelFeature.Load();

    [StarMapAllModsLoaded]
    public void OnFullyLoaded()
    {
        // The vent plume first: it does not need a tower, so the tower's early returns below must not skip it.
        // It catches its own exceptions.
        Vent.VentFeature.Load();
        // The part cameras (KSAStarshipCameras.toml) need no tower either, and catch their own exceptions.
        Cameras.CameraFeature.Load();
        // The fuel page (Mods > KSAStarship > Fuel) needs no tower either, and catches its own exceptions.
        Fuel.FuelFeature.Load();
        // The payload bay doors (KSAStarshipDoors.toml) need no tower either, and catch their own exceptions.
        Doors.DoorFeature.Load();
        // The pad's floodlights (KSAStarbaseLights.toml) need no tower either, and catch their own exceptions.
        Lights.PadLightFeature.Load();
        Perf.Context = PerfContext;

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
            TowerPatches.ApplyStrips(harmony);
        }
        catch (Exception ex)
        {
            DefaultCategory.Log.Warning($"[KSAStarbase] The rail caps' force patch failed, so a catch runs without their spring (CONTACT on the rails' hard stop). The towers still move: {ex.Message}");
        }
        try
        {
            TowerPatches.ApplyRelease(harmony);
        }
        catch (Exception ex)
        {
            DefaultCategory.Log.Warning($"[KSAStarbase] The release patch failed, so a stack released from the launch mount does not take control. The towers still move: {ex.Message}");
        }
        try
        {
            SiteOceanPatch.Apply(harmony);
        }
        catch (Exception ex)
        {
            DefaultCategory.Log.Warning($"[KSAStarbase] The site ocean-contact patch failed, so a site craft on land near the sea may show Bottomed. The towers still move: {ex.Message}");
        }
        try
        {
            TowerSleepPatch.Apply(harmony);
        }
        catch (Exception ex)
        {
            DefaultCategory.Log.Warning($"[KSAStarbase] The tower sleep-hold patch failed, so a tower held awake still goes on rails for a frame every 255 steps. The towers still move: {ex.Message}");
        }
        DefaultCategory.Log.Info($"[KSAStarbase] Loaded: launch towers move{(TowerPatches.AeroApplied ? ", with their one-collider aero source" : "")}"
            + $"{(TowerPatches.StripsApplied ? ", the sprung rail caps push the ship" : "")}"
            + $"{(TowerPatches.ReleaseApplied ? ", and a stack released from the launch mount takes control" : "")}"
            + $"{(SiteOceanPatch.Applied ? ", and a site craft on land keeps no false ocean contact" : "")}"
            + $"{(TowerSleepPatch.Applied ? ", and a tower held awake never sleeps" : "")}.");
    }

    [StarMapAfterGui]
    public void DrawGui(double dt)
    {
        Perf.GuiFrame();
        using (Perf.VentGui.Time())
            Vent.VentFeature.AfterGui();
        using (Perf.CameraGui.Time())
            Cameras.CameraFeature.AfterGui();
        Fuel.FuelFeature.AfterGui();
        Doors.DoorFeature.AfterGui();
        if (TowerRegistry.Any)
        {
            using (Perf.TowerGui.Time())
                TowerWindow.Draw(dt);
        }
    }

    // The facts beside the timings in the Perf context line: what the frame carries that our timers cannot see (the
    // part cameras' extra viewports are drawn by the game, on the GPU).
    private static string PerfContext()
    {
        int views = 0, main = 0;
        foreach (Cameras.CameraView view in Cameras.CameraFeature.OpenViews)
        {
            views++;
            if (view.IsMainView)
                main++;
        }
        return $"part cameras open {views} ({views - main} picture-in-picture), towers live {TowerActuators.Live.Length}, "
            + $"trees kept awake {Volatile.Read(ref TowerActuators.Awake).Length}, craft in frame {Program.VehiclesInFrame.Length}";
    }

    [StarMapUnload]
    public void Unload()
    {
        Perf.Flush();
        Perf.Reset();
        SteelFeature.Unload();
        Vent.VentFeature.Unload();
        Cameras.CameraFeature.Unload();
        Fuel.FuelFeature.Unload();
        Doors.DoorFeature.Unload();
        Lights.PadLightFeature.Unload();
        _harmony?.UnpatchAll(HarmonyId);
        _harmony = null;
        TowerPatches.Reset();
        SiteOceanPatch.Reset();
        TowerSleepPatch.Reset();
        TowerActuators.Reset();
        TowerWindow.Reset();
        TowerRegistry.Reset();
        Log.Reset();
        DefaultCategory.Log.Info("[KSAStarbase] Unloaded.");
    }
}
