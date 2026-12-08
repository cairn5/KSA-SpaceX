using System.Reflection;
using HarmonyLib;
using KSA;

namespace KSAStarbase.Doors;

/// <summary>
/// The payload bay doors: the subparts that the enabled mods' KSAStarshipDoors.toml files declare
/// (<see cref="DoorDeclarationFile"/>; tools/Bundle writes the ship's from the .blend), swung from Mods > KSAStarship >
/// Payload bay (<see cref="DoorWindow"/>). It owns its Harmony instance, kept apart from the tower's, the vent's, the
/// cameras' and the fuel page's, so it loads and unloads on its own, with or without a tower. With no door declared it
/// patches nothing. The patches: the tick (Universe.ApplyVehicleSolvers), the wake (KeyframeAnimationModule.AnyAnimating),
/// the save sidecar (UncompressedSave.Write and ApplyLoaded) and the menu entry (Program.DrawProgramMenusHook); they go
/// on together or not at all.
/// </summary>
internal static class DoorFeature
{
    internal const string HarmonyId = "ksastarbase.doors";

    private static Harmony? _harmony;
    private static bool _guiFailed;
    private static Dictionary<string, DoorSpec[]> _byPart = new(StringComparer.Ordinal);

    internal static bool Loaded => _harmony != null;

    /// <summary>The doors declared on a part template, in file order, or null.</summary>
    internal static DoorSpec[]? DoorsOf(string? partId)
        => partId != null && _byPart.TryGetValue(partId, out DoorSpec[]? doors) ? doors : null;

    internal static void Load()
    {
        try
        {
            ReadDeclarations();
        }
        catch (Exception ex)
        {
            _byPart = new(StringComparer.Ordinal);
            Log.Warning($"Doors: could not read the mods' {DoorDeclarationFile.FileName} files, so no door moves: {ex}");
            return;
        }
        if (_byPart.Count == 0)
            return;

        var harmony = new Harmony(HarmonyId);
        try
        {
            harmony.Patch(Require(AccessTools.DeclaredMethod(typeof(Universe), nameof(Universe.ApplyVehicleSolvers), Type.EmptyTypes), "Universe.ApplyVehicleSolvers()"),
                postfix: new HarmonyMethod(typeof(DoorActuators), nameof(DoorActuators.FramePostfix)));
            MethodInfo wake = Require(AccessTools.DeclaredMethod(typeof(KeyframeAnimationModule), nameof(KeyframeAnimationModule.AnyAnimating), [typeof(ModuleStateList)]),
                "KeyframeAnimationModule.AnyAnimating(ModuleStateList)");
            MethodInfo write = Require(AccessTools.DeclaredMethod(typeof(UncompressedSave), nameof(UncompressedSave.Write), Type.EmptyTypes), "UncompressedSave.Write()");
            if (wake.ReturnType != typeof(bool) || write.ReturnType != typeof(bool))
                throw new MissingMethodException("UncompressedSave.Write or KeyframeAnimationModule.AnyAnimating no longer returns bool.");
            harmony.Patch(wake, postfix: new HarmonyMethod(typeof(DoorActuators), nameof(DoorActuators.WakePostfix)));
            harmony.Patch(write, postfix: new HarmonyMethod(typeof(DoorActuators), nameof(DoorActuators.SaveWrittenPostfix)));
            harmony.Patch(Require(AccessTools.DeclaredMethod(typeof(UncompressedSave), "ApplyLoaded", Type.EmptyTypes), "UncompressedSave.ApplyLoaded()"),
                postfix: new HarmonyMethod(typeof(DoorActuators), nameof(DoorActuators.SaveLoadedPostfix)));
            harmony.Patch(Require(AccessTools.Method(typeof(Program), nameof(Program.DrawProgramMenusHook), Type.EmptyTypes), "Program.DrawProgramMenusHook()"),
                postfix: new HarmonyMethod(typeof(DoorWindow), nameof(DoorWindow.MenuPostfix)));
            _harmony = harmony;
            int doors = _byPart.Values.Sum(d => d.Length);
            Log.Info($"Doors: loaded, {doors} door(s) on {_byPart.Count} part(s). Open them from Mods > KSAStarship > Payload bay.");
        }
        catch (Exception ex)
        {
            harmony.UnpatchAll(HarmonyId);
            _harmony = null;
            Log.Warning($"Doors: patching failed, so no door moves. The towers, vent, cameras and fuel page are not affected: {ex}");
        }
    }

    private static MethodInfo Require(MethodInfo? method, string name)
        => method ?? throw new MissingMethodException($"{name} was not found in this game version.");

    private static void ReadDeclarations()
    {
        var doors = new List<DoorSpec>();
        var notes = new List<string>();
        ModManifest? manifest = ModLibrary.Manifest;
        if (manifest != null)
        {
            foreach (ModEntry entry in manifest.Mods)
            {
                if (!entry.Enabled || string.IsNullOrEmpty(entry.Id) || ModLibrary.Find(entry.Id) is not { DirectoryPath.Length: > 0 } mod)
                    continue;
                string path = Path.Combine(mod.DirectoryPath, DoorDeclarationFile.FileName);
                if (File.Exists(path))
                    DoorDeclarationFile.Parse(File.ReadAllLines(path), entry.Id + "/" + DoorDeclarationFile.FileName, doors, notes);
            }
        }
        foreach (string note in notes)
            Log.Warning("Doors: " + note);
        _byPart = doors.GroupBy(d => d.PartId, StringComparer.Ordinal)
            .ToDictionary(g => g.Key, g => g.ToArray(), StringComparer.Ordinal);
    }

    internal static void AfterGui()
    {
        if (!Loaded || _guiFailed)
            return;
        try
        {
            DoorWindow.Draw();
        }
        catch (Exception ex)
        {
            _guiFailed = true;
            Log.Warning($"Doors: the payload bay window failed and is off until the mod reloads: {ex}");
        }
    }

    internal static void Unload()
    {
        _harmony?.UnpatchAll(HarmonyId);
        _harmony = null;
        _guiFailed = false;
        _byPart = new(StringComparer.Ordinal);
        DoorActuators.ResetWorldState();
        DoorWindow.Reset();
    }
}
