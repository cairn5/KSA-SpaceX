using System.Reflection;
using HarmonyLib;
using KSA;

namespace KSAStarbase.Fuel;

/// <summary>
/// The fuel page: Mods > KSAStarship > Fuel (<see cref="FuelWindow"/>), with transfer and dump (<see cref="FuelFlows"/>)
/// and the CG trim (<see cref="FuelTrim"/>). It owns its Harmony instance, kept apart from the tower's, the vent's and
/// the cameras', so it loads and unloads on its own. The patches: the menu entry (a postfix on
/// Program.DrawProgramMenusHook) and the flow step (a postfix on InputEvents.ApplyInputEvents, where the game applies
/// its own refill and empty of a craft).
/// </summary>
internal static class FuelFeature
{
    internal const string HarmonyId = "ksastarbase.fuel";

    private static Harmony? _harmony;
    private static bool _guiFailed;

    internal static bool Loaded => _harmony != null;

    internal static void Load()
    {
        var harmony = new Harmony(HarmonyId);
        try
        {
            MethodInfo apply = AccessTools.Method(typeof(InputEvents), nameof(InputEvents.ApplyInputEvents), Type.EmptyTypes)
                ?? throw new MissingMethodException("InputEvents.ApplyInputEvents()");
            harmony.Patch(apply, postfix: new HarmonyMethod(typeof(FuelFlows), nameof(FuelFlows.ApplyPostfix)));
            harmony.Patch(AccessTools.Method(typeof(Program), nameof(Program.DrawProgramMenusHook), Type.EmptyTypes),
                postfix: new HarmonyMethod(typeof(FuelWindow), nameof(FuelWindow.MenuPostfix)));
            _harmony = harmony;
            Log.Info("Fuel: loaded. Open it from Mods > KSAStarship > Fuel.");
        }
        catch (Exception ex)
        {
            harmony.UnpatchAll(HarmonyId);
            _harmony = null;
            Log.Warning($"Fuel: patching failed, so there is no fuel page. The towers, vent and cameras are not affected: {ex}");
        }
    }

    internal static void AfterGui()
    {
        if (!Loaded || _guiFailed)
            return;
        try
        {
            FuelWindow.Draw();
        }
        catch (Exception ex)
        {
            _guiFailed = true;
            Log.Warning($"Fuel: the fuel window failed and is off until the mod reloads: {ex}");
        }
    }

    internal static void Unload()
    {
        _harmony?.UnpatchAll(HarmonyId);
        _harmony = null;
        _guiFailed = false;
        FuelFlows.Reset();
        FuelWindow.Reset();
        FuelTrim.Reset();
    }
}
