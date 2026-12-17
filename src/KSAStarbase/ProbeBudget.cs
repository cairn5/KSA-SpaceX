using System.Diagnostics;
using Brutal.Logging;
using Brutal.Numerics;
using HarmonyLib;
using KSA;
using KSA.Rendering;

namespace KSAStarbase;

internal static class ProbeBudget
{
    private static readonly ProbeCadence Cadence = new();
    private static Action<VesselReflectionProbe>? _idle;
    private static Vehicle? _last;
    private static bool _steel;
    private static bool _failed;

    internal static void Install(Harmony hooks)
    {
        try
        {
            var type = typeof(VesselReflectionProbe);
            var idle = AccessTools.DeclaredMethod(type, "Idle", Type.EmptyTypes);
            var update = AccessTools.DeclaredMethod(type, nameof(VesselReflectionProbe.Update), [typeof(IGameViewport)]);
            if (idle == null || update == null) throw new MissingMethodException("probe Idle/Update");
            _idle = idle.CreateDelegate<Action<VesselReflectionProbe>>();
            hooks.Patch(update, prefix: new HarmonyMethod(typeof(ProbeBudget), nameof(BeforeUpdate)));
            DefaultCategory.Log.Info("[KSAStarship] Adaptive cubemap updates enabled.");
        }
        catch (Exception ex) { FallBack(ex); }
    }

    internal static void Reset()
    {
        _last = null;
        _idle = null;
        _failed = false;
    }

    private static void FallBack(Exception ex)
    {
        _failed = true;
        _last = null;
        DefaultCategory.Log.Warning($"[KSAStarship] Using stock cubemap cadence: {ex.Message}");
    }

    private static bool HasSteel(Vehicle vehicle)
    {
        foreach (Part part in vehicle.Parts.Parts)
            if (part.Template?.Id is "KSAStarship_Prefab_BodyA" or "KSAStarship_Prefab_BoosterTankA"
                or "KSAStarship_Prefab_BoosterEnginesA" or "KSAStarship_Prefab_NoseA")
                return true;
        return false;
    }

    private static bool BeforeUpdate(VesselReflectionProbe __instance, IGameViewport __0)
    {
        if (_failed || _idle == null) return true;
        try
        {
            // Always let KSA deactivate and switch targets. Respect manual multi-face capture.
            if (!VesselReflectionProbe.Enabled || VesselReflectionProbe.FacesPerFrame != 1 ||
                KSA.Program.Editor != null || __0.BaseCamera.Following is not Vehicle vehicle || vehicle.IsDisposed)
            {
                _last = null;
                return true;
            }
            bool changed = !ReferenceEquals(_last, vehicle);
            if (changed)
            {
                _last = vehicle;
                _steel = HasSteel(vehicle);
            }
            if (!_steel) return true;
            var parent = vehicle.Parent;
            double3 position = vehicle.GetPositionCce().Transform(parent.GetCce2Ccf());
            if (Cadence.Due(Stopwatch.GetTimestamp() / (double)Stopwatch.Frequency,
                position.X, position.Y, position.Z, position.Length() - parent.MeanRadius,
                changed || !ReferenceEquals(__instance.Target, vehicle))) return true;

            // Idle hides only the six capture viewports and clears the pending face
            // mask. Record then exits before filtering, retaining the last cube.
            // Skipping before Update also preserves the round-robin face index.
            _idle(__instance);
            return false;
        }
        catch (Exception ex) { FallBack(ex); return true; }
    }
}
