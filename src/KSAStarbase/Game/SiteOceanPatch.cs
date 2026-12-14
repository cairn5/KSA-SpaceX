using System.Reflection;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace KSAStarbase;

/// <summary>
/// A postfix on <see cref="PhysicsBubble.EndStepFrame"/> that takes a false ocean contact off a site craft, so the
/// Starbase site (mount and tower) standing on land stays Landed instead of flickering to Bottomed.
///
/// KSA sets the ocean bit in PhysicsStates.UpdateInOceanContact when the craft's whole bounding sphere reaches below
/// the local ocean radius (<see cref="SiteOceanContact"/> has the sums). That method and its only caller,
/// UpdateSituationAndComputeTimestep, are AggressiveInlining members of a ref struct, inlined into
/// PhysicsBubble.FullPhysicsStepUntil, and they only run for an awake craft; a craft loaded Bottomed and asleep never
/// meets them. EndStepFrame is the narrowest target that is not inlined into the stepping and sees every craft of
/// the bubble once per frame, asleep or awake, after the frame's last substep (and FullPhysicsEndFrame's terrain
/// update) and before the results go to the main thread (VehicleUpdateTask.ApplyResultsToMainThread).
///
/// Only a craft that has the ocean bit, whose collider box is wholly above the water by a margin, and whose tree holds
/// a declared tower or site part is touched: its new properties' situation loses the ocean bit (an asleep craft left
/// with no contact becomes Landed, as KSA's TryToPutOnRails would make it). A site genuinely in the water keeps the
/// bit, and every other craft is left alone. The bound is checked before the part walk, so a craft afloat costs a few
/// sums and nothing else does more than a byte test.
///
/// Threading: EndStepFrame runs on a vehicle worker, one job per bubble (BubbleEndStepJob, or PhysicsBubble.RunStep
/// for a lone bubble), with no other job on that bubble at the time, so the postfix writes only its own bubble's
/// vehicle states, as FullPhysicsEndFrame does. It reads the part tree as TowerAeroPatch's Gather postfix does, and
/// logs through <see cref="Log"/>, which is safe from any thread. Never throws into the step.
/// </summary>
internal static class SiteOceanPatch
{
    private static readonly MethodInfo? EndStepFrame =
        AccessTools.DeclaredMethod(typeof(PhysicsBubble), nameof(PhysicsBubble.EndStepFrame), Type.EmptyTypes);

    private static AccessTools.FieldRef<PhysicsBubble, List<VehicleUpdateState>>? _vehicleStates;

    private static long _clears;

    /// <summary>How many times a site craft's false ocean contact was cleared, on any thread.</summary>
    internal static long Clears => Interlocked.Read(ref _clears);

    /// <summary>Whether the postfix is on.</summary>
    internal static bool Applied { get; private set; }

    /// <summary>The switch that leaves the patch off, for a test of the stock behaviour: KSASTARBASE_OCEAN_FIX=0 (or off, false).</summary>
    internal const string SwitchVariable = "KSASTARBASE_OCEAN_FIX";

    /// <summary>Whether <see cref="SwitchVariable"/> turned the patch off at the last <see cref="Apply"/>.</summary>
    internal static bool SwitchedOff { get; private set; }

    /// <summary>Patches EndStepFrame. Throws, with nothing patched, when the target or the vehicle list is missing.</summary>
    internal static void Apply(Harmony harmony)
    {
        string? off = System.Environment.GetEnvironmentVariable(SwitchVariable)?.Trim();
        SwitchedOff = off == "0" || string.Equals(off, "off", StringComparison.OrdinalIgnoreCase)
            || string.Equals(off, "false", StringComparison.OrdinalIgnoreCase);
        if (SwitchedOff)
        {
            Brutal.Logging.DefaultCategory.Log.Info($"[KSAStarbase] {SwitchVariable}={off}: the site ocean-contact patch is off, so KSA's own ocean test stands.");
            return;
        }
        MethodInfo target = EndStepFrame
            ?? throw new MissingMethodException("PhysicsBubble.EndStepFrame() was not found in this game version.");
        FieldInfo states = AccessTools.DeclaredField(typeof(PhysicsBubble), "_vehicleStates")
            ?? throw new MissingFieldException("PhysicsBubble._vehicleStates was not found in this game version.");
        if (states.FieldType != typeof(List<VehicleUpdateState>))
            throw new MissingFieldException("PhysicsBubble._vehicleStates is no longer a List<VehicleUpdateState>.");
        _vehicleStates = AccessTools.FieldRefAccess<PhysicsBubble, List<VehicleUpdateState>>(states);
        MethodInfo patch = AccessTools.DeclaredMethod(typeof(SiteOceanPatch), nameof(Postfix))
            ?? throw new MissingMethodException("KSAStarbase's own SiteOceanPatch.Postfix was not found.");
        harmony.Patch(target, postfix: new HarmonyMethod(patch) { priority = Priority.Normal });
        Applied = true;
    }

    /// <summary>The unload: the patch is off (Harmony.UnpatchAll took it), and the counter starts again.</summary>
    internal static void Reset()
    {
        Applied = false;
        Interlocked.Exchange(ref _clears, 0);
    }

    private static void Postfix(PhysicsBubble __instance)
    {
        using var perf = Perf.Ocean.Time();
        try
        {
            if (_vehicleStates is not { } field || !TowerRegistry.AnySitePart)
                return;
            List<VehicleUpdateState> states = field(__instance);
            for (int i = 0; i < states.Count; i++)
            {
                VehicleUpdateState state = states[i];
                if (state == null || !SiteOceanContact.HasOcean((byte)state.GetReadOnlyProps().Situation))
                    continue;
                TryClear(state);
            }
        }
        catch (Exception ex)
        {
            // The stock situation stands: Bottomed is wrong for a site on land, but harmless to the step.
            Log.WarnOnce("ocean:" + ex.GetType().Name, $"Could not check a site craft's ocean contact (logged once): {ex.Message}");
        }
    }

    private static void TryClear(VehicleUpdateState state)
    {
        ReadOnlyPhysicsStates s = state.GetReadOnlyStates();
        if (!s.Environment.InPhysicsRadius)
            return;
        ref readonly VehicleProperties props = ref s.Props;
        byte situation = (byte)props.Situation;
        double3 com = s.GetPositionBub();
        doubleQuat q = s.Kinematic.Body2Phys;
        float3 centre = props.MassToGeometryAsmb;
        double lowest = SiteOceanContact.LowestRadiusBound(
            new TowerVec3(com.X, com.Y, com.Z),
            new TowerQuat(q.X, q.Y, q.Z, q.W),
            new TowerVec3(centre.X, centre.Y, centre.Z),
            new TowerVec3(props.BoundingBoxAsmb.HalfWidth, props.BoundingBoxAsmb.HalfHeight, props.BoundingBoxAsmb.HalfLength));
        double margin = SiteOceanContact.MarginM(s.ComputeSurfaceVelocityBub().Length());
        double still = s.Environment.ClosestParent is Celestial body && body.BodyTemplate.OceanReference is { } sea
            ? body.MeanRadius + (double)sea.Level
            : double.NaN;
        double ocean = SiteOceanContact.StillWaterRadiusM(s.Environment.OceanRadius, still);
        if (!SiteOceanContact.OceanBitIsFalse(situation, lowest, ocean, margin))
            return;
        Vehicle vehicle = state.ReadOnlyVehicle;
        if (vehicle == null || vehicle.IsDisposed || !TowerRegistry.HoldsSitePart(vehicle.Parts))
            return;
        byte cleared = SiteOceanContact.WithoutOcean(situation);
        state.GetNewProps().Situation = (Situation)cleared;
        Interlocked.Increment(ref _clears);
        Log.InfoOnce("ocean-clear:" + vehicle.Id,
            $"'{vehicle.Id}' had KSA's ocean contact with its lowest point {lowest - ocean:0.0} m above the water: "
            + $"{(Situation)situation} becomes {(Situation)cleared} (logged once per craft).");
    }
}
