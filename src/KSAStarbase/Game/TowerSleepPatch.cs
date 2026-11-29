using System.Reflection;
using BepuPhysics;
using HarmonyLib;
using KSA;

namespace KSAStarbase;

/// <summary>
/// A postfix on <see cref="ConstraintSim.UpdateSimFromVehicle"/> that stops Bepu sleeping the body of a craft whose
/// tree is in <see cref="TowerActuators.Awake"/> (a tower that moved lately, or a catch that keeps its tower awake),
/// and gives the body KSA's own sleep threshold back once the tree leaves the set (<see cref="TowerSleepHold"/>).
///
/// Without it the wake postfix (<see cref="TowerWakePatch"/>) keeps the craft off rails, but its body still sleeps:
/// a held tower barely moves, so after 255 steps under KSA's threshold (ConstraintSim.AddVehicle: 0.005, 255) Bepu
/// sleeps it at the start of a timestep, ConstraintSim.ReadBackFromSim and UpdateVehicleFromSim see an asleep body
/// with constraints and no engine firing and put the craft on rails, and the next situation pass
/// (PhysicsBubble's AnyAnimating test, which the wake postfix answers) takes it off again: one frame on rails every
/// 255 steps, about every 3.8 s.
///
/// UpdateSimFromVehicle is where KSA itself manages a craft body's activity: it wakes the body of a craft off rails,
/// sets MinimumTimestepsUnderThreshold on every call, and rewrites SleepThreshold for a kitten only. It runs for every
/// craft of a bubble from PhysicsBubble.PopulateBepuStatesFromKinematic, once or twice per bubble step (after
/// DetectCollisions finds contact) and always before ConstraintSim.Simulate, so a hold set here is in place before
/// the timestep's Simulation.Sleep. The threshold lives in the body's BodyActivity, which Bepu carries across sleep
/// and wake, so it holds until this postfix releases it; a body added again (a bubble change, a pooled sim's reset)
/// gets KSA's 0.005 from AddVehicle and is held again at its next call.
///
/// Only a body whose craft's tree is in the set is held, and only a body holding <see cref="TowerSleepHold.HoldThreshold"/>
/// (set by nothing else) is released, so no other craft is touched. A kitten is never touched. A craft resting in
/// contact with a held tower shares its island and so cannot sleep while the tower is held either, as Bepu sleeps
/// whole islands; that is a booster in the arms, which a held tower keeps off rails anyway.
///
/// Threading: on a vehicle worker, one job per bubble, with nothing else stepping that bubble's ConstraintSim, so the
/// write to its body activity is the same kind KSA makes in the method itself. <see cref="TowerActuators.Awake"/> is
/// written on the main thread between solves and read here with a volatile read. With no tower held it costs one
/// volatile read, a body activity read and a compare per craft. Never throws into the step.
/// </summary>
internal static class TowerSleepPatch
{
    private static readonly MethodInfo? UpdateSimFromVehicle =
        AccessTools.DeclaredMethod(typeof(ConstraintSim), nameof(ConstraintSim.UpdateSimFromVehicle),
            [typeof(VehicleUpdateState), typeof(double), typeof(double)]);

    private static long _holds;
    private static long _releases;

    /// <summary>How many times a body was held (set never to sleep), on any thread.</summary>
    internal static long Holds => Interlocked.Read(ref _holds);

    /// <summary>How many times a held body got KSA's threshold back, on any thread.</summary>
    internal static long Releases => Interlocked.Read(ref _releases);

    /// <summary>Whether the postfix is on.</summary>
    internal static bool Applied { get; private set; }

    /// <summary>The switch that leaves the patch off, for a test of the old behaviour: KSASTARBASE_SLEEP_HOLD=0 (or off, false).</summary>
    internal const string SwitchVariable = "KSASTARBASE_SLEEP_HOLD";

    /// <summary>Whether <see cref="SwitchVariable"/> turned the patch off at the last <see cref="Apply"/>.</summary>
    internal static bool SwitchedOff { get; private set; }

    /// <summary>Patches UpdateSimFromVehicle. Throws, with nothing patched, when the target is missing.</summary>
    internal static void Apply(Harmony harmony)
    {
        string? off = System.Environment.GetEnvironmentVariable(SwitchVariable)?.Trim();
        SwitchedOff = off == "0" || string.Equals(off, "off", StringComparison.OrdinalIgnoreCase)
            || string.Equals(off, "false", StringComparison.OrdinalIgnoreCase);
        if (SwitchedOff)
        {
            Brutal.Logging.DefaultCategory.Log.Info($"[KSAStarbase] {SwitchVariable}={off}: the tower sleep hold is off, so a tower held awake still sleeps (and goes on rails for a frame) every 255 steps.");
            return;
        }
        MethodInfo target = UpdateSimFromVehicle
            ?? throw new MissingMethodException("ConstraintSim.UpdateSimFromVehicle(VehicleUpdateState, double, double) was not found in this game version.");
        MethodInfo patch = AccessTools.DeclaredMethod(typeof(TowerSleepPatch), nameof(Postfix))
            ?? throw new MissingMethodException("KSAStarbase's own TowerSleepPatch.Postfix was not found.");
        harmony.Patch(target, postfix: new HarmonyMethod(patch) { priority = Priority.Normal });
        Applied = true;
    }

    /// <summary>The unload: the patch is off (Harmony.UnpatchAll took it), and the counters start again.</summary>
    internal static void Reset()
    {
        Applied = false;
        Interlocked.Exchange(ref _holds, 0);
        Interlocked.Exchange(ref _releases, 0);
    }

    private static void Postfix(ConstraintSim __instance, VehicleUpdateState vehicleState)
    {
        try
        {
            if (vehicleState == null || vehicleState.IsKitten || __instance.Simulation is not { } sim)
                return;
            PartTree[] awake = Volatile.Read(ref TowerActuators.Awake);
            ref BodyActivity activity = ref sim.Bodies[vehicleState.BepuHandles.Body].Activity;
            // The common case: no tower held, and this body not one this patch held.
            if (awake.Length == 0 && activity.SleepThreshold != TowerSleepHold.HoldThreshold)
                return;
            bool held = false;
            PartTree? tree = vehicleState.ReadOnlyVehicle?.Parts;
            if (tree != null)
            {
                for (int i = 0; i < awake.Length; i++)
                {
                    if (ReferenceEquals(awake[i], tree))
                    {
                        held = true;
                        break;
                    }
                }
            }
            switch (TowerSleepHold.Decide(held, isKitten: false, activity.SleepThreshold))
            {
                case TowerSleepHold.Action.Hold:
                    activity.SleepThreshold = TowerSleepHold.HoldThreshold;
                    activity.TimestepsUnderThresholdCount = 0;
                    activity.SleepCandidate = false;
                    Interlocked.Increment(ref _holds);
                    Log.InfoOnce("sleep-hold:" + vehicleState.Id, $"'{vehicleState.Id}' is held awake: its body will not sleep while its tower is (logged once per craft).");
                    break;
                case TowerSleepHold.Action.Release:
                    activity.SleepThreshold = TowerSleepHold.StockThreshold;
                    Interlocked.Increment(ref _releases);
                    Log.InfoOnce("sleep-release:" + vehicleState.Id, $"'{vehicleState.Id}' is let go: its body may sleep again (logged once per craft).");
                    break;
            }
        }
        catch (Exception ex)
        {
            // The stock activity stands: the tower still sleeps every 255 steps, as before the patch.
            Log.WarnOnce("sleep:" + ex.GetType().Name, $"Could not hold a tower's body awake (logged once): {ex.Message}");
        }
    }
}
