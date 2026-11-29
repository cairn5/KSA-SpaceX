using System.Reflection;
using System.Runtime.CompilerServices;
using Brutal.Numerics;
using HarmonyLib;
using KSA;

namespace KSAStarbase;

/// <summary>
/// One frame's strip push, immutable, as <see cref="CatchController"/> publishes it on the main thread: the caught
/// ship's tree, and the force and the torque about her centre of mass in her body frame (what
/// <see cref="Disturbances.AddPrecomputedForceBody"/> takes); the tower's reaction likewise (only with
/// <see cref="StripForcePatch.Reaction"/> on); the tick it was worked out in; and the controller that owns it.
/// </summary>
internal sealed record StripForce(object Owner, PartTree Ship, float3 ForceBody, float3 TorqueBody, PartTree? Tower, float3 TowerForceBody,
    float3 TowerTorqueBody, long Frame);

/// <summary>
/// The sprung catch strips' push on the ship (<see cref="CatchStrips"/>): a Harmony postfix on the static
/// PhysicsStates.ComputeDerivatives(in BubbleOrigin, in KinematicStates, in VehicleProperties, in PhysicsEnvironment,
/// double, double, double3, double3, ReadOnlySpan&lt;ActiveNozzle&gt;, ReadOnlySpan&lt;ActiveChute&gt;, PartTree?), the force
/// function every integrator calls for each craft (the constrained step once per outer substep for the Bepu chunks,
/// Velocity Verlet and RK8 per stage), which adds the push to the caught ship's Disturbances as a body force and torque.
/// A disturbance never enters PartContactLoad, so the stroke costs the pins nothing, where a strip collider would
/// arrest the ship rigidly at first touch. Checked against the KSA.dll installed on 2026-11-29 (decompiled): the
/// overload is a plain static member (not AggressiveInlining) of the PhysicsStates ref struct, and the constrained step
/// (through ReadOnlyPhysicsStates), Velocity Verlet and RK8 (through the instance overload) all call it.
/// <list type="bullet">
/// <item>The push is worked out from the ship as measured at the tower tick and held over the next frame (a zero-order
/// hold; the strip is massless, so nothing else carries over). A snapshot more than <see cref="MaxAgeFrames"/> ticks old
/// is not applied, so a catch that stops being stepped stops pushing.</item>
/// <item>Only calls with a step (dt above 0) are the integrator's: AdvancedFlightComputer calls the same function for its
/// aero sweeps with dt 0, and its live wrench takes the difference of two calls, so neither reads the push as
/// air.</item>
/// <item>The reaction on the tower is off unless KSASTARBASE_STRIP_REACTION=1: the tower stands on the ground, and a
/// push on its craft would only wake it.</item>
/// <item>STRIP TEST (KSASTARBASE_STRIP_TEST=1, or the catch window's box) adds a known <see cref="TestShare"/> of the
/// weight upward through the centre of mass while the catch is armed with a ship in range, so a flight can confirm that
/// AFC measures +0.1 g before trusting the strips with a catch.</item>
/// </list>
/// Threading: the postfix runs on the vehicle workers, any number at once, and only reads the snapshot
/// (<see cref="Volatile.Read{T}(ref T)"/>); the main thread replaces it whole (<see cref="Volatile.Write{T}(ref T, T)"/>).
/// With no snapshot it costs one volatile read. Never throws into the step.
/// </summary>
internal static class StripForcePatch
{
    // No static field here names a game value type: the class is touched every tower tick (NextFrame, LogFirstHit) and by
    // every catch, so a static initializer that failed to load one (a later KSA build renaming a physics struct) would
    // rethrow TypeInitializationException on every touch and stop every tower, where it should cost only the strips.
    // The patch target is looked up in Apply, inside Mod's try.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static MethodInfo? FindComputeDerivatives() => AccessTools.DeclaredMethod(typeof(PhysicsStates), nameof(PhysicsStates.ComputeDerivatives),
    [
        typeof(BubbleOrigin).MakeByRefType(), typeof(KinematicStates).MakeByRefType(), typeof(VehicleProperties).MakeByRefType(),
        typeof(PhysicsEnvironment).MakeByRefType(), typeof(double), typeof(double), typeof(double3), typeof(double3),
        typeof(ReadOnlySpan<ActiveNozzle>), typeof(ReadOnlySpan<ActiveChute>), typeof(PartTree),
    ]);

    /// <summary>A snapshot this many tower ticks old is still applied (the frame after its tick, and one more for a frame the tick ran late in).</summary>
    public const long MaxAgeFrames = 2;

    /// <summary>STRIP TEST's push, of the ship's weight.</summary>
    public const double TestShare = 0.1;

    internal const string ReactionVariable = "KSASTARBASE_STRIP_REACTION";
    internal const string TestVariable = "KSASTARBASE_STRIP_TEST";

    private static StripForce? _current;
    private static long _frame;
    private static long _hits;
    private static int _hitLogged;

    /// <summary>Whether the postfix is on. Without it the catch runs with no strips at all (CatchController), so CONTACT is the rails' again.</summary>
    internal static bool Applied { get; private set; }

    /// <summary>The tower takes the strips' reaction (KSASTARBASE_STRIP_REACTION=1); off by default.</summary>
    internal static bool Reaction { get; private set; }

    /// <summary>STRIP TEST: a known 0.1 W upward while the catch is armed with a ship (KSASTARBASE_STRIP_TEST=1 starts with it on; the catch window toggles it).</summary>
    internal static bool Test;

    /// <summary>The snapshot the workers apply now, for the window.</summary>
    internal static StripForce? Current => Volatile.Read(ref _current);

    internal static long Frame => Volatile.Read(ref _frame);

    internal static long Hits => Interlocked.Read(ref _hits);

    /// <summary>Patches ComputeDerivatives. Throws, with nothing patched, when the target is missing.</summary>
    internal static void Apply(Harmony harmony)
    {
        Reaction = System.Environment.GetEnvironmentVariable(ReactionVariable)?.Trim() == "1";
        Test = System.Environment.GetEnvironmentVariable(TestVariable)?.Trim() == "1";
        MethodInfo target = FindComputeDerivatives()
            ?? throw new MissingMethodException("The static PhysicsStates.ComputeDerivatives(in BubbleOrigin, ..., PartTree?) was not found in this game version.");
        if (!target.IsStatic || target.ReturnType != typeof(Disturbances))
            throw new MissingMethodException("PhysicsStates.ComputeDerivatives is no longer a static function returning Disturbances.");
        MethodInfo patch = AccessTools.DeclaredMethod(typeof(StripForcePatch), nameof(Postfix))
            ?? throw new MissingMethodException("KSAStarbase's own StripForcePatch.Postfix was not found.");
        harmony.Patch(target, postfix: new HarmonyMethod(patch) { priority = Priority.Normal });
        Applied = true;
        if (Reaction)
            Log.Info($"{ReactionVariable}=1: the catch strips push back on the tower too.");
        if (Test)
            Log.Info($"{TestVariable}=1: STRIP TEST is on: an armed catch pushes its ship up with {TestShare:0.0} of her weight.");
    }

    /// <summary>The start of a tower tick, main thread: the snapshots of the last ticks age by one; a tick off 1x clears them (the catch does not push in warp or pause).</summary>
    internal static void NextFrame(bool held)
    {
        Interlocked.Increment(ref _frame);
        if (held)
            Clear();
    }

    /// <summary>Main thread: this frame's push, replacing the last.</summary>
    internal static void Publish(StripForce force) => Volatile.Write(ref _current, force);

    /// <summary>Main thread: no push, if the one there is <paramref name="owner"/>'s (another catch's stands).</summary>
    internal static void ClearOwn(object owner)
    {
        StripForce? f = Volatile.Read(ref _current);
        if (f != null && ReferenceEquals(f.Owner, owner))
            Volatile.Write(ref _current, null);
    }

    internal static void Clear() => Volatile.Write(ref _current, null);

    /// <summary>Main thread: one line for the first push applied.</summary>
    internal static void LogFirstHit()
    {
        if (Volatile.Read(ref _hitLogged) == 0 && Hits > 0 && Interlocked.Exchange(ref _hitLogged, 1) == 0)
            Log.Info("The catch strips pushed a ship (first hit of the force patch).");
    }

    /// <summary>The unload: the patch is off (Harmony.UnpatchAll took it), no push, and the counters start again.</summary>
    internal static void Reset()
    {
        Applied = false;
        Clear();
        Interlocked.Exchange(ref _frame, 0);
        Interlocked.Exchange(ref _hits, 0);
        Interlocked.Exchange(ref _hitLogged, 0);
    }

    private static void Postfix(PartTree? parts, double dt, ref Disturbances __result)
    {
        StripForce? f = Volatile.Read(ref _current);
        if (f == null || parts == null || !(dt > 0.0))
            return;
        try
        {
            if (Volatile.Read(ref _frame) - f.Frame > MaxAgeFrames)
                return;
            if (ReferenceEquals(parts, f.Ship))
            {
                __result.AddPrecomputedForceBody(f.ForceBody, f.TorqueBody);
                Interlocked.Increment(ref _hits);
            }
            else if (f.Tower != null && ReferenceEquals(parts, f.Tower))
                __result.AddPrecomputedForceBody(f.TowerForceBody, f.TowerTorqueBody);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("strip-force:" + ex.GetType().Name, $"The catch strips' push could not be applied (logged once): {ex.Message}");
        }
    }
}
