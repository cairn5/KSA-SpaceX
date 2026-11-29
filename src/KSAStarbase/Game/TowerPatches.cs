using System.Diagnostics.CodeAnalysis;
using System.Numerics;
using System.Reflection;
using System.Runtime.CompilerServices;
using Brutal.Numerics;
using HarmonyLib;
using KSA;
using KSA.Aero;

namespace KSAStarbase;

/// <summary>
/// The mod's Harmony patches, in three blocks. The core block is the per-frame tick (a postfix on
/// Universe.ApplyVehicleSolvers), the save sidecar (postfixes on UncompressedSave.Write and ApplyLoaded) and the wake
/// (a postfix on KeyframeAnimationModule.AnyAnimating); without all of them no tower moves, so they go on together
/// or not at all. The aero block is the Gather postfix alone: without it a tower still moves, and only its first
/// awake step builds a costly mesh. The release block is the Decoupler.Decouple postfix alone (control goes to the
/// stack when a stack leaves the launch mount); without it the player stays on the site craft at a release. The strips
/// block is the ComputeDerivatives postfix alone (<see cref="StripForcePatch"/>: the catch strips' push on the ship);
/// without it the catch runs without strips, CONTACT on the rails as before. Every
/// target is pinned by its signature, and every patch is inert for anything that is not a declared tower or site
/// part. AdvancedFlightComputer and KSAero patch some of the same methods; each patch here
/// has an explicit priority, and the Gather postfix runs first so that the other postfixes see the tower's
/// one-collider source (neither has anything to do for a tree of tower parts).
///
/// The wake and Gather patches count their hits, on whatever thread runs them, and the tick logs the first hit of
/// each once from the main thread, so the log shows that each took effect.
/// </summary>
internal static class TowerPatches
{
    private static readonly MethodInfo? ApplyVehicleSolvers =
        AccessTools.DeclaredMethod(typeof(Universe), nameof(Universe.ApplyVehicleSolvers), Type.EmptyTypes);

    private static readonly MethodInfo? SaveWrite =
        AccessTools.DeclaredMethod(typeof(UncompressedSave), nameof(UncompressedSave.Write), Type.EmptyTypes);

    // Private: the step of a load that calls Universe.DeserializeSave, so its postfix runs once for each save really loaded, on the main thread.
    private static readonly MethodInfo? SaveApplyLoaded =
        AccessTools.DeclaredMethod(typeof(UncompressedSave), "ApplyLoaded", Type.EmptyTypes);

    private static readonly MethodInfo? AnyAnimating =
        AccessTools.DeclaredMethod(typeof(KeyframeAnimationModule), nameof(KeyframeAnimationModule.AnyAnimating), [typeof(ModuleStateList)]);

    private static readonly MethodInfo? Gather =
        AccessTools.DeclaredMethod(typeof(AeroMeshSource), nameof(AeroMeshSource.Gather), [typeof(PartTree)]);

    private static readonly MethodInfo? Decouple =
        AccessTools.DeclaredMethod(typeof(Decoupler), nameof(Decoupler.Decouple), [typeof(Vehicle)]);

    private static long _wakeHits;
    private static long _gatherHits;
    private static int _wakeLogged;
    private static int _gatherLogged;

    internal static long WakeHits => Interlocked.Read(ref _wakeHits);

    internal static long GatherHits => Interlocked.Read(ref _gatherHits);

    /// <summary>Whether the core block is on: the towers move, keep their poses in the save, and stay awake while they move.</summary>
    internal static bool CoreApplied { get; private set; }

    /// <summary>Whether the tower craft gets its one-collider aero source.</summary>
    internal static bool AeroApplied { get; private set; }

    /// <summary>Whether control goes to the stack when a stack is released from a site part.</summary>
    internal static bool ReleaseApplied { get; private set; }

    /// <summary>The core block. Throws, with nothing left patched by it, when a target is missing or a patch fails.</summary>
    internal static void ApplyCore(Harmony harmony)
    {
        MethodInfo tick = Require(ApplyVehicleSolvers, "Universe.ApplyVehicleSolvers()");
        MethodInfo write = Require(SaveWrite, "UncompressedSave.Write()");
        MethodInfo loaded = Require(SaveApplyLoaded, "UncompressedSave.ApplyLoaded()");
        MethodInfo wake = Require(AnyAnimating, "KeyframeAnimationModule.AnyAnimating(ModuleStateList)");
        if (write.ReturnType != typeof(bool) || wake.ReturnType != typeof(bool))
            throw new MissingMethodException("UncompressedSave.Write or KeyframeAnimationModule.AnyAnimating no longer returns bool.");
        var done = new List<(MethodInfo Target, MethodInfo Patch)>();
        try
        {
            Patch(harmony, tick, nameof(FramePostfix), Priority.Normal, done);
            Patch(harmony, write, nameof(SaveWrittenPostfix), Priority.Normal, done);
            Patch(harmony, loaded, nameof(SaveLoadedPostfix), Priority.Normal, done);
            Patch(harmony, wake, nameof(TowerWakePatch.Postfix), Priority.Normal, done, typeof(TowerWakePatch));
        }
        catch
        {
            foreach ((MethodInfo target, MethodInfo patch) in done)
                harmony.Unpatch(target, patch);
            throw;
        }
        CoreApplied = true;
    }

    /// <summary>The aero block. Throws when the target is missing or the patch fails.</summary>
    internal static void ApplyAero(Harmony harmony)
    {
        MethodInfo gather = Require(Gather, "AeroMeshSource.Gather(PartTree)");
        if (gather.ReturnType != typeof(AeroMeshSource))
            throw new MissingMethodException("AeroMeshSource.Gather no longer returns an AeroMeshSource.");
        Patch(harmony, gather, nameof(TowerAeroPatch.Postfix), Priority.First, new List<(MethodInfo, MethodInfo)>(), typeof(TowerAeroPatch));
        AeroApplied = true;
    }

    /// <summary>Whether the catch strips push the ship (<see cref="StripForcePatch"/>).</summary>
    internal static bool StripsApplied => StripForcePatch.Applied;

    /// <summary>The strips block, beside the aero block. Throws when the target is missing or the patch fails.</summary>
    internal static void ApplyStrips(Harmony harmony) => StripForcePatch.Apply(harmony);

    /// <summary>The release block. Throws when the target is missing or the patch fails.</summary>
    internal static void ApplyRelease(Harmony harmony)
    {
        MethodInfo decouple = Require(Decouple, "Decoupler.Decouple(Vehicle)");
        if (decouple.ReturnType != typeof(Vehicle))
            throw new MissingMethodException("Decoupler.Decouple no longer returns the new Vehicle.");
        Patch(harmony, decouple, nameof(SiteReleasePatch.Postfix), Priority.Normal, new List<(MethodInfo, MethodInfo)>(), typeof(SiteReleasePatch));
        ReleaseApplied = true;
    }

    private static MethodInfo Require(MethodInfo? method, string name)
        => method ?? throw new MissingMethodException($"{name} was not found in this game version.");

    private static void Patch(Harmony harmony, MethodInfo target, string postfix, int priority, List<(MethodInfo, MethodInfo)> done, Type? owner = null)
    {
        MethodInfo patch = AccessTools.DeclaredMethod(owner ?? typeof(TowerPatches), postfix)
            ?? throw new MissingMethodException($"KSAStarbase's own {postfix} was not found.");
        harmony.Patch(target, postfix: new HarmonyMethod(patch) { priority = priority });
        done.Add((target, patch));
    }

    // Universe.ApplyVehicleSolvers: the tower tick. Never throws into the frame.
    private static void FramePostfix()
    {
        Perf.Poll();
        using var perf = Perf.Tick.Time();
        try
        {
            TowerActuators.Tick();
        }
        catch (Exception ex)
        {
            Log.WarnOnce("tick:" + ex.GetType().Name, $"The tower tick threw (logged once): {ex}");
        }
    }

    // UncompressedSave.Write: the poses go beside the save just written. A failed write keeps the old file.
    private static void SaveWrittenPostfix(UncompressedSave __instance, bool __result)
    {
        if (__result)
            TowerSaveFile.OnSaveWritten(__instance.Id ?? "", __instance.Directory);
    }

    // UncompressedSave.ApplyLoaded: the world was just rebuilt from the save. The old towers are gone; the saved poses go back on before the first step.
    private static void SaveLoadedPostfix(UncompressedSave __instance)
    {
        try
        {
            TowerActuators.ResetWorldState();
        }
        catch (Exception ex)
        {
            Log.WarnOnce("load-reset:" + ex.GetType().Name, $"Could not reset the tower state at a save load: {ex}");
        }
        TowerSaveFile.OnSaveLoaded(__instance.Id ?? "", __instance.Directory);
    }

    internal static void NoteWakeHit() => Interlocked.Increment(ref _wakeHits);

    internal static void NoteGatherHit() => Interlocked.Increment(ref _gatherHits);

    /// <summary>Main thread: one line for the first hit of each patch.</summary>
    internal static void LogFirstHits()
    {
        if (Volatile.Read(ref _wakeLogged) == 0 && WakeHits > 0 && Interlocked.Exchange(ref _wakeLogged, 1) == 0)
            Log.Info("The wake patch keeps a moving tower off rails (first hit).");
        if (Volatile.Read(ref _gatherLogged) == 0 && GatherHits > 0 && Interlocked.Exchange(ref _gatherLogged, 1) == 0)
            Log.Info("A tower craft got its one-collider aero source (first hit).");
        StripForcePatch.LogFirstHit();
    }

    /// <summary>The unload: the patches are off, and the counters start again.</summary>
    internal static void Reset()
    {
        CoreApplied = false;
        AeroApplied = false;
        ReleaseApplied = false;
        StripForcePatch.Reset();
        Interlocked.Exchange(ref _wakeHits, 0);
        Interlocked.Exchange(ref _gatherHits, 0);
        Interlocked.Exchange(ref _wakeLogged, 0);
        Interlocked.Exchange(ref _gatherLogged, 0);
    }
}

/// <summary>
/// A postfix on <see cref="KeyframeAnimationModule.AnyAnimating"/>, which PhysicsBubble asks on the vehicle workers
/// whether a craft must stay off rails, as stock does for a playing part animation. It turns false into true for
/// the trees in <see cref="TowerActuators.Awake"/> and leaves every other answer alone. The set holds trees and the
/// postfix reads their States at call time, because a tree replaces its States when it rebuilds. With no tower
/// moving it costs one volatile read.
/// </summary>
internal static class TowerWakePatch
{
    internal static void Postfix(ModuleStateList states, ref bool __result)
    {
        if (__result)
            return;
        using var perf = Perf.Wake.Time();
        PartTree[] awake = Volatile.Read(ref TowerActuators.Awake);
        for (int i = 0; i < awake.Length; i++)
        {
            if (ReferenceEquals(awake[i].States, states))
            {
                __result = true;
                TowerPatches.NoteWakeHit();
                return;
            }
        }
    }
}

/// <summary>
/// A first-priority postfix on <see cref="AeroMeshSource.Gather"/>. A tree made only of declared tower and site parts
/// (the site craft: the mount with the tower, or a tower alone) gets a source built from one small collider that no
/// actuator moves, instead of every collider of a 143 m lattice and the mount, so PartTree.RefreshAerodynamics builds
/// a trivial mesh and the first awake step's AwaitAerodynamics is cheap. A tree that holds site parts and others (a
/// stack on the mount, before its release) gets the stock source without the site parts' colliders, so the stack's
/// own mesh is built (and AFC's aero sweeps on the pad see the stack, not the lattice). Every other tree keeps the
/// stock source untouched. Poses are composed as stock Gather composes them. May run on any thread: it reads the part
/// tree as stock Gather does.
/// </summary>
internal static class TowerAeroPatch
{
    internal static void Postfix(PartTree tree, ref AeroMeshSource __result)
    {
        using var perf = Perf.Gather.Time();
        try
        {
            if (tree == null || !TowerRegistry.HoldsSitePart(tree))
                return;
            AeroMeshSource? source;
            if (TowerRegistry.OnlySiteParts(tree))
            {
                if (!TryTrivialSource(tree, out source))
                    return;
            }
            else if (!TryGatherWithoutSite(tree, out source))
                return;
            __result = source;
            TowerPatches.NoteGatherHit();
        }
        catch (Exception ex)
        {
            // The stock source stands: a costly mesh is better than none.
            Log.WarnOnce("gather:" + ex.GetType().Name, $"The tower aero source could not be built, so the tower keeps its full mesh: {ex.Message}");
        }
    }

    private static bool TryTrivialSource(PartTree tree, [NotNullWhen(true)] out AeroMeshSource? source)
    {
        source = null;
        var names = new List<string>();
        ColliderModule? best = null;
        int bestIndex = -1;
        double bestVolume = double.PositiveInfinity;
        ReadOnlySpan<Part> parts = tree.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            Part part = parts[i];
            if (part.IsSubPart)
                continue;
            int index = names.Count;
            names.Add(part.Template.Id);
            TowerSpec? spec = TowerRegistry.TowerOf(part.Template.Id);
            Span<ColliderModule> colliders = part.SubtreeModules.Get<ColliderModule>();
            for (int k = 0; k < colliders.Length; k++)
            {
                ColliderModule c = colliders[k];
                // From the declaration, not the bound state, which may not exist yet: a collider that moves would change the source with every pose.
                if (spec != null && OnMovingSubpart(c.Parent, spec))
                    continue;
                double volume = c.VolumeCubicMetres;
                if (double.IsFinite(volume) && volume > 0.0 && volume < bestVolume)
                {
                    best = c;
                    bestIndex = index;
                    bestVolume = volume;
                }
            }
        }
        if (best == null)
            return false;

        // As stock Gather: the parent's unit axes give the orientation (the collider has its own scale), then the collider's own place in the part.
        double4x4 m = best.Parent.ComputeMatrixAsmb2VehicleAsmb();
        Vector3 x = Vector3.Normalize(new Vector3((float)m.M11, (float)m.M12, (float)m.M13));
        Vector3 y = Vector3.Normalize(new Vector3((float)m.M21, (float)m.M22, (float)m.M23));
        Vector3 z = Vector3.Normalize(new Vector3((float)m.M31, (float)m.M32, (float)m.M33));
        var basis = new Matrix4x4(x.X, x.Y, x.Z, 0f, y.X, y.Y, y.Z, 0f, z.X, z.Y, z.Z, 0f, 0f, 0f, 0f, 1f);
        Quaternion parentRotation = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(basis));
        var parentPosition = new Vector3((float)m.M41, (float)m.M42, (float)m.M43);
        Quaternion rotation = Quaternion.Concatenate(best.Collider2PartAsmb.ToBepu(), parentRotation);
        Vector3 position = parentPosition + Vector3.Transform(best.PositionPartAsmb.ToBepu(), parentRotation);
        float scale = (float)best.Scale;
        if (!(scale > 0f) || !float.IsFinite(scale) || !float.IsFinite(rotation.LengthSquared()) || !float.IsFinite(position.LengthSquared()))
            return false;

        var builder = new AeroShapeSetBuilder();
        if (!builder.TryAdd(best.ShapeTemplate, scale, rotation, position, bestIndex))
            return false;
        AeroShapeSet shapes = builder.Build();
        if (shapes.Count == 0)
            return false;

        // The same inputs give the same hash, so AerodynamicsBuilder sees an unchanged tower as up to date. Stock's
        // own hash is internal; this FNV mix stands in for it, and only ever meets itself, since a tower tree always
        // gets this source. TryAdd uses shared hulls, so the source has no hull pool to clear.
        ulong hash = Mix(Mix(14695981039346656037UL, (uint)names.Count), unchecked((uint)RuntimeHelpers.GetHashCode(best.ShapeTemplate)));
        hash = MixFloat(hash, scale);
        hash = MixFloat(MixFloat(MixFloat(MixFloat(hash, rotation.X), rotation.Y), rotation.Z), rotation.W);
        hash = MixFloat(MixFloat(MixFloat(hash, position.X), position.Y), position.Z);
        source = new AeroMeshSource(shapes, names.ToArray(), hash == 0 ? 1UL : hash);
        return true;
    }

    // Stock Gather with the site parts' colliders left out (their names stay, so the indices are stock's). False when
    // nothing is left (a site craft with only colliderless parts on it): the stock source stands then.
    private static bool TryGatherWithoutSite(PartTree tree, [NotNullWhen(true)] out AeroMeshSource? source)
    {
        source = null;
        var builder = new AeroShapeSetBuilder();
        var names = new List<string>();
        ulong hash = 14695981039346656037UL;
        int added = 0;
        ReadOnlySpan<Part> parts = tree.Parts;
        for (int i = 0; i < parts.Length; i++)
        {
            Part part = parts[i];
            if (part.IsSubPart)
                continue;
            int index = names.Count;
            names.Add(part.Template.Id);
            hash = Mix(hash, (uint)index);
            if (TowerRegistry.IsSitePart(part.Template.Id))
                continue;
            Span<ColliderModule> colliders = part.SubtreeModules.Get<ColliderModule>();
            for (int k = 0; k < colliders.Length; k++)
            {
                ColliderModule c = colliders[k];
                if (!TryPose(c, out Quaternion rotation, out Vector3 position, out float scale))
                    continue;
                if (!builder.TryAdd(c.ShapeTemplate, scale, rotation, position, index))
                    continue;
                added++;
                hash = Mix(Mix(hash, (uint)index), unchecked((uint)RuntimeHelpers.GetHashCode(c.ShapeTemplate)));
                hash = MixFloat(hash, scale);
                hash = MixFloat(MixFloat(MixFloat(MixFloat(hash, rotation.X), rotation.Y), rotation.Z), rotation.W);
                hash = MixFloat(MixFloat(MixFloat(hash, position.X), position.Y), position.Z);
            }
        }
        if (added == 0)
            return false;
        AeroShapeSet shapes = builder.Build();
        if (shapes.Count == 0)
            return false;
        source = new AeroMeshSource(shapes, names.ToArray(), hash == 0 ? 1UL : hash);
        return true;
    }

    // A collider's pose in the craft's assembly frame, as stock Gather composes it: the parent's unit axes, then the collider's own place in the part.
    private static bool TryPose(ColliderModule c, out Quaternion rotation, out Vector3 position, out float scale)
    {
        double4x4 m = c.Parent.ComputeMatrixAsmb2VehicleAsmb();
        Vector3 x = Vector3.Normalize(new Vector3((float)m.M11, (float)m.M12, (float)m.M13));
        Vector3 y = Vector3.Normalize(new Vector3((float)m.M21, (float)m.M22, (float)m.M23));
        Vector3 z = Vector3.Normalize(new Vector3((float)m.M31, (float)m.M32, (float)m.M33));
        var basis = new Matrix4x4(x.X, x.Y, x.Z, 0f, y.X, y.Y, y.Z, 0f, z.X, z.Y, z.Z, 0f, 0f, 0f, 0f, 1f);
        Quaternion parentRotation = Quaternion.Normalize(Quaternion.CreateFromRotationMatrix(basis));
        var parentPosition = new Vector3((float)m.M41, (float)m.M42, (float)m.M43);
        rotation = Quaternion.Concatenate(c.Collider2PartAsmb.ToBepu(), parentRotation);
        position = parentPosition + Vector3.Transform(c.PositionPartAsmb.ToBepu(), parentRotation);
        scale = (float)c.Scale;
        return scale > 0f && float.IsFinite(scale) && float.IsFinite(rotation.LengthSquared()) && float.IsFinite(position.LengthSquared());
    }

    // Whether the part is one of the tower's moving subparts or rides on one.
    private static bool OnMovingSubpart(Part part, TowerSpec spec)
    {
        for (Part? p = part; p != null && p.IsSubPart; p = p.PartParent)
        {
            string? id = p.Template?.Id;
            foreach (ActuatorSpec a in spec.Actuators)
                if (string.Equals(a.SubpartId, id, StringComparison.Ordinal))
                    return true;
        }
        return false;
    }

    private static ulong Mix(ulong hash, uint value) => unchecked((hash ^ value) * 1099511628211UL);

    private static ulong MixFloat(ulong hash, float value) => Mix(hash, BitConverter.SingleToUInt32Bits(value));
}

/// <summary>
/// A postfix on Decoupler.Decouple(Vehicle): the release of a stack from a site part (the launch mount's
/// _connectorBooster). KSA splits the child side of the connection off as a new craft and, unlike an undock, leaves
/// control where it was. With the mount as the root (vehicles/starbase), the stack is the child: the player would be
/// left on the site craft and the stack would fly on unflown. So when the decoupler is on a site part, the craft that
/// keeps that part is now site parts only, the new craft holds none, and the player was on the site craft, control
/// goes to the stack, and the camera with it if it followed the site, as an undock hands them over. With the stack
/// as the root, the site is the new craft and nothing changes here. Main thread (the input events' decouple).
/// </summary>
internal static class SiteReleasePatch
{
    internal static void Postfix(Decoupler __instance, Vehicle? __result)
    {
        try
        {
            if (__result == null || __result.IsDisposed || !TowerRegistry.AnySitePart)
                return;
            Part? part = __instance.Parent?.FullPart;
            if (part == null || !TowerRegistry.IsSitePart(part.Template.Id))
                return;
            Vehicle? site = part.Tree?.OwningVehicle;
            if (site == null || site.IsDisposed || ReferenceEquals(site, __result))
                return;
            if (!TowerRegistry.OnlySiteParts(site.Parts) || TowerRegistry.HoldsSitePart(__result.Parts))
                return;
            if (!ReferenceEquals(Program.ControlledVehicle, site))
                return;
            Camera camera = Program.GetHoveredCamera();
            if (ReferenceEquals(camera.Following, site))
                camera.SetFollow(__result, tidalLocking: true, changeControl: false, alert: false);
            Program.ControlledVehicle = __result;
            Log.Info($"Released '{__result.Id}' from the site part '{part.Template.Id}': control goes to it, '{site.Id}' stays on the pad.");
        }
        catch (Exception ex)
        {
            Log.WarnOnce("release:" + ex.GetType().Name, $"Could not hand control to a released stack (logged once): {ex.Message}");
        }
    }
}
