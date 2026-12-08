using Brutal.Numerics;
using KSA;

namespace KSAStarbase.Doors;

/// <summary>
/// Swings the declared doors of every craft in the system, once a frame on the main thread, from a postfix on
/// Universe.ApplyVehicleSolvers: the same frame stage as the launch tower's tick (<see cref="TowerActuators"/>), and
/// posed the same way. A door's subparts go to their rest pose turned about its hinge
/// (<see cref="DoorMotion.Pose"/>); then the part's bounds are recomputed, its colliders flagged so the compound is
/// refitted on the next solve, and the vehicle-frame caches of the moved subparts and colliders filled here, so the
/// workers only read them. The aero mesh stays as built: the doors fly closed as far as stock aero sees them.
///
/// A craft whose doors moved in the last <see cref="AwakeHoldS"/> is in <see cref="Awake"/>, which the wake postfix
/// (on KeyframeAnimationModule.AnyAnimating) uses to keep it off rails while the colliders move. While the sim does
/// not run at 1x nothing moves, and the targets wait for 1x, as the tower's commands do.
///
/// The angles go beside each save (<see cref="SaveFileName"/>), keyed on the craft's id, the part template and its
/// ordinal among that craft's parts of the template, and come back at a load before the first step: KSA's own save
/// rebuilds subparts at their template pose.
/// </summary>
internal static class DoorActuators
{
    internal const string SaveFileName = "ksastarship-doors.toml";
    internal const double AwakeHoldS = 0.5;

    private const string SaveHeader = "# KSAStarship payload bay door angles (degrees open) of the craft in this save, written with the save by KSAStarbase.dll.";

    /// <summary>The trees whose doors moved lately. Written on the main thread, read by the wake postfix on the vehicle workers.</summary>
    internal static PartTree[] Awake = [];

    private static readonly List<PartTree> _awakeNext = new();
    private static readonly List<(Vehicle Vehicle, DoorState State)> _live = new();
    private static double _lastSim = double.NaN;
    private static CelestialSystem? _lastSystem;

    /// <summary>The door parts seen in the last tick.</summary>
    internal static IReadOnlyList<(Vehicle Vehicle, DoorState State)> Live => _live;

    /// <summary>Whether the last tick held the doors because the sim was not at 1x.</summary>
    internal static bool HeldByWarp { get; private set; }

    internal static void FramePostfix()
    {
        try
        {
            Tick();
        }
        catch (Exception ex)
        {
            Log.WarnOnce("doors-tick:" + ex.GetType().Name, $"Doors: the tick threw (logged once): {ex}");
        }
    }

    private static void Tick()
    {
        CelestialSystem? system = Universe.CurrentSystem;
        if (!ReferenceEquals(system, _lastSystem))
        {
            ResetWorldState();
            _lastSystem = system;
        }
        _live.Clear();
        _awakeNext.Clear();
        if (system == null)
        {
            Volatile.Write(ref Awake, []);
            return;
        }
        double now = Universe.GetElapsedSeconds();
        double dt = double.IsNaN(_lastSim) || !double.IsFinite(now) ? 0.0 : Math.Max(0.0, now - _lastSim);
        _lastSim = now;
        bool held = Math.Abs(Universe.GetSimulationSpeed() - 1.0) > 1e-9;
        HeldByWarp = held;

        foreach (Astronomical body in system.All.AsSpan())
        {
            if (body is not Vehicle vehicle || vehicle.IsDisposed || vehicle.Parts is not { IsDisposed: false } tree)
                continue;
            foreach (Part part in tree.Parts)
            {
                if (part.IsSubPart || DoorFeature.DoorsOf(part.Template?.Id) is not { } doors)
                    continue;
                DoorState s = DoorState.For(part, doors);
                _live.Add((vehicle, s));
                if (!s.Bound)
                    continue;
                bool moved = false;
                if (!held)
                {
                    for (int i = 0; i < s.Doors.Length; i++)
                    {
                        double next = DoorMotion.Step(s.Angle[i], s.Target[i], s.Doors[i].RateDps, s.Doors[i].OpenDeg, dt);
                        moved |= next != s.Angle[i];
                        s.Angle[i] = next;
                    }
                }
                if (moved)
                    s.LastMoveSim = now;
                if (s.PoseDirty || PoseOwed(s))
                    Pose(s);
                if (!held && (s.Busy || now - s.LastMoveSim < AwakeHoldS) && !_awakeNext.Contains(tree))
                    _awakeNext.Add(tree);
            }
        }
        Volatile.Write(ref Awake, _awakeNext.Count == 0 ? [] : _awakeNext.ToArray());
    }

    private static bool PoseOwed(DoorState s)
    {
        for (int i = 0; i < s.Doors.Length; i++)
            if (DoorMotion.ShouldPose(s.Applied[i], s.Angle[i], s.Target[i]))
                return true;
        return false;
    }

    internal static void PoseNow(DoorState s)
    {
        if (s.Bound)
            Pose(s);
    }

    private static void Pose(DoorState s)
    {
        for (int i = 0; i < s.Doors.Length; i++)
        {
            s.Applied[i] = s.Angle[i];
            foreach (Part sub in s.Subparts[i])
            {
                double3 restP = sub.PositionParentAsmbSafe;
                doubleQuat restQ = sub.Asmb2ParentAsmbSafe;
                (TowerVec3 p, TowerQuat q) = DoorMotion.Pose(s.Doors[i], s.Angle[i],
                    new TowerVec3(restP.X, restP.Y, restP.Z), new TowerQuat(restQ.X, restQ.Y, restQ.Z, restQ.W));
                // Both setters clear the subpart's own cached vehicle-frame values; they leave the aero mesh alone.
                sub.PositionParentAsmb = new double3(p.X, p.Y, p.Z);
                sub.Asmb2ParentAsmb = new doubleQuat(q.X, q.Y, q.Z, q.W);
            }
        }
        foreach (Part rider in s.Riders)
            rider.ResetCachedPosMatrixValues();

        Part part = s.Part;
        part.UpdateBounds();
        Span<ColliderModule> colliders = part.SubtreeModules.Get<ColliderModule>();
        for (int i = 0; i < colliders.Length; i++)
            colliders[i].NeedsColliderUpdate = true;
        foreach (Part[] subs in s.Subparts)
            foreach (Part sub in subs)
                Warm(sub);
        foreach (Part rider in s.Riders)
            Warm(rider);
        for (int i = 0; i < colliders.Length; i++)
        {
            _ = colliders[i].PositionVehicleAsmb;
            _ = colliders[i].Collider2VehicleAsmb;
        }
        s.PoseDirty = false;
    }

    private static void Warm(Part part)
    {
        _ = part.PositionVehicleAsmb;
        _ = part.Asmb2VehicleAsmb;
        _ = part.MatrixAsmb2VehicleAsmb;
    }

    /// <summary>Sets every door of <paramref name="s"/> (or the one named <paramref name="name"/>) moving to fully open or closed.</summary>
    internal static void Command(DoorState s, bool open, string? name = null)
    {
        for (int i = 0; i < s.Doors.Length; i++)
            if (name == null || s.Doors[i].Name == name)
                s.Target[i] = open ? s.Doors[i].OpenDeg : 0.0;
    }

    /// <summary>Stops every door of <paramref name="s"/> where it is.</summary>
    internal static void Stop(DoorState s)
    {
        for (int i = 0; i < s.Doors.Length; i++)
            s.Target[i] = s.Angle[i];
    }

    // KeyframeAnimationModule.AnyAnimating: true for a tree whose doors are moving, as stock answers for a playing part animation.
    internal static void WakePostfix(ModuleStateList states, ref bool __result)
    {
        if (__result)
            return;
        PartTree[] awake = Volatile.Read(ref Awake);
        for (int i = 0; i < awake.Length; i++)
        {
            if (ReferenceEquals(awake[i].States, states))
            {
                __result = true;
                return;
            }
        }
    }

    // UncompressedSave.Write: the angles go beside the save just written.
    internal static void SaveWrittenPostfix(UncompressedSave __instance, bool __result)
    {
        if (!__result)
            return;
        try
        {
            WriteTo(__instance.Directory, Universe.CurrentSystem);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("doors-save:" + ex.GetType().Name, $"Doors: could not write the door angles into save '{__instance.Id}', so its doors load closed: {ex.Message}");
        }
    }

    // UncompressedSave.ApplyLoaded: the old craft are gone; the saved angles go back on before the first step.
    internal static void SaveLoadedPostfix(UncompressedSave __instance)
    {
        try
        {
            ResetWorldState();
            RestoreFrom(__instance.Id ?? "", __instance.Directory, Universe.CurrentSystem);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("doors-load:" + ex.GetType().Name, $"Doors: could not read the door angles of save '{__instance.Id}', so its doors stay closed: {ex.Message}");
        }
    }

    private static void WriteTo(DirectoryInfo? directory, CelestialSystem? system)
    {
        if (directory == null || system == null)
            return;
        var records = new List<TowerSaveRecord>();
        foreach (Astronomical body in system.All.AsSpan())
        {
            if (body is not Vehicle vehicle || vehicle.IsDisposed || vehicle.Parts is not { IsDisposed: false } tree)
                continue;
            var ordinals = new Dictionary<string, int>(StringComparer.Ordinal);
            foreach (Part part in tree.Parts)
            {
                if (part.IsSubPart || part.Template?.Id is not { } id || DoorFeature.DoorsOf(id) == null)
                    continue;
                int ordinal = ordinals.GetValueOrDefault(id);
                ordinals[id] = ordinal + 1;
                if (DoorState.Existing(part) is not { Bound: true } s)
                    continue;
                var values = new List<(string, double)>();
                bool any = false;
                for (int i = 0; i < s.Doors.Length; i++)
                {
                    // Where it is heading: a door caught mid-swing by the save loads where it was going.
                    values.Add((s.Doors[i].Name, s.Target[i]));
                    any |= s.Target[i] != 0.0 || s.Angle[i] != 0.0;
                }
                if (any)
                    records.Add(new TowerSaveRecord(vehicle.Id, id, ordinal, values));
            }
        }
        directory.Refresh();
        if (!directory.Exists)
            return;
        string path = Path.Combine(directory.FullName, SaveFileName);
        if (records.Count == 0)
        {
            if (File.Exists(path))
                File.Delete(path);
            return;
        }
        string temp = path + "." + Guid.NewGuid().ToString("N") + ".tmp";
        try
        {
            using (var writer = new StreamWriter(temp))
                TowerSaveText.Write(writer, records, SaveHeader);
            File.Move(temp, path, overwrite: true);
        }
        finally
        {
            if (File.Exists(temp))
                File.Delete(temp);
        }
    }

    private static void RestoreFrom(string saveId, DirectoryInfo? directory, CelestialSystem? system)
    {
        if (directory == null || system == null)
            return;
        string path = Path.Combine(directory.FullName, SaveFileName);
        if (!File.Exists(path))
            return;
        var notes = new List<string>();
        int restored = 0;
        foreach (TowerSaveRecord record in TowerSaveText.Parse(File.ReadAllLines(path), notes))
        {
            if (!system.All.TryGet(record.Vehicle, out Astronomical? found) || found is not Vehicle vehicle || vehicle.IsDisposed
                || vehicle.Parts is not { IsDisposed: false } tree)
            {
                notes.Add($"craft '{record.Vehicle}' is not in the save");
                continue;
            }
            if (DoorFeature.DoorsOf(record.Part) is not { } doors)
            {
                notes.Add($"part '{record.Part}' has no declared doors");
                continue;
            }
            Part? part = NthPart(tree, record.Part, record.Ordinal);
            if (part == null)
            {
                notes.Add($"craft '{record.Vehicle}' has no part '{record.Part}' number {record.Ordinal}");
                continue;
            }
            DoorState s = DoorState.For(part, doors);
            if (!s.Bound)
                continue;
            foreach ((string name, double value) in record.Values)
            {
                int i = Array.FindIndex(s.Doors, d => d.Name == name);
                if (i < 0 || !double.IsFinite(value))
                {
                    notes.Add($"door '{name}' of '{record.Part}' is not declared");
                    continue;
                }
                s.Angle[i] = s.Target[i] = Math.Clamp(value, 0.0, s.Doors[i].OpenDeg);
            }
            PoseNow(s);
            restored++;
        }
        if (notes.Count > 0)
            Log.Warning($"Doors of save '{saveId}': {restored} part(s) restored; {string.Join("; ", notes)}.");
        else if (restored > 0)
            Log.Info($"Doors of save '{saveId}': {restored} part(s) restored.");
    }

    private static Part? NthPart(PartTree tree, string partId, int ordinal)
    {
        int seen = 0;
        foreach (Part part in tree.Parts)
        {
            if (part.IsSubPart || !string.Equals(part.Template?.Id, partId, StringComparison.Ordinal))
                continue;
            if (seen++ == ordinal)
                return part;
        }
        return null;
    }

    internal static void ResetWorldState()
    {
        Volatile.Write(ref Awake, []);
        _awakeNext.Clear();
        _live.Clear();
        _lastSim = double.NaN;
        _lastSystem = Universe.CurrentSystem;
    }
}
