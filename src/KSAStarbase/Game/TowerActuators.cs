using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>
/// Moves the declared tower parts of every craft in the system, once a frame on the main thread, from the postfix of
/// Universe.ApplyVehicleSolvers (<see cref="TowerPatches"/>). Program.PrepareFrame runs that after it has waited for
/// the vehicle solvers and before the input events, PartTree.FlushDirtyDerived and the next solve, so no worker reads
/// a part while it is posed here, a split in the input events builds the new craft's compound from the posed
/// colliders, and a later catch tracker reads the booster from the step that just ended. KSAero's FlushDirtyDerived
/// prefix runs in the same window; this one is a frame stage earlier, which only matters for that tracker.
///
/// Each tower steps its limiter in sim seconds and poses its subparts when an actuator has moved by a quantum. A
/// subpart's pose is its rest pose (PositionParentAsmbSafe, Asmb2ParentAsmbSafe, which the Part keeps from its
/// template) moved by the composed displacement of <see cref="TowerKinematics"/>. Then the part's bounds are
/// recomputed and every collider of the part is flagged, so Vehicle.UpdateColliderCompound refits the compound on
/// the next solve, as stock part animation and KSAero's surfaces do; and the vehicle-frame caches of the moved
/// subparts and their colliders are filled here, so the workers only ever read them. A tower that moved in the last
/// <see cref="AwakeHoldS"/> is in <see cref="Awake"/>, which keeps its craft off rails (<see cref="TowerWakePatch"/>),
/// and leaves it after that, so the craft can settle and sleep. While the sim does not run at 1x nothing moves, the
/// commands are kept, and nothing is kept awake.
/// </summary>
internal static class TowerActuators
{
    /// <summary>The trees of the towers that moved lately. Written here on the main thread, read by the wake postfix on the vehicle workers.</summary>
    internal static PartTree[] Awake = [];

    /// <summary>How long a tower stays awake after its last move, s of sim time.</summary>
    internal const double AwakeHoldS = 0.5;

    private static readonly List<PartTree> _awakeNext = new();
    private static readonly List<TowerHandle> _live = new();
    private static TowerHandle[] _liveSnapshot = [];
    private static double _lastSim = double.NaN;
    private static CelestialSystem? _lastSystem;
    private static TowerRigid[] _scratch = new TowerRigid[8];

    /// <summary>The bound and refused towers seen in the last tick, in the order of the system's craft.</summary>
    internal static ReadOnlySpan<TowerHandle> Live => _liveSnapshot;

    /// <summary>Whether the last tick held every tower because the sim was not at 1x.</summary>
    internal static bool HeldByWarp { get; private set; }

    internal static void Tick()
    {
        TowerPatches.LogFirstHits();
        CelestialSystem? system = Universe.CurrentSystem;
        if (!ReferenceEquals(system, _lastSystem))
        {
            // A system swap with no save load: the towers of the old system are gone. A load has reset already.
            ResetWorldState();
            _lastSystem = system;
        }
        if (system == null)
            return;

        double now = Universe.GetElapsedSeconds();
        // A load or a jump back in time takes no step.
        double dt = double.IsNaN(_lastSim) || !double.IsFinite(now) ? 0.0 : Math.Max(0.0, now - _lastSim);
        _lastSim = now;
        // Time warp (and pause, and the editor's speed 0): the limiter holds, the commands wait for 1x.
        bool held = Math.Abs(Universe.GetSimulationSpeed() - 1.0) > 1e-9;
        HeldByWarp = held;
        // The catch strips' pushes age by a tick, and none is applied off 1x.
        StripForcePatch.NextFrame(held);

        _awakeNext.Clear();
        _live.Clear();
        ReadOnlySpan<Astronomical> bodies = system.All.AsSpan();
        foreach (Astronomical body in bodies)
        {
            if (body is not Vehicle vehicle || vehicle.IsDisposed)
                continue;
            PartTree? tree = vehicle.Parts;
            if (tree == null || tree.IsDisposed)
                continue;
            ReadOnlySpan<Part> parts = tree.Parts;
            for (int i = 0; i < parts.Length; i++)
            {
                Part part = parts[i];
                if (part.IsSubPart || TowerRegistry.TowerOf(part.Template?.Id) is not { } spec)
                    continue;
                TowerState s = TowerState.For(part, spec);
                var handle = new TowerHandle(vehicle, part, s);
                _live.Add(handle);
                if (!s.Bound)
                    continue;
                StepTower(handle, dt, held, bodies);
                if (!held && now - s.LastMoveSim < AwakeHoldS && !_awakeNext.Contains(tree))
                    _awakeNext.Add(tree);
            }
        }

        // The catches: their reports to the ship's flight computer, the trees they keep awake, the warp they refuse.
        using (Perf.Catch.Time()) CatchManager.AfterTowers(_awakeNext, now, dt, held);
        if (!SameTrees(Awake, _awakeNext))
            Volatile.Write(ref Awake, _awakeNext.Count == 0 ? [] : _awakeNext.ToArray());
        if (!SameHandles(_liveSnapshot, _live))
            _liveSnapshot = _live.ToArray();
        TowerSeat.Tick();
    }

    private static void StepTower(TowerHandle t, double dt, bool held, ReadOnlySpan<Astronomical> bodies)
    {
        TowerState s = t.State;
        // A tracker drives its actuators afresh each tick; whatever it does not drive, the limiter holds.
        Array.Clear(s.Motion.Driven);
        if (s.Owner == TowerOwner.Tracker && s.Tracker is { } tracker)
        {
            try
            {
                tracker.Update(t, dt);
            }
            catch (Exception ex)
            {
                Log.WarnOnce("tracker:" + ex.GetType().Name, $"A tower tracker threw, so tower '{s.Spec.Name}' on '{t.Vehicle.Id}' is back under manual control: {ex}");
                LaunchTowers.TakeOver(s, TowerOwner.Manual);
            }
        }
        // An actuator that returns (a catch strip) goes back to rest in any tick nothing drives it: its command, set
        // directly, so the tower stays with whoever holds it.
        for (int i = 0; i < s.Spec.Actuators.Length; i++)
            if (s.Spec.Actuators[i].Returns && !s.Motion.Driven[i] && s.Motion.Command[i] != 0.0)
                TowerLimiter.SetCommand(s.Spec, s.Motion, i, 0.0);

        s.Held = held;
        // Only a tower that has somewhere to go pays for the look at the other craft.
        s.NearContact = !held && s.Busy && OtherCraftNear(t.Vehicle, t.Part, bodies);
        if (TowerLimiter.Step(s.Spec, s.Motion, dt, held, s.NearContact))
            s.LastMoveSim = _lastSim;
        if (s.PoseDirty || PoseOwed(s))
            Pose(s);
    }

    private static bool PoseOwed(TowerState s)
    {
        for (int i = 0; i < s.Spec.Actuators.Length; i++)
            if (TowerLimiter.ShouldPose(s.Spec.Actuators[i], s.Applied[i], s.Motion.Current[i], s.Motion.Velocity[i], s.Motion.Driven[i]))
                return true;
        return false;
    }

    /// <summary>Poses a tower at its current values now, as a restore does before the first step.</summary>
    internal static void PoseNow(TowerState s)
    {
        if (s.Bound)
            Pose(s);
    }

    private static void Pose(TowerState s)
    {
        TowerSpec spec = s.Spec;
        int n = spec.Actuators.Length;
        Array.Copy(s.Motion.Current, s.Applied, n);
        if (_scratch.Length < n)
            _scratch = new TowerRigid[n];
        Span<TowerRigid> d = _scratch.AsSpan(0, n);
        TowerKinematics.Compose(spec.Actuators, s.Pivots, s.Applied, d);
        for (int i = 0; i < n; i++)
        {
            // A catch strip the prefab does not have yet (TowerState.Bind) has nothing to pose.
            if (s.Subparts[i] is not { } sub)
                continue;
            TowerVec3 position = d[i].Apply(TowerState.ToTower(sub.PositionParentAsmbSafe));
            doubleQuat rest = sub.Asmb2ParentAsmbSafe;
            TowerQuat turned = TowerQuat.Then(new TowerQuat(rest.X, rest.Y, rest.Z, rest.W), d[i].R);
            // Both setters clear the subpart's cached vehicle-frame values and invalidate its render transform. For a subpart they leave the aero mesh alone.
            sub.PositionParentAsmb = TowerState.ToGame(position);
            sub.Asmb2ParentAsmb = new doubleQuat(turned.X, turned.Y, turned.Z, turned.W);
        }
        // A subpart's setters clear its own caches only; those below it would keep the old pose.
        foreach (Part rider in s.Riders)
            rider.ResetCachedPosMatrixValues();

        Part part = s.Part;
        part.UpdateBounds();
        Span<ColliderModule> colliders = part.SubtreeModules.Get<ColliderModule>();
        for (int i = 0; i < colliders.Length; i++)
            colliders[i].NeedsColliderUpdate = true;

        // The vehicle-frame values of a part are caches that the first reader fills. Fill them here on the main
        // thread, so the workers that refit the compound and draw the part only read them.
        foreach (Part? sub in s.Subparts)
            if (sub != null)
                Warm(sub);
        foreach (Part rider in s.Riders)
            Warm(rider);
        for (int i = 0; i < colliders.Length; i++)
        {
            _ = colliders[i].PositionVehicleAsmb;
            _ = colliders[i].Collider2VehicleAsmb;
        }
        s.PoseDirty = false;
        s.PoseCount++;
    }

    private static void Warm(Part part)
    {
        _ = part.PositionVehicleAsmb;
        _ = part.Asmb2VehicleAsmb;
        _ = part.MatrixAsmb2VehicleAsmb;
    }

    // Conservative: another craft's centre of mass, in the tower part's frame, inside the part's box grown by that craft's bounding sphere.
    private static bool OtherCraftNear(Vehicle tower, Part part, ReadOnlySpan<Astronomical> bodies)
    {
        (double3 min, double3 max) = part.BoundingBoxPartAsmb;
        if (!(min.X <= max.X) || !(min.Y <= max.Y) || !(min.Z <= max.Z))
            return false;
        // A cheap first cut: the box's half diagonal from its centre, plus the other craft's sphere.
        double3 centre = 0.5 * (min + max);
        double halfDiagonal = 0.5 * (max - min).Length();
        foreach (Astronomical body in bodies)
        {
            if (body is not Vehicle other || other.IsDisposed || ReferenceEquals(other, tower) || !ReferenceEquals(other.Parent, tower.Parent))
                continue;
            double3 local = LaunchTowers.CceToTower(tower, part, other.GetPositionCce());
            double r = other.BoundingSphereRadiusBody;
            if (!double.IsFinite(r) || r < 0.0)
                r = 0.0;
            if ((local - centre).Length() > halfDiagonal + r)
                continue;
            if (local.X >= min.X - r && local.X <= max.X + r
                && local.Y >= min.Y - r && local.Y <= max.Y + r
                && local.Z >= min.Z - r && local.Z <= max.Z + r)
                return true;
        }
        return false;
    }

    /// <summary>A save load or a system swap: the towers of the old world are gone, and the first tick of the new one takes no step.</summary>
    internal static void ResetWorldState()
    {
        Volatile.Write(ref Awake, []);
        _awakeNext.Clear();
        _live.Clear();
        _liveSnapshot = [];
        _lastSim = double.NaN;
        _lastSystem = Universe.CurrentSystem;
        HeldByWarp = false;
        StripForcePatch.Clear();
        TowerSeat.Reset();
        CatchManager.ResetWorldState();
    }

    /// <summary>The unload: also forgets the system, so a later load starts clean.</summary>
    internal static void Reset()
    {
        ResetWorldState();
        _lastSystem = null;
    }

    private static bool SameTrees(PartTree[] current, List<PartTree> next)
    {
        if (current.Length != next.Count)
            return false;
        for (int i = 0; i < current.Length; i++)
            if (!ReferenceEquals(current[i], next[i]))
                return false;
        return true;
    }

    private static bool SameHandles(TowerHandle[] current, List<TowerHandle> next)
    {
        if (current.Length != next.Count)
            return false;
        for (int i = 0; i < current.Length; i++)
            if (!ReferenceEquals(current[i].Vehicle, next[i].Vehicle) || !ReferenceEquals(current[i].Part, next[i].Part) || !ReferenceEquals(current[i].State, next[i].State))
                return false;
        return true;
    }

    /// <summary>Whether any craft in the system holds a declared tower part. For the HOOKS OFF line while the patches are off.</summary>
    internal static bool AnyDeclaredTowerLoaded()
    {
        CelestialSystem? system = Universe.CurrentSystem;
        if (system == null)
            return false;
        foreach (Astronomical body in system.All.AsSpan())
        {
            if (body is Vehicle vehicle && !vehicle.IsDisposed && TowerRegistry.HoldsTower(vehicle.Parts))
                return true;
        }
        return false;
    }
}
