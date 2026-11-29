using System.Runtime.CompilerServices;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase;

/// <summary>
/// The catch on one tower part that declares [[catchArms]]: the game side of <see cref="CatchCore"/>. ARM claims the
/// tower (<see cref="LaunchTowers.Claim"/>) with this controller as its tracker; each tick, before the limiter, it
/// measures the ship in the tower frame, reads AFC's plan and the contact sensor, steps the core and poses both arms
/// with <see cref="LaunchTowers.Drive"/>. CONTACT sets the tower's CAUGHT hold, which a takeover keeps. ARM first
/// commands the tower to its <see cref="ReadyPreset"/> pose (the carriage to the catch height, the QD arm clear) and arms
/// once the carriage is at rest there; the carriage is not driven after that. Main thread only.
/// </summary>
internal sealed class CatchController : ITowerTracker
{
    /// <summary>A ship farther than this from the tower is never picked, m.</summary>
    public const double PickRangeM = 500.0;

    /// <summary>Plans whose site is farther than this from the tower's catch target are ignored, m.</summary>
    public const double SiteMatchM = 50.0;

    public readonly CatchArmsSpec Spec;
    public readonly CatchCore Core;
    public readonly int Port, Stbd;
    public readonly int[] Frozen;

    public Vehicle? Ship;
    public CatchPointSpec? Point;
    public bool PickedByHand;
    public double ClampSetpointN;
    public FeedMode Feed = FeedMode.Auto;
    public CatchForces Forces = CatchForces.None(CatchSensorStatus.Off);
    public double PlanAge = double.NaN;
    public string PlanNote = "";
    public string WarpNote = "";
    public double LastDt;

    /// <summary>The tower was taken from the catch and the catch has let go of it (or holds a ship without driving).</summary>
    public bool Detached;

    /// <summary>DUMMY TARGET (game test G1): a synthetic ship on the catch target, moved by the window's sliders; no AFC, no sensor.</summary>
    public bool DummyOn;
    public float DummyDz = 8f, DummyEz, DummyEy;
    private TowerVec3 _dummyLast;
    private bool _dummyHave;

    /// <summary>The Starship's numbers, for the dummy when no mod declares a catch point.</summary>
    private static readonly CatchPointSpec DummyPoint = new("DUMMY", "DUMMY", 0.0, 0.0, new TowerVec3(1, 0, 0), new TowerVec3(0, 1, 0),
        2.939, 4.936, 0.15, 0.10, 4.5, 3.0, [], "KSAStarbase");
    private readonly List<Vehicle> _pick = new();

    private CatchCommands _pending;
    private AfcCatchPlan? _plan;
    private long _planId = long.MinValue;
    private ReadOnlyMemory<double> _planMemory;
    private bool _planForHere;
    private readonly TowerRigid[] _scratch;

    public CatchController(TowerSpec tower, CatchArmsSpec spec)
    {
        Spec = spec;
        Core = new CatchCore(spec);
        Port = tower.IndexOf(spec.Port);
        Stbd = tower.IndexOf(spec.Starboard);
        ClampSetpointN = spec.Clamp.DefaultN;
        var frozen = new List<int>();
        foreach (int arm in new[] { Port, Stbd })
            for (int p = tower.Actuators[arm].Parent; p >= 0; p = tower.Actuators[p].Parent)
                if (!frozen.Contains(p))
                    frozen.Add(p);
        Frozen = frozen.ToArray();
        _scratch = new TowerRigid[tower.Actuators.Length];
    }

    /// <summary>A button press for the next tick. ARM, and any button while the tower was taken from a held catch, claims the tower.</summary>
    public void Press(TowerHandle t, CatchCommands c)
    {
        if (c.Arm || ((c.Release || c.ForceRelease || c.Clamp) && Core.Machine.NoOpen) || (c.Abort && Core.Machine.Drives))
        {
            LaunchTowers.Claim(t, this, this);
            Detached = false;
        }
        if (c.Disarm || c.Abort)
            ArmWhenReady = false;
        // ARM first takes the tower to its catch pose (the CATCH-READY preset, the arms aside: the catch poses those), then
        // arms once the carriage is at rest there (ArmCheck), each tick in Run.
        if (c.Arm && !Core.Machine.NoOpen && Core.State is CatchState.Standby && CommandReadyPose(t))
            ArmWhenReady = true;
        else
            _pending.Arm |= c.Arm;
        _pending.Disarm |= c.Disarm;
        _pending.Abort |= c.Abort;
        _pending.Release |= c.Release;
        _pending.ForceRelease |= c.ForceRelease;
        _pending.Clamp |= c.Clamp;
    }

    public bool Owns(TowerHandle t) => t.State.Owner == TowerOwner.Tracker && ReferenceEquals(t.State.OwnerToken, this);

    void ITowerTracker.Update(TowerHandle tower, double dt) => Run(tower, dt);

    private void Run(TowerHandle t, double dt)
    {
        LastDt = dt;
        Detached = false;
        if (!DummyOn && (!ShipValid() || (!PickedByHand && Core.State is CatchState.Standby or CatchState.Armed)))
            PickShip(t);
        if (!DummyOn)
            _dummyHave = false;
        CatchInput input = BuildInput(t, dt);
        if (ArmWhenReady && input.ArmAllowed)
        {
            ArmWhenReady = false;
            _pending.Arm = true;
        }
        input.Commands = _pending;
        _pending = default;
        Core.Step(input);
        Apply(t);
    }

    /// <summary>The tower preset ARM takes the tower to before it arms: the carriage (what the arms ride) at the catch height and the QD arm clear.</summary>
    public const string ReadyPreset = "CATCH-READY";

    /// <summary>ARM was pressed and the tower is on its way to <see cref="ReadyPreset"/>: the catch arms once the carriage is at rest there.</summary>
    public bool ArmWhenReady { get; private set; }

    // Commands every actuator of ReadyPreset but the two arms, as the tracker. True when one of them still has to move.
    private bool CommandReadyPose(TowerHandle t)
    {
        if (t.Spec.Preset(ReadyPreset) is not { } preset)
            return false;
        bool moves = false;
        foreach ((int actuator, double value) in preset.Values)
        {
            if (actuator == Port || actuator == Stbd)
                continue;
            TowerMotion m = t.State.Motion;
            if (Math.Abs(m.Current[actuator] - value) > 1e-6 || m.Velocity[actuator] != 0.0)
                moves = true;
            LaunchTowers.Command(t, actuator, value, TowerOwner.Tracker, this);
        }
        if (moves)
            Log.Info($"Catch on '{t.Spec.Name}': ARM takes the tower to {ReadyPreset} first, then arms.");
        return moves;
    }

    /// <summary>Poses the arms and keeps the CAUGHT hold in step with NO-OPEN.</summary>
    private void Apply(TowerHandle t)
    {
        if (Core.Machine.Drives)
        {
            LaunchTowers.Drive(t, Port, this, Core.Arms[0].PoseValue, Core.Arms[0].PoseVelocity);
            LaunchTowers.Drive(t, Stbd, this, Core.Arms[1].PoseValue, Core.Arms[1].PoseVelocity);
        }
        SyncCaught(t);
        if (!Core.Machine.Drives && !ArmWhenReady && Owns(t))
            LaunchTowers.Release(t, this);
    }

    public void SyncCaught(TowerHandle t)
    {
        if (Core.Machine.NoOpen && !t.State.Caught)
            LaunchTowers.SetCaught(t, true, [Port, Stbd], Frozen);
        else if (!Core.Machine.NoOpen && t.State.Caught)
            LaunchTowers.SetCaught(t, false, [], []);
    }

    /// <summary>A ship found resting on the rails after a load: HOLD with NO-OPEN and no clamp, the tower claimed.</summary>
    public void Adopt(TowerHandle t, Vehicle ship, CatchPointSpec point)
    {
        Ship = ship;
        Point = point;
        PickedByHand = true;
        CatchInput input = BuildInput(t, 0.0);
        Core.Adopt(input);
        LaunchTowers.Claim(t, this, this);
        SyncCaught(t);
        Log.Info($"Catch on '{t.Spec.Name}': '{ship.Id}' rests on the rails after the load, so the arms hold it (no clamp; CLAMP in the window).");
    }

    /// <summary>Whether a candidate ship rests on these rails now.</summary>
    public bool RestsOnRails(TowerHandle t, Vehicle ship, CatchPointSpec point)
    {
        Vehicle? keepShip = Ship;
        CatchPointSpec? keepPoint = Point;
        Ship = ship;
        Point = point;
        CatchInput input = BuildInput(t, 0.0);
        Ship = keepShip;
        Point = keepPoint;
        return CatchCore.RestsOnRails(input);
    }

    private bool ShipValid() => Ship is { IsDisposed: false } && Point != null;

    /// <summary>The ship the window picks, or null for the nearest one with a declared catch point.</summary>
    public void Pick(TowerHandle t, Vehicle? ship)
    {
        if (Core.State is not (CatchState.Standby or CatchState.Armed))
            return;
        if (ship == null)
        {
            PickedByHand = false;
            PickShip(t);
            return;
        }
        if (PointOf(ship) is { } p)
        {
            Ship = ship;
            Point = p;
            PickedByHand = true;
        }
    }

    private void PickShip(TowerHandle t)
    {
        Vehicle? best = null;
        CatchPointSpec? bestPoint = null;
        double bestD = PickRangeM;
        Candidates(t, _pick);
        foreach (Vehicle v in _pick)
        {
            double d = (v.GetPositionCce() - t.Vehicle.GetPositionCce()).Length();
            if (d < bestD && PointOf(v) is { } p)
            {
                best = v;
                bestPoint = p;
                bestD = d;
            }
        }
        if (best != null || Core.State is CatchState.Standby or CatchState.Armed)
        {
            Ship = best;
            Point = bestPoint;
        }
    }

    /// <summary>The craft near the tower that carry a declared catch point, into <paramref name="into"/>.</summary>
    public static void Candidates(TowerHandle t, List<Vehicle> into)
    {
        into.Clear();
        if (Universe.CurrentSystem is not { } system || !CatchRegistry.AnyPoint)
            return;
        foreach (Astronomical body in system.All.AsSpan())
        {
            if (body is not Vehicle v || v.IsDisposed || ReferenceEquals(v, t.Vehicle) || !ReferenceEquals(v.Parent, t.Vehicle.Parent))
                continue;
            if ((v.GetPositionCce() - t.Vehicle.GetPositionCce()).Length() > PickRangeM)
                continue;
            if (PointOf(v) != null)
                into.Add(v);
        }
    }

    public static CatchPointSpec? PointOf(Vehicle v) => PartOf(v) is { } part ? CatchRegistry.PointOf(part.Template?.Id) : null;

    private static Part? PartOf(Vehicle v)
    {
        if (v.Parts is not { IsDisposed: false } tree)
            return null;
        foreach (Part p in tree.Parts)
            if (CatchRegistry.PointOf(p.Template?.Id) != null)
                return p;
        return null;
    }

    #region Measurement

    private CatchInput BuildInput(TowerHandle t, double dt)
    {
        TowerSpec spec = t.Spec;
        TowerMotion m = t.State.Motion;
        TowerKinematics.Compose(spec.Actuators, t.State.Pivots, m.Current, _scratch);
        ArmFrame port = Frame(t, Port, +1);
        ArmFrame stbd = Frame(t, Stbd, -1);
        TowerVec3 target = spec.BoosterAxis ?? new TowerVec3(0.0, 32.0, 0.0);
        double now = Universe.GetElapsedSeconds();
        var input = new CatchInput
        {
            Now = now,
            Dt = dt,
            DtNext = dt > 0.0 ? dt : 1.0 / 60.0,
            Port = port,
            Stbd = stbd,
            PortValue = m.Current[Port],
            StbdValue = m.Current[Stbd],
            PortVelocity = m.Velocity[Port],
            StbdVelocity = m.Velocity[Stbd],
            PortClamped = m.DrivenClamped[Port],
            StbdClamped = m.DrivenClamped[Stbd],
            TargetY = target.Y,
            TargetZ = target.Z,
            ClampSetpointN = ClampSetpointN,
            Feed = Feed,
            ArmRefusal = "",
        };
        double r = t.Vehicle.GetPositionCce().Length();
        input.Gravity = r > 1.0 ? t.Vehicle.Parent.Mu / (r * r) : 9.81;
        (input.ArmAllowed, input.ArmRefusal) = ArmCheck(t);

        if (DummyOn)
        {
            CatchPointSpec dp = CatchRegistry.Points.Count > 0 ? CatchRegistry.Points[0] : DummyPoint;
            var c = new TowerVec3(port.DatumX + DummyDz, target.Y + DummyEy, target.Z + DummyEz);
            TowerVec3 v = _dummyHave && dt > 0.0 ? (c - _dummyLast) * (1.0 / dt) : default;
            _dummyLast = c;
            _dummyHave = true;
            input.Ship = new CatchShip
            {
                Present = true,
                Axis = new ShipAxis(c, new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), v),
                MassKg = 120e3,
                InertiaAcross = 120e3 * 50.0 * 50.0 / 12.0,
                ComToCatchM = 12.0,
                Point = dp,
            };
            Forces = CatchForces.None(CatchSensorStatus.Off);
            input.Forces = Forces;
            _plan = null;
            PlanAge = double.NaN;
            PlanNote = "DUMMY TARGET";
        }
        else if (Ship is { IsDisposed: false } ship && Point is { } point && PartOf(ship) is { } shipPart)
        {
            input.Ship = Measure(t, ship, shipPart, point);
            ReadPlan(t, ship, input.Ship.ComToCatchM, now);
            input.Plan = _plan;
            input.PlanForHere = _planForHere;
            TowerVec3 padPort = port.PadCentre(port.PhiOfValue(m.Current[Port]));
            TowerVec3 padStbd = stbd.PadCentre(stbd.PhiOfValue(m.Current[Stbd]));
            Forces = CatchContactSensor.Read(t, ship, port.DatumX, padPort, padStbd, input.Ship.Axis.At(port.DatumX).Z);
            input.Forces = Forces;
        }
        else
        {
            Forces = CatchForces.None(CatchSensorStatus.Off);
            input.Forces = Forces;
            _plan = null;
            PlanAge = double.NaN;
        }
        return input;
    }

    private ArmFrame Frame(TowerHandle t, int index, int sigma)
    {
        ActuatorSpec a = t.Spec.Actuators[index];
        TowerVec3 pivot = t.State.Pivots[index];
        TowerVec3 hinge = a.Parent >= 0 ? _scratch[a.Parent].Apply(pivot) : pivot;
        return new ArmFrame(sigma, hinge.Y, hinge.Z, hinge.X + Spec.DatumUpM, Spec, a.DisplayBase, a.Min, a.Max);
    }

    // ARM needs the carriage (what the arms ride) at rest on its command, every interlock guard clear, and 1x.
    private (bool, string) ArmCheck(TowerHandle t)
    {
        TowerMotion m = t.State.Motion;
        foreach (int p in Frozen)
            if (m.Velocity[p] != 0.0 || m.Command[p] != m.Current[p])
                return (false, t.Spec.Actuators[p].Label + " IS MOVING");
        foreach (InterlockSpec rule in t.Spec.Interlocks)
            if (!rule.GuardClear(m.Current[rule.Guard]))
                return (false, t.Spec.Actuators[rule.Guard].Label + " IS OUT");
        if (Math.Abs(Universe.GetSimulationSpeed() - 1.0) > 1e-9)
            return (false, "NOT AT 1X");
        if (Core.Machine.NoOpen)
            return (false, "A SHIP IS HELD");
        return (true, "");
    }

    private static TowerVec3 PartPointToTower(TowerHandle t, Vehicle ship, Part part, TowerVec3 local)
    {
        double3 asmb = TowerState.ToGame(local).Transform(part.Asmb2VehicleAsmb) + part.PositionVehicleAsmb;
        double3 cce = (asmb - ship.CenterOfMassAsmb).Transform(ship.Asmb2Cce) + ship.GetPositionCce();
        return TowerState.ToTower(LaunchTowers.CceToTower(t, cce));
    }

    private static double3 CceDirToTower(TowerHandle t, double3 dirCce)
        => dirCce.Transform(t.Vehicle.Asmb2Cce.Inverse()).Transform(t.Part.Asmb2VehicleAsmb.Inverse());

    private static CatchShip Measure(TowerHandle t, Vehicle ship, Part part, CatchPointSpec point)
    {
        TowerVec3 c = PartPointToTower(t, ship, part, point.CatchPoint);
        double3 upAsmb = TowerState.ToGame(point.Up).Transform(part.Asmb2VehicleAsmb);
        double3 pinAsmb = TowerState.ToGame(point.PinLine).Transform(part.Asmb2VehicleAsmb);
        double3 upCce = upAsmb.Transform(ship.Asmb2Cce), pinCce = pinAsmb.Transform(ship.Asmb2Cce);
        TowerVec3 up = Unit(TowerState.ToTower(CceDirToTower(t, upCce)));
        TowerVec3 pin = Unit(TowerState.ToTower(CceDirToTower(t, pinCce)));

        // The catch point's velocity relative to the tower: the ship's, plus its turn about its centre of mass, less the
        // velocity of the tower-fixed point where it is. CCE does not turn with the body, and the tower is fixed to the
        // ground, so that point moves with the body's turn about the tower's centre of mass (CatchKinematics).
        double3 cAsmb = TowerState.ToGame(point.CatchPoint).Transform(part.Asmb2VehicleAsmb) + part.PositionVehicleAsmb;
        double3 arm = (cAsmb - ship.CenterOfMassAsmb).Transform(ship.Asmb2Cce);
        double3 omega = ship.BodyRates.Transform(ship.Body2Cce);
        double3 fromTower = arm + ship.GetPositionCce() - t.Vehicle.GetPositionCce();
        double3 towerOmega = t.Vehicle.Parent.GetAngularVelocityCce();
        TowerVec3 rel = CatchKinematics.RelativeVelocity(Tv(ship.GetVelocityCce()), Tv(omega), Tv(arm), Tv(t.Vehicle.GetVelocityCce()), Tv(towerOmega), Tv(fromTower));
        TowerVec3 v = TowerState.ToTower(CceDirToTower(t, new double3(rel.X, rel.Y, rel.Z)));
        TowerVec3 w = TowerState.ToTower(CceDirToTower(t, omega - towerOmega));

        ref readonly MassProperties props = ref ship.TotalMassPropsBody;
        double across = 0.5 * (props.Inertia.YY + props.Inertia.ZZ);
        double comToCatch = double3.Dot(cAsmb - ship.CenterOfMassAsmb, upAsmb);
        return new CatchShip
        {
            Present = true,
            Axis = new ShipAxis(c, up, pin, v, w),
            MassKg = ship.TotalMass,
            InertiaAcross = across,
            ComToCatchM = comToCatch,
            Point = point,
        };
    }

    // A CCE vector as plain numbers, axes unchanged (not a tower-frame conversion).
    private static TowerVec3 Tv(double3 v) => new(v.X, v.Y, v.Z);

    private static TowerVec3 Unit(TowerVec3 v)
    {
        double l = v.Length();
        return l > 1e-12 ? v * (1.0 / l) : new TowerVec3(1, 0, 0);
    }

    // AFC's plan: a new PlanId builds the ENU-to-tower map once (both ends are fixed to the ground) and checks the site.
    private void ReadPlan(TowerHandle t, Vehicle ship, double comToCatch, double now)
    {
        ReadOnlyMemory<double> mem = Feed == FeedMode.Off || Feed == FeedMode.Extrapolated ? default : AfcBridge.Plan(ship);
        if (mem.Length == 0)
        {
            _plan = null;
            _planMemory = default;
            PlanAge = double.NaN;
            PlanNote = AfcBridge.HasPlans ? "NO PLAN" : "AFC NOT FOUND";
            return;
        }
        if (!PlanSampler.TryReadHeader(mem.Span, out PlanHeader h, out string why))
        {
            Log.WarnOnce("afc-layout:" + why, $"AFC's published trajectory is not understood ({why}), so the catch runs without it.");
            _plan = null;
            PlanNote = "PLAN NOT UNDERSTOOD";
            return;
        }
        if (_plan == null || h.PlanId != _planId || !mem.Equals(_planMemory))
        {
            _planId = h.PlanId;
            _planMemory = mem;
            IParentBody parent = t.Vehicle.Parent;
            doubleQuat ccf2Cce = parent.GetCcf2Cce();
            TowerVec3 ToTowerPoint(TowerVec3 ccf) => TowerState.ToTower(LaunchTowers.CceToTower(t, TowerState.ToGame(ccf).Transform(ccf2Cce)));
            TowerVec3 ToTowerDir(TowerVec3 ccf) => TowerState.ToTower(CceDirToTower(t, TowerState.ToGame(ccf).Transform(ccf2Cce)));
            var frame = new PlanFrame(ToTowerPoint(h.OriginCcf), ToTowerDir(h.E), ToTowerDir(h.N), ToTowerDir(h.U));
            _plan = new AfcCatchPlan(mem.ToArray(), h, frame, comToCatch);
            TowerVec3 target = t.Spec.BoosterAxis ?? new TowerVec3(0.0, 32.0, 0.0);
            double3 targetCce = LaunchTowers.TowerToCce(t, TowerState.ToGame(target));
            TowerVec3 targetCcf = TowerState.ToTower(targetCce.Transform(ccf2Cce.Inverse()));
            double miss = PlanSampler.SiteMiss(h, targetCcf);
            bool body = Math.Abs(h.BodyMeanRadius - parent.MeanRadius) <= Math.Max(1.0, 1e-6 * parent.MeanRadius);
            _planForHere = miss <= SiteMatchM && body;
            PlanNote = _planForHere ? "" : !body ? "PLAN FOR ANOTHER BODY" : $"PLAN AIMS {miss:0} m AWAY";
        }
        _plan.ComToCatchM = comToCatch;
        PlanAge = now - _plan.Header.AdoptedAt;
    }

    #endregion
}

/// <summary>
/// The catches of the loaded towers: one <see cref="CatchController"/> per tower part with [[catchArms]], made on
/// first use. Once a frame, after every tower has stepped, it reports to each held or waved-off ship's flight
/// computer, keeps the armed towers and the caught ships awake, refuses time warp while a ship is caught, notices a
/// takeover, and in the first seconds after a load re-adopts a ship found resting on the rails.
/// </summary>
internal static class CatchManager
{
    private static readonly ConditionalWeakTable<TowerState, CatchController> Controllers = new();
    private static double _adoptUntil = double.NaN;
    private static double _loadAt = double.NaN;
    private static readonly List<Vehicle> _candidates = new();

    /// <summary>The re-adopt runs this long after a load, s of sim time.</summary>
    public const double AdoptWindowS = 3.0;

    public static CatchController? For(TowerHandle t)
    {
        if (!t.Usable || CatchRegistry.ArmsOf(t.Spec.PartId) is not { } arms)
            return null;
        if (Controllers.TryGetValue(t.State, out CatchController? c))
            return c;
        int port = t.Spec.IndexOf(arms.Port), stbd = t.Spec.IndexOf(arms.Starboard);
        if (port < 0 || stbd < 0)
            return null;
        c = new CatchController(t.Spec, arms);
        Controllers.AddOrUpdate(t.State, c);
        return c;
    }

    public static CatchController? Existing(TowerHandle t) => Controllers.TryGetValue(t.State, out CatchController? c) ? c : null;

    internal static void AfterTowers(List<PartTree> awake, double now, double dt, bool held)
    {
        if (CatchRegistry.Arms.Count == 0)
            return;
        if (double.IsNaN(_loadAt))
        {
            _loadAt = now;
            _adoptUntil = now + AdoptWindowS;
        }
        foreach (TowerHandle t in LaunchTowers.Loaded)
        {
            if (!t.Usable)
                continue;
            CatchController? c = Existing(t);
            if (c == null && now <= _adoptUntil && !held)
                c = For(t);
            if (c == null)
                continue;
            try
            {
                Tend(c, t, awake, now);
            }
            catch (Exception ex)
            {
                Log.WarnOnce("catch-tend:" + ex.GetType().Name, $"The catch's frame upkeep threw (logged once): {ex}");
            }
        }
    }

    private static void Tend(CatchController c, TowerHandle t, List<PartTree> awake, double now)
    {
        CatchMachine m = c.Core.Machine;
        if (m.Drives && !c.Owns(t) && !c.Detached)
        {
            c.Core.Detach("TAKEN OVER BY A MANUAL MOVE");
            c.Detached = true;
            c.SyncCaught(t);
        }
        if (m.NoOpen && c.Ship is not { IsDisposed: false })
        {
            // The held ship is gone: nothing left to hold, and the latch goes with it.
            m.Step(now, 0.0, default, default);
            c.Core.Detach("SHIP GONE");
            c.SyncCaught(t);
        }

        // Re-adopt after a load.
        if (now <= _adoptUntil && m.State == CatchState.Standby && !m.NoOpen)
        {
            CatchController.Candidates(t, _candidates);
            foreach (Vehicle v in _candidates)
            {
                if (CatchController.PointOf(v) is { } p && c.RestsOnRails(t, v, p))
                {
                    c.Adopt(t, v, p);
                    break;
                }
            }
        }

        if (c.Ship is { IsDisposed: false } ship)
        {
            // At this frame's time: a catch back in STANDBY is no longer stepped, so its own clock has stopped.
            CatchReport report = m.ReportAt(now);
            if (report != CatchReport.None)
                AfcBridge.Report(ship, report);
            if (m.BlocksWarp && ship.Parts is { IsDisposed: false } shipTree && !awake.Contains(shipTree))
                awake.Add(shipTree);
        }
        if (m.Drives && t.Vehicle.Parts is { IsDisposed: false } towerTree && !awake.Contains(towerTree))
            awake.Add(towerTree);

        c.WarpNote = "";
        if (m.BlocksWarp && Universe.GetSimulationSpeed() > 1.0 + 1e-9)
        {
            Universe.AutoWarpStop(resetSimulationSpeed: false);
            Universe.SetSimulationSpeed(1.0);
            c.WarpNote = "TIME WARP REFUSED: A SHIP IS CAUGHT";
            Log.InfoOnce("catch-warp", "Time warp is refused while a ship is caught by the tower arms (until a latch exists).");
        }
    }

    /// <summary>A save load or a system swap: the catches of the old world are gone; the re-adopt window opens again.</summary>
    internal static void ResetWorldState()
    {
        Controllers.Clear();
        _adoptUntil = double.NaN;
        _loadAt = double.NaN;
    }
}
