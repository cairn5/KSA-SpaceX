namespace KSAStarbase.Tests;

/// <summary>A scripted ship: its catch point, velocity and axes at a time, in the tower frame.</summary>
internal delegate (TowerVec3 C, TowerVec3 V, TowerVec3 A, TowerVec3 Pin) ShipScript(double t);

/// <summary>
/// The offline catch: <see cref="CatchCore"/> with the Starbase arms and the Starship's pins, a scripted ship, the
/// AFC plan as the script itself (with bias, switches, staleness), and a contact model standing in for the game's
/// solver: the pins stop on the rail tops when a rail is under them. With one pin lower (a pin-line tilt) the lower one
/// lands first and the rigid hull swings about it, its centre of mass going on down at the speed it came in with (at
/// least 0.1 m/s), until the other lands, and a pad the hull meets on the way stops the swing there. Only a pin on its
/// rail loads that rail: the weight less the thrust, which is cut once the catch reports Held, shared once both are on;
/// each pad pushes back with the solver's steady penalty spring
/// k = m_eff (2 pi 30)² on the interference, read one frame late, with the pose quantised to 7.6 µm and an optional
/// contact-count flip. Measurement noise is optional (the game's state is exact). Pure.
/// </summary>
internal sealed class CatchSim
{
    public static readonly string[] ArmsToml =
    [
        "format = 1",
        "[[catchArms]]",
        "part = \"KSAStarbase_Prefab_TowerA\"",
        "port = \"PORT\"",
        "starboard = \"STBD\"",
        "railFaceM = 5.55",
        "padAlongM = 21.5",
        "padUpM = -4.0",
        "padOffsetM = 5.97",
        "padRadiusM = 0.5",
        "armTopM = 0",
        "armBottomM = -7.5",
        "standoffM = 10.5",
        "gapM = 0.05",
        "blendM = 2.0",
        "[[catchPoint]]",
        "part = \"KSAStarship_Prefab_NoseA\"",
        "name = \"Starship\"",
        "pinUndersideX = 2.939",
        "pinReachM = 4.936",
        "pinSphereR = 0.15",
        "pinCentreZ = 0.10",
        "bodyRadiusM = 4.5",
        "offsetBelowPinsM = 3.0",
        "catchX = -0.061",
    ];

    public static (CatchArmsSpec Arms, CatchPointSpec Point) Specs(double offsetBelowPins = 3.0)
    {
        var arms = new List<CatchArmsSpec>();
        var points = new List<CatchPointSpec>();
        var notes = new List<string>();
        CatchDeclarationFile.Parse(ArmsToml, "test", arms, points, notes);
        return (arms[0], points[0] with { OffsetBelowPinsM = offsetBelowPins });
    }

    public const double DatumX = 120.0;
    public const double TargetY = 32.0;
    public const double MinValue = -68.0;
    public const double G = 9.81;

    public readonly CatchArmsSpec Arms;
    public readonly CatchPointSpec Point;
    public readonly CatchCore Core;
    public ArmFrame Port, Stbd;

    // The scenario.
    public ShipScript Script;
    public double Fps = 60.0, Jitter, NoiseM, MassKg = 120e3, InertiaAcross = 120e3 * 50.0 * 50.0 / 12.0, ComToCatchM = 12.0;
    public bool CutOnHeld = true, Sensor = true, UsePlan = true, PlanForHere = true, PlanSwitch, Stale;
    public double PlanBiasM, PlanEndsEarlyS, PlanUntil = double.PositiveInfinity, ThrustShare = 1.0;
    public double ClampN = 100e3, ContactFlipS, PoseQuantumM = 7.6e-6, HullDriftMps;
    public FeedMode Feed = FeedMode.Auto;
    public double LongFrameAt = double.NaN;
    public int Seed = 1;
    public double ArmAt = 0.0;
    public double SkipPoseAt = double.NaN;
    public bool Trace;

    /// <summary>The contact sensor reads ON but never sees a force (a pair or a mapping the game does not give).</summary>
    public bool DeadSensor;

    /// <summary>Once the core lets go of the tower (STANDBY), it is no longer stepped, as the game's tracker is not.</summary>
    public bool StopWhenReleased;

    /// <summary>Changes the sensor's reading each frame after the contact model (a sliver chunk, a knock on an arm).</summary>
    public Func<CatchSim, CatchForces, CatchForces>? ForceHook;

    /// <summary>The frame being stepped, from 1.</summary>
    public int Frame;

    // Results.
    public readonly List<(double T, CatchState S)> States = new();
    public double MinGapBeforeContact = double.PositiveInfinity;
    public double[] RailGapAtArrival = [double.NaN, double.NaN], SpeedAtArrival = [double.NaN, double.NaN];
    public double MaxTorqueShare, MaxOmegaDeg, ContactAt = double.NaN, SeatedAt = double.NaN, HeldAt = double.NaN, LandedAt = double.NaN;
    public double PinHeightAtAbort = double.NaN, PeakPadForce, Time;
    public bool OpenedAfterContact, Landed;
    public double GuardAt = double.NaN, MinGapAt = double.NaN;
    public CatchState GuardState, MinGapState;

    // The swing about the first pin to land.
    public bool Swinging, PadBlocked;
    public double SwingAt = double.NaN, SwungAt = double.NaN, MinPadGapInSwing = double.PositiveInfinity;
    public double ReleasedAt = double.NaN;
    private ShipAxis _swingFrom;
    private TowerVec3 _pivot, _swingK;
    private double _swingT0, _swingOmega, _swingNeeded, _swingBlockedTheta = double.NaN;
    private bool _firstLower;
    public double[] LastPadForce = new double[2];
    public readonly List<(double T, double F0, double F1, double D0, double D1)> PadTrace = new();

    /// <summary>The clamps' filtered (measured) force each frame of a clamped HOLD.</summary>
    public readonly List<(double T, double F0, double F1)> ClampTrace = new();

    private readonly Random _rng;
    private readonly double[] _values = new double[2];
    private readonly double[] _velocities = new double[2];
    private readonly double[] _posedAtContact = [double.NaN, double.NaN];
    private double _thrust;
    private double _cutAt = double.NaN;
    private TowerVec3 _landedC;
    private TowerVec3 _landedA, _landedPin;
    private int _flip = 1;
    private double _driftFrom = double.NaN;
    private double _nextFlip;

    public CatchSim(ShipScript script, double offsetBelowPins = 3.0, int seed = 1)
    {
        (Arms, Point) = Specs(offsetBelowPins);
        Core = new CatchCore(Arms);
        Script = script;
        Seed = seed;
        _rng = new Random(seed);
        Port = new ArmFrame(+1, 10.5, 0.35, DatumX, Arms, 60.0, MinValue, 0.0);
        Stbd = new ArmFrame(-1, 10.5, -0.35, DatumX, Arms, 60.0, MinValue, 0.0);
        AtStandoff();
    }

    /// <summary>The arms start pre-closed at the standoff (armed well before the ship arrives).</summary>
    public void AtStandoff()
    {
        var axis = new ShipAxis(new TowerVec3(DatumX, TargetY, 0), Up, PinZ, default);
        _values[0] = Port.ValueOfPhi(Port.Target(Arms.StandoffM, axis, out _));
        _values[1] = Stbd.ValueOfPhi(Stbd.Target(Arms.StandoffM, axis, out _));
    }

    /// <summary>The arms start open at the catch-ready preset (-35, display 25 deg).</summary>
    public CatchSim AtCatchReady()
    {
        _values[0] = _values[1] = -35.0;
        return this;
    }

    public CatchSim(ShipScript script, CatchArmsSpec arms, CatchPointSpec point, int seed = 1)
    {
        Arms = arms;
        Point = point;
        Core = new CatchCore(Arms);
        Script = script;
        _rng = new Random(seed);
        Port = new ArmFrame(+1, 10.5, 0.35, DatumX, Arms, 60.0, MinValue, 0.0);
        Stbd = new ArmFrame(-1, 10.5, -0.35, DatumX, Arms, 60.0, MinValue, 0.0);
        AtStandoff();
    }

    public double Value(int arm) => _values[arm];

    private double Gauss() => Math.Sqrt(-2.0 * Math.Log(1.0 - _rng.NextDouble())) * Math.Cos(2.0 * Math.PI * _rng.NextDouble());

    private static TowerVec3 Rotate(TowerVec3 v, TowerVec3 k, double theta)
        => v * Math.Cos(theta) + TowerVec3.Cross(k, v) * Math.Sin(theta) + k * (TowerVec3.Dot(k, v) * (1.0 - Math.Cos(theta)));

    private double SwingTheta(double t)
        => double.IsFinite(_swingBlockedTheta) ? _swingBlockedTheta : Math.Min(_swingNeeded, _swingOmega * Math.Max(0.0, t - _swingT0));

    private ShipAxis Swung(double theta)
    {
        TowerVec3 c = _pivot + Rotate(_swingFrom.C - _pivot, _swingK, theta);
        TowerVec3 a = Rotate(_swingFrom.A, _swingK, theta), pin = Rotate(_swingFrom.Pin, _swingK, theta);
        bool turning = !double.IsFinite(_swingBlockedTheta) && theta < _swingNeeded;
        TowerVec3 v = turning ? TowerVec3.Cross(_swingK * _swingOmega, c - _pivot) : default;
        return new ShipAxis(c, a, pin, v, turning ? _swingK * _swingOmega : default);
    }

    private ShipAxis True(double t)
    {
        if (Swinging)
            return Swung(SwingTheta(t));
        if (Landed)
        {
            // The drift builds up over a second (a held hull cannot jump to a speed).
            double since = double.IsFinite(_driftFrom) ? Math.Max(0.0, t - _driftFrom) : 0.0;
            double vd = HullDriftMps * Math.Min(1.0, since);
            double zd = since < 1.0 ? 0.5 * HullDriftMps * since * since : HullDriftMps * (since - 0.5);
            return new ShipAxis(_landedC + new TowerVec3(0, 0, zd), _landedA, _landedPin, new TowerVec3(0, 0, vd));
        }
        (TowerVec3 c, TowerVec3 v, TowerVec3 a, TowerVec3 pin) = Script(t);
        return new ShipAxis(c, a, pin, v);
    }

    /// <summary>Runs until <paramref name="untilS"/> or the catch ends in HOLD (after <paramref name="holdS"/> more) or STANDBY after an abort.</summary>
    public CatchSim Run(double untilS = 40.0, double holdS = 3.0, Func<CatchSim, CatchCommands>? commands = null)
    {
        double t = 0.0, dt = 1.0 / Fps;
        double holdEnd = double.NaN;
        double w = MassKg * G;
        _thrust = w * ThrustShare;
        bool armed = false;
        CatchState last = (CatchState)(-1);
        double prevDt = dt;
        var forces = CatchForces.None(Sensor ? CatchSensorStatus.On : CatchSensorStatus.Off);
        while (t < untilS)
        {
            double step = dt * (1.0 + Jitter * (2.0 * _rng.NextDouble() - 1.0));
            if (double.IsFinite(LongFrameAt) && t >= LongFrameAt && t < LongFrameAt + step)
                step = 0.15;
            t += step;
            Time = t;
            ShipAxis truth = True(t);

            // Landing: the lower pin reaches the rail top while a rail is under it; with the other pin higher the hull
            // swings about the first until the second lands.
            if (!Landed && !Swinging)
            {
                (double h1, double h2) = CatchGeometry.PinHeights(truth, Point, DatumX);
                if (Math.Min(h1, h2) <= 0.0 && OverRails(truth))
                {
                    LandedAt = t;
                    for (int i = 0; i < 2; i++)
                    {
                        ArmFrame f = i == 0 ? Port : Stbd;
                        RailGapAtArrival[i] = f.RailGap(f.PhiOfValue(_values[i]), truth, Point.BodyRadiusM);
                        SpeedAtArrival[i] = Math.Abs(_velocities[i]);
                    }
                    if (Math.Abs(h1 - h2) > 0.002)
                        BeginSwing(truth, h1 < h2, t);
                    else
                        Settle(truth);
                    truth = True(t);
                }
            }
            if (Swinging)
            {
                if (!double.IsFinite(_swingBlockedTheta))
                {
                    // A pad in the hull's way stops the swing where it meets it.
                    for (int i = 0; i < 2; i++)
                    {
                        ArmFrame f = i == 0 ? Port : Stbd;
                        double gap = f.PadGap(f.PhiOfValue(_values[i]), truth, Point.BodyRadiusM);
                        MinPadGapInSwing = Math.Min(MinPadGapInSwing, gap);
                        if (gap < 0.0)
                        {
                            PadBlocked = true;
                            _swingBlockedTheta = SwingTheta(t);
                        }
                    }
                }
                if (!PadBlocked && SwingTheta(t) >= _swingNeeded - 1e-12)
                {
                    SwungAt = t;
                    Settle(Swung(_swingNeeded));
                    truth = True(t);
                }
            }

            // Thrust: cut when Held is reported.
            if (CutOnHeld && double.IsNaN(_cutAt) && Core.Report == CatchReport.Held)
                _cutAt = t;
            if (double.IsFinite(_cutAt))
                _thrust = Math.Max(0.0, w * ThrustShare * (1.0 - (t - _cutAt) / 0.1));

            // The solver: forces of the poses held over the step just ended.
            // The solver's impulse over a step is about its middle's penetration.
            if (Sensor)
                forces = Contact(True(t - 0.5 * step), w);
            Frame++;
            if (ForceHook != null)
                forces = ForceHook(this, forces);

            // The measurement.
            ShipAxis measured = truth;
            if (NoiseM > 0.0)
                measured = truth with { C = truth.C + new TowerVec3(Gauss(), Gauss(), Gauss()) * NoiseM };

            var input = new CatchInput
            {
                Now = t,
                Dt = step,
                DtNext = prevDt,
                Gravity = G,
                Port = Port,
                Stbd = Stbd,
                PortValue = _values[0],
                StbdValue = _values[1],
                PortVelocity = _velocities[0],
                StbdVelocity = _velocities[1],
                TargetY = TargetY,
                TargetZ = 0.0,
                Ship = new CatchShip
                {
                    Present = true,
                    Axis = measured,
                    MassKg = MassKg,
                    InertiaAcross = InertiaAcross,
                    ComToCatchM = ComToCatchM,
                    Point = Point,
                },
                Forces = forces,
                ArmAllowed = true,
                ArmRefusal = "",
                ClampSetpointN = ClampN,
                Feed = Feed,
                PlanForHere = PlanForHere,
                Plan = UsePlan && !Stale ? MakePlan(t) : null,
            };
            CatchCommands c = commands?.Invoke(this) ?? default;
            if (!armed && t >= ArmAt)
            {
                c.Arm = true;
                armed = true;
            }
            input.Commands = c;
            prevDt = step;
            bool released = StopWhenReleased && double.IsFinite(ReleasedAt);
            if (!released)
                Core.Step(input);
            if (StopWhenReleased && double.IsNaN(ReleasedAt) && !Core.Machine.Drives && States.Count > 1)
                ReleasedAt = t;

            CatchState s = Core.State;
            if (Trace && (int)(t / 0.05) != (int)((t - step) / 0.05))
                Console.WriteLine($"    t {t:0.00} {s} dz {Core.Dz:0.00} vz {truth.V.X:0.00} acc {Core.AccelX:0.00} ttf {Core.TimeToFloor:0.00} tts {Core.TimeToSeat:0.00} ({Core.SeatSource}) "
                    + $"phi {Core.Plants[0].Theta / TowerKinematics.DegToRad:0.00}/{Core.Plants[1].Theta / TowerKinematics.DegToRad:0.00} gap {Core.Arms[0].GapM:0.000}/{Core.Arms[1].GapM:0.000} plant {Core.Plants[0].Theta / TowerKinematics.DegToRad:0.0000} w {Core.Plants[0].Omega / TowerKinematics.DegToRad:0.000} fl {Core.FloorDeg(0):0.0000} ref {Core.RefDeg(0):0.0000} star {Core.StarDeg(0):0.0000} I {Core.Controllers[0].Integral / 1e6:0.00} tau {Core.Plants[0].Torque / 1e6:0.00} sat {Core.Controllers[0].Saturated} guard {Core.GuardHits} {Core.Machine.Reason}");
            if (s != last)
            {
                States.Add((t, s));
                if (s == CatchState.Abort)
                    PinHeightAtAbort = CatchGeometry.PinHeight(truth, Point, DatumX);
                last = s;
            }
            if (Core.Machine.Contact && double.IsNaN(ContactAt))
            {
                ContactAt = t;
                _posedAtContact[0] = _values[0];
                _posedAtContact[1] = _values[1];
            }
            if (Core.Machine.Seated && double.IsNaN(SeatedAt))
                SeatedAt = t;
            if (Core.Report == CatchReport.Held && double.IsNaN(HeldAt))
                HeldAt = t;
            if (s == CatchState.Hold && Core.Machine.Clamped)
                ClampTrace.Add((t, Core.Clamps[0].Filtered, Core.Clamps[1].Filtered));
            if (Core.Machine.Drives && !(double.IsFinite(SkipPoseAt) && t >= SkipPoseAt && t < SkipPoseAt + step))
            {
                for (int i = 0; i < 2; i++)
                {
                    double nv = Core.Arms[i].PoseValue;
                    if (Core.Machine.NoOpen && double.IsFinite(_posedAtContact[i]) && nv > _posedAtContact[i] + 0.5)
                        OpenedAfterContact = true;
                    _velocities[i] = Core.Arms[i].PoseVelocity;
                    _values[i] = nv;
                }
            }
            for (int i = 0; i < 2; i++)
            {
                MaxTorqueShare = Math.Max(MaxTorqueShare, Math.Abs(Core.Plants[i].Torque) / Arms.Drive.Torque);
                MaxOmegaDeg = Math.Max(MaxOmegaDeg, Math.Abs(Core.Plants[i].Omega) / TowerKinematics.DegToRad);
            }

            if (Core.GuardHits > 0 && double.IsNaN(GuardAt))
            {
                GuardAt = t;
                GuardState = s;
            }
            // The pads' clearance to the ship over the next step, while nothing has touched.
            if (double.IsNaN(ContactAt))
            {
                ShipAxis later = True(t + step);
                for (int i = 0; i < 2; i++)
                {
                    ArmFrame f = i == 0 ? Port : Stbd;
                    double phi = f.PhiOfValue(_values[i]);
                    double gap = Math.Min(f.PadGap(phi, later, Point.BodyRadiusM), f.RailGap(phi, later, Point.BodyRadiusM));
                    double g2 = Math.Min(gap, f.PadGap(phi, truth, Point.BodyRadiusM));
                    if (g2 < MinGapBeforeContact)
                    {
                        MinGapBeforeContact = g2;
                        MinGapAt = t;
                        MinGapState = s;
                    }
                }
            }

            if (s == CatchState.Hold && double.IsNaN(holdEnd))
            {
                holdEnd = t + holdS;
                _driftFrom = t;
            }
            if (double.IsFinite(holdEnd) && t >= holdEnd)
                break;
            if (s == CatchState.Standby && States.Exists(x => x.S == CatchState.Abort) && commands == null && !StopWhenReleased)
                break;
        }
        return this;
    }

    // The lower pin is on its rail: the hull turns about that pin's lowest point, the other pin coming down.
    private void BeginSwing(in ShipAxis ship, bool firstLower, double t)
    {
        (TowerVec3 a, TowerVec3 b) = CatchGeometry.PinCentres(ship, Point);
        TowerVec3 low = firstLower ? a : b, high = firstLower ? b : a;
        _firstLower = firstLower;
        _pivot = low - new TowerVec3(Point.PinSphereR, 0, 0);
        TowerVec3 d = high - low;
        TowerVec3 k = TowerVec3.Cross(Up, d);
        _swingK = k * (1.0 / k.Length());
        _swingNeeded = Math.Asin(Math.Clamp(d.X / d.Length(), -1.0, 1.0));
        _swingOmega = Math.Max(-ship.V.X, 0.1) / (0.5 * d.Length());
        _swingFrom = ship with { V = default };
        _swingT0 = t;
        SwingAt = t;
        Swinging = true;
    }

    // Both pins on the rails: the hull at rest there, its axis vertical (CatchGeometry.SeatedPose).
    private void Settle(in ShipAxis ship)
    {
        ShipAxis seated = CatchGeometry.SeatedPose(ship, Point, DatumX);
        _landedC = seated.C;
        _landedA = seated.A;
        _landedPin = seated.Pin;
        Swinging = false;
        Landed = true;
    }

    private bool OverRails(in ShipAxis ship)
    {
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = i == 0 ? Port : Stbd;
            double face = f.RailDistance(f.PhiOfValue(_values[i]), ship.At(DatumX));
            if (face >= Point.PinCentreOut || face < Point.BodyRadiusM - 0.01)
                return false;
        }
        return true;
    }

    private CatchForces Contact(in ShipAxis ship, double w)
    {
        var f = CatchForces.None(CatchSensorStatus.On);
        if (DeadSensor)
            return f;
        if (Landed)
        {
            double rail = Math.Max(0.0, w - _thrust) * 0.5 + 500.0;
            f.RailPort = f.RailStbd = rail;
            f.RailContactPort = f.RailContactStbd = true;
        }
        else if (Swinging)
        {
            // Only the first pin is on its rail. Its side: the sign of its Z against the axis (port +Z).
            (TowerVec3 a, TowerVec3 b) = CatchGeometry.PinCentres(ship, Point);
            bool port = (_firstLower ? a : b).Z >= ship.At(DatumX).Z;
            double rail = Math.Max(0.0, w - _thrust) + 500.0;
            if (port)
            {
                f.RailPort = rail;
                f.RailContactPort = true;
            }
            else
            {
                f.RailStbd = rail;
                f.RailContactStbd = true;
            }
        }
        if (ContactFlipS > 0.0 && Time >= _nextFlip)
        {
            _flip = _rng.NextDouble() < 0.5 ? 1 : 2;
            _nextFlip = Time + ContactFlipS;
        }
        for (int i = 0; i < 2; i++)
        {
            ArmFrame fr = i == 0 ? Port : Stbd;
            double phi = fr.PhiOfValue(_values[i]);
            double gap = fr.PadGap(phi, ship, Point.BodyRadiusM);
            if (PoseQuantumM > 0.0)
                gap = Math.Round(gap / PoseQuantumM) * PoseQuantumM;
            double force = 0.0;
            if (gap < 0.0)
            {
                double comX = ship.C.X - ComToCatchM;
                double m = ClampLoop.EffectiveMass(MassKg, InertiaAcross, Math.Abs(comX - fr.PadX));
                double k = m * Math.Pow(2.0 * Math.PI * 30.0, 2) * _flip;
                force = Math.Min(-gap, 0.0409) * k;
            }
            if (i == 0)
                f.PadPort = force;
            else
                f.PadStbd = force;
            LastPadForce[i] = force;
            PeakPadForce = Math.Max(PeakPadForce, force);
        }
        if (Landed)
            PadTrace.Add((Time, f.PadPort, f.PadStbd, Core.Clamps[0].Delta, Core.Clamps[1].Delta));
        return f;
    }

    // The plan: the script itself, offset by a bias, replaced every 0.1 s with a fresh small jump when switching, ending where the script comes to rest.
    private ICatchPlan MakePlan(double now)
    {
        TowerVec3 jump = default;
        if (PlanSwitch)
        {
            var r = new Random(Seed * 7919 + (int)(now / 0.1));
            jump = new TowerVec3(r.NextDouble() - 0.5, r.NextDouble() - 0.5, r.NextDouble() - 0.5) * 0.4;
        }
        return new ScriptPlan(Script, new TowerVec3(0, PlanBiasM, PlanBiasM) + jump, now - 0.05, PlanUntil - PlanEndsEarlyS);
    }

    private sealed class ScriptPlan(ShipScript script, TowerVec3 bias, double from, double until) : ICatchPlan
    {
        public double ValidFrom => from;
        public double ValidUntil => until;

        public bool CatchPoint(double t, out TowerVec3 c, out TowerVec3 v)
        {
            c = v = default;
            if (t > until)
                return false;
            (TowerVec3 cc, TowerVec3 vv, _, _) = script(Math.Max(t, from));
            c = cc + bias;
            v = vv;
            return true;
        }
    }

    #region Profiles

    public static readonly TowerVec3 Up = new(1, 0, 0);
    public static readonly TowerVec3 PinZ = new(0, 0, 1);

    /// <summary>
    /// A descent that decelerates uniformly at <paramref name="decel"/> to rest with the pins 0.3 m above the rail
    /// top, then creeps down at 0.3 m/s. The catch point starts at <paramref name="startDz"/> above the datum;
    /// <paramref name="restAt"/> gives when it comes to rest.
    /// </summary>
    public static ShipScript ConstDecel(double decel, out double restAt, double startDz = 30.0, double offset = 3.0, double ez = 0.0, double ey = 0.0,
        double driftZ = 0.0, TowerVec3? axis = null, TowerVec3? pin = null)
    {
        double dzRest = 0.3 - offset;
        double dist = startDz - dzRest;
        double v0 = Math.Sqrt(2.0 * decel * dist);
        double tRest = v0 / decel;
        restAt = tRest;
        TowerVec3 a = axis ?? Up, p = pin ?? PinZ;
        return t =>
        {
            double dz, vz;
            if (t < tRest)
            {
                dz = startDz - v0 * t + 0.5 * decel * t * t;
                vz = -v0 + decel * t;
            }
            else
            {
                dz = dzRest - 0.3 * (t - tRest);
                vz = -0.3;
            }
            return (new TowerVec3(DatumX + dz, TargetY + ey, ez + driftZ * t), new TowerVec3(vz, 0, driftZ), a, p);
        };
    }

    /// <summary>A constant descent at <paramref name="speed"/> from <paramref name="startDz"/>.</summary>
    public static ShipScript ConstSpeed(double speed, double startDz = 30.0, double ez = 0.0)
        => t => (new TowerVec3(DatumX + startDz - speed * t, TargetY, ez), new TowerVec3(-speed, 0, 0), Up, PinZ);

    /// <summary>
    /// Descends at <paramref name="decel"/> to a hover with the catch point <paramref name="hoverDz"/> above the
    /// datum, hovers <paramref name="hoverS"/>, then either creeps down at 0.3 m/s or climbs away at
    /// <paramref name="climb"/> m/s.
    /// </summary>
    public static ShipScript Hover(double hoverDz, double hoverS, double decel = 1.5, double startDz = 30.0, double climb = 0.0)
    {
        double dist = startDz - hoverDz;
        double v0 = Math.Sqrt(2.0 * decel * dist), tRest = v0 / decel;
        return t =>
        {
            if (t < tRest)
                return (new TowerVec3(DatumX + startDz - v0 * t + 0.5 * decel * t * t, TargetY, 0), new TowerVec3(-v0 + decel * t, 0, 0), Up, PinZ);
            if (t < tRest + hoverS)
                return (new TowerVec3(DatumX + hoverDz, TargetY, 0), default, Up, PinZ);
            double s = t - tRest - hoverS;
            if (climb > 0.0)
                return (new TowerVec3(DatumX + hoverDz + climb * s, TargetY, 0), new TowerVec3(climb, 0, 0), Up, PinZ);
            return (new TowerVec3(DatumX + hoverDz - 0.3 * s, TargetY, 0), new TowerVec3(-0.3, 0, 0), Up, PinZ);
        };
    }

    #endregion
}
