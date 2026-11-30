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
/// contact-count flip. Measurement noise is optional (the game's state is exact). The scripted ship takes no notice of
/// the sprung strips' push (so with them on, CONTACT comes 0.4 m above the rails and she comes on down at her own pace);
/// in the <see cref="Heave"/> mode her height is integrated under it from the strip tops down, the engine cut on Held.
/// Pure.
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
        "railFaceM = 4.25",
        "padAlongM = 21.5",
        "padUpM = -4.0",
        "padOffsetM = 4.67",
        "padRadiusM = 0.5",
        "armTopM = 0",
        "armBottomM = -7.5",
        "railRootAlongM = 9",
        "railTipAlongM = 35",
        "pairClearM = 1",
        "standoffM = 12",
        "closeSlope = 0.25",
        "gapM = 0.05",
        "blendM = 2.0",
        "railCapStrokeM = 0.4",
        "railCapSupport = 0.95",
        "railCapDampingRatio = 1",
        "railCapRampM = 0.05",
        "railCapFriction = 0.95",
        "railCapFadeS = 1",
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

    /// <summary>The strips off (a stroke of 0): the rails alone make CONTACT, as before the strips, for the checks of the rail sensor itself.</summary>
    public static readonly StripSpec NoStrips = StripSpec.Default with { StrokeM = 0.0 };

    public const double DatumX = 120.0;
    public const double TargetY = 32.0;
    public const double MinValue = -88.0;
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

    /// <summary>Called each frame after the core's step with the true ship and the state (ScheduleChecks' measures).</summary>
    public Action<CatchSim, ShipAxis, CatchState>? Observe;

    /// <summary>The plan runs this much faster than the ship from the time it is taken on (above 1 it arrives sooner than she does, below later).</summary>
    public double PlanWarp = 1.0;

    /// <summary>The contact sensor reads ON but never sees a force (a pair or a mapping the game does not give).</summary>
    public bool DeadSensor;

    /// <summary>Once the core lets go of the tower (STANDBY), it is no longer stepped, as the game's tracker is not.</summary>
    public bool StopWhenReleased;

    /// <summary>Changes the sensor's reading each frame after the contact model (a sliver chunk, a knock on an arm).</summary>
    public Func<CatchSim, CatchForces, CatchForces>? ForceHook;

    /// <summary>The frame being stepped, from 1.</summary>
    public int Frame;

    /// <summary>
    /// The heave mode: once the pins reach the strip tops the ship's height is no longer scripted but integrated, under
    /// her weight, the strips' push the core worked out last frame (held over the frame, as the game holds it) and a
    /// stand-in engine at <see cref="ThrustShare"/> of the weight (the floor thrust she rides in on), cut on Held over
    /// <see cref="CutRampS"/>; the rails stop her. Her motion across the axis stays scripted. Once landed, the rails
    /// carry what the strips do not (the fade hands them the weight).
    /// </summary>
    public bool Heave;

    /// <summary>
    /// The true hull at each pad (0 port, 1 starboard) stands this far proud of her declared radius, m (negative: short of
    /// it): a faceted collider, a lean the axis does not show. The contact model's pads meet her there.
    /// </summary>
    public readonly double[] PadHullOffsetM = new double[2];

    /// <summary>
    /// The rocking mode: once seated, the hull swings about her pin line (tower Z through the pins on the rail tops) as the
    /// rigid pendulum she is, from <see cref="RockDeg"/> over, under gravity and the pads' friction alone (μ
    /// <see cref="PadFriction"/> on each pad's push, against the hull's slide along the pad); the pads push straight across,
    /// so without friction nothing the tower does turns her. 20:50 on 2026-11-29 (p5): seated, Held and the engine cut,
    /// she rocked 0-3 deg for 75 s in CLAMP with both pads off her, until she broke up.
    /// </summary>
    public double RockDeg, PadFriction;

    /// <summary>Once landed, the starboard pad's contact is filed under other (its normal or point off the classifier's pad), as a pad the sensor does not see.</summary>
    public bool StbdPadUnseen;

    /// <summary>How far the rocking hull swung over her last free swing period, deg, and how far over she is now (the rocking mode).</summary>
    public double RockRangeDeg => _rockPeak.Count == 0 ? 0.0 : _rockPeak.Max(x => x.Deg) - _rockPeak.Min(x => x.Deg);
    public double RockTiltDeg => _rockTheta / TowerKinematics.DegToRad;

    /// <summary>That last period's swing as the pads' mean speed along her, m/s: the swing times the deeper pad's lever under the pin line, over her free period.</summary>
    public double RockPadMps => _rockPeriod > 0.0 ? RockRangeDeg * TowerKinematics.DegToRad * Math.Max(Math.Abs(DatumX - Port.PadX), Math.Abs(DatumX - Stbd.PadX)) / _rockPeriod : 0.0;
    private double _rockTheta, _rockOmega, _rockT, _rockPeriod;
    private bool _rocking;
    private readonly Queue<(double T, double Deg)> _rockPeak = new();

    /// <summary>How long the engine takes to run down after the cut, s (KSA's shutdown is about instant).</summary>
    public double CutRampS = 0.1;

    // Strip results: the first touch, both pins pressing, both bearing, CLOSE and the cut, the speeds at the strip tops
    // and at the rails, the peak push (and the peak once on the rails).
    public double FirstStripAt = double.NaN, BothStripsAt = double.NaN, StripsCaughtAt = double.NaN, CloseAt = double.NaN, CutAt = double.NaN;
    public double StripTouchMps = double.NaN, RailArrivalMps = double.NaN, PeakStripN, PeakStripAfterLandN;

    /// <summary>The pins left the strips after they first touched, before the rails stopped them.</summary>
    public bool Separated;

    /// <summary>
    /// The lateral mode: the ship's place across and along the arms (tower Y and Z) is the script's plus what the pads'
    /// spring and the strips' drag push her by (integrated from her mass, the push of the last tick held over the frame), and
    /// <see cref="LateralAccel"/> on top (a flight computer leaning on her, or a gust) once the snug has started
    /// (<see cref="LateralFromSnug"/>) or from the start. Off, the pads' push is worked out but moves nothing.
    /// </summary>
    public bool Lateral, LateralFromSnug = true;

    /// <summary>
    /// The flight computer's own steering after a pad's first touch, with <see cref="Lateral"/>: a pull back to the catch
    /// axis capped at this, m/s² (0: none); with <see cref="AfcHearsCradled"/>, once the tower reports Cradled it holds where
    /// she is instead (damping her sideways speed only), as AFC's Cradled is to; when it first heard it.
    /// </summary>
    public double AfcPullMps2;
    public bool AfcHearsCradled;
    public double HeardCradledAt = double.NaN;
    public TowerVec3 LateralAccel;
    private double _dY, _dZ, _dvY, _dvZ;

    // The snug and the pads: when the snug started, when a pad and both first pushed, the contact point under the lower
    // pin there (m), the peak push of a pad and of the pair (N), the least pad and arm-face gap to the hull from CLOSE to
    // the landing (the colliders, m), the hull's lateral offset from the cradle while the snug held (m), the least pin
    // margin past its rail face once the snug held (m), the pads' push when CONTACT came and once HOLD was reached.
    public double SnugAt = double.NaN, FirstPadAt = double.NaN, BothPadsAt = double.NaN, PadBelowPinM = double.NaN;
    public double PeakPadSpringN, PeakPadNetN, MaxPadVerticalN, MinPadColliderGapM = double.PositiveInfinity, MinFaceGapM = double.PositiveInfinity;
    public double MaxOffCradleM, MinPinPastFaceInSnugM = double.PositiveInfinity, PadsAtContactN = double.NaN, PadsInHoldN;
    public double CradleZAtSnug = double.NaN, CradleYAtSnug = double.NaN, HullZAtSnug = double.NaN, HullYAtSnug = double.NaN;

    /// <summary>The least pin margin past its rail face in CLOSE from the lower pin 1 m over its strip top to the landing, m (with or without the snug).</summary>
    public double PinMarginNearStripsM = double.PositiveInfinity;

    /// <summary>When the one-pin stall's condition (one strip bearing, the other pin within 0.1 m of its own, both over with margin) first held, s.</summary>
    public double OnePinFrom = double.NaN;
    private bool _heaving;
    private double _hx, _hv, _ht;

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
    public double[] LastPadForce = new double[2], LastRailFaceForce = new double[2];

    /// <summary>The rails' inner faces push the hull where they meet her (filed under other on their side), as the game's do.</summary>
    public bool RailFaceContact = true;

    /// <summary>The largest pad push (true, not as read) since SEATED, N: at each pad, and at either.</summary>
    public readonly double[] PeakSeatedPadN = new double[2];
    public double PeakSeatedN => Math.Max(PeakSeatedPadN[0], PeakSeatedPadN[1]);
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

    /// <summary>The arms start open at the catch-ready preset (-31, display 29 deg).</summary>
    public CatchSim AtCatchReady()
    {
        _values[0] = _values[1] = -31.0;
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
        if (Landed && _rocking)
        {
            double th = _rockTheta + _rockOmega * (t - _rockT);
            TowerVec3 pivot = RockPivot, k = PinZ;
            TowerVec3 rc = pivot + Rotate(_landedC - pivot, k, th);
            return new ShipAxis(rc, Rotate(_landedA, k, th), Rotate(_landedPin, k, th), TowerVec3.Cross(k * _rockOmega, rc - pivot), k * _rockOmega);
        }
        if (Landed)
        {
            // The drift builds up over a second (a held hull cannot jump to a speed).
            double since = double.IsFinite(_driftFrom) ? Math.Max(0.0, t - _driftFrom) : 0.0;
            double vd = HullDriftMps * Math.Min(1.0, since);
            double zd = since < 1.0 ? 0.5 * HullDriftMps * since * since : HullDriftMps * (since - 0.5);
            return new ShipAxis(_landedC + new TowerVec3(0, 0, zd), _landedA, _landedPin, new TowerVec3(0, 0, vd));
        }
        (TowerVec3 c, TowerVec3 v, TowerVec3 a, TowerVec3 pin) = Script(t);
        c += new TowerVec3(0.0, _dY, _dZ);
        v += new TowerVec3(0.0, _dvY, _dvZ);
        if (_heaving)
            return new ShipAxis(new TowerVec3(_hx + _hv * (t - _ht), c.Y, c.Z), a, pin, new TowerVec3(_hv, v.Y, v.Z));
        return new ShipAxis(c, a, pin, v);
    }

    // The lateral mode's step: the pads' and the strips' push across the tower of the last tick, and the lean.
    private void LateralStep(double t, double step)
    {
        if (!Lateral || Landed || Swinging)
            return;
        TowerVec3 f = Core.Pads.Total + Core.Strips.Total;
        TowerVec3 lean = !LateralFromSnug || double.IsFinite(SnugAt) ? LateralAccel : default;
        if (AfcPullMps2 > 0.0 && Core.Touched)
        {
            if (AfcHearsCradled && Core.Report == CatchReport.Cradled && double.IsNaN(HeardCradledAt))
                HeardCradledAt = t;
            (TowerVec3 c0, TowerVec3 v0, _, _) = Script(t);
            double z = c0.Z + _dZ, vz = v0.Z + _dvZ;
            double az = double.IsFinite(HeardCradledAt) ? -1.6 * vz : -1.0 * z - 1.6 * vz;
            lean = lean with { Z = lean.Z + Math.Clamp(az, -AfcPullMps2, AfcPullMps2) };
        }
        _dvY += (f.Y / MassKg + lean.Y) * step;
        _dvZ += (f.Z / MassKg + lean.Z) * step;
        _dY += _dvY * step;
        _dZ += _dvZ * step;
    }

    // The rocking hull's pivot: her pin line on the rail tops, over the catch point where she settled.
    private TowerVec3 RockPivot => new(DatumX, _landedC.Y, _landedC.Z);

    // The rocking mode's step: I θ'' = -m g d sin θ less each pad's friction torque, d the centre of mass under the pivot,
    // I her inertia across her axis plus m d²; the pads' pushes of the last frame (the contact model's), each pad's lever
    // its depth under the pivot. Coulomb friction: it holds her once it can stop her within the step and gravity's turn is
    // inside its grip; else it slides against her turn at its full grip.
    private void RockStep(double t, double step)
    {
        if (!Landed || !(RockDeg != 0.0))
            return;
        if (!_rocking)
        {
            _rocking = true;
            _rockTheta = RockDeg * TowerKinematics.DegToRad;
            _rockOmega = 0.0;
            _rockT = t;
            return;
        }
        double d = DatumX - (_landedC.X - ComToCatchM);
        double inertia = InertiaAcross + MassKg * d * d;
        double gravity = -MassKg * G * d * Math.Sin(_rockTheta), grip = 0.0;
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = i == 0 ? Port : Stbd;
            grip += PadFriction * LastPadForce[i] * Math.Abs(DatumX - f.PadX);
        }
        if (Math.Abs(_rockOmega) <= grip / inertia * step && Math.Abs(gravity) <= grip)
            _rockOmega = 0.0;
        else
            _rockOmega += (gravity - Math.Sign(_rockOmega) * grip) / inertia * step;
        _rockTheta += _rockOmega * step;
        _rockT = t;
        _rockPeak.Enqueue((t, _rockTheta / TowerKinematics.DegToRad));
        double period = _rockPeriod = 2.0 * Math.PI * Math.Sqrt(inertia / (MassKg * G * d));
        while (_rockPeak.Count > 0 && _rockPeak.Peek().T < t - period)
            _rockPeak.Dequeue();
    }

    // The heave: from the pins' first touch of the strip tops, the ship's height under her weight, the strips' push of the
    // last tick (held over the frame) and the stand-in engine's thrust over the frame just ended.
    private void HeaveStep(double t, double step, double w)
    {
        if (!Heave || Landed || Swinging)
            return;
        if (!_heaving)
        {
            (TowerVec3 c, TowerVec3 v, TowerVec3 a, TowerVec3 pin) = Script(t);
            var scripted = new ShipAxis(c, a, pin, v);
            // From the strip tops, or from wherever the engine was cut above them (a stall's drop onto the strips).
            if (!double.IsFinite(_cutAt) && (CatchGeometry.PinHeight(scripted, Point, DatumX) > Arms.Strips.StrokeM || !OverRails(scripted)))
                return;
            _heaving = true;
            _hx = c.X;
            _hv = v.X;
            _ht = t;
            if (CatchGeometry.PinHeight(scripted, Point, DatumX) <= Arms.Strips.StrokeM)
                StripTouchMps = -v.X;
            return;
        }
        if (double.IsNaN(StripTouchMps) && (Core.Strips.Sides[0].X > 0.0 || Core.Strips.Sides[1].X > 0.0))
            StripTouchMps = -_hv;
        double f = Core.Strips.Total.X;
        double acc = (_thrust + f - w) / MassKg;
        _hv += acc * step;
        _hx += _hv * step;
        _ht = t;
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
            LateralStep(t, step);
            HeaveStep(t, step, w);
            RockStep(t, step);
            ShipAxis truth = True(t);

            // Landing: the lower pin reaches the rail top while a rail is under it; with the other pin higher the hull
            // swings about the first until the second lands.
            if (!Landed && !Swinging)
            {
                (double h1, double h2) = CatchGeometry.PinHeights(truth, Point, DatumX);
                if (Math.Min(h1, h2) <= 0.0 && OverRails(truth))
                {
                    LandedAt = t;
                    if (_heaving)
                        RailArrivalMps = -truth.V.X;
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
                CutAt = _cutAt = t;
            if (double.IsFinite(_cutAt))
                _thrust = CutRampS > 0.0 ? Math.Max(0.0, w * ThrustShare * (1.0 - (t - _cutAt) / CutRampS)) : 0.0;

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
            StripResults(t, s);
            PadResults(t, s, truth);
            Observe?.Invoke(this, truth, s);
            if (Trace && (int)(t / 0.05) != (int)((t - step) / 0.05))
                Console.WriteLine($"    t {t:0.00} {s} dz {Core.Dz:0.00} vz {truth.V.X:0.00} acc {Core.AccelX:0.00} ttf {Core.TimeToFloor:0.00} tts {Core.TimeToSeat:0.00} ({Core.SeatSource}) "
                    + $"phi {Core.Plants[0].Theta / TowerKinematics.DegToRad:0.00}/{Core.Plants[1].Theta / TowerKinematics.DegToRad:0.00} gap {Core.Arms[0].GapM:0.000}/{Core.Arms[1].GapM:0.000} plant {Core.Plants[0].Theta / TowerKinematics.DegToRad:0.0000} w {Core.Plants[0].Omega / TowerKinematics.DegToRad:0.000} fl {Core.FloorDeg(0):0.0000} ref {Core.RefDeg(0):0.0000} star {Core.StarDeg(0):0.0000} I {Core.Controllers[0].Integral / 1e6:0.00} tau {Core.Plants[0].Torque / 1e6:0.00} sat {Core.Controllers[0].Saturated} guard {Core.GuardHits} togo {Core.StripTau:0.00} sched {Core.SchedGapM[0]:0.000} due {(Core.Due[0] ? "Y" : "n")} flaps {(Core.FlapsAlongside ? "Y" : "n")} {Core.Machine.Reason}");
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
                    // Only where the hull is: a ship leaning or off to the side high above runs its axis line near the arms long before its hull.
                    TowerVec3 pad = f.PadCentre(phi);
                    double gap = Math.Min(HullSpans(later, pad, Point) ? f.PadGap(phi, later, Point.BodyRadiusM) : double.PositiveInfinity,
                        HullSpans(later, later.At(DatumX), Point) ? f.RailGap(phi, later, Point.BodyRadiusM) : double.PositiveInfinity);
                    double g2 = Math.Min(gap, HullSpans(truth, pad, Point) ? f.PadGap(phi, truth, Point.BodyRadiusM) : double.PositiveInfinity);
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

    private void PadResults(double t, CatchState s, in ShipAxis truth)
    {
        CatchCore c = Core;
        CatchPads p = c.Pads;
        if (c.Snug && double.IsNaN(SnugAt))
        {
            SnugAt = t;
            CradleYAtSnug = c.CradleY;
            CradleZAtSnug = c.CradleZ;
            ShipAxis seated = CatchGeometry.SeatedPose(truth, Point, DatumX);
            HullYAtSnug = seated.C.Y;
            HullZAtSnug = seated.C.Z;
        }
        double lowPin = DatumX + CatchGeometry.PinHeight(truth, Point, DatumX);
        if (p.Bearing && double.IsNaN(FirstPadAt))
        {
            FirstPadAt = t;
            int i = p.Sides[0].Fn > 0.0 ? 0 : 1;
            PadBelowPinM = lowPin - p.Sides[i].At.X;
        }
        if (p.BothBearing && double.IsNaN(BothPadsAt))
            BothPadsAt = t;
        PeakPadSpringN = Math.Max(PeakPadSpringN, Math.Max(p.Sides[0].Fn, p.Sides[1].Fn));
        TowerVec3 net = p.Total;
        PeakPadNetN = Math.Max(PeakPadNetN, net.Length());
        MaxPadVerticalN = Math.Max(MaxPadVerticalN, Math.Abs(net.X));
        if (Core.Machine.Contact && double.IsNaN(PadsAtContactN))
            PadsAtContactN = p.Sides[0].Fn + p.Sides[1].Fn;
        if (s == CatchState.Hold)
            PadsInHoldN = Math.Max(PadsInHoldN, p.Sides[0].Fn + p.Sides[1].Fn);
        // The colliders from CLOSE to the landing: the pads and the arms' inner faces (top, rail line at the datum, bottom).
        if (s == CatchState.Close && !Landed && !Swinging)
        {
            for (int i = 0; i < 2; i++)
            {
                ArmFrame f = i == 0 ? Port : Stbd;
                double phi = f.PhiOfValue(_values[i]);
                MinPadColliderGapM = Math.Min(MinPadColliderGapM, f.PadGap(phi, truth, Point.BodyRadiusM));
                double rh = Point.BodyRadiusM / Math.Max(0.5, truth.A.X);
                foreach (double x in new[] { f.TopX, f.DatumX, f.BottomX })
                    MinFaceGapM = Math.Min(MinFaceGapM, f.RailDistance(phi, truth.At(x)) - rh);
            }
        }
        StripSide sa = c.Strips.Sides[0], sb = c.Strips.Sides[1];
        if (s == CatchState.Close && !Landed && !Swinging && double.IsFinite(sa.PastM) && double.IsFinite(sb.PastM)
            && Math.Min(sa.HeightM, sb.HeightM) <= 1.0)
            PinMarginNearStripsM = Math.Min(PinMarginNearStripsM, Math.Min(sa.PastM, sb.PastM));
        if (double.IsNaN(OnePinFrom) && s == CatchState.Close && !c.Machine.Contact && c.Strips.Latched && sa.Over && sb.Over
            && sa.PastM >= CatchCore.StallPastFaceM && sb.PastM >= CatchCore.StallPastFaceM
            && ((sa.Fn >= CatchStrips.BearingShare * c.Strips.WeightN && sb.HeightM <= CatchCore.OnePinAboveM)
                || (sb.Fn >= CatchStrips.BearingShare * c.Strips.WeightN && sa.HeightM <= CatchCore.OnePinAboveM)))
            OnePinFrom = t;
        if (c.Snug && s == CatchState.Close && !Landed && !Swinging)
        {
            ShipAxis seated = CatchGeometry.SeatedPose(truth, Point, DatumX);
            MaxOffCradleM = Math.Max(MaxOffCradleM, Math.Sqrt(Math.Pow(seated.C.Y - c.CradleY, 2) + Math.Pow(seated.C.Z - c.CradleZ, 2)));
            if (c.Strips.Sides[0].PastM is double a && c.Strips.Sides[1].PastM is double b && double.IsFinite(a) && double.IsFinite(b))
                MinPinPastFaceInSnugM = Math.Min(MinPinPastFaceInSnugM, Math.Min(a, b));
        }
    }

    private void StripResults(double t, CatchState s)
    {
        if (s == CatchState.Close && double.IsNaN(CloseAt))
            CloseAt = t;
        CatchStrips st = Core.Strips;
        bool any = st.Sides[0].X > 0.0 || st.Sides[1].X > 0.0, both = st.Sides[0].X > 0.0 && st.Sides[1].X > 0.0;
        if (any && double.IsNaN(FirstStripAt))
            FirstStripAt = t;
        if (both && double.IsNaN(BothStripsAt))
            BothStripsAt = t;
        if (st.Caught && double.IsNaN(StripsCaughtAt))
            StripsCaughtAt = t;
        if (double.IsFinite(FirstStripAt) && !Landed && !Swinging && !any)
            Separated = true;
        double push = st.Total.X;
        PeakStripN = Math.Max(PeakStripN, push);
        if (Landed)
            PeakStripAfterLandN = Math.Max(PeakStripAfterLandN, push);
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

    /// <summary>Whether the hull (<see cref="CatchPointSpec.HullBelowM"/> under the catch point to <see cref="CatchPointSpec.HullAboveM"/> over it) runs past <paramref name="p"/>'s place along the axis.</summary>
    public static bool HullSpans(in ShipAxis ship, TowerVec3 p, CatchPointSpec point)
    {
        double along = TowerVec3.Dot(p - ship.C, ship.A);
        return along >= -point.HullBelowM && along <= point.HullAboveM;
    }

    private CatchForces Contact(in ShipAxis ship, double w)
    {
        var f = CatchForces.None(CatchSensorStatus.On);
        if (DeadSensor)
            return f;
        if (Landed)
        {
            // In the heave the strips still carry their share until the fade hands it to the rails.
            double rail = Math.Max(0.0, w - _thrust - (Heave ? Core.Strips.Total.X : 0.0)) * 0.5 + 500.0;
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
            double gap = fr.PadGap(phi, ship, Point.BodyRadiusM) - PadHullOffsetM[i];
            if (PoseQuantumM > 0.0)
                gap = Math.Round(gap / PoseQuantumM) * PoseQuantumM;
            double force = 0.0;
            // The hull is a finite cylinder: a pad below its base or above its tip touches nothing, however near the
            // axis line runs (an off-box ship 6 m to the side of the 8.6 m standoff is 2.6 m from it, 60 m up).
            if (gap < 0.0 && HullSpans(ship, fr.PadCentre(phi), Point))
            {
                double comX = ship.C.X - ComToCatchM;
                double m = ClampLoop.EffectiveMass(MassKg, InertiaAcross, Math.Abs(comX - fr.PadX));
                double k = m * Math.Pow(2.0 * Math.PI * 30.0, 2) * _flip;
                force = Math.Min(-gap, 0.0409) * k;
            }
            if (i == 0)
                f.PadPort = force;
            else if (StbdPadUnseen && Landed)
            {
                f.Other += force;
                f.OtherStbd += force;
            }
            else
                f.PadStbd = force;
            // The rail's inner face on the hull (at the arm's top or bottom edge, whichever is nearer her), filed under other
            // on its side as the game's classifier files a lateral contact off the pad: the arm's first surface on her for a
            // catch point about 0.9 m or more along it from the pad (arms2, 2026-11-29). Modelled once she has landed on the
            // rails (the clamp's phase): before that the sim, as before, has only the pads touch her.
            if (RailFaceContact && Landed)
            {
                double railGap = Math.Min(fr.RailDistance(phi, ship.At(fr.TopX)), fr.RailDistance(phi, ship.At(fr.BottomX))) - Point.BodyRadiusM;
                if (railGap < 0.0)
                {
                    double comX = ship.C.X - ComToCatchM;
                    double m = ClampLoop.EffectiveMass(MassKg, InertiaAcross, Math.Abs(comX - fr.PadX));
                    double railN = Math.Min(-railGap, 0.0409) * m * Math.Pow(2.0 * Math.PI * 30.0, 2);
                    f.Other += railN;
                    if (i == 0)
                        f.OtherPort += railN;
                    else
                        f.OtherStbd += railN;
                    LastRailFaceForce[i] = railN;
                }
                else
                    LastRailFaceForce[i] = 0.0;
            }
            LastPadForce[i] = force;
            PeakPadForce = Math.Max(PeakPadForce, force);
            if (double.IsFinite(SeatedAt))
                PeakSeatedPadN[i] = Math.Max(PeakSeatedPadN[i], force);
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
        if (PlanWarp != 1.0)
        {
            ShipScript real = Script;
            double w = PlanWarp, n0 = now;
            return new ScriptPlan(t => real(t <= n0 ? t : n0 + (t - n0) * w), new TowerVec3(0, PlanBiasM, PlanBiasM) + jump, now - 0.05, PlanUntil - PlanEndsEarlyS);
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
