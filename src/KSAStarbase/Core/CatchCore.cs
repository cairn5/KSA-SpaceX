namespace KSAStarbase;

/// <summary>How an arm is driven: not at all, by the plant toward the governor's reference, by the plant on the clamp's braked approach, posed stalled on the hull by the clamp, or held where it is.</summary>
internal enum ArmMode
{
    Off,
    Position,
    Approach,
    Force,
    Frozen,
}

/// <summary>The window's feed-forward choice: the plan when it can be trusted, else extrapolation (AUTO); one source only; or none.</summary>
internal enum FeedMode
{
    Auto,
    Plan,
    Extrapolated,
    Off,
}

internal enum FeedSource
{
    None,
    Plan,
    Extrapolated,
}

[Flags]
internal enum ArmFlags
{
    None = 0,
    Floor = 1,
    Guard = 2,
    OutOfReach = 4,
    AtOpen = 8,
}

/// <summary>The ship as the tower measures it this frame, in the tower part frame.</summary>
internal struct CatchShip
{
    public bool Present;
    public ShipAxis Axis;
    public double MassKg;

    /// <summary>The ship's moment of inertia across its axis about its centre of mass, kg m².</summary>
    public double InertiaAcross;

    /// <summary>The catch point is the centre of mass plus the axis times this, m.</summary>
    public double ComToCatchM;

    public CatchPointSpec? Point;
}

/// <summary>One frame's inputs to <see cref="CatchCore.Step"/>.</summary>
internal struct CatchInput
{
    public double Now, Dt, DtNext, Gravity;
    public ArmFrame Port, Stbd;
    public double PortValue, StbdValue, PortVelocity, StbdVelocity;

    /// <summary>The tower's limiter stopped the arm short of the pose the catch gave it last tick (its range or an interlock band): the plant takes the arm from where it is.</summary>
    public bool PortClamped, StbdClamped;
    public double TargetY, TargetZ;
    public CatchShip Ship;
    public ICatchPlan? Plan;

    /// <summary>The plan is for this tower's site and body (checked by the caller); the core still checks it against the measured ship.</summary>
    public bool PlanForHere;
    public CatchForces Forces;
    public CatchCommands Commands;

    /// <summary>Whether ARM may be taken now, and why not.</summary>
    public bool ArmAllowed;
    public string ArmRefusal;
    public double ClampSetpointN;
    public FeedMode Feed;
}

/// <summary>One arm's readouts for the window, and its pose for the frame.</summary>
internal struct ArmReadout
{
    public ArmMode Mode;
    public ArmFlags Flags;
    public double PhiDeg, OmegaDegS, TorqueNm, TorqueShare, GapM, GapTargetM, ClampN, ClampMeasuredN, DeltaM;
    public double PoseValue, PoseVelocity;
}

/// <summary>
/// The whole catch for one tower, pure: the two arms' plants and controllers, their clamps, the state machine, the
/// funnel targets from the measured ship, the feed-forward from AFC's plan (or extrapolation), and the signals the
/// machine reads. The game side (CatchController) fills a <see cref="CatchInput"/> once a frame on the main thread
/// and poses the arms at <see cref="ArmReadout.PoseValue"/>; the offline checks drive it with scripted ships.
///
/// Within a frame the plants integrate the interval just ended at 240 Hz (or 60 substeps of a longer frame) toward
/// the targets the last frame measured, extrapolated by their rates; then the new measurement sets the targets for
/// the next frame, and each arm is posed half the next step ahead of its integrated angle.
/// </summary>
internal sealed class CatchCore
{
    public const double SubstepS = 1.0 / 240.0;
    public const int MaxSubsteps = 60;
    // The rate preview's lead. final.md says 0.3 s; that lags the reference 10-15 cm behind the funnel's rounding
    // (the rate there falls by a third in 0.3 s), so the lead is the plant's own lag instead.
    public const double PreviewS = 0.1;
    public const double PreviewSpanS = 0.05;
    public const double OmegaStarSlewDegPerFrame = 2.0;
    public const double AccelFilterS = 0.2;
    public const double CaptureLateralM = 5.0;
    public const double CaptureAlongM = 3.0;
    public const double ReachBelowDz = 6.0;
    public const double AlongArmLimitM = 0.8, AlongArmBelowDz = 2.0;
    public const double RollLimitDeg = 8.0, RollBelowDz = 3.0;
    public const double PinTiltLimitDeg = 2.0, PinTiltBelowDz = 1.0;
    public const double AxisTiltLimitDeg = 5.0;
    public const double MissedBelowPinsM = 0.3;
    public const double LongFrameS = 0.1;
    public const double UnexpectedN = 50e3;
    public const double BackOffM = 0.05;
    public const double BudgetMarginS = 0.3;
    public const double MinBudgetS = 0.05;
    public const double FloorLatchS = 0.2;
    public const double CommitAboveM = 1.0;
    public const double SeatedBlendFromDz = 3.0, SeatedBlendToDz = 1.0;
    public const double RailsBelowDz = 1.0, RailOverlapM = 0.03;

    /// <summary>In ARMED, a ship whose hull is alongside the arms within this far along them (and across them within the standoff plus its reach and <see cref="HullClearM"/>) but outside the capture box is waved off.</summary>
    public const double NearAlongM = 9.0;

    /// <summary>In ARMED, below this dz the wave-off also judges the capture box on the axis where it meets the datum (above it, on the catch point's own place only), m.</summary>
    public const double NearAxisBelowDz = 6.0;

    /// <summary>An off-box hull alongside the arms is kept this far clear of their faces past its reach (radius plus flaps), m.</summary>
    public const double HullClearM = 1.0;

    /// <summary>The hull counts as alongside the arms within this of their band (their inner faces' extent about the datum), m.</summary>
    public const double HullBandMarginM = 1.0;

    /// <summary>In ARMED the arms open for an off-box hull this long before it comes alongside them at its vertical speed, s, and this far, m: time to open.</summary>
    public const double HullLeadS = 3.0, HullLeadM = 2.0;

    /// <summary>The sensor is read as blind once it shows no rail load for this long while the geometry has both pins resting on the rails, s.</summary>
    public const double SensorBlindS = 0.5;

    /// <summary>The clamp's approach ends once either pad pushes with this share of the clamp force, whatever the geometry says.</summary>
    public const double ApproachForceShare = 0.5;

    /// <summary>In CLOSE the arm follows a closing floor this far behind, s of the floor's rate.</summary>
    public const double CloseLeadS = 0.15;

    /// <summary>Pose each arm half the next step ahead (the hull predicted at mid-step); off only for the checks that show why.</summary>
    public bool PredictPose = true;

    /// <summary>The arms count as at the floor within 2 cm of it at the pads (the rails are then well inside the pins' reach).</summary>
    public double FloorNearRad => 0.02 / Spec.PadAlongM;
    public const double SeatAboveM = 0.3;
    public const double CreepMps = 0.3;
    public const double ApproachMps = 0.02, ApproachSlowMps = 0.001, ApproachSlowM = 0.002;
    public const double StillMps = 0.02, HullStillMps = 0.002, ContactStillMps = 0.1, ContactNearM = 0.03;

    public readonly CatchArmsSpec Spec;
    public readonly CatchMachine Machine = new();
    public readonly ArmPlant[] Plants = new ArmPlant[2];
    public readonly ArmController[] Controllers = new ArmController[2];
    public readonly ClampLoop[] Clamps = new ClampLoop[2];
    public readonly ArmMode[] Modes = [ArmMode.Off, ArmMode.Off];
    public readonly ArmReadout[] Arms = new ArmReadout[2];

    /// <summary>The contact sensor's readings with sliver chunks held over or blended (see <see cref="CatchForceGate"/>).</summary>
    public readonly CatchForceGate Gate = new();

    // The targets the last frame measured, for this frame's substeps.
    private readonly double[] _star = new double[2], _starRate = new double[2], _omegaStar = new double[2];
    private readonly double[] _floor = new double[2], _floorRate = new double[2];
    private readonly double[] _pose = new double[2];
    private double _snapshotAt = double.NaN;
    private double _approachGap;
    private bool _approachDone, _releaseBackOff, _releaseDone;
    private double _approachSettle;
    private bool _floorReached;
    private TowerVec3 _lastV;
    private bool _haveLastV;
    private TowerVec3 _accel;

    // Readouts.
    public double Dz = double.NaN, Ez = double.NaN, Ey = double.NaN, RollDeg = double.NaN, PinTiltDeg = double.NaN, AxisTiltDeg = double.NaN;

    /// <summary>The catch point's own lateral offset from the target, m (Ez and Ey are the axis's where it meets the datum): ARMED's wave-off judges the box on it.</summary>
    public double CEz = double.NaN, CEy = double.NaN;
    public double TimeToFloor = double.NaN, TimeToSeat = double.NaN, PinHeight = double.NaN;

    /// <summary>The ship's hull is alongside the arms' band now, and (with the lead) soon; whether the arms hold open for it this frame.</summary>
    public bool HullAlongside, HullSoon, HoldingOpen;

    /// <summary>The forces the catch used this frame: the sensor's, with a sliver chunk's replaced by the last whole reading.</summary>
    public CatchForces Forces;
    public FeedSource SeatSource, Feed;
    public double AccelX => _accel.X;
    public double FloorDeg(int i) => _floor[i] / TowerKinematics.DegToRad;
    public double StarDeg(int i) => _star[i] / TowerKinematics.DegToRad;
    public double RefDeg(int i) => Controllers[i].ThetaR / TowerKinematics.DegToRad;
    public bool PlanTrusted;
    public string Refusal = "";
    public CatchReport Report => Machine.Report;
    public CatchReport ReportAt(double now) => Machine.ReportAt(now);

    /// <summary>
    /// The sensor read nothing on the rails while both pins rested on them (a pair or a mapping the game did not give):
    /// from then until the catch ends it is not trusted, and CONTACT, SEATED, the release and the clamp go by the
    /// geometry, as with no sensor.
    /// </summary>
    public bool SensorBlind;
    public string SensorAlarm = "";
    private double _blindFor;
    public int GuardHits => Controllers[0].GuardHits + Controllers[1].GuardHits;

    public CatchCore(CatchArmsSpec spec)
    {
        Spec = spec;
        for (int i = 0; i < 2; i++)
        {
            Plants[i] = new ArmPlant(spec.Drive, -Math.PI, Math.PI);
            Controllers[i] = new ArmController(spec.Drive, spec.PadAlongM);
            Clamps[i] = new ClampLoop(spec.Clamp);
        }
    }

    public CatchState State => Machine.State;

    private static ArmFrame FrameOf(in CatchInput inp, int i) => i == 0 ? inp.Port : inp.Stbd;

    /// <summary>A ship found resting on the rails after a load: HOLD, no clamp, NO-OPEN, the arms where they are.</summary>
    public void Adopt(in CatchInput inp)
    {
        Machine.Adopt(inp.Now);
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            double phi = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
            Plants[i].ThetaMin = f.PhiMin;
            Plants[i].ThetaMax = f.PhiMax;
            Plants[i].Reset(phi, 0.0);
            Controllers[i].Reset(phi, 0.0);
            Clamps[i].Reset();
            Modes[i] = ArmMode.Frozen;
            _pose[i] = phi;
        }
        _snapshotAt = inp.Now;
    }

    /// <summary>
    /// The tower was taken from the catch (a manual move, a preset, STOP, a tracker fault). With a ship held the
    /// arms stay where they are (the tower's CAUGHT hold keeps them) and the catch goes to HOLD with an alarm;
    /// otherwise it is STANDBY.
    /// </summary>
    public void Detach(string why)
    {
        if (Machine.NoOpen)
        {
            Machine.Abort(why);
            for (int i = 0; i < 2; i++)
            {
                Modes[i] = ArmMode.Frozen;
                Plants[i].Omega = 0.0;
            }
            return;
        }
        Machine.Standby(why);
        for (int i = 0; i < 2; i++)
        {
            Modes[i] = ArmMode.Off;
            Clamps[i].Reset();
        }
    }

    /// <summary>
    /// Whether a ship rests on these rails: both pins within 3 cm of the datum, each over its own arm's rail (the rail
    /// face inside the pin's reach, the pin outside the hull), still.
    /// </summary>
    public static bool RestsOnRails(in CatchInput inp)
    {
        if (!inp.Ship.Present || inp.Ship.Point is not { } p)
            return false;
        ShipAxis ax = inp.Ship.Axis;
        double datum = inp.Port.DatumX;
        (double h1, double h2) = CatchGeometry.PinHeights(ax, p, datum);
        if (Math.Abs(h1) > ContactNearM || Math.Abs(h2) > ContactNearM || ax.V.Length() > StillMps)
            return false;
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            double rail = f.RailGap(f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue), ax, p.BodyRadiusM);
            if (rail < 0.0 || rail + p.BodyRadiusM >= p.PinCentreOut)
                return false;
        }
        return true;
    }

    public void Step(in CatchInput inp)
    {
        double dt = Math.Max(0.0, inp.Dt);
        double now = inp.Now;
        Refusal = "";
        CatchCommands cmd = inp.Commands;
        CatchForces fz = Gate.Read(inp.Forces, now);
        Forces = fz;
        if (cmd.Arm && Machine.State == CatchState.Standby && !inp.ArmAllowed)
        {
            Refusal = inp.ArmRefusal.Length > 0 ? inp.ArmRefusal : "ARM REFUSED";
            cmd.Arm = false;
        }
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            Plants[i].ThetaMin = f.PhiMin;
            Plants[i].ThetaMax = f.PhiMax;
            // The limiter held the arm short of its pose (its range, an interlock band): the plant is where the arm is.
            if ((i == 0 ? inp.PortClamped : inp.StbdClamped) && Modes[i] is ArmMode.Position or ArmMode.Approach)
            {
                double phi = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
                Plants[i].Reset(phi, 0.0);
                Controllers[i].Reset(phi, 0.0);
            }
        }

        // 1. The interval just ended, toward last frame's targets.
        if (Machine.Drives && dt > 0.0 && double.IsFinite(_snapshotAt))
            Integrate(inp, dt);

        // 2. The ship now.
        CatchShip ship = inp.Ship;
        CatchPointSpec? point = ship.Point;
        bool present = ship.Present && point != null;
        double r = point?.BodyRadiusM ?? 4.5;
        double datum = inp.Port.DatumX;
        var signals = new CatchSignals { Ship = present, SensorOn = fz.Status == CatchSensorStatus.On && !SensorBlind };
        ShipAxis ax = ship.Axis;
        if (present)
        {
            if (_haveLastV && dt > 0.0)
            {
                TowerVec3 raw = (ax.V - _lastV) * (1.0 / dt);
                _accel = _accel + (raw - _accel) * (1.0 - Math.Exp(-dt / AccelFilterS));
            }
            _lastV = ax.V;
            _haveLastV = true;
            Dz = ax.C.X - datum;
            TowerVec3 atDatum = ax.At(datum);
            Ez = atDatum.Z - inp.TargetZ;
            Ey = atDatum.Y - inp.TargetY;
            RollDeg = CatchGeometry.RollDeg(ax);
            PinTiltDeg = CatchGeometry.PinTiltDeg(ax);
            AxisTiltDeg = CatchGeometry.AxisTiltDeg(ax);
            PinHeight = CatchGeometry.PinHeight(ax, point!, datum);
        }
        else
        {
            _haveLastV = false;
            _accel = default;
            Dz = Ez = Ey = CEz = CEy = RollDeg = PinTiltDeg = AxisTiltDeg = PinHeight = double.NaN;
        }

        // 3. The plan, if it can be trusted.
        ICatchPlan? plan = null;
        PlanTrusted = false;
        if (present && inp.Plan is { } candidate && inp.PlanForHere && inp.Feed is FeedMode.Auto or FeedMode.Plan
            && candidate.CatchPoint(now, out TowerVec3 cp, out _))
        {
            TowerVec3 d = cp - ax.C;
            if (Math.Sqrt(d.Y * d.Y + d.Z * d.Z) < 1.0 && Math.Abs(d.X) < 2.0)
            {
                plan = candidate;
                PlanTrusted = true;
            }
        }
        Feed = !present || inp.Feed == FeedMode.Off ? FeedSource.None
            : plan != null ? FeedSource.Plan
            : inp.Feed is FeedMode.Auto or FeedMode.Extrapolated ? FeedSource.Extrapolated
            : FeedSource.None;

        // 4. Targets and signals at the measured ship.
        double g = Spec.GapM + (now < Machine.BackOffUntil ? BackOffM : 0.0);
        var funnel = new double[2];
        var floor = new double[2];
        ArmReach reachFunnel = ArmReach.None, reachFloor = ArmReach.None;
        double funnelD = present ? CatchGeometry.Funnel(Dz, r, Spec.GapM, Spec.BlendM, Spec.StandoffM) : Spec.StandoffM;
        if (present)
        {
            for (int i = 0; i < 2; i++)
            {
                ArmFrame f = FrameOf(inp, i);
                funnel[i] = f.Target(funnelD, ax, out ArmReach rf);
                floor[i] = FloorAngle(f, ax, point!, r + g, datum, out ArmReach rl);
                reachFunnel |= rf;
                reachFloor |= rl;
            }
            signals.InBox = Math.Abs(Ez) <= CaptureLateralM && Math.Abs(Ey) <= CaptureAlongM;
            // The hull alongside the arms: anywhere from its base to its tip within their band (with the lead, soon).
            double bandLow = datum + Spec.ArmBottomM - HullBandMarginM, bandHigh = datum + Spec.ArmTopM + HullBandMarginM;
            double hullLow = ax.C.X - point!.HullBelowM, hullHigh = ax.C.X + point.HullAboveM;
            double lead = HullLeadM + Math.Abs(ax.V.X) * HullLeadS;
            HullAlongside = hullLow < bandHigh && hullHigh > bandLow;
            HullSoon = hullLow < bandHigh + lead && hullHigh > bandLow - lead;
            // The wave-off judges the box on the catch point's own lateral place (the axis projected down to the datum
            // from tens of metres up mostly measures the ship's lean in the landing burn, which it rights before it
            // arrives), and, near the arms, on the axis at the datum as well, which there all but is the catch point.
            // The hold-open below goes by the axis: that is where the hull is when it spans the arm band.
            CEz = ax.C.Z - inp.TargetZ;
            CEy = ax.C.Y - inp.TargetY;
            double nearLateral = Spec.StandoffM + r + point.FlapReachM + HullClearM;
            bool outsideC = !(Math.Abs(CEz) <= CaptureLateralM && Math.Abs(CEy) <= CaptureAlongM)
                && Math.Abs(CEz) <= nearLateral && Math.Abs(CEy) <= NearAlongM;
            bool outsideAxis = Dz < NearAxisBelowDz && !signals.InBox && Math.Abs(Ez) <= nearLateral && Math.Abs(Ey) <= NearAlongM;
            signals.NearOutsideBox = HullAlongside && (outsideC || outsideAxis);
            signals.Dz = Dz;
            signals.DzRate = ax.V.X;
            signals.FunnelActive = funnelD < Spec.StandoffM - 1e-9;
            signals.FloorReached = Dz <= CatchGeometry.FloorDz(Spec.GapM, Spec.BlendM);
            double w = Math.Max(1.0, ship.MassKg * inp.Gravity);
            signals.ForcesHeld = signals.SensorOn && fz.Held;
            (double h1, double h2) = CatchGeometry.PinHeights(ax, point!, datum);
            double speed = ax.V.Length();
            bool restsByGeometry = h1 <= ContactNearM && h2 <= ContactNearM && speed < ContactStillMps;
            // A sensor that sees no rail load under pins the geometry has resting on the rails is blind (the pair or its
            // mapping is not what the game gives); without this the catch would wait in CLOSE for a CONTACT that never comes.
            bool blindNow = signals.SensorOn && Machine.State == CatchState.Close && !Machine.Contact
                && restsByGeometry && speed < StillMps && !(fz.RailContactPort && fz.RailContactStbd);
            _blindFor = blindNow ? _blindFor + dt : 0.0;
            if (_blindFor >= SensorBlindS - 1e-9)
            {
                SensorBlind = true;
                SensorAlarm = "THE SENSOR SEES NO RAIL LOAD: CONTACT AND SEATED GO BY THE GEOMETRY";
                signals.SensorOn = false;
            }
            signals.ContactNow = signals.SensorOn ? fz.RailContactPort && fz.RailContactStbd : restsByGeometry;
            signals.SeatedNow = fz.Rail >= 0.5 * w && fz.RailPort >= 0.15 * w && fz.RailStbd >= 0.15 * w;
            signals.Still = speed < StillMps;
            signals.HullStill = Math.Sqrt(ax.V.Y * ax.V.Y + ax.V.Z * ax.V.Z) < HullStillMps;
            signals.RailLowNow = fz.Rail < 0.2 * w;
            signals.RailReleasedNow = signals.SensorOn ? fz.Rail < 0.1 * w : h1 > 0.05 && h2 > 0.05;
            bool afterContact = Machine.Contact;
            bool settling = afterContact && now - Machine.ContactTime < CatchMachine.SettleS;
            signals.UnexpectedContact = signals.SensorOn && !afterContact && !settling && !fz.Held
                && (fz.Other > UnexpectedN || fz.PadPort > UnexpectedN || fz.PadStbd > UnexpectedN);
            signals.Reach = (reachFunnel | reachFloor).HasFlag(ArmReach.OutOfReach) && Dz < ReachBelowDz;
            signals.AlongArm = Math.Abs(Ey) > AlongArmLimitM && Dz < AlongArmBelowDz;
            signals.Roll = RollDeg > RollLimitDeg && Dz < RollBelowDz;
            signals.PinTilt = PinTiltDeg > PinTiltLimitDeg && Dz < PinTiltBelowDz;
            signals.AxisTilt = AxisTiltDeg > AxisTiltLimitDeg;
            signals.Missed = PinHeight < -MissedBelowPinsM;
            // At the floor, each rail's face must be inside its pin's reach (pin-line tilt with a tall arm face, a roll, a reach limit).
            if (Dz < RailsBelowDz)
            {
                for (int i = 0; i < 2; i++)
                {
                    ArmFrame f = FrameOf(inp, i);
                    double face = f.RailDistance(Math.Max(floor[i], f.PhiMin), ax.At(datum));
                    double reachOut = point!.PinCentreOut * Math.Sqrt(Math.Max(0.0, 1.0 - Math.Pow(Math.Sin(RollDeg * TowerKinematics.DegToRad), 2)));
                    signals.RailsMissed |= face > reachOut - RailOverlapM;
                }
            }

            // The time budget: how long the governor needs to the floor, against how long until the pins seat.
            TimeToSeat = SeatTime(now, ax, point!, datum, plan);
            double ttf = 0.0;
            for (int i = 0; i < 2; i++)
            {
                ArmFrame f = FrameOf(inp, i);
                if (Modes[i] is ArmMode.Position or ArmMode.Approach)
                    ttf = Math.Max(ttf, Controllers[i].TimeToFloor(Controllers[i].ThetaR, Controllers[i].OmegaR, floor[i], f.PhiMin, f.PhiMax, FloorNearRad));
                else if (Modes[i] == ArmMode.Off)
                    ttf = Math.Max(ttf, Controllers[i].TimeToFloor(f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue), 0.0, floor[i], f.PhiMin, f.PhiMax, FloorNearRad));
            }
            TimeToFloor = ttf;
            // Arms already at the floor (or all but) made it in time, however soon the pins seat.
            if (Machine.State == CatchState.Close && ttf <= FloorLatchS)
                _floorReached = true;
            else if (Machine.State is not CatchState.Close)
                _floorReached = false;
            // Below the commit height the catch goes on: an abort there would open the arms with the pins about to land,
            // and a rail out of the pins' reach is caught by its own check.
            signals.TimeBudget = !_floorReached && PinHeight > CommitAboveM && ttf > MinBudgetS && ttf > TimeToSeat - BudgetMarginS;
        }
        else
        {
            TimeToFloor = TimeToSeat = double.NaN;
            HullAlongside = HullSoon = false;
        }
        signals.LongFrame = dt > LongFrameS;

        // ARMED waits at the standoff, held open for an off-box hull coming alongside; an abort before CONTACT opens fully.
        var armedStar = new double[2];
        var abortStar = new double[2];
        bool open = true;
        bool offBox = present && !signals.InBox && HullSoon;
        double clearM = r + (point?.FlapReachM ?? CatchPointSpec.DefaultFlapReachM) + HullClearM;
        HoldingOpen = false;
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            // The standoff about the ship once one is in the capture box, so both arms then close the same way; else about the target.
            var targetAxis = new ShipAxis(new TowerVec3(datum, inp.TargetY, inp.TargetZ), new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), default);
            if (present && signals.InBox && Machine.State != CatchState.Abort)
                targetAxis = ax with { V = default };
            double standoff = Math.Clamp(f.Target(Spec.StandoffM, targetAxis, out _), f.PhiMin, f.PhiMax);
            double phiNow = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
            // Opening moves an arm away from a ship on its inner side, and toward one beyond it: an arm opens only for a ship inside it.
            bool inside = !present || ShipInside(f, phiNow, ax);
            armedStar[i] = standoff;
            if (offBox && inside && WithinArm(f, phiNow, ax, clearM))
            {
                // Every arm face the hull's reach plus a metre off its axis: |Ez| + R + flapReach + 1 from the target, or fully open.
                double clear = Math.Min(f.Target(clearM, ax, out _), f.PhiMax);
                if (clear > standoff)
                {
                    armedStar[i] = clear;
                    HoldingOpen = true;
                }
            }
            abortStar[i] = inside ? f.PhiMax : standoff;
            // An arm the limiter holds short (an interlock band) is as open as it can be.
            bool heldShort = (i == 0 ? inp.PortClamped : inp.StbdClamped) && abortStar[i] > Plants[i].Theta;
            open &= Modes[i] != ArmMode.Position || heldShort || (Math.Abs(Plants[i].Theta - abortStar[i]) < 0.3 * TowerKinematics.DegToRad
                && Math.Abs(Plants[i].Omega) < 0.5 * TowerKinematics.DegToRad);
        }
        signals.ArmsOpen = open;
        signals.ApproachDone = _approachDone;
        signals.ReleaseDone = _releaseDone;
        double setpoint = Math.Clamp(inp.ClampSetpointN, 0.0, Spec.Clamp.MaxN);
        bool settled = true;
        for (int i = 0; i < 2; i++)
        {
            ClampLoop c = Clamps[i];
            bool ramped = Modes[i] == ArmMode.Force && c.Command >= setpoint - 1.0;
            settled &= ramped && (!signals.SensorOn || Math.Abs(c.Filtered - c.Command) <= 0.15 * Math.Max(c.Command, 1.0) || setpoint <= 0.0);
        }
        signals.ClampSettledNow = settled;

        // 5. The machine.
        CatchState before = Machine.State;
        Machine.Step(now, dt, signals, cmd);
        CatchState after = Machine.State;
        if (after != before || (after == CatchState.Hold && !Machine.Clamped && Modes[0] == ArmMode.Force))
            OnEnter(before, after, inp);
        if (after is CatchState.Standby or CatchState.Armed && !Machine.NoOpen)
        {
            SensorBlind = false;
            SensorAlarm = "";
            _blindFor = 0.0;
        }

        // 6. The targets for the next frame, by state.
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            ArmFlags flags = ArmFlags.None;
            double star, starRate = 0.0, omegaStar = 0.0, fl, flRate = 0.0;
            switch (after)
            {
                case CatchState.Armed:
                    star = armedStar[i];
                    fl = present ? floor[i] : f.PhiMin;
                    break;
                case CatchState.Abort:
                    star = abortStar[i];
                    fl = present ? floor[i] : f.PhiMin;
                    break;
                case CatchState.Track:
                    star = funnel[i];
                    fl = floor[i];
                    if (Feed != FeedSource.None)
                    {
                        starRate = Rate(f, ax, point!, datum, r, funnelOnly: true);
                        omegaStar = Preview(f, ax, point!, datum, r, now, plan);
                    }
                    flRate = Rate(f, ax, point!, datum, r + g, funnelOnly: false);
                    break;
                case CatchState.Close:
                    fl = floor[i];
                    flRate = starRate = omegaStar = Rate(f, ax, point!, datum, r + g, funnelOnly: false);
                    // A floor that closes (the hull moving off this arm, as in the swing about the first pin to land)
                    // can stop at once: the arm follows it CloseLeadS behind, so the stop costs that margin and not the
                    // floor guard.
                    star = fl + Math.Max(0.0, -flRate) * CloseLeadS;
                    break;
                case CatchState.Clamp when Modes[i] == ArmMode.Approach:
                case CatchState.Release when Modes[i] == ArmMode.Approach:
                    star = fl = present ? FloorAngle(f, ax, point!, r + _approachGap, datum, out _) : _pose[i];
                    break;
                default:
                    star = fl = Plants[i].Theta;
                    break;
            }
            omegaStar = SlewOmegaStar(i, omegaStar);
            _star[i] = star;
            _starRate[i] = starRate;
            _omegaStar[i] = omegaStar;
            _floor[i] = fl;
            _floorRate[i] = flRate;
            if (Plants[i].Theta <= fl + 1e-6 && Modes[i] is ArmMode.Position or ArmMode.Approach)
                flags |= ArmFlags.Floor;
            if (Controllers[i].GuardActive)
                flags |= ArmFlags.Guard;
            if ((reachFunnel | reachFloor).HasFlag(ArmReach.OutOfReach) && present && after is CatchState.Track or CatchState.Close)
                flags |= ArmFlags.OutOfReach;
            if (Plants[i].Theta >= f.PhiMax - 1e-6)
                flags |= ArmFlags.AtOpen;
            Arms[i].Flags = flags;
        }
        _snapshotAt = now;

        // 7. Clamp, approach and release, then the poses.
        Advance(inp, fz, dt, present, ax, point, r, datum, setpoint, signals.HullStill, signals.SensorOn);
        Pose(inp, present, ax, r);
    }

    // The ship's axis on the inner side of the arm's inner face, at the top and the bottom of its band.
    private static bool ShipInside(in ArmFrame f, double phi, in ShipAxis ax)
        => f.RailDistance(phi, ax.At(f.TopX)) > 0.0 && f.RailDistance(phi, ax.At(f.BottomX)) > 0.0;

    // The ship within the arm's length (its pad and the clearance beyond it), not out past its tip.
    private static bool WithinArm(in ArmFrame f, double phi, in ShipAxis ax, double clear)
        => f.Qu(phi, ax.At(f.PadX)) <= f.Spec.PadAlongM + f.Spec.PadRadiusM + clear;

    // The floor: R + gap at the measured ship and, in CLOSE, at the pose it settles to.
    private double FloorAngle(in ArmFrame f, in ShipAxis ax, CatchPointSpec point, double d, double datum, out ArmReach reach)
    {
        double dz = ax.C.X - datum;
        double phi = f.Target(d, ax, out reach);
        if (Machine.State is CatchState.Close or CatchState.Track)
        {
            // The pose it settles to, blended in from 3 m to 1 m above (whole in CLOSE), so the floor never jumps.
            double w = Machine.State == CatchState.Close ? 1.0 : Math.Clamp((SeatedBlendFromDz - dz) / (SeatedBlendFromDz - SeatedBlendToDz), 0.0, 1.0);
            if (w > 0.0)
            {
                ShipAxis seated = CatchGeometry.SeatedPose(ax, point, datum);
                double s = f.Target(d, seated, out ArmReach rs);
                if (s > phi)
                    phi += w * (s - phi);
                if (w >= 1.0)
                    reach |= rs;
            }
        }
        return phi;
    }

    // The rate of an arm's target within the frame from the measured velocity, rad/s.
    private double Rate(in ArmFrame f, in ShipAxis ax, CatchPointSpec point, double datum, double d, bool funnelOnly)
    {
        const double e = 0.02;
        ShipAxis later = ax.Advanced(e);
        if (funnelOnly)
        {
            double r = point.BodyRadiusM;
            double a0 = f.Target(CatchGeometry.Funnel(ax.C.X - datum, r, Spec.GapM, Spec.BlendM, Spec.StandoffM), ax, out _);
            double a1 = f.Target(CatchGeometry.Funnel(later.C.X - datum, r, Spec.GapM, Spec.BlendM, Spec.StandoffM), later, out _);
            return (a1 - a0) / e;
        }
        return (FloorAngle(f, later, point, d, datum, out _) - FloorAngle(f, ax, point, d, datum, out _)) / e;
    }

    // The funnel target's rate along the predicted path PreviewS ahead: from the plan, or extrapolated from the measured state.
    private double Preview(in ArmFrame f, in ShipAxis ax, CatchPointSpec point, double datum, double r, double now, ICatchPlan? plan)
    {
        double t1 = PreviewS - PreviewSpanS, t2 = PreviewS + PreviewSpanS;
        if (!(Predict(ax, now, t1, plan, out ShipAxis a1) && Predict(ax, now, t2, plan, out ShipAxis a2)))
            return 0.0;
        double p1 = f.Target(CatchGeometry.Funnel(a1.C.X - datum, r, Spec.GapM, Spec.BlendM, Spec.StandoffM), a1, out _);
        double p2 = f.Target(CatchGeometry.Funnel(a2.C.X - datum, r, Spec.GapM, Spec.BlendM, Spec.StandoffM), a2, out _);
        return (p2 - p1) / (t2 - t1);
    }

    private bool Predict(in ShipAxis ax, double now, double ahead, ICatchPlan? plan, out ShipAxis at)
    {
        if (plan != null && plan.CatchPoint(now + ahead, out TowerVec3 c, out TowerVec3 v))
        {
            at = ax with { C = c, V = v };
            return true;
        }
        if (plan != null && now + ahead > plan.ValidUntil)
        {
            // Past the plan's end: the plan ends at rest on the aim, so hold its last point.
            if (plan.CatchPoint(plan.ValidUntil, out TowerVec3 ce, out _))
            {
                at = ax with { C = ce, V = default };
                return true;
            }
        }
        at = ax with { C = ax.C + ax.V * ahead + _accel * (0.5 * ahead * ahead) };
        return true;
    }

    private double SlewOmegaStar(int i, double target)
    {
        double max = OmegaStarSlewDegPerFrame * TowerKinematics.DegToRad;
        double prev = _omegaStar[i];
        return prev + Math.Clamp(target - prev, -max, max);
    }

    /// <summary>
    /// Seconds until the pins seat: until they cross the datum + 0.3 m, from the plan when one is trusted (with the
    /// creep after its end) or else extrapolated with the filtered acceleration (a ship that would stop above
    /// creeps down), plus the 0.3 m creep at 0.3 m/s.
    /// </summary>
    private double SeatTime(double now, in ShipAxis ax, CatchPointSpec point, double datum, ICatchPlan? trusted)
    {
        double lift = point.OffsetBelowPinsM;
        double h0 = ax.C.X + lift - datum;
        if (trusted != null)
        {
            SeatSource = FeedSource.Plan;
            double end = trusted.ValidUntil;
            double last = h0, lastV = ax.V.X;
            for (int k = 0; ; k++)
            {
                double t = Math.Min(now + 0.05 * k, end);
                if (!trusted.CatchPoint(t, out TowerVec3 c, out TowerVec3 v))
                    break;
                last = c.X + lift - datum;
                lastV = v.X;
                if (last <= SeatAboveM)
                    return t - now + Math.Max(0.0, last) / Math.Max(CreepMps, -lastV);
                if (t >= end)
                    break;
            }
            // Past the plan's end (it ends at rest on the aim): the creep.
            return Math.Max(0.0, end - now) + Math.Max(0.0, last) / CreepMps;
        }
        SeatSource = FeedSource.Extrapolated;
        double v0 = ax.V.X, a = _accel.X;
        if (h0 <= SeatAboveM)
            return Math.Max(0.0, h0) / Math.Max(CreepMps, -v0);
        double dh = h0 - SeatAboveM;
        // h0 + v t + a t²/2 = 0.3: the smallest positive root, if any; then the last 0.3 m at the speed there (at least the creep).
        double tx = double.PositiveInfinity;
        if (Math.Abs(a) < 1e-6)
        {
            if (v0 < 0.0)
                tx = dh / -v0;
        }
        else
        {
            double disc = v0 * v0 - 2.0 * a * dh;
            if (disc >= 0.0)
            {
                double sq = Math.Sqrt(disc);
                double t1 = (-v0 - sq) / a, t2 = (-v0 + sq) / a;
                if (t1 > 0.0)
                    tx = t1;
                if (t2 > 0.0 && t2 < tx)
                    tx = t2;
            }
        }
        if (double.IsFinite(tx))
        {
            double vx = v0 + a * tx;
            return tx + SeatAboveM / Math.Max(CreepMps, -vx);
        }
        // Stops above (or climbs): then creeps down.
        double tStop = a > 0.0 && v0 < 0.0 ? -v0 / a : 0.0;
        double hStop = dh + v0 * tStop + 0.5 * a * tStop * tStop;
        return tStop + Math.Max(0.0, hStop + SeatAboveM) / CreepMps;
    }

    private void OnEnter(CatchState before, CatchState after, in CatchInput inp)
    {
        switch (after)
        {
            case CatchState.Armed:
            case CatchState.Track:
            case CatchState.Close:
            case CatchState.Abort:
                for (int i = 0; i < 2; i++)
                {
                    if (Modes[i] == ArmMode.Off)
                    {
                        ArmFrame f = FrameOf(inp, i);
                        double phi = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
                        double omega = (i == 0 ? inp.PortVelocity : inp.StbdVelocity) * TowerKinematics.DegToRad;
                        Plants[i].Reset(phi, omega);
                        Controllers[i].Reset(phi, omega);
                        Controllers[i].GuardHits = 0;
                        _omegaStar[i] = 0.0;
                    }
                    else if (Modes[i] != ArmMode.Position)
                        Controllers[i].Reset(Plants[i].Theta, Plants[i].Omega);
                    Modes[i] = ArmMode.Position;
                }
                break;
            case CatchState.Clamp:
                _approachGap = Spec.GapM;
                _approachDone = false;
                _approachSettle = 0.0;
                for (int i = 0; i < 2; i++)
                {
                    Clamps[i].Reset();
                    if (Modes[i] != ArmMode.Position && Modes[i] != ArmMode.Approach)
                        Plants[i].Reset(Plants[i].Theta, 0.0);
                    Controllers[i].Reset(Plants[i].Theta, Plants[i].Omega);
                    Modes[i] = ArmMode.Approach;
                }
                // Start the approach from where the arms are, not from the floor.
                if (inp.Ship.Present && inp.Ship.Point is { } pp)
                    _approachGap = Math.Clamp(Math.Min(GapNow(inp, 0, pp), GapNow(inp, 1, pp)), 0.0, Spec.GapM + 0.2);
                break;
            case CatchState.Hold:
                for (int i = 0; i < 2; i++)
                {
                    if (!Machine.Clamped)
                    {
                        // A clamp that was pressing (an abort after CONTACT in the force loop) lets its interference go
                        // first: the arm is frozen on the hull, not δ into it, so nothing presses unregulated.
                        if (Modes[i] == ArmMode.Force && inp.Ship.Present && inp.Ship.Point is { } hp)
                        {
                            ArmFrame f = FrameOf(inp, i);
                            _pose[i] = Math.Clamp(f.Target(hp.BodyRadiusM, inp.Ship.Axis, out _), f.PhiMin, f.PhiMax);
                            Plants[i].Theta = _pose[i];
                            Clamps[i].Reset();
                        }
                        Modes[i] = ArmMode.Frozen;
                        Plants[i].Omega = 0.0;
                    }
                }
                break;
            case CatchState.Release:
                _releaseBackOff = false;
                _releaseDone = false;
                for (int i = 0; i < 2; i++)
                {
                    if (Modes[i] != ArmMode.Force)
                    {
                        // Not clamped: straight to the back-off.
                        _releaseBackOff = true;
                    }
                }
                if (_releaseBackOff)
                    BeginBackOff(inp);
                break;
            case CatchState.Standby:
                for (int i = 0; i < 2; i++)
                {
                    Modes[i] = ArmMode.Off;
                    Clamps[i].Reset();
                }
                break;
        }
    }

    private void BeginBackOff(in CatchInput inp)
    {
        _releaseBackOff = true;
        _approachGap = 0.0;
        if (inp.Ship.Present && inp.Ship.Point is { } p)
        {
            // From the gap the arms have now.
            double gap = Math.Min(GapNow(inp, 0, p), GapNow(inp, 1, p));
            _approachGap = Math.Clamp(gap, 0.0, Spec.GapM);
        }
        for (int i = 0; i < 2; i++)
        {
            Plants[i].Reset(Plants[i].Theta, 0.0);
            Controllers[i].Reset(Plants[i].Theta, 0.0);
            Clamps[i].Reset();
            Modes[i] = ArmMode.Approach;
        }
    }

    private double GapNow(in CatchInput inp, int i, CatchPointSpec p)
    {
        ArmFrame f = FrameOf(inp, i);
        return Math.Min(f.PadGap(Plants[i].Theta, inp.Ship.Axis, p.BodyRadiusM), f.RailGap(Plants[i].Theta, inp.Ship.Axis, p.BodyRadiusM));
    }

    private void Integrate(in CatchInput inp, double dt)
    {
        int n = (int)Math.Ceiling(dt / SubstepS - 1e-9);
        n = Math.Clamp(n, 1, MaxSubsteps);
        double h = dt / n;
        for (int i = 0; i < 2; i++)
        {
            if (Modes[i] is not (ArmMode.Position or ArmMode.Approach))
                continue;
            ArmFrame f = FrameOf(inp, i);
            ArmPlant plant = Plants[i];
            ArmController ctrl = Controllers[i];
            for (int k = 0; k < n; k++)
            {
                // The targets at the substep's start: the governor moves the reference to where they are at its end.
                double t = k * h;
                double star = _star[i] + _starRate[i] * t;
                double fl = _floor[i] + _floorRate[i] * t;
                ctrl.Govern(h, star, _omegaStar[i], fl, _floorRate[i], f.PhiMin, f.PhiMax);
                double tau = ctrl.Command(plant, h, fl, _floorRate[i]);
                plant.Step(tau, h);
            }
        }
    }

    // The approach and the release's back-off move a gap at a braked rate; the clamp steps its force loop.
    private void Advance(in CatchInput inp, in CatchForces fz, double dt, bool present, in ShipAxis ax, CatchPointSpec? point, double r, double datum, double setpoint, bool hullStill, bool sensorOn)
    {
        CatchState s = Machine.State;
        // The pads already push (the hull is not quite where it was measured): the approach is over, and the force loop
        // takes the arms from there, rather than the pose driving on into the hull.
        bool pressing = sensorOn && setpoint > 0.0
            && Math.Max(fz.PadPort, fz.PadStbd) > ApproachForceShare * setpoint;
        if (s == CatchState.Clamp && Modes[0] == ArmMode.Approach && present && point != null && pressing)
        {
            _approachGap = 0.0;
            _approachDone = true;
            for (int i = 0; i < 2; i++)
            {
                Clamps[i].Reset();
                Modes[i] = ArmMode.Force;
            }
        }
        if (s == CatchState.Clamp && Modes[0] == ArmMode.Approach && present && point != null)
        {
            if (hullStill || _approachGap <= 0.0)
            {
                double v = _approachGap > ApproachSlowM ? Math.Min(ApproachMps, ApproachSlowMps + (_approachGap - ApproachSlowM) * 10.0) : ApproachSlowMps;
                _approachGap = Math.Max(0.0, _approachGap - v * dt);
            }
            if (_approachGap <= 0.0)
            {
                bool arrived = true;
                for (int i = 0; i < 2; i++)
                    arrived &= Math.Abs(Plants[i].Theta - _star[i]) < 1e-6 && Math.Abs(Plants[i].Omega) < 1e-5;
                _approachSettle += dt;
                if (arrived || _approachSettle > 3.0)
                {
                    _approachDone = true;
                    for (int i = 0; i < 2; i++)
                    {
                        Clamps[i].Reset();
                        Modes[i] = ArmMode.Force;
                    }
                }
            }
        }
        if (s == CatchState.Release && _releaseBackOff && Modes[0] == ArmMode.Approach)
        {
            _approachGap = Math.Min(Spec.GapM, _approachGap + ApproachMps * dt);
            if (_approachGap >= Spec.GapM)
            {
                bool arrived = true;
                for (int i = 0; i < 2; i++)
                    arrived &= Math.Abs(Plants[i].Theta - _star[i]) < 1e-4 && Math.Abs(Plants[i].Omega) < 1e-3;
                _releaseDone |= arrived;
            }
        }

        for (int i = 0; i < 2; i++)
        {
            if (Modes[i] != ArmMode.Force || !present || point == null)
                continue;
            ArmFrame f = FrameOf(inp, i);
            ClampLoop c = Clamps[i];
            // RELEASE takes F_cmd down to zero over the ramp from where it was.
            c.Step(dt, s == CatchState.Release ? 0.0 : setpoint, sensorOn ? fz.PadOf(i) : double.NaN, KHat(inp, ax, f, point), fz.Share);
            double phi = f.Target(r - c.Delta, ax, out _);
            double omega = dt > 0.0 ? (phi - Plants[i].Theta) / dt : 0.0;
            Plants[i].Theta = phi;
            Plants[i].Omega = omega;
            Plants[i].Torque = c.Torque(Spec.PadAlongM);
        }
        if (s == CatchState.Release && !_releaseBackOff && Modes[0] == ArmMode.Force
            && Clamps[0].Command <= 1.0 && Clamps[1].Command <= 1.0 && Clamps[0].Delta <= 1e-9 && Clamps[1].Delta <= 1e-9)
            BeginBackOff(inp);
    }

    private double KHat(in CatchInput inp, in ShipAxis ax, in ArmFrame f, CatchPointSpec point)
    {
        double comX = ax.C.X - ax.A.X * inp.Ship.ComToCatchM;
        double lever = Math.Abs(comX - f.PadX);
        double m = ClampLoop.EffectiveMass(inp.Ship.MassKg, inp.Ship.InertiaAcross, lever);
        return Clamps[0].Stiffness(m);
    }

    private void Pose(in CatchInput inp, bool present, in ShipAxis ax, double r)
    {
        double lead = Math.Max(0.0, inp.DtNext) * 0.5;
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            ArmPlant p = Plants[i];
            ref ArmReadout o = ref Arms[i];
            o.Mode = Modes[i];
            double phi;
            switch (Modes[i])
            {
                case ArmMode.Position:
                case ArmMode.Approach:
                    phi = p.Theta + p.Omega * lead;
                    break;
                case ArmMode.Force:
                    phi = present ? f.Target(r - Clamps[i].Delta, PredictPose ? ax.Advanced(lead) : ax, out _) : p.Theta;
                    break;
                case ArmMode.Frozen:
                    phi = _pose[i];
                    break;
                default:
                    phi = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
                    break;
            }
            phi = Math.Clamp(phi, f.PhiMin, f.PhiMax);
            if (Modes[i] != ArmMode.Frozen)
                _pose[i] = phi;
            o.PoseValue = f.ValueOfPhi(phi);
            o.PoseVelocity = Modes[i] is ArmMode.Position or ArmMode.Approach ? p.Omega / TowerKinematics.DegToRad : 0.0;
            o.PhiDeg = p.Theta / TowerKinematics.DegToRad;
            o.OmegaDegS = p.Omega / TowerKinematics.DegToRad;
            o.TorqueNm = Modes[i] == ArmMode.Force ? Clamps[i].Torque(Spec.PadAlongM) : Modes[i] == ArmMode.Off ? 0.0 : p.Torque;
            o.TorqueShare = o.TorqueNm / Spec.Drive.Torque;
            o.ClampN = Clamps[i].Command + (Modes[i] == ArmMode.Force ? Clamps[i].Integral : 0.0);
            o.ClampMeasuredN = Clamps[i].Filtered;
            o.DeltaM = Clamps[i].Delta;
            o.GapM = present ? f.PadGap(phi, ax, r) : double.NaN;
            o.GapTargetM = Modes[i] == ArmMode.Force ? -Clamps[i].Delta
                : present && Modes[i] is ArmMode.Position or ArmMode.Approach ? f.PadGap(_star[i], ax, r) : double.NaN;
        }
    }
}
