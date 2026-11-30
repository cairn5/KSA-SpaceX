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

    /// <summary>Held open about the hull: an arm cannot reach her (<see cref="CatchCore.ReachHolding"/>).</summary>
    ReachHold = 16,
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
/// arms' close on the time to go (<see cref="DueLeadS"/>) from AFC's plan (or extrapolation), and the signals the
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
    public const double OmegaStarSlewDegPerFrame = 2.0;
    public const double AccelFilterS = 0.2;
    /// <summary>
    /// The capture box about the target, across and along the arms, m. Across: about the pins' reach with the pair swung
    /// toward her (<see cref="InReach"/>; 5 m off at the pads is a 13 deg swing, and an unrolled ship's pins reach the
    /// turned rails to about 6.2 m, where the rail line sets the floor); the reach hold judges a ship in the box by the pins
    /// themselves.
    /// </summary>
    public const double CaptureLateralM = 5.0;
    public const double CaptureAlongM = 3.0;
    public const double ReachBelowDz = 6.0;
    public const double AlongArmLimitM = 0.8, AlongArmBelowDz = 2.0;
    /// <summary>The roll abort holds below this catch point height, m; its limit is the pins' at each arm's rail face on its floor (<see cref="RollLimitDeg"/>).</summary>
    public const double RollBelowDz = 3.0;
    public const double PinTiltLimitDeg = 2.0, PinTiltBelowDz = 1.0;
    public const double AxisTiltLimitDeg = 5.0;

    /// <summary>
    /// The axis-tilt abort holds below this catch point height, m: where TRACK began on the old y = x line from 10.5 m, so
    /// a capture under way does not abort a ship still righting itself in its landing burn (10:50 on 2026-11-29 leaned
    /// 5.6 deg at a catch point 10 m up, and came in 0.8 deg over).
    /// </summary>
    public const double AxisTiltBelowDz = 6.0;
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

    /// <summary>
    /// The hull counts as coming alongside the arms once it is within this far of their band, m; and as soon
    /// (<see cref="HullSoon"/>) within this long along its predicted path, s, which with the hull's speed (capped,
    /// <see cref="HullLeadMaxM"/>) also sets the centre's lead (<see cref="CentreWeight"/>). An arm holds open for an
    /// off-box or leaning hull from the time it needs to open that far before the hull arrives (<see cref="HullOpenMarginS"/>).
    /// </summary>
    public const double HullLeadS = 3.0, HullLeadM = 2.0;

    /// <summary>
    /// An arm holding open for a hull starts this long before the hull arrives past the time it needs to open that far
    /// from its standoff, s, along the hull's predicted path (the trusted plan, or the measured state braking with its
    /// filtered acceleration).
    /// </summary>
    public const double HullOpenMarginS = 0.5;

    /// <summary>The hull's predicted path is sampled this often for the hold-open, s.</summary>
    public const double HullPathStepS = 0.1;

    /// <summary>
    /// The speed part of the centre's lead (<see cref="CentreWeight"/>) is capped at this, m: 3 s at a bellyflop's 46 m/s
    /// was 140 m, which moved the arms over to a ship still hundreds of metres up that slows to a third of that before its
    /// hull reaches them. The hold-open is not capped: it goes by the ship's predicted path, which a braking ship already
    /// shortens, and a 50 m cap left a ship still at 27 m/s 1.9 s, where a 6-8 m opening takes 2.4-3 s.
    /// </summary>
    public const double HullLeadMaxM = 50.0;

    /// <summary>
    /// A ship leaning more than this counts for the arms by its catch point's own vertical (the axis does not say where
    /// the hull will pass them), deg; the measured axis counts whole from <see cref="CentreFullTiltDeg"/>. In ARMED the
    /// arms otherwise wait about the target and move their centre over to the measured hull only within the hold-open's
    /// lead of it (<see cref="CentreWeight"/>): in the 2026-11-29 catches they followed a bellyflopping hull from 400 m
    /// up (its axis projected down to them, its floor about a hull lying flat) through 50-86 deg of travel, and then
    /// could not close in time.
    /// </summary>
    public const double CentreTiltDeg = 20.0, CentreFullTiltDeg = 10.0;

    /// <summary>
    /// A ship leaning more than this is in her flip, not leaning into the arms, deg: the hold-open for a leaning hull
    /// (her measured axis, before it is alongside) waits until she is below it. In the 2026-11-29 catches the hull lay
    /// 40-90 deg over from 330 m down to 130 m, still braking at 40 m/s, and would have held the arms open from there.
    /// </summary>
    public const double FlipTiltDeg = 30.0;

    /// <summary>The sensor is read as blind once it shows no rail load for this long while the geometry has both pins resting on the rails, s.</summary>
    public const double SensorBlindS = 0.5;

    /// <summary>In CLOSE the arm follows a closing floor this far behind, s of the floor's rate.</summary>
    public const double CloseLeadS = 0.15;

    /// <summary>
    /// The snug (<see cref="PadSpringSpec"/>) starts in CLOSE once the lower pin is within this of its strip top, m: the
    /// pads, 4 m under the rail top, then meet the hull 5.4 m under the pins and about 9 m over her centre of mass.
    /// </summary>
    public const double SnugAboveStripM = 1.0;

    /// <summary>
    /// The snug starts only for a catch point within this of the target along the arms, m: the pad stays the first arm
    /// surface on the hull for an along-arm miss up to about 0.9 m. Across the arms there is no distance gate: the pair
    /// swings about her, and only the pins' reach of the turned rails counts (<see cref="SnugInReach"/>; it was 1.2 m while
    /// each arm stopped at its own -8 deg, 1.48-1.76 m of reach).
    /// </summary>
    public const double SnugAlongM = 0.8;

    /// <summary>
    /// The snug starts only for a ship leaning at most this, deg, and with her pin line within the pins' reach of the
    /// rails (<see cref="SnugInReach"/>: each pin over its rail with the pads at the snug's gap). A leaning hull still gets
    /// its room to right itself (the floor keeps the seated pose), so the lean only keeps the far pad off her until she is
    /// upright.
    /// </summary>
    public const double SnugTiltDeg = 5.0;

    /// <summary>
    /// The roll abort's limit this frame, deg: the least, over the two arms on their floors about her, of the roll to that
    /// arm past which her pin leaves its rail (<see cref="ArmFrame.PinRollLimitDeg"/>: the rail's face where the arm
    /// stands, not a face assumed at the pad's station; review 2026-11-30: past about 4.8 m across the rail line sets the
    /// floor, R + gap from the face, and the old fixed R + gap + proud aborted a ship 5.05 m out whose pins were over both
    /// rails). About 13.2 deg near the target (the pads set the floor), 14.4 deg 5 m across and 14.6 deg at 5.2 m, where the
    /// rail line does (an unrolled ship's swing is 13.1 and 13.6 deg there). NaN with no
    /// ship, or with both faces past her pin's reach unrolled (a matter of reach: <see cref="InReach"/> and the rails' check).
    /// </summary>
    public double RollLimitDeg = double.NaN;

    /// <summary>
    /// Whether each arm at its angle in <paramref name="phi"/> (within its range) has the ship's pin on its side over its
    /// rail by <see cref="RailOverlapM"/> plus <paramref name="margin"/> (<see cref="ArmFrame.PinPastFace"/>), for a ship
    /// at <paramref name="seated"/>: the catch's reach across the arms, whatever the pair's swing and her roll.
    /// </summary>
    private static bool PinsOnRails(in CatchInput inp, in ShipAxis seated, CatchPointSpec p, double[] phi, double margin)
    {
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            if (!(f.PinPastFace(Math.Clamp(phi[i], f.PhiMin, f.PhiMax), seated, p) >= RailOverlapM + margin))
                return false;
        }
        return true;
    }

    /// <summary>Before CONTACT the snug lets go (the arms back out to the floor's gap) past these: the lean by this much more, the catch point this much further off along the arms, deg and m; or a pin off its rail's face (<see cref="SnugReachLost"/>).</summary>
    public const double SnugEndTiltDeg = 2.0, SnugEndOffM = 0.3;

    /// <summary>The gap the arms close by goes from the floor's to the snug's, and back, at this, m/s.</summary>
    public const double SnugRateMps = 0.1;

    /// <summary>
    /// The snug's hold gives this much past the snug's gap: an arm whose cradle is further than this off the hull follows
    /// her there, so a hull drifting off an arm never takes a pin off its rail (an upright, centred hull's pin centres are
    /// 0.12-0.14 m past the rail faces at the snug's gap, and the slack costs the far pin as much again; a 0.1 m slack left
    /// 6 cm for a hull 0.8 m off the axis), m. The pads' spring reaches as far (its range less the snug gap at the
    /// defaults): inside it the far pad's spring eases off and the near one pushes her back toward the cradle, 300 kN/m;
    /// past it the near pad's cap, steady.
    /// </summary>
    public const double HoldSlackM = 0.05;

    /// <summary>The pads' spring comes in over this once the snug starts, s, and goes out over <see cref="PadFadeS"/> after SEATED (or a snug let go).</summary>
    public const double PadShareInS = 0.3, PadFadeS = 1.0;

    /// <summary>
    /// The stall (2026-11-29, the user: "a detection when a pin has stalled just above the rail, like we already do for
    /// the cut; a small fall onto the shock absorber won't matter too much"): in CLOSE before CONTACT, with both pins
    /// this far past their rail faces (over their strips with margin), BOTH pins' undersides within
    /// <see cref="StallAboveM"/> of their strip tops (the higher pin is the one that falls furthest) and the pins sinking
    /// slower than <see cref="StallSinkMps"/> for <see cref="StallS"/>, the pins count as on the rails for CONTACT: Held
    /// follows and AFC cuts the engine, and each pin drops onto its strip at sqrt(2 g 0.3) = 2.4 m/s at most, under AFC's
    /// own 3 m/s safe drop. A ship leaning along the pin line with one pin low and the other higher is left to the one-pin
    /// rule (<see cref="OnePinAboveM"/>) and AFC's own stalled-on-catch cut.
    /// </summary>
    public const double StallPastFaceM = 0.05, StallAboveM = 0.30, StallSinkMps = 0.05, StallS = 0.5;

    /// <summary>The one-pin stall: one strip bearing (<see cref="CatchStrips.BearingShare"/>) and the other pin within this of its strip top for <see cref="OnePinS"/>, both pins over their strips with margin, m and s.</summary>
    public const double OnePinAboveM = 0.10, OnePinS = 0.3;

    /// <summary>
    /// The arms' close on the time to go (2026-11-29, the user: "the arms should just start wide and then come in at their
    /// own rate with the time to go"; "they come in, they brush the sides of the ship, and then it settles straight onto
    /// them"). No TRACK state and no closing line by height: in ARMED both arms wait at the standoff, and each falls due
    /// (<see cref="Due"/>) once the time until the lower pin's underside reaches its strip top (<see cref="StripTau"/>,
    /// along the trusted plan, else extrapolated) is down to that arm's own travel time to its floor
    /// (<see cref="TravelS"/>) plus this lead plus <see cref="DueMarginS"/>. From then its gap to the hull goes down
    /// in that time at a steady rate, easing onto the floor's gap (<see cref="EaseShare"/>) this lead before the pins
    /// arrive, so each arm comes in at its own rate and reaches the hull as she settles onto the strips, s.
    /// </summary>
    public const double DueLeadS = 0.7;

    /// <summary>An arm falls due this much before it needs to (<see cref="DueLeadS"/>), s.</summary>
    public const double DueMarginS = 0.4;

    /// <summary>
    /// The close eases onto the floor: the gap's rate comes down to nothing at the floor, at this share of the arms'
    /// braking at the pads (ArmController.BrakeAccelDeg, 4.5 m/s² at the 21.5 m pad), so the arm settles onto the hull
    /// rather than arriving at speed for the floor guard to stop.
    /// </summary>
    public const double EaseShare = 0.5;

    /// <summary>
    /// The time to go is never more than braking to rest at the strips from here takes (2 h / |vz|): a plan that says
    /// later than the ship arrives would make the arms late. Then extrapolated: it says nothing while the pins are over
    /// <see cref="ExtrapolatedTopM"/> up or the ship leans past <see cref="ExtrapolatedTiltDeg"/> (her flip), m and deg.
    /// </summary>
    public const double ExtrapolatedTopM = 40.0, ExtrapolatedTiltDeg = 20.0;

    /// <summary>The time to go is not looked for further than this along a plan, s (infinity past it).</summary>
    public const double StripTauHorizonS = 30.0;

    /// <summary>The backstop: a scheduled gap is never more than the floor's plus this per metre the lower pin is over its strip top past <see cref="BackstopAboveM"/>, m/m and m.</summary>
    public const double BackstopPerM = 1.0, BackstopAboveM = 0.3;

    /// <summary>The backstop eases onto the floor's gap over this much of the pins' height, m (as <see cref="EaseShare"/> does the schedule).</summary>
    public const double BackstopEaseM = 0.5;

    /// <summary>
    /// The flap floor: while the hull's lowest <see cref="FlapSpanM"/> (the aft flaps) is in the arms' band, no arm face
    /// comes nearer the hull than its flaps' reach plus <see cref="FlapClearM"/>, m. From that floor to the hull's takes
    /// about 1.7 s, which sets the last of the close.
    /// </summary>
    public const double FlapSpanM = 9.0, FlapClearM = 0.5;

    /// <summary>
    /// The reach hold (2026-11-29, 15:01: the near arm hugged a hull 2.5-6.7 m across the arms that the far arm could never
    /// reach, and the ship was lost onto it): once the close is near (the time to go within <see cref="ReachCommitS"/>, the
    /// pins within <see cref="ReachCommitBelowM"/> of their strips, or an arm's scheduled gap inside the flaps' reach plus
    /// <see cref="FlapClearM"/>), a ship no arm can close on with her pin over its rail (<see cref="InReach"/>: each arm on
    /// its floor about her as she will seat, within its range, the pin on its side past its rail face by
    /// <see cref="RailOverlapM"/>; the pair swings toward an off-axis ship, so the pins' angle to the turned rails is what
    /// limits the reach across the arms, about 5 m) holds both arms at the flaps' reach plus <see cref="FlapClearM"/> off
    /// the hull, until she is back in reach. It works with the aborts off.
    /// </summary>
    public const double ReachCommitS = 1.5, ReachCommitBelowM = 6.0;

    /// <summary>
    /// The reach hold's wave-off (review 2026-11-29): a ship still reach-held with the pins within this of their strips is
    /// waved off (<see cref="ReachLost"/>), with the aborts off too: else nothing tells the flight computer, which flies on
    /// to its plan end and cuts the engine over open arms. A 13:36-like ship that comes back into reach before then is
    /// still caught. By height only: the time to go (extrapolated, 2 h / v for a braking ship) said 1 s with the pins 18 m
    /// up at 13:24, leaning 6 deg on her way back into reach, m.
    /// </summary>
    public const double ReachWaveOffBelowM = 1.0;

    /// <summary>The reach hold has lasted down to <see cref="ReachWaveOffBelowM"/>: the ship is waved off.</summary>
    public bool ReachLost;

    /// <summary>
    /// Each arm can close on her floor's gap with her pin on its side over its rail, where she will seat (the reach hold's
    /// test before its commit, every frame of a capture under way); <see cref="SnugInReach"/> the same at the snug's gap, and
    /// <see cref="SnugReachLost"/> a pin off its rail's face altogether there (the snug lets go).
    /// </summary>
    public bool InReach, SnugInReach, SnugReachLost;

    /// <summary>
    /// The pair as posed this frame, deg: its swing, half the port arm's angle less the starboard's (both turned together,
    /// toward port positive: the swing toward an off-axis ship), and its spread, half their sum (both closed in negative, 0
    /// parallel at rest); and the pair rule's gap between the rail faces, m (<see cref="CatchGeometry.PairGap"/>).
    /// </summary>
    public double SwingDeg = double.NaN, SpreadDeg = double.NaN, PairGapM = double.NaN;

    /// <summary>
    /// The first touch (the user, 2026-11-29: "once one bumper makes contact, treat that as the new correct landing
    /// position, and the other bumper should move in, overriding its schedule"): a pad within the pads' spring range of the
    /// hull, or the sensor reading this much on a pad, while the arms close (and in reach), the pins within ReachCommitBelowM of
    /// their strips, her aft flaps past the arms and the pad on the hull above them, closes both to the floor's gap (as fast as the arm goes, easing onto it)
    /// at once, CLOSE starts, and the snug starts there with its cradle on the hull where she is (no walk back to the
    /// target), N.
    /// </summary>
    public const double TouchN = 1000.0;

    /// <summary>A ship climbing faster than this for this long while the arms close in ARMED ends the close: they wait wide again, m/s and s.</summary>
    public const double ClimbMps = 0.5, ClimbS = 0.3;

    /// <summary>The schedule per arm: its gap to the hull now (m), its travel time to its floor (s), whether it is due and the time to go when it fell due (s).</summary>
    public readonly double[] SchedGapM = [double.NaN, double.NaN], TravelS = [double.NaN, double.NaN], DueTau = [double.NaN, double.NaN];
    public readonly bool[] Due = new bool[2];

    /// <summary>The time until the lower pin's underside reaches its strip top, s (<see cref="DueLeadS"/>).</summary>
    public double StripTau = double.NaN;

    /// <summary>Both scheduled gaps are at the floor's (and no reach hold): the arms are on the hull.</summary>
    public bool SchedDone;

    /// <summary>A pad touched the hull (<see cref="TouchN"/>): which arm, and when.</summary>
    public bool Touched;
    public int TouchArm = -1;
    public double TouchedAt = double.NaN;

    /// <summary>The hull's aft flaps are alongside the arms (<see cref="FlapSpanM"/>).</summary>
    public bool FlapsAlongside;

    /// <summary>Either arm cannot reach the hull: both held off her (<see cref="ReachCommitS"/>).</summary>
    public bool ReachHolding;

    /// <summary>The arms close on their schedule: an arm due, a pad touched, or the backstop bringing an arm in from the standoff.</summary>
    public bool Closing => Due[0] || Due[1] || Touched || _backstopIn;

    private readonly double[] _gap0 = new double[2], _tau0 = new double[2], _gapLatch = [double.PositiveInfinity, double.PositiveInfinity];
    private readonly double[] _rateM = new double[2], _easeS = new double[2];

    // Each arm's angle when it fell due (its own or the standoff's, the more open): its schedule never opens it past that
    // (review 2026-11-29: 13:24 with the perfect plan, the standoff about a ship swinging 1.5 m toward the starboard arm,
    // leaning 6 deg, dragged that due arm open from 18.6 to 28.2 deg, too far to get back to her before the pins landed).
    // Only the floors (the hull's and her flaps') and the hold-opens open it further.
    private readonly double[] _dueStar = [double.PositiveInfinity, double.PositiveInfinity];
    private readonly double[] _standoffStar = new double[2], _flapFloor = new double[2], _schedRate = new double[2];
    private double _riseFor;
    private bool _touchNow, _backstopIn;

    // The hull the schedule closes about: ARMED's, the catch point's vertical while she is high or leaning, moved over to
    // her measured axis by CentreWeight as she comes alongside (an axis leaning 13 deg from 79 m up crosses the arms 15 m
    // off: closing about it swung an arm to its stop for a ship still far above them, 13:28 replayed); each arm keeps the
    // gap about that and about her catch point's vertical both (a hull righting itself swings its base across the arms
    // toward that vertical at metres a second: 13:28, 3 m/s from pins 35 m, into an arm already at the flaps' floor).
    private ShipAxis _about, _aboutUp;

    // The arm angle a gap d off the hull, about both (the more open), and its rate.
    private double AboutBoth(in ArmFrame f, double d) => Math.Max(f.Target(d, _about, out _), f.Target(d, _aboutUp, out _));

    /// <summary>The snug may start (<see cref="SnugAboveStripM"/>); off only for the checks that compare a catch without it.</summary>
    public bool SnugEnabled = true;

    /// <summary>Pose each arm half the next step ahead (the hull predicted at mid-step); off only for the checks that show why.</summary>
    public bool PredictPose = true;

    /// <summary>The arms count as at the floor within 2 cm of it at the pads (the rails are then well inside the pins' reach).</summary>
    public double FloorNearRad => 0.02 / Spec.PadAlongM;
    public const double SeatAboveM = 0.3;
    public const double CreepMps = 0.3;
    /// <summary>
    /// The clamp's approach: its speed far from the declared hull (and the release's back-off), the speed it closes the last
    /// <see cref="ApproachSlowM"/> at without a force command to size it by, and that last stretch. With one, the last
    /// stretch is closed at <see cref="TouchMps"/> instead.
    /// </summary>
    public const double ApproachMps = 0.02, ApproachSlowMps = 0.001, ApproachSlowM = 0.002;

    /// <summary>Each arm's speed onto the hull in the clamp's last stretch this frame, m/s (<see cref="TouchMps"/>), and how fast her own motion moves her surface at that arm's face, m/s.</summary>
    public readonly double[] TouchSpeedMps = [double.NaN, double.NaN], HullSwingMps = [double.NaN, double.NaN];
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

    /// <summary>
    /// The sprung strips on the rails: their push on the ship this frame, which the game side applies to her body over the
    /// next one. Both bearing counts as CONTACT's pins on the rails (<see cref="CatchSignals.ContactNow"/>).
    /// </summary>
    public readonly CatchStrips Strips;

    /// <summary>The pads' spring: the snug's touch on the hull, applied with the strips' push (<see cref="CatchPads"/>).</summary>
    public readonly CatchPads Pads;

    /// <summary>The snug holds (<see cref="SnugAboveStripM"/>): the arms close to the snug gap about the cradle; since when.</summary>
    public bool Snug;
    public double SnugAt = double.NaN;

    /// <summary>The gap the floor and the schedule's floor are worked out at now, m: the floor's, or the snug's while it holds (ramped).</summary>
    public double CloseGapM;

    /// <summary>The cradle's centre, tower Y and Z (the vertical the snug holds the arms about).</summary>
    public double CradleY = double.NaN, CradleZ = double.NaN;

    /// <summary>The pins stalled over the strips (<see cref="StallS"/>, <see cref="OnePinS"/>): CONTACT's pins on the rails until CLOSE is left; and why.</summary>
    public bool StallContact;
    public string StallWhy = "";
    private double _stallFor, _onePinFor;

    // The targets the last frame measured, for this frame's substeps.
    private readonly double[] _star = new double[2], _starRate = new double[2], _omegaStar = new double[2];
    private readonly double[] _floor = new double[2], _floorRate = new double[2];
    private readonly double[] _pose = new double[2];
    private double _snapshotAt = double.NaN;
    // Each arm's gap in the clamp's approach and the release's back-off (m off the declared hull, negative inside it), the
    // hull as its own pad found it (the declared hull plus this, m; the force loop poses about it) and its settle timer.
    private readonly double[] _armGap = new double[2], _hullAt = new double[2], _approachSettle = new double[2];
    // Each side's other force at CLAMP's first reading (N; NaN until it), and whether its pad has read the hull since CLAMP.
    private readonly double[] _otherAt = new double[2];
    private readonly bool[] _padFelt = new bool[2];
    // Each arm's recent swing at its face (when, and how fast her own motion moves her surface at the arm's nearest face,
    // m/s) over her last free swing period on the pins (TouchMps).
    private readonly Queue<(double T, double U)>[] _swing = [new(), new()];
    private bool _approachDone, _releaseBackOff, _releaseDone;
    private bool _floorReached;
    private TowerVec3 _lastV;
    private bool _haveLastV;
    private TowerVec3 _accel;
    private double _lastTilt = double.NaN, _tiltRate;

    // How long the ship has been seen without a break, s: the filtered acceleration settles over a few AccelFilterS.
    private double _seenFor;

    // Readouts.
    public double Dz = double.NaN, Ez = double.NaN, Ey = double.NaN, RollDeg = double.NaN, PinTiltDeg = double.NaN, AxisTiltDeg = double.NaN;

    /// <summary>The catch point's own lateral offset from the target, m (Ez and Ey are the axis's where it meets the datum): ARMED's wave-off judges the box on it.</summary>
    public double CEz = double.NaN, CEy = double.NaN;
    public double TimeToFloor = double.NaN, TimeToSeat = double.NaN, PinHeight = double.NaN;

    /// <summary>
    /// The ship's hull is alongside the arms' band now, and soon (within <see cref="HullLeadM"/> of it in
    /// <see cref="HullLeadS"/> along its predicted path); whether an arm holds open for it this frame.
    /// </summary>
    public bool HullAlongside, HullSoon, HoldingOpen;

    /// <summary>
    /// How far ARMED has moved the arms' centre from the target over to the measured hull, 0 to 1: 0 while the hull's
    /// base is more than the centre's lead above the arms' band (<see cref="HullLeadS"/> at its speed, at most
    /// <see cref="HullLeadMaxM"/>) or the ship leans past <see cref="CentreTiltDeg"/>, rising linearly to 1 as the base
    /// reaches the band; the scheduled close and CLOSE are about the hull whole.
    /// </summary>
    public double CentreWeight;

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
        Strips = new CatchStrips(spec.Strips);
        Pads = new CatchPads(spec.Pads);
        CloseGapM = spec.GapM;
        for (int i = 0; i < 2; i++)
        {
            Plants[i] = new ArmPlant(spec.Drive, -Math.PI, Math.PI);
            Controllers[i] = new ArmController(spec.Drive, spec.PadAlongM);
            Clamps[i] = new ClampLoop(spec.Clamp);
        }
    }

    public CatchState State => Machine.State;

    private static ArmFrame FrameOf(in CatchInput inp, int i) => i == 0 ? inp.Port : inp.Stbd;

    /// <summary>
    /// The most closed angle arm <paramref name="i"/> may take with the other arm at <paramref name="phiOther"/>: its own
    /// closing limit, or the pair rule's (<see cref="CatchGeometry.PairMin"/>: the two rail faces never nearer each other
    /// than <see cref="CatchArmsSpec.PairClearM"/>). The arms rotate together (a swing of the pair toward an off-axis ship
    /// takes the closing arm well past rest, the other opening with it); only the two closing in on each other is limited.
    /// With a ship between them each arm's floor about her hull is the nearer limit.
    /// </summary>
    private static double ClosingLimit(in CatchInput inp, int i, double phiOther)
        => CatchGeometry.PairMin(FrameOf(inp, i), FrameOf(inp, 1 - i), phiOther, i == 0);

    // Arm i's angle now: the plant's while it drives the arm, else where the game has it.
    private double ArmAngle(in CatchInput inp, int i)
        => Modes[i] is ArmMode.Position or ArmMode.Approach ? Plants[i].Theta : FrameOf(inp, i).PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);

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
        // The pins are on the rails already: the strips under them are spent, and must not lift her off.
        Strips.Spend(inp.Now, inp.Ship.MassKg, inp.Gravity);
        EndSnug();
    }

    // No snug, no stall, no pad push: the floor's gap again.
    private void EndSnug()
    {
        Snug = false;
        SnugAt = CradleY = CradleZ = double.NaN;
        CloseGapM = Spec.GapM;
        StallContact = false;
        StallWhy = "";
        _stallFor = _onePinFor = 0.0;
        Pads.Off();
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
            // The arms hold where they are: no pads' push on her from a catch no longer driving them.
            Snug = false;
            Pads.Off();
            return;
        }
        Machine.Standby(why);
        Strips.Reset();
        EndSnug();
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
            Plants[i].ThetaMin = ClosingLimit(inp, i, ArmAngle(inp, 1 - i));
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
            _seenFor += dt;
            Dz = ax.C.X - datum;
            TowerVec3 atDatum = ax.At(datum);
            Ez = atDatum.Z - inp.TargetZ;
            Ey = atDatum.Y - inp.TargetY;
            RollDeg = CatchGeometry.RollDeg(ax);
            PinTiltDeg = CatchGeometry.PinTiltDeg(ax);
            AxisTiltDeg = CatchGeometry.AxisTiltDeg(ax);
            PinHeight = CatchGeometry.PinHeight(ax, point!, datum);
            // The lean's rate, filtered as the acceleration is: negative for a ship righting itself.
            if (double.IsFinite(_lastTilt) && dt > 0.0)
                _tiltRate += ((AxisTiltDeg - _lastTilt) / dt - _tiltRate) * (1.0 - Math.Exp(-dt / AccelFilterS));
            _lastTilt = AxisTiltDeg;
        }
        else
        {
            _haveLastV = false;
            _seenFor = 0.0;
            _accel = default;
            _lastTilt = double.NaN;
            _tiltRate = 0.0;
            Dz = Ez = Ey = CEz = CEy = RollDeg = RollLimitDeg = PinTiltDeg = AxisTiltDeg = PinHeight = double.NaN;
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
        // The floor's gap, or the snug's while it holds (ramped either way, so the floor never jumps).
        double g = CloseGapM + (now < Machine.BackOffUntil ? BackOffM : 0.0);
        var floor = new double[2];
        ArmReach reachFloor = ArmReach.None;
        bool armedInBox = false;
        if (present)
        {
            for (int i = 0; i < 2; i++)
            {
                ArmFrame f = FrameOf(inp, i);
                floor[i] = FloorAngle(f, ax, point!, r + g, datum, out ArmReach rl);
                reachFloor |= rl;
            }
            // The roll error is the pin line's angle to the arms' normal where they close on her (their floors): the
            // rails turn with the pair's swing toward an off-axis ship.
            RollDeg = CatchGeometry.RollDeg(ax, inp.Port, Math.Clamp(floor[0], inp.Port.PhiMin, inp.Port.PhiMax),
                inp.Stbd, Math.Clamp(floor[1], inp.Stbd.PhiMin, inp.Stbd.PhiMax));
            signals.InBox = Math.Abs(Ez) <= CaptureLateralM && Math.Abs(Ey) <= CaptureAlongM;
            // The hull alongside the arms: anywhere from its base to its tip within their band (soon: along its predicted path).
            double bandLow = datum + Spec.ArmBottomM - HullBandMarginM, bandHigh = datum + Spec.ArmTopM + HullBandMarginM;
            double hullLow = ax.C.X - point!.HullBelowM, hullHigh = ax.C.X + point.HullAboveM;
            double lead = HullLeadM + Math.Min(HullLeadMaxM, Math.Abs(ax.V.X) * HullLeadS);
            HullAlongside = hullLow < bandHigh && hullHigh > bandLow;
            HullSoon = HullComes(ax, point, now, plan, bandLow, bandHigh, HullLeadS);
            // The arms' centre moves from the target to the hull over the capped lead (the time the arms need to move
            // before the hull's base reaches their band), whole once the hull is alongside, and only for a ship upright
            // enough for its axis to say where the hull will pass them.
            double upright = Math.Clamp((CentreTiltDeg - AxisTiltDeg) / (CentreTiltDeg - CentreFullTiltDeg), 0.0, 1.0);
            CentreWeight = HullAlongside ? upright : Math.Clamp(1.0 - (hullLow - bandHigh) / lead, 0.0, 1.0) * upright;
            // The wave-off judges the box on the catch point's own lateral place (the axis projected down to the datum
            // from tens of metres up mostly measures the ship's lean in the landing burn, which it rights before it
            // arrives), and, near the arms, on the axis at the datum as well, which there all but is the catch point.
            // ARMED's centre and hold-open below judge it the same way, and go by the axis only as CentreWeight lets them:
            // that is where the hull is once it spans the arm band.
            CEz = ax.C.Z - inp.TargetZ;
            CEy = ax.C.Y - inp.TargetY;
            double nearLateral = Spec.StandoffM + r + point.FlapReachM + HullClearM;
            bool boxC = Math.Abs(CEz) <= CaptureLateralM && Math.Abs(CEy) <= CaptureAlongM;
            armedInBox = boxC && (Dz >= NearAxisBelowDz || signals.InBox);
            bool outsideC = !boxC && Math.Abs(CEz) <= nearLateral && Math.Abs(CEy) <= NearAlongM;
            bool outsideAxis = Dz < NearAxisBelowDz && !signals.InBox && Math.Abs(Ez) <= nearLateral && Math.Abs(Ey) <= NearAlongM;
            signals.NearOutsideBox = HullAlongside && (outsideC || outsideAxis);
            signals.Dz = Dz;
            signals.DzRate = ax.V.X;
            Schedule(inp, fz, signals.SensorOn, ax, point, r, g, datum, now, plan, floor, armedInBox, dt);
            signals.Closing = Closing;
            signals.ReachLost = ReachLost;
            signals.Touch = _touchNow;
            signals.OnHull = SchedDone;
            signals.FloorReached = Dz <= CatchGeometry.FloorDz(Spec.GapM, Spec.BlendM) || SchedDone;
            double w = Math.Max(1.0, ship.MassKg * inp.Gravity);
            signals.ForcesHeld = signals.SensorOn && fz.Held;
            (double h1, double h2) = CatchGeometry.PinHeights(ax, point!, datum);
            double speed = ax.V.Length();
            bool restsByGeometry = h1 <= ContactNearM && h2 <= ContactNearM && speed < ContactStillMps;
            // A sensor that sees no rail load under pins the geometry has resting on the rails is blind (the pair or its
            // mapping is not what the game gives); without this the catch would wait in CLOSE for a CONTACT that never comes,
            // or (CONTACT made by the strips) for a SEATED that never comes.
            bool blindNow = signals.SensorOn && Machine.State == CatchState.Close
                && restsByGeometry && speed < StillMps && !(fz.RailContactPort && fz.RailContactStbd);
            _blindFor = blindNow ? _blindFor + dt : 0.0;
            if (_blindFor >= SensorBlindS - 1e-9)
            {
                SensorBlind = true;
                SensorAlarm = "THE SENSOR SEES NO RAIL LOAD: CONTACT AND SEATED GO BY THE GEOMETRY";
                signals.SensorOn = false;
            }
            // The strips: their push for the next frame, from the ship as measured and the arms where they are. Both
            // bearing is the pins on the rails for CONTACT (its three readings, then Held and the engine cut, as on legs):
            // the plan's end is unchanged (the pins aim for the rail top, the strips fully pressed), so the ship meets the
            // strips 0.4 m above it with the plan still flying, and the cut lets the spring lower her onto the rails.
            bool railsLoaded = signals.SensorOn ? fz.RailContactPort && fz.RailContactStbd : restsByGeometry;
            ArmFrame fp = inp.Port, fs = inp.Stbd;
            Strips.Step(now, dt, ax, point!, datum, fp, fp.PhiOfValue(inp.PortValue), fs, fs.PhiOfValue(inp.StbdValue), ship.MassKg, inp.Gravity,
                railsLoaded, signals.ForcesHeld);
            Stall(now, dt, ship.MassKg * inp.Gravity);
            signals.ContactNow = railsLoaded || Strips.Caught || StallContact;
            signals.ContactStall = StallContact && !(railsLoaded || Strips.Caught);
            signals.SeatedNow = fz.Rail >= 0.5 * w && fz.RailPort >= 0.15 * w && fz.RailStbd >= 0.15 * w;
            signals.Still = speed < StillMps;
            signals.HullStill = Math.Sqrt(ax.V.Y * ax.V.Y + ax.V.Z * ax.V.Z) < HullStillMps;
            signals.RailLowNow = fz.Rail < 0.2 * w;
            signals.RailReleasedNow = signals.SensorOn ? fz.Rail < 0.1 * w : h1 > 0.05 && h2 > 0.05;
            bool afterContact = Machine.Contact;
            bool settling = afterContact && now - Machine.ContactTime < CatchMachine.SettleS;
            signals.UnexpectedContact = signals.SensorOn && !afterContact && !settling && !fz.Held
                && (fz.Other > UnexpectedN || fz.PadPort > UnexpectedN || fz.PadStbd > UnexpectedN);
            signals.Reach = reachFloor.HasFlag(ArmReach.OutOfReach) && Dz < ReachBelowDz;
            signals.AlongArm = Math.Abs(Ey) > AlongArmLimitM && Dz < AlongArmBelowDz;
            // The roll: each arm on its floor about her, her pin line's angle to that arm's normal against the roll its rail
            // face, where it stands, leaves her pin (the geometry the rails' check judges, the cause told apart: a face her pin
            // reaches unrolled, so the roll is what takes it off). The rails turn with the pair's swing toward an off-axis ship.
            bool rolledOff = false;
            double rollLimit = double.PositiveInfinity;
            for (int i = 0; i < 2; i++)
            {
                ArmFrame f = FrameOf(inp, i);
                double phiF = Math.Clamp(floor[i], f.PhiMin, f.PhiMax);
                double lim = f.PinRollLimitDeg(phiF, ax, point!, RailOverlapM);
                if (double.IsNaN(lim))
                    continue;
                rollLimit = Math.Min(rollLimit, lim);
                rolledOff |= f.RollToDeg(phiF, ax) > lim;
            }
            RollLimitDeg = double.IsPositiveInfinity(rollLimit) ? double.NaN : rollLimit;
            signals.Roll = rolledOff && Dz < RollBelowDz;
            signals.PinTilt = PinTiltDeg > PinTiltLimitDeg && Dz < PinTiltBelowDz;
            signals.AxisTilt = AxisTiltDeg > AxisTiltLimitDeg && Dz < AxisTiltBelowDz;
            signals.Missed = PinHeight < -MissedBelowPinsM;
            // At the floor, each rail's face must be inside its pin's reach (pin-line tilt with a tall arm face, a roll, the
            // pair's swing, a reach limit): the pins as they are, each over its own arm's rail by RailOverlapM, with the arms on
            // their floors about her as she is.
            if (Dz < RailsBelowDz)
                signals.RailsMissed = !PinsOnRails(inp, ax, point!, floor, 0.0);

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
            // Not on a ship only just seen: extrapolated, her filtered deceleration starts from nothing (three of its time
            // constants to settle), so she looks to land seconds sooner than she will.
            signals.TimeBudget = !_floorReached && PinHeight > CommitAboveM && ttf > MinBudgetS && ttf > TimeToSeat - BudgetMarginS
                && (plan != null || _seenFor >= 3.0 * AccelFilterS);
        }
        else
        {
            TimeToFloor = TimeToSeat = double.NaN;
            HullAlongside = HullSoon = false;
            CentreWeight = 0.0;
            Strips.Absent(dt);
            _stallFor = _onePinFor = 0.0;
            ResetSchedule();
        }
        signals.LongFrame = dt > LongFrameS;

        // ARMED waits at the standoff, held open for an off-box hull coming alongside; an abort before CONTACT opens fully.
        // The box is judged as the wave-off judges it (the catch point, and near the arms the axis at the datum), and the
        // hull counts where it will pass the arms: its catch point's vertical while it is high or leaning, moved over to
        // its measured axis by CentreWeight as it comes alongside.
        var armedStar = new double[2];
        var abortStar = new double[2];
        bool open = true;
        bool offBox = present && !armedInBox;
        ShipAxis measured = present ? ax with { V = default, Omega = default } : default;
        double clearM = r + (point?.FlapReachM ?? CatchPointSpec.DefaultFlapReachM) + HullClearM;
        var targetAxis = new ShipAxis(new TowerVec3(datum, inp.TargetY, inp.TargetZ), new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), default);
        // A leaning hull's base is where its axis meets the arms, and goes over toward its catch point's vertical as the
        // ship rights itself: each arm keeps clear of both, so it does not close on the base only to open again for it as
        // it swings out (10:46 on 2026-11-29: 5 deg over, 5 m off, the base swung 2-3 m across the arms).
        ShipAxis hull = present ? Blend(Vertical(ax), ax, CentreWeight, datum) : targetAxis, hullUp = present ? Vertical(ax) : targetAxis;
        // The standoff about the ship once one is in the capture box, so both arms then close the same way; else about the target.
        bool aboutShip = present && armedInBox && Machine.State != CatchState.Abort;
        ShipAxis centre = aboutShip ? Blend(targetAxis, ax, CentreWeight, datum) : targetAxis;
        ShipAxis centreUp = aboutShip ? Blend(targetAxis, Vertical(ax), CentreWeight, datum) : targetAxis;
        HoldingOpen = false;
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            double standoff = Math.Clamp(Math.Max(f.Target(Spec.StandoffM, centre, out _), f.Target(Spec.StandoffM, centreUp, out _)), f.PhiMin, f.PhiMax);
            double phiNow = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
            // Opening moves an arm away from a ship on its inner side, and toward one beyond it: an arm opens only for a ship inside it.
            bool inside = !present || ShipInside(f, phiNow, hull);
            armedStar[i] = standoff;
            _standoffStar[i] = standoff;
            // Every arm face the hull's reach plus a metre off its axis: |Ez| + R + flapReach + 1 from the target, or fully
            // open. Alongside, about the hull as measured. Before that, about where her catch point will be as her hull
            // comes alongside (along the trusted plan; extrapolated, the nearer of that and where she is now, since a ship
            // steering in swings across by metres in a second or two), held open from as long before then as this arm
            // needs to open that far, and only for a ship still off the box there. A lead capped in metres left a ship
            // still at 27 m/s 1.9 s for the 2.4 s a 6 m opening takes; one uncapped, about the hull now, held the arms open
            // from 130 m up for a ship AFC was steering into the box (10:46 on 2026-11-29, 8 m off at 40 m/s, braking).
            double clear = standoff;
            if (offBox && inside && WithinArm(f, phiNow, hull, clearM))
            {
                double c = Math.Min(Math.Max(f.Target(clearM, hull, out _), f.Target(clearM, hullUp, out _)), f.PhiMax);
                if (HullAlongside)
                    clear = Math.Max(clear, c);
                else if (ArrivesWithin(i, f, inp, ax, point!, now, plan, standoff, f.PhiMax, out double tA, out TowerVec3 cA) && OffBoxAt(cA, inp))
                {
                    // The hull as now (its lean, CentreWeight's blend), moved over to where her catch point will be then.
                    ShipAxis moved = ax with { C = cA, V = default, Omega = default }, thereUp = Vertical(moved);
                    double cThere = Math.Min(Math.Max(f.Target(clearM, Blend(thereUp, moved, CentreWeight, datum), out _), f.Target(clearM, thereUp, out _)), f.PhiMax);
                    if (plan == null)
                        cThere = Math.Min(cThere, c);
                    if (cThere > clear && tA <= OpenTime(i, f, standoff, cThere))
                        clear = cThere;
                }
            }
            // The measured axis itself, in the box or not, once the hull is alongside, or soon for a ship leaning past
            // CentreFullTiltDeg that is not righting itself in time (where CentreWeight no longer moves the centre over to
            // her): a catch point on the target with the hull leaning 18 deg across the arms had them wait about the target
            // and met them 2 m inside her hull. A ship coming out of her flip (past FlipTiltDeg, or righting herself before
            // she arrives at her filtered rate) counts by her catch point's vertical as before. Inside the arm by her axis or by her catch point's vertical: a hull
            // leaning across an arm reaches the arms beyond its face (18 deg, 10 m out) and sweeps in toward her catch
            // point as she comes down, so the arm opens wide for it ahead of time, and not only once her axis is inside.
            if (present && (ShipInside(f, phiNow, measured) || ShipInside(f, phiNow, hullUp)) && WithinArm(f, phiNow, measured, clearM))
            {
                double c = Math.Min(f.Target(clearM, measured, out _), f.PhiMax);
                if (c > clear && (HullAlongside || (AxisTiltDeg > CentreFullTiltDeg && AxisTiltDeg < FlipTiltDeg
                    && ArrivesWithin(i, f, inp, ax, point!, now, plan, standoff, c, out double tA, out _) && AxisTiltDeg + _tiltRate * tA > CentreFullTiltDeg)))
                    clear = c;
            }
            if (clear > standoff)
            {
                armedStar[i] = clear;
                HoldingOpen = true;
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
        if (after != before || (after == CatchState.Hold && !Machine.Clamped && (Modes[0] == ArmMode.Force || Modes[1] == ArmMode.Force)))
            OnEnter(before, after, inp);
        if (after is CatchState.Standby or CatchState.Armed && !Machine.NoOpen)
        {
            SensorBlind = false;
            SensorAlarm = "";
            _blindFor = 0.0;
            // A new attempt latches the next ship afresh (this frame's push, already worked out, stands).
            if (after != before)
                Strips.Reset();
        }
        // The stall is CLOSE's own: a ship that rose out of it, or a catch past it, starts afresh.
        if (after != CatchState.Close)
        {
            StallContact = false;
            StallWhy = "";
            _stallFor = _onePinFor = 0.0;
        }
        UpdateSnug(inp, present, ax, point, datum, after, reachFloor, floor, dt);
        Machine.CradledNow = Touched && Snug && !ReachHolding && !Machine.Contact;
        ShipAxis cradleAxis = new(new TowerVec3(datum, CradleY, CradleZ), new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), default);

        // 6. The targets for the next frame, by state.
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            ArmFlags flags = ArmFlags.None;
            double star, starRate = 0.0, omegaStar = 0.0, fl, flRate = 0.0;
            switch (after)
            {
                // The floor (R + gap about the measured hull) only once the hull is alongside the arms: about a ship still
                // above them, or lying flat in its bellyflop, it drove the arms fully open from 300 m up (2026-11-29).
                // The arms wait at the standoff (held open wider for a hull off the box or leaning in), each closing on its
                // own schedule once due (SchedStar), with the flaps' floor while they pass.
                case CatchState.Armed when present:
                {
                    bool holdOpen = armedStar[i] > _standoffStar[i] + 1e-9;
                    double sched = holdOpen ? armedStar[i] : SchedStar(f, r, i);
                    double schedRate = holdOpen ? 0.0 : SchedRate(i, sched);
                    fl = HullAlongside ? Math.Max(floor[i], _flapFloor[i]) : f.PhiMin;
                    flRate = HullAlongside ? Rate(f, ax, point!, datum, r + g) : 0.0;
                    // Never onto the floor itself: CloseLeadS behind it as it closes, as in CLOSE, so the floor guard stays out of it.
                    double lead = HullAlongside ? fl + Math.Max(0.0, -flRate) * CloseLeadS : f.PhiMin;
                    star = Math.Max(sched, lead);
                    starRate = omegaStar = sched >= lead ? schedRate : flRate;
                    break;
                }
                case CatchState.Armed:
                    star = armedStar[i];
                    fl = f.PhiMin;
                    break;
                case CatchState.Abort:
                    star = abortStar[i];
                    fl = present && HullAlongside ? floor[i] : f.PhiMin;
                    break;
                // CLOSE before the arm's schedule is at the floor (CLOSE on the old floor height): it goes on closing on it.
                case CatchState.Close when present && !Snug && !Machine.Contact && SchedGapM[i] > g + 1e-6:
                {
                    fl = Math.Max(floor[i], _flapFloor[i]);
                    flRate = Rate(f, ax, point!, datum, r + g);
                    double lead = fl + Math.Max(0.0, -flRate) * CloseLeadS, sched = SchedStar(f, r, i);
                    star = Math.Max(lead, sched);
                    starRate = omegaStar = sched >= lead ? SchedRate(i, sched) : flRate;
                    break;
                }
                case CatchState.Close:
                    fl = floor[i];
                    flRate = starRate = omegaStar = Rate(f, ax, point!, datum, r + g);
                    if (Snug)
                    {
                        // The snug's hold: the cradle about where she came in, but never more closed than the floor (the
                        // arm yields to a hull coming at it, and never pushes but by the spring) and never more open than
                        // HoldSlackM past the hull (it follows one drifting off it, so the pin stays on its rail).
                        double cradle = f.Target(r + g, cradleAxis, out _);
                        double slack = FloorAngle(f, ax, point!, r + g + HoldSlackM, datum, out _);
                        double hold = Math.Min(cradle, slack);
                        // On the floor, CloseLeadS behind it as it closes (below), so a hull that stops at once costs that margin.
                        double lead = fl + Math.Max(0.0, -flRate) * CloseLeadS;
                        star = Math.Max(lead, hold);
                        starRate = omegaStar = star > lead ? (hold < cradle ? Rate(f, ax, point!, datum, r + g + HoldSlackM) : 0.0) : flRate;
                        break;
                    }
                    // A floor that closes (the hull moving off this arm, as in the swing about the first pin to land)
                    // can stop at once: the arm follows it CloseLeadS behind, so the stop costs that margin and not the
                    // floor guard.
                    star = fl + Math.Max(0.0, -flRate) * CloseLeadS;
                    break;
                case CatchState.Clamp when Modes[i] == ArmMode.Approach:
                case CatchState.Release when Modes[i] == ArmMode.Approach:
                    star = fl = present ? FloorAngle(f, ax, point!, r + _armGap[i], datum, out _) : _pose[i];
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
            if (reachFloor.HasFlag(ArmReach.OutOfReach) && present && (after == CatchState.Close || (after == CatchState.Armed && Machine.Closing)))
                flags |= ArmFlags.OutOfReach;
            if (ReachHolding && present && after is CatchState.Armed or CatchState.Close)
                flags |= ArmFlags.ReachHold;
            if (Plants[i].Theta >= f.PhiMax - 1e-6)
                flags |= ArmFlags.AtOpen;
            Arms[i].Flags = flags;
        }
        _snapshotAt = now;

        // 7. Clamp, approach and release, then the poses.
        Advance(inp, fz, dt, present, ax, point, r, setpoint, signals.SensorOn);
        Pose(inp, present, ax, r);

        // 8. The pads' push for the next frame, at the arms as posed: in while the snug holds, out over PadFadeS after
        // SEATED or a snug let go, and none outside CLOSE and CLAMP.
        double share = Pads.Share;
        if (after == CatchState.Close && Snug)
            share = Math.Min(1.0, share + dt / PadShareInS);
        else if (after is CatchState.Close or CatchState.Clamp)
            share = Math.Max(0.0, share - dt / PadFadeS);
        else
            share = 0.0;
        if (present)
            Pads.Step(ax, point!, inp.Port, inp.Port.PhiOfValue(Arms[0].PoseValue), Modes[0] is ArmMode.Position or ArmMode.Approach ? Plants[0].Omega : 0.0,
                inp.Stbd, inp.Stbd.PhiOfValue(Arms[1].PoseValue), Modes[1] is ArmMode.Position or ArmMode.Approach ? Plants[1].Omega : 0.0, share);
        else
            Pads.Off();
    }

    /// <summary>
    /// The snug, after the machine's step: starts in CLOSE before CONTACT at a pad's first touch (<see cref="TouchN"/>,
    /// its cradle latched where her pins put her axis and kept there), or once the lower pin is within
    /// <see cref="SnugAboveStripM"/> of its strip top with both arms in reach and on their floor, her pins within reach
    /// of the rails at the snug's gap (<see cref="SnugInReach"/>: across the arms the pair swings about her), the catch
    /// point within <see cref="SnugAlongM"/> of the target along the arms and the ship upright enough; latches the cradle
    /// where her pins put her axis; lets go before CONTACT if any of that is lost by more than its margin (a pin off its
    /// rail's face, <see cref="SnugReachLost"/>); ends with CLOSE. An arm still closing onto its floor (one late from ARMED,
    /// 13:24) only goes on closing, to the snug's gap instead of the floor's. The gap the arms close by ramps to the snug's
    /// and back at <see cref="SnugRateMps"/>. The cradle stays where it latched (2026-11-29, the user: no carry back, the
    /// arms stay where they are once she is caught; it used to walk her to the target at 0.1 m/s), and comes along at
    /// once with a ship moving toward the target herself (each way across and along the arms), so the hold only ever
    /// resists her moving off it: in 13:36 AFC brought the ship back to the axis at 0.4 m/s in her last metres.
    /// </summary>
    private void UpdateSnug(in CatchInput inp, bool present, in ShipAxis ax, CatchPointSpec? point, double datum, CatchState after, ArmReach reach,
        double[] floor, double dt)
    {
        double snugGap = Math.Min(Spec.Pads.SnugGapM, Spec.GapM);
        if (after != CatchState.Close || !present || point == null)
        {
            Snug = false;
            SnugAt = CradleY = CradleZ = double.NaN;
        }
        else
        {
            double overStrip = PinHeight - Spec.Strips.StrokeM;
            bool outOfReach = reach.HasFlag(ArmReach.OutOfReach);
            if (!Snug)
            {
                // Only before CONTACT: the snug is the pads on her before the pins bear (one started holds on to SEATED). After
                // a pad's first touch, where she is is the centre: no height or offset gates, only the reach and her lean.
                bool place = Touched ? !ReachHolding
                    : overStrip <= SnugAboveStripM && SnugInReach && Math.Abs(CEy) <= SnugAlongM && !ReachHolding
                        && Math.Max(SchedGapM[0], SchedGapM[1]) <= Spec.GapM + 1e-6;
                // Across the arms only the pins' reach counts (SnugInReach: her pin line to the rails, the pair swung about
                // her); her roll to the arms is in it.
                if (SnugEnabled && !Machine.Contact && place && Modes[0] == ArmMode.Position && Modes[1] == ArmMode.Position && !outOfReach
                    && AxisTiltDeg <= SnugTiltDeg && SnugInReach)
                {
                    Snug = true;
                    SnugAt = inp.Now;
                    ShipAxis seated = CatchGeometry.SeatedPose(ax, point, datum);
                    CradleY = seated.C.Y;
                    CradleZ = seated.C.Z;
                }
            }
            else if (!Machine.Contact && (outOfReach || ReachHolding || AxisTiltDeg > SnugTiltDeg + SnugEndTiltDeg || SnugReachLost
                || (!Touched && Math.Abs(CEy) > SnugAlongM + SnugEndOffM)))
            {
                Snug = false;
                SnugAt = CradleY = CradleZ = double.NaN;
            }
        }
        if (Snug)
        {
            CloseGapM = Math.Max(snugGap, CloseGapM - SnugRateMps * dt);
            // A ship moving toward the target takes the cradle with her, each way (past it, the cradle stops on it): the
            // hold only ever resists her moving off it. The cradle never walks her anywhere itself (2026-11-29, the user:
            // no carry back; the arms stay where they caught her), so a ship caught off the axis stays where she came in.
            ShipAxis seated = CatchGeometry.SeatedPose(ax, point!, datum);
            CradleY = Toward(CradleY, seated.C.Y, inp.TargetY);
            CradleZ = Toward(CradleZ, seated.C.Z, inp.TargetZ);
        }
        else if (after == CatchState.Close || (after == CatchState.Armed && Machine.Closing))
            CloseGapM = Math.Min(Spec.GapM, CloseGapM + SnugRateMps * dt);
        else
            CloseGapM = Spec.GapM;
    }

    // The cradle's place on one axis with the hull at h: the hull's own where she is nearer the target on the cradle's
    // side, the target where she is past it, else the cradle's.
    private static double Toward(double cradle, double hull, double target)
    {
        double c = cradle - target, h = hull - target;
        if (Math.Sign(h) != Math.Sign(c))
            return target;
        return Math.Abs(h) < Math.Abs(c) ? hull : cradle;
    }

    /// <summary>
    /// The stall (<see cref="StallS"/>, <see cref="OnePinS"/>), in CLOSE before CONTACT with the strips on: both pins over
    /// their strips with <see cref="StallPastFaceM"/> past their rail faces, and either the higher pin (so both) within
    /// <see cref="StallAboveM"/> of its strip top with the pins sinking slower than <see cref="StallSinkMps"/>, or one strip
    /// bearing and the other pin within <see cref="OnePinAboveM"/> of its top. Latches <see cref="StallContact"/>.
    /// </summary>
    private void Stall(double now, double dt, double weightN)
    {
        if (Machine.State != CatchState.Close || Machine.Contact || !Spec.Strips.Enabled || StallContact)
        {
            if (Machine.State != CatchState.Close || Machine.Contact)
                _stallFor = _onePinFor = 0.0;
            return;
        }
        StripSide a = Strips.Sides[0], b = Strips.Sides[1];
        bool over = a.Over && b.Over && a.PastM >= StallPastFaceM && b.PastM >= StallPastFaceM;
        // The higher pin bounds the drop: with both within StallAboveM neither falls further than that onto its strip.
        double high = Math.Max(a.HeightM, b.HeightM), sink = Math.Max(a.U, b.U);
        double w = Strips.Latched ? Strips.WeightN : weightN;
        bool stalled = over && high <= StallAboveM && sink < StallSinkMps;
        bool onePin = over && ((a.Fn >= CatchStrips.BearingShare * w && b.HeightM <= OnePinAboveM) || (b.Fn >= CatchStrips.BearingShare * w && a.HeightM <= OnePinAboveM));
        _stallFor = stalled ? _stallFor + dt : 0.0;
        _onePinFor = onePin ? _onePinFor + dt : 0.0;
        if (_stallFor >= StallS - 1e-9)
        {
            StallContact = true;
            StallWhy = $"THE PINS STALLED {Math.Max(0.0, high):0.00} M OVER THE RAIL CAPS";
        }
        else if (_onePinFor >= OnePinS - 1e-9)
        {
            StallContact = true;
            StallWhy = $"ONE PIN ON ITS RAIL CAP, THE OTHER STALLED {Math.Max(0.0, Math.Max(a.HeightM, b.HeightM)):0.00} M OVER ITS OWN";
        }
    }

    // No ship, or no capture: nothing due, nothing touched, the gaps open again.
    private void ResetSchedule()
    {
        for (int i = 0; i < 2; i++)
        {
            Due[i] = false;
            DueTau[i] = TravelS[i] = SchedGapM[i] = double.NaN;
            _gapLatch[i] = double.PositiveInfinity;
            _schedRate[i] = 0.0;
            _flapFloor[i] = double.NegativeInfinity;
            _dueStar[i] = double.PositiveInfinity;
        }
        StripTau = double.NaN;
        Touched = _touchNow = _backstopIn = SchedDone = ReachHolding = ReachLost = FlapsAlongside = false;
        InReach = SnugInReach = SnugReachLost = false;
        TouchArm = -1;
        TouchedAt = double.NaN;
        _riseFor = 0.0;
    }

    /// <summary>
    /// The arms' schedule (<see cref="DueLeadS"/>) for this frame, before the machine's step: the time to go, each arm's
    /// travel time and due, the flap floor, the reach hold, the first touch, and each arm's scheduled gap and its rate.
    /// </summary>
    private void Schedule(in CatchInput inp, in CatchForces fz, bool sensorOn, in ShipAxis ax, CatchPointSpec point, double r, double g, double datum, double now,
        ICatchPlan? plan, double[] floor, bool inBox, double dt)
    {
        CatchState st = Machine.State;
        _touchNow = false;
        if (st is not (CatchState.Armed or CatchState.Close))
        {
            ResetSchedule();
            return;
        }
        double hp = PinHeight - Spec.Strips.StrokeM;
        StripTau = StripTime(now, ax, point, datum, plan);
        double tau = StripTau;
        bool sinking = ax.V.X < -1e-3 && AxisTiltDeg <= ExtrapolatedTiltDeg;
        if (plan == null && (hp > ExtrapolatedTopM || AxisTiltDeg > ExtrapolatedTiltDeg))
            tau = double.PositiveInfinity;
        else if (sinking)
            tau = Math.Min(tau, 2.0 * Math.Max(0.0, hp) / -ax.V.X);
        StripTau = tau;
        // A climb ends the close in ARMED: the arms wait wide again, and stay so while she climbs (no arm falls due, no
        // backstop: review 2026-11-29, a climb from pins 1-4 m over the strips had the backstop bring the arms straight back
        // in, Capturing until she was 8 m up, the arms opening only 1 m per metre she climbed).
        _riseFor = ax.V.X > ClimbMps ? _riseFor + dt : 0.0;
        bool climbing = st == CatchState.Armed && _riseFor >= ClimbS - 1e-9;
        if (climbing && Closing)
        {
            double rise = _riseFor;
            ResetSchedule();
            _riseFor = rise;
            StripTau = tau;
        }
        // The aft flaps: the hull's lowest FlapSpanM in the arms' band (with its margin).
        double bandLow = datum + Spec.ArmBottomM - HullBandMarginM, bandHigh = datum + Spec.ArmTopM + HullBandMarginM;
        double cosT = Math.Max(0.5, ax.A.X);
        double baseX = ax.C.X - point.HullBelowM * cosT, flapTop = baseX + FlapSpanM * cosT;
        FlapsAlongside = flapTop > bandLow && baseX < bandHigh;
        double standoffGap = Spec.StandoffM - r;
        _about = Blend(Vertical(ax), ax, CentreWeight, datum);
        _aboutUp = Vertical(ax);
        ShipAxis aboutMoving = _about with { V = ax.V, Omega = CentreWeight >= 1.0 ? ax.Omega : default }, upMoving = _aboutUp with { V = ax.V };
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            _flapFloor[i] = FlapsAlongside ? AboutBoth(f, r + point.FlapReachM + FlapClearM) : f.PhiMin;
            bool driven = Modes[i] is ArmMode.Position or ArmMode.Approach;
            double th = driven ? Controllers[i].ThetaR : f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
            double om = driven ? Controllers[i].OmegaR : 0.0;
            // The travel to where the schedule closes it: the floor's gap about the hull as the close judges her (_about: her
            // catch point's vertical while she is high or leaning, her axis once alongside). About her measured axis alone, a
            // ship leaning high up puts it metres across at the datum, which only the old -8 deg stop used to bound: with the
            // pair's swing to -28 it made the arms fall due seconds early and chase her (replay 15:11, 2026-11-29).
            double travelTo = Math.Max(f.Target(r + g, _about, out _), f.PhiMin);
            TravelS[i] = Controllers[i].TimeToFloor(th, om, travelTo, f.PhiMin, f.PhiMax, FloorNearRad, 8.0);
            // Only for a ship in the capture box (as ARMED judges it): one off it is ARMED's to hold open for and wave off.
            if (!Due[i] && !climbing && inBox && double.IsFinite(tau) && tau <= TravelS[i] + DueLeadS + DueMarginS)
            {
                Due[i] = true;
                DueTau[i] = tau;
                _dueStar[i] = Math.Max(th, double.IsFinite(_standoffStar[i]) ? _standoffStar[i] : th);
                _gap0[i] = Math.Max(g, f.PadGap(th, _about, r));
                _tau0[i] = tau;
                // The gap's excess over the floor's, G, goes down at m from now and eases to nothing over the last B
                // seconds before DueLeadS at a = m / B: m (T - B / 2) = G with T the time to DueLeadS. Too late for
                // that, the parabola alone from where it would have been.
                double a = EaseShare * ArmController.BrakeAccel * Spec.PadAlongM;
                double big = _gap0[i] - g, span = Math.Max(1e-3, tau - DueLeadS), disc = span * span - 2.0 * big / a;
                _rateM[i] = disc >= 0.0 ? a * (span - Math.Sqrt(disc)) : a * span;
                _easeS[i] = disc >= 0.0 ? _rateM[i] / a : span;
            }
        }
        // The reach hold: each arm on its floor about her as she will seat, within its range, with her pin on its side over
        // its rail (PinsOnRails), judged once the close is near. The pair swings toward an off-axis ship (each arm's floor is
        // about her), so what limits the reach across the arms is the pins' angle to the turned rails, not an arm's stop.
        // Her pin line as the catch asks for it (along the tower's Z, the catch's pin line, as the flight computer lands her):
        // her own roll on the way in is hers to right (it is judged at the floor, RailsMissed, and by the snug), and the
        // reach is the pair's swing to her place.
        ShipAxis seatedNow = CatchGeometry.SeatedPose(ax, point, datum);
        ShipAxis aligned = seatedNow with { Pin = new TowerVec3(0.0, 0.0, 1.0) };
        var reachPhi = new double[2];
        var snugPhi = new double[2];
        bool beyond = false;
        double snugGap = Math.Min(Spec.Pads.SnugGapM, Spec.GapM);
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            reachPhi[i] = f.Target(r + g, aligned, out ArmReach rr);
            snugPhi[i] = f.Target(r + snugGap, seatedNow, out _);
            beyond |= rr.HasFlag(ArmReach.OutOfReach);
        }
        bool reachBad = beyond || !PinsOnRails(inp, aligned, point, reachPhi, 0.0);
        InReach = !reachBad;
        // The snug's reach: the pins over both rails with the pads at the snug's gap, and still on them (past the faces at
        // all) for the snug to hold on.
        SnugInReach = !beyond && PinsOnRails(inp, seatedNow, point, snugPhi, 0.0);
        SnugReachLost = beyond || !PinsOnRails(inp, seatedNow, point, snugPhi, -RailOverlapM);
        // Near: soon, low, or an arm about to come within the flaps' reach of her (its last scheduled gap).
        double flapGap = point.FlapReachM + FlapClearM;
        bool committed = tau <= ReachCommitS || hp <= ReachCommitBelowM || Math.Min(_gapLatch[0], _gapLatch[1]) < flapGap;
        ReachHolding = !Machine.Contact && committed && reachBad;
        ReachLost = ReachHolding && hp <= ReachWaveOffBelowM;
        // The first touch: a pad on the hull (by the geometry, or the sensor's push) while the arms close and can reach her,
        // only near the end (the pins within ReachCommitBelowM of their strips), with her aft flaps past the arms and the
        // pad on the hull above them (review 2026-11-29: a knock on a pad with the flaps alongside, pins 30 m up, was taken
        // for the touch: CLOSE, the snug and Cradled 3 s early, the flap floor dropped). A push anywhere else is not a touch
        // (with the sensor on it is an unexpected contact, signals.UnexpectedContact, as before).
        if (!Touched && !Machine.Contact && !ReachHolding && (st == CatchState.Close || Closing) && hp <= ReachCommitBelowM && !FlapsAlongside)
        {
            for (int i = 0; i < 2; i++)
            {
                ArmFrame f = FrameOf(inp, i);
                double phi = Plants[i].Theta;
                TowerVec3 pad = f.PadCentre(phi);
                double along = TowerVec3.Dot(pad - ax.C, ax.A);
                if (along < -point.HullBelowM + FlapSpanM || along > point.HullAboveM)
                    continue;
                if (f.PadGap(phi, ax, r) <= Spec.Pads.RangeM || (sensorOn && fz.PadOf(i) > TouchN))
                {
                    Touched = _touchNow = true;
                    TouchArm = i;
                    TouchedAt = now;
                    break;
                }
            }
        }
        bool done = true;
        _backstopIn = false;
        double ease = EaseShare * ArmController.BrakeAccel * Spec.PadAlongM, fastest = ArmController.SpeedShare * Spec.Drive.CatchRateRad * Spec.PadAlongM;
        for (int i = 0; i < 2; i++)
        {
            double gap, rate = 0.0;   // the gap's rate, m/s, as the time to go runs down at 1 s/s
            if (Touched)
            {
                // Overriding its schedule, from where it was as fast as the arm goes, easing onto the floor's gap.
                double ex = Math.Max(0.0, (double.IsFinite(_gapLatch[i]) ? _gapLatch[i] : g) - g);
                double v = Math.Min(fastest, Math.Sqrt(2.0 * ease * ex));
                double next = Math.Max(0.0, ex - v * dt);
                gap = g + next;
                rate = next > 0.0 ? -v : 0.0;
            }
            else if (Due[i])
            {
                double x = tau - DueLeadS, m = _rateM[i], b = Math.Max(1e-3, _easeS[i]);
                double excess = x <= 0.0 ? 0.0 : x < b ? m * x * x / (2.0 * b) : m * (x - 0.5 * b);
                gap = g + Math.Min(_gap0[i] - g, excess);
                rate = x <= 0.0 || excess >= _gap0[i] - g ? 0.0 : x < b ? -m * x / b : -m;
            }
            else
                gap = standoffGap;
            // The backstop, eased onto the floor over its last BackstopEaseM so the arm meets her at no speed.
            double over = Math.Max(0.0, hp - BackstopAboveM), be = BackstopEaseM;
            double back = g + BackstopPerM * (over < be ? over * over / (2.0 * be) : over - 0.5 * be);
            if (back < gap && !climbing && (inBox || Due[i] || Touched))
            {
                gap = back;
                rate = ax.V.X < 0.0 && over > 0.0 ? BackstopPerM * ax.V.X * Math.Min(1.0, over / be) : 0.0;
            }
            // Never open again while she sinks (a climb ends the close, above).
            if (gap > _gapLatch[i])
            {
                gap = _gapLatch[i];
                rate = 0.0;
            }
            _gapLatch[i] = gap;
            ArmFrame f = FrameOf(inp, i);
            if (ReachHolding)
            {
                // Held open about the hull (never about the target, which may be inside her), with a floor there too.
                gap = Math.Max(gap, point.FlapReachM + FlapClearM);
                rate = 0.0;
                _flapFloor[i] = Math.Max(_flapFloor[i], AboutBoth(f, r + gap));
            }
            SchedGapM[i] = gap;
            done &= gap <= g + 1e-6;
            _backstopIn |= gap < standoffGap - 1e-6;
            // The target's rate in angle: the gap's own rate and the hull's motion, 20 ms on.
            const double e = 0.02;
            double d1 = r + Math.Max(g, gap + rate * e);
            double a0 = f.Target(r + gap, aboutMoving, out _), u0 = f.Target(r + gap, upMoving, out _);
            double a1 = a0 >= u0 ? f.Target(d1, aboutMoving.Advanced(e), out _) : f.Target(d1, upMoving.Advanced(e), out _);
            _schedRate[i] = Due[i] || Touched || gap < standoffGap - 1e-6 ? (a1 - Math.Max(a0, u0)) / e : 0.0;
        }
        SchedDone = done && !ReachHolding;
    }

    // The scheduled angle: no more closed than the scheduled gap about the hull (both ways, _aboutUp), and no more open than the
    // standoff (an arm not yet due waits there); held open about the hull while either arm cannot reach her.
    // The scheduled angle's rate: none opening it past the angle it fell due at (_dueStar), where the angle is held.
    private double SchedRate(int i, double sched) => sched >= _dueStar[i] - 1e-9 ? Math.Min(0.0, _schedRate[i]) : _schedRate[i];

    private double SchedStar(in ArmFrame f, double r, int i)
    {
        if (ReachHolding)
            return Math.Min(f.PhiMax, AboutBoth(f, r + SchedGapM[i]));
        if (!Due[i] && !Touched && !(SchedGapM[i] < Spec.StandoffM - r - 1e-6))
            return _standoffStar[i];
        // Touched, the cradle is where she is: about her measured hull only (the vertical through her catch point is
        // not where a leaning hull meets the pads).
        double cap = Math.Min(_standoffStar[i], _dueStar[i]);
        if (Touched)
            return Math.Min(cap, f.Target(r + SchedGapM[i], _about, out _));
        return Math.Min(cap, AboutBoth(f, r + SchedGapM[i]));
    }

    // Seconds until the lower pin's underside reaches its strip top (the stroke over the datum): along the trusted plan
    // (past its end, the creep from its last point), or extrapolated with the filtered acceleration (a ship that would
    // stop above then creeps); infinity past StripTauHorizonS along a plan.
    private double StripTime(double now, in ShipAxis ax, CatchPointSpec point, double datum, ICatchPlan? trusted)
    {
        double lift = PinHeight - (ax.C.X - datum);
        double hT = Spec.Strips.StrokeM;
        double h0 = ax.C.X + lift - datum;
        if (h0 <= hT)
            return 0.0;
        if (trusted != null)
        {
            double end = trusted.ValidUntil;
            double lastT = now, lastH = h0;
            for (int k = 1; ; k++)
            {
                double t = Math.Min(now + 0.05 * k, end);
                if (t - now > StripTauHorizonS)
                    return double.PositiveInfinity;
                if (!trusted.CatchPoint(t, out TowerVec3 c, out _))
                    break;
                double hh = c.X + lift - datum;
                if (hh <= hT)
                    return lastT - now + (t - lastT) * (lastH - hT) / Math.Max(1e-9, lastH - hh);
                lastT = t;
                lastH = hh;
                if (t >= end)
                    break;
            }
            return Math.Max(0.0, lastT - now) + Math.Max(0.0, lastH - hT) / CreepMps;
        }
        double v0 = ax.V.X, a = _accel.X, dh = h0 - hT;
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
            return tx;
        double tStop = a > 0.0 && v0 < 0.0 ? -v0 / a : 0.0;
        double hStop = dh + v0 * tStop + 0.5 * a * tStop * tStop;
        return tStop + Math.Max(0.0, hStop) / CreepMps;
    }

    /// <summary>
    /// Whether the hull (base to tip) comes within <see cref="HullLeadM"/> of the arms' band within
    /// <paramref name="horizonS"/>: along the trusted plan, or else extrapolated with the filtered acceleration, so a ship
    /// braking in its landing burn counts by where it will be and not by its speed alone (Predict; past the plan's end, its
    /// last point).
    /// </summary>
    private bool HullComes(in ShipAxis ax, CatchPointSpec point, double now, ICatchPlan? plan, double bandLow, double bandHigh, double horizonS)
        => double.IsFinite(HullArrival(ax, point, now, plan, bandLow, bandHigh, horizonS, out _));

    // The first time within horizonS (0 now) the hull comes within HullLeadM of the band, and the catch point predicted
    // there; infinity if it does not.
    private double HullArrival(in ShipAxis ax, CatchPointSpec point, double now, ICatchPlan? plan, double bandLow, double bandHigh, double horizonS,
        out TowerVec3 c)
    {
        double low = bandLow - HullLeadM, high = bandHigh + HullLeadM;
        int n = Math.Max(1, (int)Math.Ceiling(horizonS / HullPathStepS));
        for (int k = 0; k <= n; k++)
        {
            double t = horizonS * k / n;
            c = ax.C;
            // Along the plan when trusted; else extrapolated, braking with the filtered acceleration up the tower but at
            // the velocity alone across it: the lateral acceleration of a ship steering in swings about over seconds.
            if (k > 0 && plan != null && Predict(ax, now, t, plan, out ShipAxis at))
                c = at.C;
            else if (k > 0)
                c = ax.C + ax.V * t + new TowerVec3(0.5 * _accel.X * t * t, 0.0, 0.0);
            if (c.X - point.HullBelowM < high && c.X + point.HullAboveM > low)
                return t;
        }
        c = ax.C;
        return double.PositiveInfinity;
    }

    // Whether the hull comes alongside arm i within the time the arm needs to open from its standoff to phi, plus
    // HullOpenMarginS: when (tA, 0 now) and with the catch point where (cA). The time is from the
    // standoff at rest, not from where the arm is: an arm already opening needs less, and a horizon that shrank with it
    // would let it go back to the standoff and start again.
    private bool ArrivesWithin(int i, in ArmFrame f, in CatchInput inp, in ShipAxis ax, CatchPointSpec point, double now, ICatchPlan? plan, double standoff,
        double phi, out double tA, out TowerVec3 cA)
    {
        double datum = f.DatumX;
        tA = HullArrival(ax, point, now, plan, datum + Spec.ArmBottomM - HullBandMarginM, datum + Spec.ArmTopM + HullBandMarginM,
            OpenTime(i, f, standoff, phi), out cA);
        return double.IsFinite(tA);
    }

    // How long before the hull arrives arm i starts opening from its standoff to phi: the time that takes from rest, and HullOpenMarginS.
    private double OpenTime(int i, in ArmFrame f, double standoff, double phi)
        => Controllers[i].TimeToPose(standoff, phi, f.PhiMin, f.PhiMax, FloorNearRad) + HullOpenMarginS;

    // A catch point outside the capture box (on its own place, as ARMED's wave-off judges a ship still above the arms).
    private static bool OffBoxAt(TowerVec3 c, in CatchInput inp)
        => !(Math.Abs(c.Z - inp.TargetZ) <= CaptureLateralM && Math.Abs(c.Y - inp.TargetY) <= CaptureAlongM);

    // The vertical through the ship's catch point: where its hull will pass the arms, as far as a ship still high or leaning says.
    private static ShipAxis Vertical(in ShipAxis ax) => new(ax.C, new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), default);

    // The axis w of the way from a to b: through the point w of the way between where each meets the datum, along the
    // direction w of the way between theirs (the arms' targets read an axis only where it crosses their own heights).
    private static ShipAxis Blend(in ShipAxis a, in ShipAxis b, double w, double datum)
    {
        if (w <= 0.0)
            return a with { V = default, Omega = default };
        if (w >= 1.0)
            return b with { V = default, Omega = default };
        TowerVec3 pa = a.At(datum), pb = b.At(datum);
        TowerVec3 dir = a.A + (b.A - a.A) * w;
        double len = dir.Length();
        return new ShipAxis(pa + (pb - pa) * w, len > 1e-9 ? dir * (1.0 / len) : a.A, b.Pin, default);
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
        if (Machine.State == CatchState.Close || (Machine.State == CatchState.Armed && Machine.Closing))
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

    // The rate of an arm's floor within the frame from the measured velocity, rad/s.
    private double Rate(in ArmFrame f, in ShipAxis ax, CatchPointSpec point, double datum, double d)
    {
        const double e = 0.02;
        ShipAxis later = ax.Advanced(e);
        return (FloorAngle(f, later, point, d, datum, out _) - FloorAngle(f, ax, point, d, datum, out _)) / e;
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
    /// creeps down), plus the 0.3 m creep at 0.3 m/s. It aims at the rail top with the strips on too: the budget only
    /// aborts, and the arms reaching their floor after the pins pass the strip tops (a stroke higher) costs a part-pressed
    /// strip's force step, at most the spring's 1.4 W, or at the stroke's end the rigid rail landing of before the strips;
    /// still a catch, where timing the budget to the strip tops waved off the hard-decel and 4 m/s cases.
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
                // A plan with no end whose ship never comes down: no seat in sight (it looped forever before).
                if (t - now > StripTauHorizonS)
                    return double.PositiveInfinity;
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
                _approachDone = false;
                for (int i = 0; i < 2; i++)
                {
                    // Start each arm's approach from where it is, not from the floor, in the measure it is posed by
                    // (PoseOnHull: its nearest face's true gap, which a rocking hull's tilt does not move).
                    _armGap[i] = inp.Ship.Present && inp.Ship.Point is { } pp
                        ? Math.Clamp(FrameOf(inp, i).FaceGap(Plants[i].Theta, inp.Ship.Axis, pp.BodyRadiusM), 0.0, Spec.GapM + 0.2) : Spec.GapM;
                    _hullAt[i] = 0.0;
                    _approachSettle[i] = 0.0;
                    _otherAt[i] = double.NaN;
                    _padFelt[i] = false;
                    Clamps[i].Reset();
                    if (Modes[i] != ArmMode.Position && Modes[i] != ArmMode.Approach)
                        Plants[i].Reset(Plants[i].Theta, 0.0);
                    Controllers[i].Reset(Plants[i].Theta, Plants[i].Omega);
                    Modes[i] = ArmMode.Approach;
                }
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
                            _pose[i] = Math.Clamp(f.Target(hp.BodyRadiusM + _hullAt[i], inp.Ship.Axis, out _, padOnHull: true), f.PhiMin, f.PhiMax);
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
        for (int i = 0; i < 2; i++)
        {
            // Each from the gap it has now (inside the declared hull for an arm whose pad found her there).
            _armGap[i] = inp.Ship.Present && inp.Ship.Point is { } p ? Math.Clamp(GapNow(inp, i, p), Math.Min(0.0, _hullAt[i]), Spec.GapM) : 0.0;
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
        // Substep by substep, both arms together: the pair rule's limit on each arm moves with the other's angle.
        double[] other = [ArmAngle(inp, 0), ArmAngle(inp, 1)];
        for (int k = 0; k < n; k++)
        {
            for (int i = 0; i < 2; i++)
            {
                if (Modes[i] is not (ArmMode.Position or ArmMode.Approach) || ClampApproach(i))
                    continue;
                ArmFrame f = FrameOf(inp, i);
                ArmPlant plant = Plants[i];
                ArmController ctrl = Controllers[i];
                double lo = ClosingLimit(inp, i, other[1 - i]);
                plant.ThetaMin = lo;
                // The targets at the substep's start: the governor moves the reference to where they are at its end.
                double t = k * h;
                double star = _star[i] + _starRate[i] * t;
                double fl = _floor[i] + _floorRate[i] * t;
                ctrl.Govern(h, star, _omegaStar[i], fl, _floorRate[i], lo, f.PhiMax);
                double tau = ctrl.Command(plant, h, fl, _floorRate[i]);
                plant.Step(tau, h);
                other[i] = plant.Theta;
            }
        }
    }

    // The approach and the release's back-off move each arm's gap at a braked rate; the clamp steps its force loop.
    //
    // The approach closes whatever the hull does: the arms follow her measured axis, and once she is seated (the engine
    // cut, the pads' spring and the strips faded) nothing but the pads' own contact can still her. It used to wait for a
    // hull still to 2 mm/s, and a ship rocking on her pins (20:50 on 2026-11-29: 0-3 deg, 0.4 m/s at a 6 s period) held
    // it off for 45-110 s, or until she broke up on the rails. With the sensor, each arm closes until its own pad touches
    // (TouchN, as in CLOSE), on past the declared hull as far as it may start outside it (the gap), and then takes the hull
    // as where that reading puts it: the gap of the arm as posed plus the reading over the stiffness estimate. Its force
    // loop poses about that, from the first touch, while the other arm closes on. A hull a few mm off its declared radius
    // at one pad (a faceted collider, a lean) left that pad short of her for good: the approach ended for both arms on the
    // other's push, and the force loop's trim reaches 0.25 mm, so its pad read nothing and CLAMP never settled.
    private void Advance(in CatchInput inp, in CatchForces fz, double dt, bool present, in ShipAxis ax, CatchPointSpec? point, double r, double setpoint, bool sensorOn)
    {
        CatchState s = Machine.State;
        bool feel = sensorOn && setpoint > 0.0;
        for (int i = 0; i < 2; i++)
            UpdateTouchSpeed(inp, i, present, ax, point, r, setpoint);
        if (s == CatchState.Clamp && present && point != null)
        {
            for (int i = 0; i < 2; i++)
            {
                if (Modes[i] != ArmMode.Approach)
                    continue;
                ArmFrame f = FrameOf(inp, i);
                double pad = feel ? fz.PadOf(i) : 0.0;
                if (sensorOn && double.IsNaN(_otherAt[i]))
                    _otherAt[i] = fz.OtherOf(i);
                // A rise on its side in what the sensor files under other is a touch too: a pad it does not see as one
                // (the normal off the lateral, the point off the pad), or the hull on the arm's frame.
                double unseen = feel ? fz.OtherOf(i) - _otherAt[i] : 0.0;
                if (feel && (pad > TouchN || unseen > TouchN))
                {
                    bool seen = pad > TouchN;
                    _padFelt[i] |= seen;
                    // The reading is of the arm where the game has it (the plant lags its reference on the approach). A
                    // blended reading has moved only its share of the way from the nothing it read the frame before.
                    // An unseen touch is the arm's first surface on her, the rail's face where it meets her before the pad
                    // (FaceGap): by the pad's gap, a ship 1.3 m along the arm was taken 84 mm further off than the rail
                    // that touched her, and the force loop posed the rail back off her (arms2, 2026-11-29).
                    double phiNow = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
                    double posed = seen ? f.PadGap(phiNow, ax, r) : f.FaceGap(phiNow, ax, r);
                    double reading = seen ? pad : unseen;
                    double touch = fz.Blended && fz.Share > 0.0 ? reading / fz.Share : reading;
                    double kHat = KHat(inp, ax, f, point), found = posed + touch / kHat;
                    // A hull found within the trim's reach of where she is declared (the command over the stiffness, either
                    // way) is taken as declared: one touch's reading is noisier than the trim's average of them. An unseen
                    // touch is taken where it puts her (its reading over the pad's stiffness errs outward if it was not the
                    // pad), since no reading will move the trim off it: the trim then leans on her by its cap, twice the
                    // command, and no more.
                    _hullAt[i] = seen && Math.Abs(found) <= setpoint / kHat ? 0.0 : found;
                    ToForce(i);
                    continue;
                }
                // The last stretch at the speed whose first touch costs no more than the command (TouchMps), the rest at
                // up to ApproachMps easing onto it; the arm posed about her as measured, so her rocking is no speed onto her.
                double g = _armGap[i];
                double slow = feel ? TouchSpeedMps[i] : ApproachSlowMps;
                double v = g > ApproachSlowM ? Math.Min(ApproachMps, slow + (g - ApproachSlowM) * 10.0) : slow;
                double deepest = feel ? -Spec.GapM : 0.0;
                _armGap[i] = Math.Max(deepest, g - v * dt);
                PoseOnHull(i, f, ax, r + _armGap[i], dt);
                if (_armGap[i] > deepest)
                    continue;
                // At the declared hull without a reading to go by, or as far past it as the approach goes with one that
                // never came: the force loop from the declared hull, a frame after the arm is posed there (a reading
                // comes a frame late).
                bool arrived = _approachSettle[i] > 0.0;
                _approachSettle[i] += dt;
                if (arrived || _approachSettle[i] > 3.0)
                {
                    _hullAt[i] = 0.0;
                    ToForce(i);
                }
            }
            _approachDone = Modes[0] == ArmMode.Force && Modes[1] == ArmMode.Force;
        }
        if (s == CatchState.Release && _releaseBackOff)
        {
            bool done = true;
            for (int i = 0; i < 2; i++)
            {
                if (Modes[i] != ArmMode.Approach)
                    continue;
                _armGap[i] = Math.Min(Spec.GapM, _armGap[i] + ApproachMps * dt);
                done &= _armGap[i] >= Spec.GapM && Math.Abs(Plants[i].Theta - _star[i]) < 1e-4 && Math.Abs(Plants[i].Omega) < 1e-3;
            }
            _releaseDone |= done;
        }

        for (int i = 0; i < 2; i++)
        {
            if (Modes[i] != ArmMode.Force || !present || point == null)
                continue;
            ArmFrame f = FrameOf(inp, i);
            ClampLoop c = Clamps[i];
            // RELEASE takes F_cmd down to zero over the ramp from where it was.
            double kHat = KHat(inp, ax, f, point);
            // Where the rail meets her before the pad (ArmFrame.RailFirst: her catch point about 0.9 m or more along the arm
            // from it), the rail's face is the clamp's surface: what the sensor files under other on this side, over its
            // reading at CLAMP's start, is this arm's push, and the hull is walked in to until the rail bears (arms2,
            // 2026-11-29: the pads read nothing and CLAMP never settled).
            bool railFirst = f.RailFirst(r + _hullAt[i] - c.Delta, ax);
            if (sensorOn && double.IsNaN(_otherAt[i]))
                _otherAt[i] = fz.OtherOf(i);
            double push = sensorOn ? fz.PadOf(i) + (railFirst ? Math.Max(0.0, fz.OtherOf(i) - _otherAt[i]) : 0.0) : double.NaN;
            c.Step(dt, s == CatchState.Release ? 0.0 : setpoint, push, kHat, fz.Share);
            _padFelt[i] |= sensorOn && c.Filtered > TouchN;
            // The trim can only lean on the hull its pad found by up to the command again, and never back off it: a hull
            // taken a little too near or too far (a lagging blended reading at the switch, a hull settling) leaves the trim
            // pinned at an end with the force still off. There the hull it poses about moves instead, at the interference's
            // own rate limit, until the trim has room again, whether she is still or not: the pads pose on the axis line
            // itself (PadTarget), so a hull rocking on her pins no longer pins the trim each way in turn, and a pad left
            // pushing harder than the command on a swinging hull would otherwise squeeze on until she stilled. On in only
            // once its pad has read her: a pad the sensor does not see reads nothing however far in it goes, and keeps the
            // trim's cap (twice the command).
            if (s != CatchState.Release && c.Command > 0.0 && (c.Pinned < 0 || (c.Pinned > 0 && (_padFelt[i] || railFirst))))
            {
                double walk = c.Spec.MaxDeltaRateMps * dt * Math.Clamp(fz.Share, 0.0, 1.0);
                // Never on in past the hull as far as the approach may go; out (away from her) as far as it needs.
                _hullAt[i] = c.Pinned > 0 ? Math.Max(Math.Min(_hullAt[i], -Spec.GapM), _hullAt[i] - walk) : _hullAt[i] + walk;
            }
            double phi = f.Target(r + _hullAt[i] - c.Delta, ax, out _, padOnHull: true);
            double omega = dt > 0.0 ? (phi - Plants[i].Theta) / dt : 0.0;
            Plants[i].Theta = phi;
            Plants[i].Omega = omega;
            Plants[i].Torque = c.Torque(Spec.PadAlongM);
        }
        if (s == CatchState.Release && !_releaseBackOff && Modes[0] == ArmMode.Force && Modes[1] == ArmMode.Force
            && Clamps[0].Command <= 1.0 && Clamps[1].Command <= 1.0 && Clamps[0].Delta <= 1e-9 && Clamps[1].Delta <= 1e-9)
            BeginBackOff(inp);
    }

    // An arm in the clamp's approach: posed about the hull as measured each frame (PoseOnHull), not driven by its plant.
    private bool ClampApproach(int i) => Machine.State == CatchState.Clamp && Modes[i] == ArmMode.Approach;

    // The clamp's approach poses the arm d off the hull as measured, as its force loop does once it touches, and in the
    // force loop's measure (its nearest face's true gap, padOnHull): the arm's drive follows a hull rocking on her pins
    // with room to spare (a few mm/s at the pad for the 4 deg swing of arms3 p3, against the arm's 3.8 m/s), where its
    // plant's reference governor followed the gap without the hull's rate and lagged her swing, and the floor's measure
    // (the gap over the cosine of her tilt) moved the true gap by 5 mm/s as her 4 deg rock changed her tilt: at 30 fps
    // the old approach met a 4.2 deg swing at 440 kN.
    private void PoseOnHull(int i, in ArmFrame f, in ShipAxis ax, double d, double dt)
    {
        double phi = Math.Clamp(f.Target(d, ax, out _, padOnHull: true), Plants[i].ThetaMin, f.PhiMax);
        Plants[i].Omega = dt > 0.0 ? (phi - Plants[i].Theta) / dt : 0.0;
        Plants[i].Theta = phi;
        _star[i] = _floor[i] = phi;
        Controllers[i].Reset(phi, Plants[i].Omega);
    }

    /// <summary>
    /// Arm <paramref name="i"/>'s speed onto the hull for the clamp's last stretch (<see cref="TouchSpeedMps"/>), from the
    /// contact's physics. The tower's colliders are teleported once a frame, so a pad that closes at u meets the hull with
    /// up to u Δt of interference by the end of the first frame in contact, which the solver's contact spring answers with
    /// k̂ u Δt (k̂ the stiffness estimate the clamp poses by: the hull's effective mass at the pad times (2π ContactHz)²):
    /// within the force command F at u = F / (k̂ Δt), Δt the longer of this frame and the next. On top, the hull's own
    /// motion: the pad is posed once a frame about where she will be at mid-frame, so at the frame's ends she stands
    /// nearer by half of what her motion moves her surface at the arm's nearest face in a frame (<see cref="HullSwingMps"/>,
    /// from her measured velocity and turn rate). Of that, only what she swings above her slowest over her last free swing
    /// period on the pins counts (T = 2π √((I + m d²) / (m g d)), d her centre of mass under the pin line): a pad cannot
    /// wait out a steady drift, but on a hull rocking on her pins it waits for the end of a swing and meets her there, as
    /// she turns. Without a force command, or before any frame time is known, the approach's own slow speed.
    /// </summary>
    private void UpdateTouchSpeed(in CatchInput inp, int i, bool present, in ShipAxis ax, CatchPointSpec? point, double r, double setpoint)
    {
        Queue<(double T, double U)> q = _swing[i];
        if (!present || point == null)
        {
            q.Clear();
            TouchSpeedMps[i] = HullSwingMps[i] = double.NaN;
            return;
        }
        ArmFrame f = FrameOf(inp, i);
        const double e = 0.02;
        double phi = Plants[i].Theta;
        double u = Math.Abs(f.FaceGap(phi, ax.Advanced(e), r) - f.FaceGap(phi, ax, r)) / e;
        if (!double.IsFinite(u))
            u = 0.0;
        HullSwingMps[i] = u;
        double now = inp.Now, period = SwingPeriodS(inp, ax, f.DatumX);
        q.Enqueue((now, u));
        while (q.Count > 1 && q.Peek().T < now - period)
            q.Dequeue();
        double slowest = q.Min(x => x.U);
        double frame = Math.Max(inp.Dt, inp.DtNext);
        if (!(frame > 0.0) || !(setpoint > 0.0))
        {
            TouchSpeedMps[i] = ApproachSlowMps;
            return;
        }
        double kHat = KHat(inp, ax, f, point);
        TouchSpeedMps[i] = Math.Max(0.0, setpoint / (kHat * frame) - 0.5 * (u - slowest));
    }

    /// <summary>The ship's free swing period hanging on her pins (a rigid pendulum about the pin line at the datum), s; 0 when her centre of mass is not below it.</summary>
    private static double SwingPeriodS(in CatchInput inp, in ShipAxis ax, double datum)
    {
        double comX = ax.C.X - ax.A.X * inp.Ship.ComToCatchM, d = datum - comX, m = inp.Ship.MassKg, g = inp.Gravity;
        if (!(d > 0.0) || !(m > 0.0) || !(g > 0.0))
            return 0.0;
        return 2.0 * Math.PI * Math.Sqrt((Math.Max(0.0, inp.Ship.InertiaAcross) + m * d * d) / (m * g * d));
    }

    private void ToForce(int i)
    {
        Clamps[i].Reset();
        Modes[i] = ArmMode.Force;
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
        var posed = new double[2];
        for (int i = 0; i < 2; i++)
            posed[i] = PoseAngle(inp, i, present, ax, r, lead);
        // The pair rule on the poses too: an arm driven by the plant is never posed into the other (each held off the
        // other's pose; an arm on the hull, frozen or not driven is where it is).
        for (int i = 0; i < 2; i++)
            if (Modes[i] is ArmMode.Position or ArmMode.Approach)
                posed[i] = Math.Max(posed[i], Math.Min(ClosingLimit(inp, i, posed[1 - i]), FrameOf(inp, i).PhiMax));
        // The pair as posed: its swing (both turned together, toward port +) and spread (both closed in, -), and the rail faces' gap.
        SwingDeg = (posed[0] - posed[1]) / 2.0 / TowerKinematics.DegToRad;
        SpreadDeg = (posed[0] + posed[1]) / 2.0 / TowerKinematics.DegToRad;
        PairGapM = CatchGeometry.PairGap(inp.Port, posed[0], inp.Stbd, posed[1]);
        for (int i = 0; i < 2; i++)
        {
            ArmFrame f = FrameOf(inp, i);
            ArmPlant p = Plants[i];
            ref ArmReadout o = ref Arms[i];
            o.Mode = Modes[i];
            double phi = posed[i];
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
            o.GapTargetM = Modes[i] == ArmMode.Force ? _hullAt[i] - Clamps[i].Delta
                : present && Modes[i] is ArmMode.Position or ArmMode.Approach ? f.PadGap(_star[i], ax, r) : double.NaN;
        }
    }

    // Arm i's pose for the frame, by its mode, inside its range.
    private double PoseAngle(in CatchInput inp, int i, bool present, in ShipAxis ax, double r, double lead)
    {
        ArmFrame f = FrameOf(inp, i);
        ArmPlant p = Plants[i];
        double phi;
        switch (Modes[i])
        {
            case ArmMode.Approach when present && ClampApproach(i):
                // The clamp's approach, as its force loop: about the hull predicted at mid-step.
                phi = Math.Max(f.Target(r + _armGap[i], PredictPose ? ax.Advanced(lead) : ax, out _, padOnHull: true), p.ThetaMin);
                break;
            case ArmMode.Position:
            case ArmMode.Approach:
                phi = p.Theta + p.Omega * lead;
                break;
            case ArmMode.Force:
                phi = present ? f.Target(r + _hullAt[i] - Clamps[i].Delta, PredictPose ? ax.Advanced(lead) : ax, out _, padOnHull: true) : p.Theta;
                break;
            case ArmMode.Frozen:
                phi = _pose[i];
                break;
            default:
                phi = f.PhiOfValue(i == 0 ? inp.PortValue : inp.StbdValue);
                break;
        }
        return Math.Clamp(phi, f.PhiMin, f.PhiMax);
    }
}
