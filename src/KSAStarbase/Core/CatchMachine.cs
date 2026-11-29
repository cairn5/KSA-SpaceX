namespace KSAStarbase;

internal enum CatchState
{
    Standby,
    Armed,
    Track,
    Close,
    Clamp,
    Hold,
    Release,
    Abort,
}

/// <summary>What the catch tells the ship's flight computer (AdvancedFlightComputer.Api.ExternalContact kinds).</summary>
internal enum CatchReport
{
    None = 0,
    Held = 1,
    WaveOff = 2,
}

/// <summary>What the catch saw this frame, worked out by <see cref="CatchCore"/> from the ship, the arms and the sensor.</summary>
internal struct CatchSignals
{
    public bool Ship;
    public bool InBox;

    /// <summary>The ship's hull is alongside the arms (anywhere from its base to its tip in their band), near them, but outside the capture box (judged on the catch point's own place, and near the arms on the axis at the datum too): in ARMED, held 0.3 s, it is waved off.</summary>
    public bool NearOutsideBox;
    public bool FunnelActive;
    public double Dz, DzRate;
    public bool FloorReached;
    public bool ContactNow;
    public bool SeatedNow;
    public bool Still;
    public bool HullStill;
    public bool ApproachDone;
    public bool ClampSettledNow;
    public bool RailLowNow;
    public bool RailReleasedNow;
    public bool ArmsOpen;
    public bool ReleaseDone;
    public bool SensorOn;

    /// <summary>The sensor read a sliver chunk this frame and its forces are the last whole reading held over: CONTACT's frame count neither counts nor resets on it.</summary>
    public bool ForcesHeld;

    // Abort checks, each as it stands this frame.
    public bool TimeBudget, Reach, RailsMissed, AlongArm, Roll, PinTilt, AxisTilt, Missed, LongFrame, UnexpectedContact;
}

/// <summary>The window's buttons for one frame.</summary>
internal struct CatchCommands
{
    public bool Arm, Disarm, Abort, Release, ForceRelease, Clamp;
}

/// <summary>
/// The catch's state machine (final.md 2.9), pure. STANDBY, ARMED (arms pre-closed to the standoff), TRACK (the
/// funnel), CLOSE (the floor; CONTACT and SEATED inside it), CLAMP (approach, then the force loop), HOLD, RELEASE and
/// ABORT. The aborts of TRACK and CLOSE apply before CONTACT only, each after it has held 0.3 s unless it is
/// immediate (a missed catch, a long frame, a repeated unexpected contact). In ARMED, a hull alongside the arms outside
/// the capture box aborts once that has held 0.3 s, and any unexpected contact aborts at once. An abort before CONTACT opens the arms fully and waves
/// the ship off. CONTACT sets <see cref="NoOpen"/>: from
/// then on nothing opens the arms; an abort becomes HOLD with an alarm and no clamp. NO-OPEN clears only on a
/// confirmed RELEASE (the rails unloaded) or a forced one, or when the ship is gone.
/// </summary>
internal sealed class CatchMachine
{
    public const double Persist = 0.3;
    public const int ContactFrames = 3;
    public const double SeatedHoldS = 0.2;
    public const double SeatedFallbackS = 0.5;
    public const double SettleS = 1.0;
    public const double ClampSettleS = 1.0;
    public const double SlipS = 0.3;
    public const double WaveOffRate = 0.5;
    public const double WaveOffS = 0.5;
    public const double WaveOffAbove = 3.0;
    public const double CloseBackAbove = 1.0;
    public const double BackOffS = 1.0;
    public const double WaveOffReportS = 3.0;

    public CatchState State { get; private set; } = CatchState.Standby;
    public string Reason { get; private set; } = "";
    public string Alarm { get; private set; } = "";

    /// <summary>CONTACT has been published, so the arms may not open.</summary>
    public bool NoOpen { get; private set; }
    public bool Contact { get; private set; }
    public bool Seated { get; private set; }

    /// <summary>In HOLD, whether the clamp holds (else the arms only hold their pose).</summary>
    public bool Clamped { get; private set; }

    /// <summary>In RELEASE, whether it was forced.</summary>
    public bool Forced { get; private set; }

    /// <summary>The floor is moved out by the back-off until this time, after the first unexpected contact.</summary>
    public double BackOffUntil { get; private set; } = double.NegativeInfinity;

    public double Time { get; private set; }
    public double ContactTime { get; private set; } = double.NaN;
    public double StateSince { get; private set; }
    private double _abortedAt = double.NegativeInfinity;

    private readonly Dictionary<string, double> _held = new(StringComparer.Ordinal);
    private int _contactFrames;
    private double _seatedFor, _stillFor, _settledFor, _lowFor, _climbFor;
    private int _unexpected;

    /// <summary>The report for the flight computer at the machine's last step.</summary>
    public CatchReport Report => ReportAt(Time);

    /// <summary>
    /// The report for the flight computer at <paramref name="now"/>: Held while NO-OPEN holds a ship, WaveOff in ABORT
    /// and for <see cref="WaveOffReportS"/> after a capture was abandoned (or an abort's arms came open). The caller's clock, not the machine's: once
    /// the catch is back in STANDBY its tracker is no longer stepped, so <see cref="Time"/> stops, and a wave-off read
    /// against it would never lapse.
    /// </summary>
    public CatchReport ReportAt(double now)
        => NoOpen && State is CatchState.Close or CatchState.Clamp or CatchState.Hold or CatchState.Release ? CatchReport.Held
            : State == CatchState.Abort || now - _abortedAt < WaveOffReportS ? CatchReport.WaveOff
            : CatchReport.None;

    /// <summary>Whether time warp must be refused: from CLOSE to RELEASE.</summary>
    public bool BlocksWarp => State is CatchState.Close or CatchState.Clamp or CatchState.Hold or CatchState.Release;

    /// <summary>Whether the arms are the catch's to drive.</summary>
    public bool Drives => State != CatchState.Standby;

    /// <summary>A loaded ship that rests on the rails: HOLD with no clamp and NO-OPEN set.</summary>
    public void Adopt(double now)
    {
        Time = now;
        Enter(CatchState.Hold, "RE-ADOPTED AFTER LOAD");
        NoOpen = Contact = Seated = true;
        Clamped = false;
        ContactTime = now;
    }

    public void Step(double now, double dt, in CatchSignals s, in CatchCommands c)
    {
        Time = now;
        if (State == CatchState.Standby)
        {
            if (c.Arm)
                Enter(CatchState.Armed, "ARMED");
            return;
        }

        if (c.Disarm && !NoOpen && State is CatchState.Armed or CatchState.Track or CatchState.Close or CatchState.Abort)
        {
            // A capture under way is abandoned: the ship is waved off, as from an abort.
            if (State is CatchState.Track or CatchState.Close)
                _abortedAt = Time;
            Enter(CatchState.Standby, "DISARMED");
            return;
        }
        if (c.ForceRelease && NoOpen)
        {
            Forced = true;
            Enter(CatchState.Release, "FORCE RELEASE");
            return;
        }
        if (c.Abort)
        {
            Abort("ABORT PRESSED");
            return;
        }
        if (!s.Ship && State is not (CatchState.Armed or CatchState.Abort))
        {
            if (NoOpen)
            {
                // Nothing left to hold: the latch goes with the ship.
                NoOpen = false;
                Enter(CatchState.Standby, "SHIP GONE");
            }
            else
                Abort("SHIP LOST");
            return;
        }

        switch (State)
        {
            case CatchState.Armed:
                // Nothing should touch the arms while they wait: whatever does, they open and the ship is waved off.
                if (s.Ship && s.UnexpectedContact && Aborts)
                    Abort("UNEXPECTED CONTACT WHILE ARMED");
                else if (s.Ship && s.InBox && s.FunnelActive)
                    Enter(CatchState.Track, "TRACKING");
                else
                    Held("OUTSIDE THE CAPTURE BOX", s.Ship && s.NearOutsideBox, dt);
                break;

            case CatchState.Track:
                if (PreContactAborts(dt, s))
                    return;
                _climbFor = s.DzRate > WaveOffRate && s.Dz > WaveOffAbove ? _climbFor + dt : 0.0;
                if (_climbFor >= WaveOffS)
                {
                    Enter(CatchState.Armed, "SHIP CLIMBED AWAY");
                    break;
                }
                if (s.FloorReached)
                    Enter(CatchState.Close, "AT THE FLOOR");
                break;

            case CatchState.Close:
                if (!Contact)
                {
                    if (PreContactAborts(dt, s))
                        return;
                    if (s.Dz > CloseBackAbove)
                    {
                        Enter(CatchState.Track, "SHIP ROSE");
                        break;
                    }
                    // Three whole readings with both rails loaded; a sliver's held-over reading is not a new one.
                    if (!s.ForcesHeld)
                        _contactFrames = s.ContactNow ? _contactFrames + 1 : 0;
                    if (_contactFrames >= ContactFrames)
                    {
                        Contact = NoOpen = true;
                        ContactTime = now;
                        Reason = "CONTACT";
                    }
                    break;
                }
                if (s.SensorOn)
                {
                    _seatedFor = s.SeatedNow ? _seatedFor + dt : 0.0;
                    if (_seatedFor >= SeatedHoldS)
                        Seat();
                }
                else
                {
                    _stillFor = s.Still ? _stillFor + dt : 0.0;
                    if (_stillFor >= SeatedFallbackS)
                        Seat();
                }
                break;

            case CatchState.Clamp:
                Slip(dt, s);
                if (c.Release)
                {
                    Enter(CatchState.Release, "RELEASE");
                    break;
                }
                _settledFor = s.ClampSettledNow ? _settledFor + dt : 0.0;
                if (_settledFor >= ClampSettleS)
                {
                    Clamped = true;
                    Enter(CatchState.Hold, "HOLDING");
                }
                break;

            case CatchState.Hold:
                Slip(dt, s);
                if (c.Release)
                    Enter(CatchState.Release, "RELEASE");
                else if (c.Clamp && !Clamped && Alarm.Length == 0)
                    Enter(CatchState.Clamp, "CLAMPING");
                break;

            case CatchState.Release:
                if (s.ReleaseDone && (Forced || s.RailReleasedNow))
                {
                    NoOpen = Contact = Seated = false;
                    Enter(CatchState.Standby, Forced ? "FORCE RELEASED" : "RELEASED");
                }
                break;

            case CatchState.Abort:
                if (s.ArmsOpen)
                {
                    // The wave-off runs on from here, once the arms are open.
                    _abortedAt = Time;
                    Enter(CatchState.Standby, "ABORTED: " + Reason);
                }
                break;
        }
    }

    private void Seat()
    {
        Seated = true;
        Enter(CatchState.Clamp, "SEATED");
    }

    private void Slip(double dt, in CatchSignals s)
    {
        _lowFor = s.SensorOn && s.RailLowNow ? _lowFor + dt : 0.0;
        if (_lowFor >= SlipS && Alarm.Length == 0)
            Alarm = "SLIP: THE RAILS CARRY LESS THAN 20 % OF THE SHIP";
        else if (_lowFor == 0.0 && Alarm.StartsWith("SLIP", StringComparison.Ordinal))
            Alarm = "";
    }

    // The checks of TRACK and CLOSE before CONTACT. True when one aborted.
    private bool PreContactAborts(double dt, in CatchSignals s)
    {
        if (!Aborts)
            return false;
        if (s.LongFrame)
            return Abort("LONG FRAME");
        if (s.Missed)
            return Abort("MISSED THE RAILS");
        if (s.UnexpectedContact && Time >= BackOffUntil)
        {
            _unexpected++;
            if (_unexpected >= 2)
                return Abort("UNEXPECTED CONTACT, TWICE");
            BackOffUntil = Time + BackOffS;
        }
        return Held("TIME BUDGET: THE ARMS CANNOT CLOSE IN TIME", s.TimeBudget, dt)
            || Held("OUT OF REACH", s.Reach, dt)
            || Held("PINS WOULD MISS THE RAILS", s.RailsMissed, dt)
            || Held("ALONG-ARM MISS", s.AlongArm, dt)
            || Held("ROLL", s.Roll, dt)
            || Held("PIN LINE TILT", s.PinTilt, dt)
            || Held("AXIS TILT", s.AxisTilt, dt);
    }

    /// <summary>
    /// False turns every automatic abort off: in ARMED the capture box and an unexpected contact, and before CONTACT
    /// the long frame, missed rails, repeated unexpected contact, time budget, reach, rails, along-arm, roll, pin-line
    /// and axis tilt. The arms then track and close on whatever comes, for testing a catch approach. Only ABORT pressed
    /// and a ship that is gone still abort. OFF BY DEFAULT for now (2026-11-29, while the catch approach is tested: the
    /// aborts were tighter than the catch needs); KSASTARBASE_CATCH_ABORTS=1 starts with them on, and the catch window's
    /// TOWER ABORTS box toggles it.
    /// </summary>
    public static bool Aborts = System.Environment.GetEnvironmentVariable("KSASTARBASE_CATCH_ABORTS")?.Trim() == "1";

    private bool Held(string why, bool now, double dt)
    {
        double t = now ? (_held.TryGetValue(why, out double v) ? v : 0.0) + dt : 0.0;
        _held[why] = t;
        return Aborts && t >= Persist - 1e-9 && Abort(why);
    }

    /// <summary>Back to STANDBY from outside (a manual takeover, a lost tower), unless a ship is held. A capture under way (TRACK, CLOSE) is abandoned, so the ship is waved off.</summary>
    public bool Standby(string why)
    {
        if (NoOpen)
            return false;
        if (State is CatchState.Track or CatchState.Close)
            _abortedAt = Time;
        Enter(CatchState.Standby, why);
        return true;
    }

    /// <summary>An abort: before CONTACT the arms open fully and the ship is waved off; after it they hold where they are, with an alarm.</summary>
    public bool Abort(string why)
    {
        if (State == CatchState.Standby)
            return false;
        if (NoOpen)
        {
            Alarm = "ABORT AFTER CONTACT (" + why + "): THE ARMS HOLD, THE CLAMP IS OFF";
            Clamped = false;
            Enter(CatchState.Hold, "HOLD AT FLOOR");
            return true;
        }
        _abortedAt = Time;
        Enter(CatchState.Abort, why);
        return true;
    }

    private void Enter(CatchState state, string reason)
    {
        if (state != State)
            StateSince = Time;
        State = state;
        Reason = reason;
        _held.Clear();
        _contactFrames = 0;
        _seatedFor = _stillFor = _settledFor = _climbFor = 0.0;
        if (state is CatchState.Standby or CatchState.Armed)
        {
            Contact = Seated = false;
            _unexpected = 0;
            BackOffUntil = double.NegativeInfinity;
            if (!NoOpen)
                Alarm = "";
            Forced = false;
            Clamped = false;
        }
    }
}
