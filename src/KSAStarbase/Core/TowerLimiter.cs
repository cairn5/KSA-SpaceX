namespace KSAStarbase;

/// <summary>
/// The motion of one tower's actuators, by index into <see cref="TowerSpec.Actuators"/>: where each is, how fast it
/// moves, and where it was told to go. <see cref="WaitingFor"/> names the actuator whose interlock holds an actuator
/// short of its command, or is -1, so the page can say what it waits for.
/// </summary>
internal sealed class TowerMotion
{
    public readonly double[] Current;
    public readonly double[] Velocity;
    public readonly double[] Command;
    public readonly int[] WaitingFor;

    /// <summary>
    /// Set by a tracker that poses an actuator itself this tick (LaunchTowers.Drive): the limiter then only keeps it
    /// inside its range and the band the interlocks allow, and it is posed at the fine quantum. Cleared each tick
    /// before the tracker runs.
    /// </summary>
    public readonly bool[] Driven;

    /// <summary>
    /// The caught-ship hold: while finite, an actuator may not go below <see cref="LockLow"/> or above
    /// <see cref="LockHigh"/> by any command, preset, STOP or the limiter (a catch arm may not open, the carriage may
    /// not move). NaN for no hold.
    /// </summary>
    public readonly double[] LockLow, LockHigh;

    /// <summary>Set by the limiter when it had to move a driven actuator back inside its band this step.</summary>
    public readonly bool[] DrivenClamped;

    public TowerMotion(int count)
    {
        Current = new double[count];
        Velocity = new double[count];
        Command = new double[count];
        WaitingFor = new int[count];
        Array.Fill(WaitingFor, -1);
        Driven = new bool[count];
        DrivenClamped = new bool[count];
        LockLow = new double[count];
        LockHigh = new double[count];
        Array.Fill(LockLow, double.NaN);
        Array.Fill(LockHigh, double.NaN);
    }

    /// <summary>Whether any actuator is held by the caught-ship lock.</summary>
    public bool Locked
    {
        get
        {
            for (int i = 0; i < Count; i++)
                if (double.IsFinite(LockLow[i]) || double.IsFinite(LockHigh[i]))
                    return true;
            return false;
        }
    }

    public int Count => Current.Length;

    public bool Moving
    {
        get
        {
            foreach (double v in Velocity)
                if (v != 0.0)
                    return true;
            return false;
        }
    }
}

/// <summary>
/// Moves a tower's actuators toward their commands. Each actuator keeps to its rate and its acceleration, brakes on
/// the curve that stops it at its target, and lands on the target without overshoot. Interlocks narrow the range an
/// actuator may move in from the others' latest values, one actuator after another, so two actuators can never cross
/// into a forbidden pair in the same step. A guard counts as clear, and a blocked actuator as out of its band, only
/// when it can also stop there, so a rule that starts to apply never needs a sudden stop; the range is still a hard
/// bound as a last resort. Every step moves an actuator by at most its rate (or contact rate) times the step, so no
/// frame teleports a collider further than that. Pure: no game types, and nothing here throws for a motion that does
/// not fit its tower; it does nothing instead.
/// </summary>
internal static class TowerLimiter
{
    /// <summary>The smallest change worth a new pose: 1 mm, or 0.01 deg.</summary>
    public const double QuantumM = 0.001;
    public const double QuantumDeg = 0.01;

    /// <summary>The quantum of an actuator a tracker drives (a catch arm): 1e-5 deg, about 4 µm at the pads, so the clamp's sub-millimetre interference is posed.</summary>
    public const double FineQuantumDeg = 1e-5;
    public const double FineQuantumM = 1e-5;

    /// <summary>The longest step the limiter takes at once, s. Time warp holds the tower instead (<see cref="Hold"/>), so this only guards against a stalled frame.</summary>
    public const double MaxStepS = 1.0;

    // Stops are planned at this share of the acceleration, and may use all of it, so a frame a little longer than the one a stop was planned for still lands within the acceleration.
    private const double PlanAccel = 0.75;

    public static double Quantum(ActuatorSpec actuator) => actuator.Kind == ActuatorKind.Translate ? QuantumM : QuantumDeg;

    /// <summary>Whether a subpart posed at <paramref name="applied"/> should be posed again for <paramref name="current"/>: after a move of one quantum, or when it comes to rest anywhere else.</summary>
    public static bool ShouldPose(ActuatorSpec actuator, double applied, double current, double velocity)
        => Math.Abs(current - applied) >= Quantum(actuator) || (velocity == 0.0 && current != applied);

    /// <summary>As the overload without <paramref name="fine"/>, at the fine quantum for an actuator a tracker drives.</summary>
    public static bool ShouldPose(ActuatorSpec actuator, double applied, double current, double velocity, bool fine)
        => fine
            ? Math.Abs(current - applied) >= (actuator.Kind == ActuatorKind.Translate ? FineQuantumM : FineQuantumDeg) || (velocity == 0.0 && current != applied)
            : ShouldPose(actuator, applied, current, velocity);

    /// <summary>Sets one command, inside the actuator's range. Returns whether the command changed.</summary>
    public static bool SetCommand(TowerSpec spec, TowerMotion motion, int index, double value)
    {
        if (!Fits(spec, motion) || (uint)index >= (uint)spec.Actuators.Length || !double.IsFinite(value))
            return false;
        double clamped = spec.Actuators[index].Clamp(value);
        bool changed = motion.Command[index] != clamped;
        motion.Command[index] = clamped;
        return changed;
    }

    /// <summary>Sets the commands that <paramref name="preset"/> names and leaves the others as they are. The interlocks sequence the moves.</summary>
    public static void ApplyPreset(TowerSpec spec, TowerMotion motion, PresetSpec preset)
    {
        foreach ((int actuator, double value) in preset.Values)
            SetCommand(spec, motion, actuator, value);
    }

    /// <summary>STOP: every actuator stays where it is now.</summary>
    public static void Stop(TowerMotion motion)
    {
        Array.Copy(motion.Current, motion.Command, motion.Count);
        Array.Clear(motion.Velocity);
    }

    /// <summary>
    /// A tracker poses actuator <paramref name="index"/> at <paramref name="value"/> this tick, moving at
    /// <paramref name="velocity"/>: Command = Current = value, so a takeover holds it where it is. Clamped to the
    /// range; the limiter's step then keeps it inside its band. Returns false for a bad index or value.
    /// </summary>
    public static bool Drive(TowerSpec spec, TowerMotion motion, int index, double value, double velocity)
    {
        if (!Fits(spec, motion) || (uint)index >= (uint)spec.Actuators.Length || !double.IsFinite(value))
            return false;
        double v = spec.Actuators[index].Clamp(value);
        motion.Current[index] = v;
        motion.Command[index] = v;
        motion.Velocity[index] = double.IsFinite(velocity) && v == value ? velocity : 0.0;
        motion.Driven[index] = true;
        return true;
    }

    /// <summary>Holds actuator <paramref name="index"/> inside [low, high] (NaN for no bound) until <see cref="Unlock"/>.</summary>
    public static void Lock(TowerMotion motion, int index, double low, double high)
    {
        if ((uint)index >= (uint)motion.Count)
            return;
        motion.LockLow[index] = low;
        motion.LockHigh[index] = high;
    }

    public static void Unlock(TowerMotion motion)
    {
        Array.Fill(motion.LockLow, double.NaN);
        Array.Fill(motion.LockHigh, double.NaN);
    }

    /// <summary>Whether <paramref name="motion"/> has one slot per actuator of <paramref name="spec"/>.</summary>
    public static bool Fits(TowerSpec spec, TowerMotion motion) => motion.Count == spec.Actuators.Length;

    /// <summary>Time warp: nothing moves, and the commands are kept for when the warp ends.</summary>
    public static void Hold(TowerMotion motion) => Array.Clear(motion.Velocity);

    /// <summary>
    /// Moves every actuator by one step of <paramref name="dt"/> seconds of sim time, in declaration order, and
    /// gives whether any moved. <paramref name="held"/> is the time warp hold. <paramref name="nearContact"/> caps
    /// each speed at its contactRate where one is declared.
    /// </summary>
    public static bool Step(TowerSpec spec, TowerMotion motion, double dt, bool held = false, bool nearContact = false)
    {
        if (held)
        {
            Hold(motion);
            return false;
        }
        if (!double.IsFinite(dt) || dt <= 0.0 || !Fits(spec, motion))
            return false;
        dt = Math.Min(dt, MaxStepS);
        bool moved = false;
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            ActuatorSpec a = spec.Actuators[i];
            (double lo, double hi, int loBy, int hiBy) = Allowed(spec, motion, i, dt);
            if (motion.Driven[i])
            {
                // A tracker posed it this tick: only the range and the band apply. A clamp stops it there.
                double posed = double.IsFinite(motion.Current[i]) ? motion.Current[i] : a.Clamp(motion.Current[i]);
                double kept = Math.Clamp(posed, lo, hi);
                motion.DrivenClamped[i] = kept != posed;
                if (kept != posed)
                {
                    motion.Velocity[i] = 0.0;
                    motion.Command[i] = kept;
                }
                motion.Current[i] = kept;
                motion.WaitingFor[i] = -1;
                continue;
            }
            motion.DrivenClamped[i] = false;
            // Only a motion written from outside can hold a value that is not a number; it is read as at rest, on the rest pose or where it is.
            double x = double.IsFinite(motion.Current[i]) ? motion.Current[i] : a.Clamp(motion.Current[i]);
            double command = double.IsFinite(motion.Command[i]) ? motion.Command[i] : x;
            double target = Math.Clamp(command, lo, hi);
            motion.WaitingFor[i] = target > command + 1e-12 ? loBy : target < command - 1e-12 ? hiBy : -1;

            double rate = a.RateLimit(nearContact);
            double v = double.IsFinite(motion.Velocity[i]) ? Math.Clamp(motion.Velocity[i], -rate, rate) : 0.0;
            double err = target - x;
            double accelStep = a.Accel * dt;
            double next, xNext;
            if (Math.Abs(err) <= 1e-12)
            {
                // On the target. A planned stop arrives with at most one step of speed, which this step takes away.
                next = 0.0;
                xNext = target;
            }
            else
            {
                double sign = Math.Sign(err), distance = Math.Abs(err);
                double toward = v * sign;
                double speed = Math.Min(Math.Min(rate, BrakingSpeed(distance, a.Accel * PlanAccel, dt)), toward + accelStep);
                speed = Math.Max(speed, toward - accelStep);
                next = sign * speed;
                xNext = x + next * dt;
                if (speed * dt >= distance - 1e-12)
                {
                    // Lands this step. A planned stop lands at no more than one step of speed. A command closer than the braking distance, given while moving toward it, ends in a sudden stop on it rather than a pass and a return: a tower arm must not go beyond where it was sent.
                    xNext = target;
                    next = distance / dt <= accelStep + 1e-12 ? sign * distance / dt : 0.0;
                }
            }
            if (xNext < lo || xNext > hi)
            {
                xNext = Math.Clamp(xNext, lo, hi);
                next = 0.0;
            }
            if (xNext != x)
                moved = true;
            motion.Current[i] = xNext;
            motion.Velocity[i] = next;
        }
        return moved;
    }

    /// <summary>
    /// The largest speed for the coming step, toward a target <paramref name="distance"/> away, from which later
    /// steps of <paramref name="dt"/> can still stop exactly on it while losing at most accel * dt of speed per step.
    /// Each step moves speed * dt. With m further braking steps the speed v gives a distance of dt ((m + 1) v - a m (m + 1) / 2),
    /// a = accel * dt, for v between m a and (m + 1) a, which this solves for v. As dt goes to zero it is the
    /// braking curve sqrt(2 accel distance).
    /// </summary>
    public static double BrakingSpeed(double distance, double accel, double dt)
    {
        double a = accel * dt;
        double units = distance / (a * dt);
        // A distance too far to stop from in any number of steps that a double counts has no speed limit of its own.
        if (!double.IsFinite(units))
            return double.IsNaN(units) ? 0.0 : double.PositiveInfinity;
        double m = units <= 1.0 ? 0.0 : Math.Max(0.0, Math.Ceiling((Math.Sqrt(1.0 + 8.0 * units) - 3.0) / 2.0));
        // The closed form is off by at most a step or two from rounding. The loops are bounded because, past about
        // 2^53 steps, m - 1 and m + 1 round back to m.
        for (int i = 0; i < 4 && m > 0.0 && m * (m + 1.0) / 2.0 >= units; i++)
            m--;
        for (int i = 0; i < 4 && (m + 1.0) * (m + 2.0) / 2.0 < units; i++)
            m++;
        return distance / (dt * (m + 1.0)) + a * m / 2.0;
    }

    /// <summary>
    /// The range actuator <paramref name="index"/> may move in this step, given the others' latest values, and the
    /// actuators whose interlocks set its low and high ends (-1 for its own range).
    /// </summary>
    public static (double Lo, double Hi, int LoBy, int HiBy) Allowed(TowerSpec spec, TowerMotion motion, int index, double dt)
    {
        ActuatorSpec a = spec.Actuators[index];
        double lo = a.Min, hi = a.Max;
        int loBy = -1, hiBy = -1;
        double x = a.Clamp(motion.Current[index]);
        foreach (InterlockSpec rule in spec.Interlocks)
        {
            if (rule.Blocks == index && !GuardStaysClear(spec, motion, rule, dt))
            {
                // Held on the side of the band it is on. Inside the band (only from a broken state) the rule leaves it free, and the guard is the one held.
                if (x <= rule.From && rule.From < hi)
                {
                    hi = rule.From;
                    hiBy = rule.Guard;
                }
                else if (x >= rule.To && rule.To > lo)
                {
                    lo = rule.To;
                    loBy = rule.Guard;
                }
            }
            if (rule.Guard == index && BlockedInBand(spec, motion, rule, dt))
            {
                // May always move toward clear, and never further from it than it is now or than the clear end.
                double g = x;
                if (rule.ClearBelow)
                {
                    double bound = Math.Max(rule.ClearAt, g);
                    if (bound < hi)
                    {
                        hi = bound;
                        hiBy = rule.Blocks;
                    }
                }
                else
                {
                    double bound = Math.Min(rule.ClearAt, g);
                    if (bound > lo)
                    {
                        lo = bound;
                        loBy = rule.Blocks;
                    }
                }
            }
        }
        // The catch arms' pair rule: never closed in on the other arm past the rule, judged against the other where it is
        // or, moved by hand, where it would stop if it braked now (the more closed). An arm already inside the rule (only
        // from a broken state) may only open. A pose the catch drives is judged against the other's pose alone: the
        // catch keeps its own poses inside the rule, and a reach ahead would clamp them.
        foreach (PairLimitSpec pair in spec.Pairs)
        {
            int other = pair.OtherOf(index);
            if (other < 0 || other >= motion.Count)
                continue;
            ActuatorSpec oa = spec.Actuators[other];
            (double near, double far) = Reach(oa, motion.Current[other], motion.Velocity[other], dt);
            double o = motion.Driven[index] ? near : Math.Min(near, far);
            // (A driven pose on the rule, as the catch solved it, is not clamped for the solve's last digits.)
            double bound = motion.Driven[index] ? pair.MinValue(index, o) - 1e-9 : Math.Min(pair.MinValue(index, o), x);
            if (bound > lo)
            {
                lo = Math.Min(bound, hi);
                loBy = other;
            }
        }
        // The caught-ship hold narrows the range further; a driven actuator is not held by it (the tracker moves the hold with it).
        if (!motion.Driven[index])
        {
            if (double.IsFinite(motion.LockLow[index]) && motion.LockLow[index] > lo)
                lo = Math.Min(motion.LockLow[index], hi);
            if (double.IsFinite(motion.LockHigh[index]) && motion.LockHigh[index] < hi)
                hi = Math.Max(motion.LockHigh[index], lo);
        }
        if (lo > hi)
        {
            // Two rules that cannot both hold (only from a broken state): stay where it is.
            lo = hi = x;
        }
        return (lo, hi, loBy, hiBy);
    }

    /// <summary>Whether the guard of <paramref name="rule"/> is clear and would still be clear where it stops if it braked now.</summary>
    public static bool GuardStaysClear(TowerSpec spec, TowerMotion motion, InterlockSpec rule, double dt)
    {
        (double near, double far) = Reach(spec.Actuators[rule.Guard], motion.Current[rule.Guard], motion.Velocity[rule.Guard], dt);
        return rule.GuardClear(near) && rule.GuardClear(far);
    }

    /// <summary>Whether the blocked actuator of <paramref name="rule"/> is in its band, or would be in it before it could stop.</summary>
    public static bool BlockedInBand(TowerSpec spec, TowerMotion motion, InterlockSpec rule, double dt)
    {
        (double near, double far) = Reach(spec.Actuators[rule.Blocks], motion.Current[rule.Blocks], motion.Velocity[rule.Blocks], dt);
        double low = Math.Min(near, far), high = Math.Max(near, far);
        return high > rule.From && low < rule.To;
    }

    // Where an actuator is and where it would stop if it braked now, as Step plans a stop, with one step of margin for the steps of the stop.
    private static (double Now, double Stop) Reach(ActuatorSpec a, double x, double v, double dt)
    {
        x = a.Clamp(x);
        if (v == 0.0 || !double.IsFinite(v))
            return (x, x);
        double margin = double.IsFinite(dt) && dt > 0.0 ? Math.Abs(v) * Math.Min(dt, MaxStepS) : 0.0;
        double stop = x + Math.Sign(v) * (v * v / (2.0 * a.Accel * PlanAccel) + margin);
        return (x, Math.Clamp(stop, a.Min, a.Max));
    }

    /// <summary>
    /// Puts saved values back: each inside its range, at rest, with its command equal to its value, so a load starts
    /// nothing. A saved pair that breaks an interlock (the guard not clear while the blocked actuator is in its band)
    /// moves the guard to its clear end and keeps the blocked actuator where it is. A missing or bad value is 0, the
    /// rest pose. Returns whether any value was changed from what was saved.
    /// </summary>
    public static bool Restore(TowerSpec spec, TowerMotion motion, IReadOnlyList<double> saved)
    {
        if (!Fits(spec, motion))
            return false;
        bool changed = false;
        for (int i = 0; i < spec.Actuators.Length; i++)
        {
            double value = i < saved.Count ? saved[i] : double.NaN;
            double clamped = spec.Actuators[i].Clamp(value);
            if (clamped != value)
                changed = true;
            motion.Current[i] = clamped;
        }
        // A guard sent to its clear end may be the blocked actuator of another rule, so go round until no rule is
        // broken, at most once more than there are rules. Rules that guard each other round a loop may still be
        // broken after the last pass; Step then lets each such guard move only toward clear.
        for (int pass = 0; pass <= spec.Interlocks.Length; pass++)
        {
            bool fixedOne = false;
            foreach (InterlockSpec rule in spec.Interlocks)
            {
                if (rule.Allows(motion.Current[rule.Guard], motion.Current[rule.Blocks]))
                    continue;
                ActuatorSpec guard = spec.Actuators[rule.Guard];
                motion.Current[rule.Guard] = rule.ClearBelow ? guard.Min : guard.Max;
                changed = fixedOne = true;
            }
            if (!fixedOne)
                break;
        }
        // A saved pair of catch arms that breaks their pair rule (a save from before the beams moved in, 2026-11-29: both at
        // the old -8 deg stop cross at the tips now) opens each just enough, the port arm first.
        foreach (PairLimitSpec pair in spec.Pairs)
        {
            if (pair.Port >= motion.Count || pair.Starboard >= motion.Count || pair.Allows(motion.Current[pair.Port], motion.Current[pair.Starboard]))
                continue;
            motion.Current[pair.Port] = Math.Max(motion.Current[pair.Port], pair.MinValue(pair.Port, motion.Current[pair.Starboard]));
            if (!pair.Allows(motion.Current[pair.Port], motion.Current[pair.Starboard]))
                motion.Current[pair.Starboard] = Math.Max(motion.Current[pair.Starboard], pair.MinValue(pair.Starboard, motion.Current[pair.Port]));
            changed = true;
        }
        Array.Copy(motion.Current, motion.Command, motion.Count);
        Array.Clear(motion.Velocity);
        Array.Fill(motion.WaitingFor, -1);
        return changed;
    }
}
