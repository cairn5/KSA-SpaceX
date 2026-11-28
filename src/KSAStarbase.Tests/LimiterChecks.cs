using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The limiter: rate, acceleration and no overshoot; STOP, the time warp hold and the contact rate; the interlock in
// both directions and in either declaration order; restore clamping; and a long random run that must never break a
// rule, pass a command or jump further than one step of its rate.
internal static class LimiterChecks
{
    private const double Dt = 1.0 / 60.0;

    public static void Run()
    {
        TowerSpec? tower = FixtureTower();
        if (tower == null || tower.Actuators.Length != 4 || tower.Interlocks.Length != 1)
        {
            Check("the fixture tower reads for the limiter checks", false);
            return;
        }
        Motion(tower);
        Interlock(tower);
        Restore(tower);
        Commands(tower);
        Fuzz("the KSAStarship tower", tower, 20261128);
        Fuzz("a tower whose guard comes before what it blocks", GuardFirst(), 5901);
        Fuzz("a tower with a guardClearMin rule and a rider", ClearMinTower(), 1127);
        LivePresets();
    }

    // Runs the limiter for up to `seconds` and gives the largest speed and speed change per second seen, checking `invariant` after every step.
    private static (double MaxSpeed, double MaxAccel, double Seconds, bool Held) RunTower(TowerSpec spec, TowerMotion m, int actuator, double seconds, double dt,
        Func<TowerMotion, bool>? invariant = null, bool nearContact = false)
    {
        double maxSpeed = 0, maxAccel = 0, time = 0;
        bool held = true;
        var before = new double[m.Count];
        while (time < seconds)
        {
            Array.Copy(m.Velocity, before, m.Count);
            bool moved = TowerLimiter.Step(spec, m, dt, false, nearContact);
            time += dt;
            maxSpeed = Math.Max(maxSpeed, Math.Abs(m.Velocity[actuator]));
            maxAccel = Math.Max(maxAccel, Math.Abs(m.Velocity[actuator] - before[actuator]) / dt);
            if (invariant != null && !invariant(m))
                held = false;
            if (Settled(m) && !moved)
                break;
        }
        return (maxSpeed, maxAccel, time, held);
    }

    private static bool Settled(TowerMotion m)
        => !m.Moving && Enumerable.Range(0, m.Count).All(i => m.Current[i] == m.Command[i] || m.WaitingFor[i] >= 0);

    private static void Motion(TowerSpec tower)
    {
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), qd = tower.IndexOf("QD");
        ActuatorSpec c = tower.Actuators[carriage];

        // A long move keeps to the rate and the acceleration and lands on the command at rest, without passing it.
        var m = new TowerMotion(4);
        double lowest = 0;
        TowerLimiter.SetCommand(tower, m, carriage, -40.0);
        var run = RunTower(tower, m, carriage, 60, Dt, s =>
        {
            lowest = Math.Min(lowest, s.Current[carriage]);
            return s.Current[carriage] >= -40.0;
        });
        Check("a carriage move never passes its command", run.Held && lowest >= -40.0);
        Check("a carriage move keeps to its rate", run.MaxSpeed <= c.Rate + 1e-9, run.MaxSpeed.ToString("R"));
        Check("a carriage move keeps to its acceleration", run.MaxAccel <= c.Accel + 1e-6, run.MaxAccel.ToString("R"));
        Check("a carriage move ends on its command at rest", m.Current[carriage] == -40.0 && m.Velocity[carriage] == 0.0 && !m.Moving);
        // 40 m at 2 m/s with 1 s to reach full speed and 1 s to stop: 21 s, and a little more for the discrete steps.
        Check("a carriage move takes about the time of its rate and acceleration", run.Seconds > 20.5 && run.Seconds < 21.6, run.Seconds.ToString("F2"));
        Check("a tower at rest on its commands does not move", !TowerLimiter.Step(tower, m, Dt));

        // Frame-time jitter and a short move that never reaches full speed: it lands without passing, and its speed never changes by more than one step of acceleration at the longest step.
        foreach ((double[] steps, string what) in new[] { (new[] { 1 / 60.0, 1 / 50.0, 1 / 72.0, 0.0, 1 / 55.0 }, "frame jitter"), (new[] { 1 / 60.0, 1 / 20.0, 1 / 144.0, 1 / 30.0 }, "ragged steps") })
        {
            var ragged = new TowerMotion(4);
            TowerLimiter.SetCommand(tower, ragged, port, -0.7);
            double maxChange = 0, low = 0, maxAccel = 0;
            for (int i = 0; i < 2000 && (ragged.Moving || ragged.Current[port] != -0.7); i++)
            {
                double step = steps[i % steps.Length];
                double v0 = ragged.Velocity[port];
                TowerLimiter.Step(tower, ragged, step);
                maxChange = Math.Max(maxChange, Math.Abs(ragged.Velocity[port] - v0));
                if (step > 0)
                    maxAccel = Math.Max(maxAccel, Math.Abs(ragged.Velocity[port] - v0) / step);
                low = Math.Min(low, ragged.Current[port]);
            }
            Check("a short hinge move with " + what + " lands without passing", ragged.Current[port] == -0.7 && low >= -0.7, $"{ragged.Current[port]:R} lowest {low:R}");
            Check("a short hinge move with " + what + " changes speed by at most one longest step of acceleration", maxChange <= tower.Actuators[port].Accel * steps.Max() + 1e-9, maxChange.ToString("R"));
            if (what == "frame jitter")
                Check("a short hinge move with frame jitter keeps to its acceleration on every step", maxAccel <= tower.Actuators[port].Accel + 1e-6, maxAccel.ToString("R"));
        }

        // A command behind a moving actuator turns it round within its acceleration.
        var back = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, back, carriage, -60.0);
        RunTower(tower, back, carriage, 5, Dt);
        TowerLimiter.SetCommand(tower, back, carriage, -2.0);
        var turn = RunTower(tower, back, carriage, 60, Dt);
        Check("a reversed command turns round within the acceleration and lands", turn.MaxAccel <= c.Accel + 1e-6 && back.Current[carriage] == -2.0 && back.Velocity[carriage] == 0.0,
            $"{turn.MaxAccel:R} at {back.Current[carriage]:R}");

        // STOP holds every actuator where it is.
        var stop = new TowerMotion(4);
        TowerLimiter.ApplyPreset(tower, stop, tower.Preset("PRE-LAUNCH")!);
        TowerLimiter.SetCommand(tower, stop, carriage, -60.0);
        RunTower(tower, stop, carriage, 3, Dt);
        double[] at = (double[])stop.Current.Clone();
        TowerLimiter.Stop(stop);
        bool movedAfterStop = TowerLimiter.Step(tower, stop, Dt);
        Check("STOP keeps every actuator where it was", !movedAfterStop && !stop.Moving && stop.Current.SequenceEqual(at) && stop.Command.SequenceEqual(at) && at[carriage] < 0 && at[qd] > 0);

        // Warp hold: nothing moves and the commands wait.
        var warp = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, warp, carriage, -30.0);
        RunTower(tower, warp, carriage, 2, Dt);
        double before = warp.Current[carriage];
        bool movedHeld = false;
        for (int i = 0; i < 600; i++)
            movedHeld |= TowerLimiter.Step(tower, warp, 4.0 * Dt, held: true);
        Check("the warp hold freezes motion and keeps the command", !movedHeld && warp.Current[carriage] == before && warp.Velocity[carriage] == 0.0 && warp.Command[carriage] == -30.0);
        var resumed = RunTower(tower, warp, carriage, 60, Dt);
        Check("after the warp hold the move resumes from rest within its acceleration", warp.Current[carriage] == -30.0 && resumed.MaxAccel <= c.Accel + 1e-6);

        // Near another vehicle the carriage keeps to its contact rate, and a stalled frame moves it by no more than one second of it.
        var slow = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, slow, carriage, -30.0);
        var contact = RunTower(tower, slow, carriage, 60, Dt, nearContact: true);
        Check("near contact the carriage keeps to its contact rate", contact.MaxSpeed <= 1.2 + 1e-9 && contact.MaxSpeed > 1.1 && slow.Current[carriage] == -30.0, contact.MaxSpeed.ToString("R"));
        var stalled = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, stalled, carriage, -60.0);
        RunTower(tower, stalled, carriage, 10, Dt);
        double x0 = stalled.Current[carriage];
        TowerLimiter.Step(tower, stalled, 30.0, nearContact: true);
        Check("a stalled 30 s frame moves the carriage at most one second of its contact rate", Math.Abs(stalled.Current[carriage] - x0) <= 1.2 + 1e-9,
            (stalled.Current[carriage] - x0).ToString("R"));
    }

    private static void Interlock(TowerSpec tower)
    {
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), qd = tower.IndexOf("QD");
        ActuatorSpec c = tower.Actuators[carriage];
        InterlockSpec rule = tower.Interlocks[0];
        bool Safe(TowerMotion s) => tower.InterlocksAllow(s.Current);

        // QD out: the carriage, coming down from park, stops at the top of the band and says what it waits for.
        var qdOut = new TowerMotion(4);
        TowerLimiter.Restore(tower, qdOut, Values(tower, ("QD", 80.0)));
        TowerLimiter.SetCommand(tower, qdOut, carriage, -20.0);
        double lowest = 0;
        var held = RunTower(tower, qdOut, carriage, 60, Dt, s =>
        {
            lowest = Math.Min(lowest, s.Current[carriage]);
            return Safe(s);
        });
        Check("with the QD arm out the carriage cannot go below the band's top", held.Held && lowest >= rule.To && qdOut.Current[carriage] == rule.To && qdOut.Velocity[carriage] == 0.0,
            $"lowest {lowest:R}");
        Check("the held carriage waits for the QD arm", qdOut.WaitingFor[carriage] == qd && qdOut.Command[carriage] == -20.0);
        Check("the carriage stopped at the band within its acceleration", held.MaxAccel <= c.Accel + 1e-6, held.MaxAccel.ToString("R"));

        // And from below the band it stops at the band's bottom.
        var fromBelow = new TowerMotion(4);
        TowerLimiter.Restore(tower, fromBelow, Values(tower, ("QD", 80.0), ("CARRIAGE", c.Min)));
        TowerLimiter.SetCommand(tower, fromBelow, carriage, 0.0);
        double highest = c.Min;
        var heldBelow = RunTower(tower, fromBelow, carriage, 120, Dt, s =>
        {
            highest = Math.Max(highest, s.Current[carriage]);
            return Safe(s);
        });
        Check("with the QD arm out the carriage cannot climb above the band's bottom", heldBelow.Held && highest <= rule.From && fromBelow.Current[carriage] == rule.From
            && fromBelow.WaitingFor[carriage] == qd, $"highest {highest:R}");

        // Carriage in the band: the QD arm cannot leave clear.
        var inBand = new TowerMotion(4);
        TowerLimiter.Restore(tower, inBand, Values(tower, ("CARRIAGE", -20.0)));
        TowerLimiter.SetCommand(tower, inBand, qd, 80.0);
        double qdHighest = 0;
        var qdHeld = RunTower(tower, inBand, qd, 60, Dt, s =>
        {
            qdHighest = Math.Max(qdHighest, s.Current[qd]);
            return Safe(s);
        });
        Check("with the carriage in the band the QD arm cannot leave clear", qdHeld.Held && qdHighest <= rule.ClearAt && inBand.Current[qd] == rule.ClearAt, $"highest {qdHighest:R}");
        Check("the held QD arm waits for the carriage", inBand.WaitingFor[qd] == carriage);
        // Moving the carriage out of the band then lets the QD arm out.
        TowerLimiter.SetCommand(tower, inBand, carriage, 0.0);
        RunTower(tower, inBand, carriage, 120, Dt, Safe);
        Check("once the carriage leaves the band the QD arm goes out", inBand.Current[carriage] == 0.0 && inBand.Current[qd] == 80.0 && inBand.WaitingFor[qd] == -1);

        // A QD arm out of clear (a broken state) may always come back toward clear, even with the carriage in the band.
        var broken = new TowerMotion(4);
        broken.Current[carriage] = broken.Command[carriage] = -20.0;
        broken.Current[qd] = broken.Command[qd] = 40.0;
        TowerLimiter.SetCommand(tower, broken, qd, 60.0);
        TowerLimiter.Step(tower, broken, Dt);
        Check("a guard outside clear may not move further away while the band is taken", broken.Current[qd] == 40.0);
        TowerLimiter.SetCommand(tower, broken, qd, 0.0);
        RunTower(tower, broken, qd, 60, Dt);
        Check("a guard outside clear may always move toward clear", broken.Current[qd] == 0.0);

        // CATCH-READY from PRE-LAUNCH: the QD arm retracts before the carriage goes into the band; and back again. No
        // step breaks the rule, and the hand-offs need no sudden stop.
        var sequence = new TowerMotion(4);
        TowerLimiter.Restore(tower, sequence, Values(tower, ("QD", 80.0)));
        TowerLimiter.ApplyPreset(tower, sequence, tower.Preset("CATCH-READY")!);
        double worstAccel = 0;
        bool safe = true;
        for (int round = 0; round < 2; round++)
        {
            for (int i = 0; i < 60 * 120; i++)
            {
                double[] v0 = (double[])sequence.Velocity.Clone();
                TowerLimiter.Step(tower, sequence, Dt);
                for (int k = 0; k < 4; k++)
                    worstAccel = Math.Max(worstAccel, Math.Abs(sequence.Velocity[k] - v0[k]) / Dt / tower.Actuators[k].Accel);
                safe &= Safe(sequence);
            }
            if (round == 0)
            {
                Check("CATCH-READY from PRE-LAUNCH ends at its preset", sequence.Current[qd] == 0.0 && sequence.Current[carriage] == -20.0
                    && sequence.Current[port] == -35.0 && sequence.Current[stbd] == -35.0 && !sequence.Moving, string.Join(",", sequence.Current));
                TowerLimiter.ApplyPreset(tower, sequence, tower.Preset("PRE-LAUNCH")!);
            }
        }
        Check("PRE-LAUNCH from CATCH-READY takes the carriage out of the band before the QD arm goes out", sequence.Current[qd] == 80.0 && sequence.Current[carriage] == 0.0,
            string.Join(",", sequence.Current));
        Check("no step of the two presets breaks the interlock", safe);
        Check("the interlock hand-offs keep every actuator to its acceleration", worstAccel <= 1.0 + 1e-6, worstAccel.ToString("R"));
    }

    private static void Restore(TowerSpec tower)
    {
        int carriage = tower.IndexOf("CARRIAGE"), port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), qd = tower.IndexOf("QD");
        ActuatorSpec c = tower.Actuators[carriage];

        var restored = new TowerMotion(4);
        bool changed = TowerLimiter.Restore(tower, restored, Values(tower, ("CARRIAGE", 100.0), ("PORT", double.NaN), ("STBD", -10.0), ("QD", 80.0)));
        Check("restore clamps to the ranges and makes a bad value the rest pose", changed && restored.Current[carriage] == c.Max && restored.Current[port] == 0.0
            && restored.Current[stbd] == -10.0 && restored.Current[qd] == 80.0);
        var inBand = new TowerMotion(4);
        Check("restore of a carriage in the band with the QD arm out retracts the QD arm and keeps the carriage",
            TowerLimiter.Restore(tower, inBand, Values(tower, ("CARRIAGE", -20.0), ("QD", 80.0))) && inBand.Current[qd] == tower.Actuators[qd].Min && inBand.Current[carriage] == -20.0);
        Check("restore starts nothing", inBand.Command.SequenceEqual(inBand.Current) && !inBand.Moving && !TowerLimiter.Step(tower, inBand, Dt)
            && inBand.WaitingFor.All(w => w == -1));
        var clean = new TowerMotion(4);
        Check("restore of a valid set changes nothing", !TowerLimiter.Restore(tower, clean, Values(tower, ("CARRIAGE", -12.5), ("PORT", -20.0), ("STBD", -20.0))) && clean.Current[carriage] == -12.5);
        var shortList = new TowerMotion(4);
        Check("restore of a short list fills in the rest pose and says so", TowerLimiter.Restore(tower, shortList, [-1.0]) && shortList.Current[0] == -1.0 && shortList.Current.Skip(1).All(v => v == 0.0));
        var misfit = new TowerMotion(3);
        Check("restore into a motion of the wrong size does nothing", !TowerLimiter.Restore(tower, misfit, Values(tower, ("QD", 80.0))) && misfit.Current.All(v => v == 0.0));
    }

    private static void Commands(TowerSpec tower)
    {
        int carriage = tower.IndexOf("CARRIAGE"), qd = tower.IndexOf("QD");
        ActuatorSpec c = tower.Actuators[carriage];
        var clamp = new TowerMotion(4);
        TowerLimiter.SetCommand(tower, clamp, carriage, 500.0);
        TowerLimiter.SetCommand(tower, clamp, qd, -5.0);
        Check("a command is clamped to the actuator's range", clamp.Command[carriage] == c.Max && clamp.Command[qd] == 0.0);
        Check("a bad command is refused", !TowerLimiter.SetCommand(tower, clamp, carriage, double.NaN) && !TowerLimiter.SetCommand(tower, clamp, 9, 1.0)
            && !TowerLimiter.SetCommand(tower, clamp, -1, 1.0) && !TowerLimiter.SetCommand(tower, new TowerMotion(2), carriage, 1.0));
        Check("a pose waits for a quantum while moving, and lands when it rests", !TowerLimiter.ShouldPose(c, 1.0, 1.0005, 0.5) && TowerLimiter.ShouldPose(c, 1.0, 1.0015, 0.5)
            && TowerLimiter.ShouldPose(c, 1.0, 1.0004, 0.0) && !TowerLimiter.ShouldPose(c, 1.0, 1.0, 0.0));
        Check("a step of a bad length or a motion of the wrong size moves nothing", !TowerLimiter.Step(tower, clamp, double.NaN) && !TowerLimiter.Step(tower, clamp, -1.0)
            && !TowerLimiter.Step(tower, clamp, 0.0) && !TowerLimiter.Step(tower, new TowerMotion(7), Dt));
        var poisoned = new TowerMotion(4);
        poisoned.Current[carriage] = double.NaN;
        poisoned.Velocity[qd] = double.PositiveInfinity;
        poisoned.Command[qd] = double.NaN;
        bool threw = false;
        try
        {
            for (int i = 0; i < 10; i++)
                TowerLimiter.Step(tower, poisoned, Dt);
        }
        catch (Exception)
        {
            threw = true;
        }
        Check("a motion holding values that are not numbers steps to finite values without throwing", !threw
            && poisoned.Current.All(double.IsFinite) && poisoned.Velocity.All(double.IsFinite), string.Join(",", poisoned.Current));

        // A spec built by hand past anything the parser lets through: the braking sums must still end.
        var wild = new ActuatorSpec("W", "W", "S", ActuatorKind.Translate, new TowerVec3(1, 0, 0), null, "", -1, -1e300, 1e300, 1e300, 1e-300, null, 0, "m");
        var wildTower = new TowerSpec("W", "W", false, null, "", null, [wild], [], [], "Wild");
        var wildMotion = new TowerMotion(1);
        TowerLimiter.SetCommand(wildTower, wildMotion, 0, 1e300);
        for (int i = 0; i < 100; i++)
            TowerLimiter.Step(wildTower, wildMotion, Dt);
        Check("a spec of extreme numbers steps without hanging and stays finite", double.IsFinite(wildMotion.Current[0]) && double.IsFinite(wildMotion.Velocity[0]));
        // 1e30 m at 1 m/s^2 in 60 Hz steps is about 8e16 steps, past 2^53, where m - 1 rounds back to m.
        Check("BrakingSpeed ends for distances past what a double counts in steps", TowerLimiter.BrakingSpeed(1e30, 1.0, Dt) > 0.0
            && TowerLimiter.BrakingSpeed(double.MaxValue, 1e-10, 1e-10) == double.PositiveInfinity);
        Check("BrakingSpeed is the braking curve for a long distance", Math.Abs(TowerLimiter.BrakingSpeed(100.0, 2.0, 1e-4) - Math.Sqrt(2.0 * 2.0 * 100.0)) < 1e-3);
    }

    // Random commands, presets, STOPs, warp holds, contact and frame times. After every step: no rule broken, every value
    // in its range and finite, and no move further than the step's rate. Then, with the commands left alone from rest,
    // every actuator goes straight toward its command, never past it, and the tower settles: on its commands or waiting.
    private static void Fuzz(string what, TowerSpec tower, int seed)
    {
        var random = new Random(seed);
        int n = tower.Actuators.Length;
        var m = new TowerMotion(n);
        double[] dts = [1 / 60.0, 1 / 30.0, 1 / 144.0, 1 / 20.0, 0.0, 0.25, 1.5];
        int broken = 0, outOfRange = 0, jumps = 0, passed = 0, unsettled = 0;
        string first = "";
        for (int episode = 0; episode < 300; episode++)
        {
            // A burst of random driving.
            for (int step = 0; step < 400; step++)
            {
                switch (random.Next(40))
                {
                    case 0:
                    case 1:
                    case 2:
                        int k = random.Next(n);
                        ActuatorSpec a = tower.Actuators[k];
                        TowerLimiter.SetCommand(tower, m, k, a.Min + random.NextDouble() * (a.Max - a.Min) * 1.2 - 0.1 * (a.Max - a.Min));
                        break;
                    case 3:
                        if (tower.Presets.Length > 0)
                            TowerLimiter.ApplyPreset(tower, m, tower.Presets[random.Next(tower.Presets.Length)]);
                        break;
                    case 4:
                        TowerLimiter.Stop(m);
                        break;
                }
                double dt = random.Next(10) == 0 ? dts[random.Next(dts.Length)] : 1 / 60.0;
                bool held = random.Next(50) == 0, near = random.Next(3) == 0;
                double[] before = (double[])m.Current.Clone();
                TowerLimiter.Step(tower, m, dt, held, near);
                for (int i = 0; i < n; i++)
                {
                    ActuatorSpec a = tower.Actuators[i];
                    if (!double.IsFinite(m.Current[i]) || m.Current[i] < a.Min || m.Current[i] > a.Max)
                        outOfRange++;
                    double limit = held || !(dt > 0) ? 0.0 : a.RateLimit(near) * Math.Min(dt, TowerLimiter.MaxStepS);
                    if (Math.Abs(m.Current[i] - before[i]) > limit + 1e-9)
                    {
                        if (jumps++ == 0 && first.Length == 0)
                            first = $"{a.Name} moved {m.Current[i] - before[i]:R} in {dt:R} s";
                    }
                }
                if (!tower.InterlocksAllow(m.Current))
                {
                    if (broken++ == 0 && first.Length == 0)
                        first = "rule broken at " + string.Join(",", m.Current);
                }
            }

            // Then stop, give fixed commands, and let it run to rest.
            TowerLimiter.Stop(m);
            for (int k = 0; k < n; k++)
            {
                if (random.Next(2) == 0)
                    continue;
                ActuatorSpec a = tower.Actuators[k];
                TowerLimiter.SetCommand(tower, m, k, a.Min + random.NextDouble() * (a.Max - a.Min));
            }
            double[] start = (double[])m.Current.Clone();
            double[] command = (double[])m.Command.Clone();
            bool settled = false;
            for (int step = 0; step < 60 * 600; step++)
            {
                double dt = random.Next(4) == 0 ? dts[random.Next(4)] : 1 / 60.0;
                TowerLimiter.Step(tower, m, dt);
                for (int i = 0; i < n; i++)
                {
                    double lo = Math.Min(start[i], command[i]), hi = Math.Max(start[i], command[i]);
                    if (m.Current[i] < lo - 1e-12 || m.Current[i] > hi + 1e-12)
                    {
                        if (passed++ == 0 && first.Length == 0)
                            first = $"{tower.Actuators[i].Name} at {m.Current[i]:R} left {start[i]:R} to {command[i]:R}";
                    }
                }
                if (!tower.InterlocksAllow(m.Current))
                    broken++;
                if (Settled(m))
                {
                    settled = true;
                    break;
                }
            }
            if (!settled)
                unsettled++;
        }
        Check(what + ": no random step breaks an interlock", broken == 0, $"{broken} {first}");
        Check(what + ": every value stays finite and in its range", outOfRange == 0, outOfRange.ToString());
        Check(what + ": no step moves an actuator further than its rate times the step", jumps == 0, $"{jumps} {first}");
        Check(what + ": a fixed command from rest is never passed", passed == 0, $"{passed} {first}");
        Check(what + ": a fixed command from rest always settles, on its command or waiting", unsettled == 0, unsettled.ToString());
    }

    // The mod's own declaration, whatever its numbers: from the rest pose, every preset and then every other preset
    // settles without breaking a rule.
    private static void LivePresets()
    {
        TowerSpec? tower = ParseOne(LiveLines(), "KSAStarship/" + TowerDeclarationFile.FileName, out _);
        if (tower == null)
        {
            Check("the live tower reads for the preset run", false);
            return;
        }
        int broken = 0, unsettled = 0;
        foreach (PresetSpec a in tower.Presets)
        {
            foreach (PresetSpec b in tower.Presets)
            {
                var m = new TowerMotion(tower.Actuators.Length);
                foreach (PresetSpec preset in new[] { a, b })
                {
                    TowerLimiter.ApplyPreset(tower, m, preset);
                    bool settled = false;
                    for (int i = 0; i < 60 * 600 && !settled; i++)
                    {
                        TowerLimiter.Step(tower, m, Dt);
                        if (!tower.InterlocksAllow(m.Current))
                            broken++;
                        settled = Settled(m);
                    }
                    if (!settled)
                        unsettled++;
                }
            }
        }
        Check("every pair of live presets runs without breaking a rule", broken == 0, broken.ToString());
        Check("every pair of live presets settles", unsettled == 0, unsettled.ToString());
    }

    // The fixture's rule with the guard declared first, so it steps before the actuator it blocks.
    private static TowerSpec GuardFirst()
    {
        string[] lines =
        [
            "format = 1",
            "[[tower]]", "part = \"G\"", "name = \"G\"",
            "[[actuator]]", "part = \"G\"", "name = \"QD\"", "subpart = \"S0\"", "kind = \"hinge\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "pivotX = 0", "pivotY = 0", "pivotZ = 0", "min = 0", "max = 80", "rate = 4", "accel = 4", "contactRate = 2",
            "[[actuator]]", "part = \"G\"", "name = \"CARRIAGE\"", "subpart = \"S1\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "min = -85", "max = 9", "rate = 2", "accel = 2", "contactRate = 1.2",
            "[[interlock]]", "part = \"G\"", "guard = \"QD\"", "guardClearMax = 5", "blocks = \"CARRIAGE\"", "from = -34.5", "to = -9.5",
            "[[preset]]", "part = \"G\"", "name = \"OUT\"", "values = \"QD=80;CARRIAGE=0\"",
            "[[preset]]", "part = \"G\"", "name = \"IN\"", "values = \"QD=0;CARRIAGE=-20\"",
            "[[preset]]", "part = \"G\"", "name = \"BOTH\"", "values = \"QD=80;CARRIAGE=-20\"",
        ];
        TowerSpec? tower = ParseOne(lines, "GuardFirst/" + TowerDeclarationFile.FileName, out List<string> notes);
        Check("the guard-first tower reads with its guard first", tower != null && notes.Count == 0 && tower.Actuators[0].Name == "QD" && tower.Interlocks.Length == 1,
            string.Join(" | ", notes));
        return tower!;
    }

    // A rule that is clear at the top of the guard's range, two rules on one actuator, and an arm that rides a guard.
    private static TowerSpec ClearMinTower()
    {
        string[] lines =
        [
            "format = 1",
            "[[tower]]", "part = \"M\"", "name = \"M\"",
            "[[actuator]]", "part = \"M\"", "name = \"LIFT\"", "subpart = \"S0\"", "kind = \"translate\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "min = -20", "max = 20", "rate = 3", "accel = 1.5",
            "[[actuator]]", "part = \"M\"", "name = \"DOOR\"", "subpart = \"S1\"", "kind = \"hinge\"", "axisX = 0", "axisY = 0", "axisZ = 1",
            "pivotX = 0", "pivotY = 0", "pivotZ = 0", "min = -90", "max = 0", "rate = 15", "accel = 30", "contactRate = 5",
            "[[actuator]]", "part = \"M\"", "name = \"ARM\"", "subpart = \"S2\"", "kind = \"hinge\"", "axisX = 1", "axisY = 0", "axisZ = 0",
            "pivotX = 0", "pivotY = 1", "pivotZ = 0", "rides = \"LIFT\"", "min = -45", "max = 45", "rate = 10", "accel = 5",
            "[[interlock]]", "part = \"M\"", "guard = \"DOOR\"", "guardClearMin = -10", "blocks = \"LIFT\"", "from = -5", "to = 5",
            "[[interlock]]", "part = \"M\"", "guard = \"ARM\"", "guardClearMax = 10", "blocks = \"LIFT\"", "from = 8", "to = 15",
            "[[preset]]", "part = \"M\"", "name = \"A\"", "values = \"LIFT=12;ARM=40;DOOR=-90\"",
            "[[preset]]", "part = \"M\"", "name = \"B\"", "values = \"LIFT=-12;ARM=0;DOOR=0\"",
        ];
        TowerSpec? tower = ParseOne(lines, "ClearMin/" + TowerDeclarationFile.FileName, out List<string> notes);
        Check("the guardClearMin tower reads", tower != null && notes.Count == 0 && tower.Interlocks.Length == 2 && !tower.Interlocks[0].ClearBelow,
            string.Join(" | ", notes));
        return tower!;
    }
}
