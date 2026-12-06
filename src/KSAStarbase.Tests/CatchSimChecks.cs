using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// T5 catch scenarios, T6 clamp and T7 seating, offline: the catch core against scripted ships and the contact model
// of CatchSim. Pass criteria (final.md 2.13, design.md 7.1): pad clearance >= 10 mm before CONTACT; both rail faces
// within R + 0.20 m and the arms below 1 deg/s when the pins arrive; |τ| <= τmax and |ω| <= ωmax; the expected
// states; no floor-guard hits in the nominal cases; aborts before the pins are within 1 m of the datum, arms opening.
// KSASTARBASE_CATCH_VERBOSE=1 prints one line per scenario.
internal static class CatchSimChecks
{
    private static readonly bool Verbose = Environment.GetEnvironmentVariable("KSASTARBASE_CATCH_VERBOSE") == "1";

    public static void Run()
    {
        if (Environment.GetEnvironmentVariable("KSASTARBASE_CATCH_TRACE") is { Length: > 0 } which)
        {
            CatchSim tr = which switch
            {
                "86x" => Decel(8.6, plan: false),
                "5x" => Decel(5.0, plan: false),
                "5p" => Decel(5.0),
                "c2" => new CatchSim(CatchSim.ConstSpeed(2.0)) { UsePlan = false },
                "tilt2" => Decel(1.2, axis: new TowerVec3(Math.Cos(0.0349), 0, -Math.Sin(0.0349)), pin: new TowerVec3(Math.Sin(0.0349), 0, Math.Cos(0.0349))),
                "lat16" => Decel(2.4, ez: 1.6),
                "drift" => new CatchSim(CatchSim.ConstDecel(2.4, out double rd)) { PlanUntil = rd, HullDriftMps = 0.01 },
                "gentle" => new CatchSim(CatchSim.ConstDecel(0.346, out double rg, 23.0 - 2.7)) { PlanUntil = rg }.AtCatchReady(),
                "hov30" => new CatchSim(CatchSim.ConstDecel(0.6, out double rh, 20.0)) { Heave = true, MassKg = 108e3, InertiaAcross = 108e3 * 50.0 * 50.0 / 12.0, ThrustShare = 1.0, Fps = 30.0, PlanUntil = rh },
                "tilt05" => Decel(1.2, axis: new TowerVec3(Math.Cos(0.00873), 0, -Math.Sin(0.00873)), pin: new TowerVec3(Math.Sin(0.00873), 0, Math.Cos(0.00873))),
                _ => Decel(2.4),
            };
            tr.Trace = true;
            tr.Run(60.0, holdS: 4.0);
            Say(which, tr);
            var mx = tr.PadTrace.OrderByDescending(p => Math.Max(p.F0, p.F1)).First();
            Console.WriteLine($"    peak at {mx.T:0.000}: {mx.F0 / 1000:0.0} / {mx.F1 / 1000:0.0}");
            foreach (var p in tr.PadTrace.Where(p => Math.Abs(p.T - mx.T) < 0.1))
                Console.WriteLine($"    pad t {p.T:0.00} F {p.F0 / 1000:0.0} / {p.F1 / 1000:0.0} kN d {p.D0 * 1e6:0.0} / {p.D1 * 1e6:0.0} um");
            return;
        }
        Profiles();
        Errors();
        Plans();
        FrameRates();
        Seating();
        Clamp();
        SeatedClamp();
        RockingFirstTouch();
        Machine();
        OffBox();
        ArmedContact();
        Slivers();
        Live();
    }

    /// <summary>
    /// The mod's own declaration (mod/KSAStarbaseTowers.toml as Bundle writes it, with the arm extent and the pins measured
    /// from the colliders): the nominal catches still catch. Its arm face ends at the catch beam's foot 7.5 m below the
    /// datum (the stabilizer pads stand 0.15 m behind the rail face, off its line), so a pin-line tilt of a degree is
    /// taken and one of 2 deg is not: 7.5 m of face leaning 2 deg is 0.26 m, past the pins' overlap of the rails.
    /// </summary>
    private static void Live()
    {
        var arms = new List<CatchArmsSpec>();
        var points = new List<CatchPointSpec>();
        var notes = new List<string>();
        CatchDeclarationFile.Parse(LiveLines(), "live", arms, points, notes);
        points.RemoveAll(p => p.PartId != "KSAStarship_Prefab_NoseA");     // the ship's (Super Heavy's is beside it)
        if (arms.Count != 1 || points.Count != 1)
        {
            Check("live: the mod's catch arms and catch point read", false, string.Join(" | ", notes));
            return;
        }
        CatchArmsSpec a = arms[0];
        CatchPointSpec p = points[0];
        CatchSim Live(double decel, double ez = 0, double tiltDeg = 0)
        {
            double r = tiltDeg * TowerKinematics.DegToRad;
            TowerVec3? pin = tiltDeg != 0 ? new TowerVec3(Math.Sin(r), 0, Math.Cos(r)) : null;
            TowerVec3? axis = tiltDeg != 0 ? new TowerVec3(Math.Cos(r), 0, -Math.Sin(r)) : null;
            ShipScript script = CatchSim.ConstDecel(decel, out double rest, 30.0, p.OffsetBelowPinsM, ez, 0, 0, axis, pin);
            return new CatchSim(script, a, p) { PlanUntil = rest };
        }
        Caught("live: decel 2.4 m/s²", Live(2.4).Run());
        Caught("live: decel 5 m/s²", Live(5.0).Run());
        Caught("live: lateral miss +1.6 m", Live(2.4, ez: 1.6).Run());
        Caught("live: lateral miss -1.6 m", Live(2.4, ez: -1.6).Run());
        CatchSim liveTilt = Live(1.2, tiltDeg: 0.5).Run();
        Caught("live: pin-line tilt 0.5 deg", liveTilt, nominal: false);
        Swung("live: pin-line tilt 0.5 deg", liveTilt);
        CatchSim liveTilt1 = Live(1.2, tiltDeg: 1.0).Run();
        Caught("live: pin-line tilt 1.0 deg", liveTilt1, nominal: false, railM: PinTilt1RailM);
        Swung("live: pin-line tilt 1.0 deg", liveTilt1);
        Check("live: the arm face ends at the catch beam (the stabilizer pads off the rail-face line)", Math.Abs(a.ArmBottomM + 7.5) < 1e-9, a.ArmBottomM.ToString());
        Aborted("live: pin-line tilt 2.0 deg", Live(1.2, tiltDeg: 2.0).Run(), "MISS THE RAILS");
    }

    private static void Say(string name, CatchSim s)
    {
        if (!Verbose)
            return;
        string states = string.Join(">", s.States.Select(x => x.S.ToString().Substring(0, 3) + "@" + x.T.ToString("0.0")));
        Console.WriteLine($"  {name}: {states} | minGap {s.MinGapBeforeContact * 1000:0.0} mm | rail@arr {s.RailGapAtArrival[0]:0.000}/{s.RailGapAtArrival[1]:0.000} | "
            + $"spd@arr {s.SpeedAtArrival[0]:0.00}/{s.SpeedAtArrival[1]:0.00} | tau {s.MaxTorqueShare:0.00} | w {s.MaxOmegaDeg:0.0} | guard {s.Core.GuardHits}@{s.GuardAt:0.00}/{s.GuardState} gapAt {s.MinGapAt:0.00}/{s.MinGapState} | "
            + $"contact {s.ContactAt:0.00} seated {s.SeatedAt:0.00} | pinsAtAbort {s.PinHeightAtAbort:0.00} | {s.Core.Machine.Reason} {s.Core.Machine.Alarm}");
    }

    private static bool Reached(CatchSim s, CatchState state) => s.States.Exists(x => x.S == state);

    /// <summary>
    /// The high rail's gap at a 1 deg pin-line tilt's arrival may be this, m: the floor about the swung pose is 0.200 m
    /// there (the check's 0.20 m held with nothing to spare), and on the 1:4 line the arm arrives 0.9 mm above it.
    /// </summary>
    private const double PinTilt1RailM = 0.205;

    /// <summary>A nominal catch: through CONTACT and SEATED into HOLD, clear of the hull, slow at arrival, within the motor's limits, no guard.</summary>
    private static void Caught(string name, CatchSim s, bool nominal = true, double minGapM = 0.010, double railM = 0.20)
    {
        Say(name, s);
        Check(name + ": caught (HOLD)", s.Core.State == CatchState.Hold && s.Core.Machine.Clamped && !Reached(s, CatchState.Abort),
            string.Join(">", s.States.Select(x => x.S)) + " " + s.Core.Machine.Reason);
        Check(name + ": pad clearance before CONTACT", s.MinGapBeforeContact >= minGapM, $"{s.MinGapBeforeContact * 1000:0.0} mm");
        double r = s.Point.BodyRadiusM;
        Check(name + $": rail faces within R + {railM:0.00#} m at pin arrival", s.RailGapAtArrival.All(g => g <= railM && g >= 0.0),
            $"{s.RailGapAtArrival[0]:0.0000} / {s.RailGapAtArrival[1]:0.0000} m");
        Check(name + ": arms below 1 deg/s at pin arrival", s.SpeedAtArrival.All(v => v <= 1.0), $"{s.SpeedAtArrival[0]:0.00} / {s.SpeedAtArrival[1]:0.00}");
        Check(name + ": torque and speed within the drive", s.MaxTorqueShare <= 1.0 + 1e-9 && s.MaxOmegaDeg <= s.Arms.Drive.CatchRateDeg * 1.001,
            $"{s.MaxTorqueShare:0.000} τmax, {s.MaxOmegaDeg:0.00} deg/s");
        if (nominal)
            Check(name + ": no floor guard", s.Core.GuardHits == 0, s.Core.GuardHits + " substeps");
        Check(name + ": the arms never opened after CONTACT", !s.OpenedAfterContact);
    }

    /// <summary>A pin-line tilt: the first pin landed, the hull swung about it clear of both pads, and the second landed.</summary>
    private static void Swung(string name, CatchSim s)
    {
        Check(name + ": the hull swung about the first pin and the second landed", double.IsFinite(s.SwingAt) && double.IsFinite(s.SwungAt) && !s.PadBlocked,
            $"swing {s.SwingAt:0.00} to {s.SwungAt:0.00}, blocked {s.PadBlocked}");
        Check(name + ": the pads clear of the hull through the swing", s.MinPadGapInSwing >= 0.010, $"{s.MinPadGapInSwing * 1000:0.0} mm");
        // Both pins must bear (2026-11-29: a cut with one pin bearing broke ships): with the strips, once both press their
        // strips (the lower one first, the swing then begun on its strip); without them, once both are on the rails.
        double both = s.Arms.Strips.Enabled ? s.BothStripsAt : s.SwungAt;
        Check(name + ": CONTACT only once both pins bear (both on their strips)", s.ContactAt >= both, $"contact {s.ContactAt:0.00}, both {both:0.00}, swung {s.SwungAt:0.00}");
    }

    /// <summary>An abort before the pins come within 1 m of the datum, the arms opened fully, then STANDBY.</summary>
    private static void Aborted(string name, CatchSim s, string? reason = null)
    {
        Say(name, s);
        Check(name + ": aborted", Reached(s, CatchState.Abort) && double.IsNaN(s.ContactAt), string.Join(">", s.States.Select(x => x.S)));
        Check(name + ": before the pins are within 1 m", !(s.PinHeightAtAbort < 1.0), $"{s.PinHeightAtAbort:0.00} m");
        if (reason != null)
            Check(name + ": for " + reason, s.States.Count > 0 && (s.Core.Machine.Reason.Contains(reason, StringComparison.Ordinal)), s.Core.Machine.Reason);
        Check(name + ": the arms opened fully, then STANDBY", s.Core.State == CatchState.Standby && s.Value(0) >= -0.5 && s.Value(1) >= -0.5,
            $"{s.Core.State} {s.Value(0):0.00} / {s.Value(1):0.00}");
    }

    /// <summary>The pin line rolled <paramref name="deg"/> about the vertical, toward +Y (the arms' tips) at its +Z end.</summary>
    private static TowerVec3 RolledPin(double deg) => new(0.0, Math.Sin(deg * TowerKinematics.DegToRad), Math.Cos(deg * TowerKinematics.DegToRad));

    private static CatchSim Decel(double a, double offset = 3.0, double ez = 0, double ey = 0, double drift = 0, bool plan = true, TowerVec3? axis = null, TowerVec3? pin = null)
    {
        ShipScript script = CatchSim.ConstDecel(a, out double rest, 30.0, offset, ez, ey, drift, axis, pin);
        return new CatchSim(script, offset) { UsePlan = plan, PlanUntil = rest };
    }

    private static void Profiles()
    {
        // Constant deceleration to rest at pins + 0.3 m, then a 0.3 m/s creep: 1.2, 2.4, 5 catch, and 8.6 with the plan
        // (the 8.6 m standoff and the 1:4 line close the arms sooner than the y = x line from 10.5 m, which aborted it);
        // 8.6 extrapolated still aborts with offset 3, the filtered deceleration lagging so the pins look to land sooner.
        foreach (double a in new[] { 1.2, 2.4, 5.0, 8.6 })
        {
            Caught($"decel {a} m/s², plan", Decel(a).Run());
            if (a < 8.0)
                Caught($"decel {a} m/s², extrapolated", Decel(a, plan: false).Run());
        }
        Aborted("decel 8.6 m/s², extrapolated", Decel(8.6, plan: false).Run(), "TIME BUDGET");
        Caught("decel 8.6 m/s², offset 10", Decel(8.6, offset: 10.0).Run());

        // Constant arrivals: 2 and 4 m/s catch (4 aborted on the time budget with the y = x line from 10.5 m), 6 m/s aborts on it.
        Caught("constant 2 m/s", new CatchSim(CatchSim.ConstSpeed(2.0)) { UsePlan = false }.Run());
        Caught("constant 4 m/s", new CatchSim(CatchSim.ConstSpeed(4.0)) { UsePlan = false }.Run());
        // 6 m/s all the way down: waved off on the time budget while the arms closed by height; on the time to go they are on
        // her in time (2026-11-29), and what she meets the strips at is her flight computer's matter.
        Caught("constant 6 m/s", new CatchSim(CatchSim.ConstSpeed(6.0)) { UsePlan = false }.Run(), nominal: false);

        // The prototype's gentle profile: 4 m/s to 0.3 m/s over the last 23 m (about 0.35 m/s²), armed from CATCH-READY.
        Caught("gentle 4 m/s from CATCH-READY", new CatchSim(CatchSim.ConstDecel(0.346, out double rest, 23.0 - 2.7)) { PlanUntil = rest }.AtCatchReady().Run(60.0));

        // Near hover with the catch point 1 m above the datum for 10 s, then the creep down.
        Caught("near hover at dz 1 for 10 s", new CatchSim(CatchSim.Hover(1.0, 10.0)) { UsePlan = false }.Run(70.0));
    }

    private static void Errors()
    {
        // Lateral misses: 0.0, ±1.0 and ±1.6 m catch, and (changed deliberately 2026-11-29: the pair swings toward an off-axis
        // ship, PairChecks) ±2.5 m catch too, where the old arms ran out of reach on their -8 deg stops. A ship 4.3 m across with
        // her pin line rolled 8 deg against the swing is out of the pins' reach of the turned rails (her roll to them 19 deg).
        foreach (double e in new[] { 1.0, -1.0, 1.6, -1.6, 2.5, -2.5 })
            Caught($"lateral miss {e:+0.0;-0.0} m", Decel(2.4, ez: e).Run(), nominal: true);
        Aborted("lateral miss +4.3 m rolled 8 deg against the swing", Decel(2.4, ez: 4.3, pin: RolledPin(8.0)).Run(), "ROLL");
        Aborted("4 m out along the arms, outside the capture box", Decel(2.4, ey: 4.0).Run(), "OUTSIDE THE CAPTURE BOX");
        Caught("lateral drift 0.05 m/s", Decel(2.4, ez: -0.5, drift: 0.05).Run());

        // Along the arm: ±0.8 m catches (the pad stays the first surface), 1.2 m aborts.
        Caught("along-arm miss +0.7 m", Decel(2.4, ey: 0.7).Run());
        Caught("along-arm miss -0.7 m", Decel(2.4, ey: -0.7).Run());
        Aborted("along-arm miss +1.2 m", Decel(2.4, ey: 1.2).Run(), "ALONG-ARM");

        // Roll of the pin line about the axis: 5 deg catches, 15 deg aborts.
        Caught("roll 5 deg", Decel(2.4, pin: Rot(5.0)).Run());
        Aborted("roll 15 deg", Decel(2.4, pin: Rot(15.0)).Run(), "ROLL");

        // Axis tilt across the pin line 2 deg catches; 6 deg aborts.
        double s2 = Math.Sin(2.0 * TowerKinematics.DegToRad), c2 = Math.Cos(2.0 * TowerKinematics.DegToRad);
        Caught("axis tilt 2 deg along the arm", Decel(2.4, axis: new TowerVec3(c2, s2, 0)).Run());
        // 6 deg aborts on the tilt, from dz 20 and from dz 30. From dz 30 its axis meets the datum 3.2 m out along the
        // arms, but its catch point is over the target, so ARMED does not wave it off (D1): the capture, under way, aborts it on the tilt.
        double s6 = Math.Sin(6.0 * TowerKinematics.DegToRad), c6 = Math.Cos(6.0 * TowerKinematics.DegToRad);
        Aborted("axis tilt 6 deg from dz 20", new CatchSim(CatchSim.ConstDecel(2.4, out double r6, 20.0, axis: new TowerVec3(c6, s6, 0))) { PlanUntil = r6 }.Run(), "AXIS TILT");
        Aborted("axis tilt 6 deg from dz 30", Decel(2.4, axis: new TowerVec3(c6, s6, 0)).Run(), "AXIS TILT");

        // Noise of 1 and 2 cm on the measured catch point. The game's state is exact; this is margin. The clamp needs
        // sub-millimetre poses, so a noisy hull is only taken to SEATED (and, at 2 cm, only kept off the hull).
        CatchSim n1 = new CatchSim(CatchSim.ConstDecel(2.4, out double r1), seed: 3) { NoiseM = 0.01, PlanUntil = r1 }.Run(20.0);
        Say("noise 1 cm", n1);
        Check("noise 1 cm: seated, clear of the hull before CONTACT", n1.Core.Machine.Seated && n1.MinGapBeforeContact >= 0.010, $"{n1.MinGapBeforeContact * 1000:0.0} mm");
        CatchSim n2 = new CatchSim(CatchSim.ConstDecel(2.4, out double r2), seed: 4) { NoiseM = 0.02, PlanUntil = r2 }.Run(20.0);
        Say("noise 2 cm", n2);
        Check("noise 2 cm: never touches the hull before CONTACT", n2.MinGapBeforeContact > 0.0, $"{n2.MinGapBeforeContact * 1000:0.0} mm");

        // Inertia ±30 % against the gains tuned for the nominal arm.
        (CatchArmsSpec arms, CatchPointSpec point) = CatchSim.Specs();
        foreach (double k in new[] { 0.7, 1.3 })
        {
            CatchArmsSpec changed = arms with { Drive = arms.Drive with { Inertia = arms.Drive.Inertia * k } };
            // The core's gains stay the nominal ones: the plant is the one that changes.
            var sim = new CatchSim(CatchSim.ConstDecel(2.4, out double rr), arms, point) { PlanUntil = rr };
            for (int i = 0; i < 2; i++)
                ReplacePlant(sim.Core, i, changed.Drive);
            Caught($"arm inertia x{k}", sim.Run(), nominal: false);
        }
    }

    private static void ReplacePlant(CatchCore core, int i, ArmDriveSpec drive)
    {
        core.Plants[i] = new ArmPlant(drive, -Math.PI, Math.PI);
    }

    private static TowerVec3 Rot(double deg)
    {
        double r = deg * TowerKinematics.DegToRad;
        return new TowerVec3(0, Math.Sin(r), Math.Cos(r));
    }

    private static void Plans()
    {
        CatchSim Make(Action<CatchSim> set, double a = 2.4)
        {
            var s = new CatchSim(CatchSim.ConstDecel(a, out double rest)) { PlanUntil = rest };
            set(s);
            return s;
        }
        Caught("plan switches every 0.1 s with ±0.2 m jumps", Make(s => s.PlanSwitch = true).Run());
        Caught("plan biased 1 m", Make(s => s.PlanBiasM = 0.7).Run());
        Caught("plan ends 1 s early", Make(s => s.PlanEndsEarlyS = 1.0).Run());
        Caught("stale plan (none published)", Make(s => s.Stale = true).Run());
        Caught("plan for another site", Make(s => s.PlanForHere = false).Run());
        Caught("feed-forward off", Make(s => s.Feed = FeedMode.Off).Run(), nominal: false);
        Caught("decel 5 m/s², plan switches", Make(s => s.PlanSwitch = true, 5.0).Run());
    }

    private static void FrameRates()
    {
        foreach (double fps in new[] { 30.0, 144.0 })
            Caught($"decel 5 m/s² at {fps} fps", new CatchSim(CatchSim.ConstDecel(5.0, out double rest)) { Fps = fps, PlanUntil = rest }.Run());
        Caught("decel 2.4 m/s², ±30 % frame jitter", new CatchSim(CatchSim.ConstDecel(2.4, out double r2), seed: 9) { Jitter = 0.3, PlanUntil = r2 }.Run());
        Caught("one frame's pose held", new CatchSim(CatchSim.ConstDecel(2.4, out double r3)) { SkipPoseAt = 9.0, PlanUntil = r3 }.Run());
        Aborted("a long frame while the arms close", new CatchSim(CatchSim.ConstDecel(1.2, out double r4)) { LongFrameAt = 4.5, PlanUntil = r4 }.Run(), "LONG FRAME");
    }

    private static void Seating()
    {
        // The engine is cut at CONTACT (Held), which the strips give 0.4 m above the rails: this scripted ship comes on down
        // at its own pace, so SEATED is held to within 0.3 s of the pins landing (the heave in StripSpringChecks takes the
        // spring, the cut and the fade together).
        CatchSim cut = Decel(2.4).Run();
        Check("T7: SEATED within 0.3 s of the pins landing, after the cut", cut.SeatedAt - cut.LandedAt <= 0.3 + 1e-9 && cut.SeatedAt > cut.HeldAt
            && cut.HeldAt < cut.LandedAt, $"{cut.SeatedAt - cut.LandedAt:0.000} s after landing, held {cut.HeldAt:0.000} landed {cut.LandedAt:0.000}");
        Check("T7: Held is reported at CONTACT", Math.Abs(cut.HeldAt - cut.ContactAt) < 1e-9);

        // Thrust at the ship's weight, never cut: CONTACT and no SEATED.
        CatchSim lit = new CatchSim(CatchSim.ConstDecel(2.4, out double r1)) { CutOnHeld = false, PlanUntil = r1 }.Run(30.0);
        Check("T7: thrust at the weight gives CONTACT but no SEATED", !double.IsNaN(lit.ContactAt) && double.IsNaN(lit.SeatedAt) && lit.Core.State == CatchState.Close,
            lit.Core.State + " " + lit.Core.Machine.Reason);

        // No sensor: the geometric fallbacks.
        CatchSim blind = new CatchSim(CatchSim.ConstDecel(2.4, out double r2)) { Sensor = false, PlanUntil = r2 }.Run();
        Caught("no sensor (geometric fallbacks)", blind);

        // A pin-line tilt (one pin lower): the lower pin lands, the hull swings about it with no pad in the way, and
        // the other lands. The floor stops dead when it does, which the floor guard may take a few substeps over (so
        // these are not held to the nominal no-guard rule). 2 deg leans the hull 0.26 m across the 7.5 m arm face, more
        // than the pin's 0.156 m overlap of the rail, so the catch aborts before the pins arrive.
        foreach (double deg in new[] { 0.5, 1.0, 2.0 })
        {
            double r = deg * TowerKinematics.DegToRad;
            var pin = new TowerVec3(Math.Sin(r), 0, Math.Cos(r));
            var axis = new TowerVec3(Math.Cos(r), 0, -Math.Sin(r));
            CatchSim tilt = Decel(1.2, axis: axis, pin: pin).Run();
            if (deg < 2.0)
            {
                Caught($"pin-line tilt {deg} deg", tilt, nominal: false, railM: deg > 0.9 ? PinTilt1RailM : 0.20);
                Swung($"pin-line tilt {deg} deg", tilt);
            }
            else
                Aborted($"pin-line tilt {deg} deg", tilt, "MISS THE RAILS");
        }

        // A sensor that reads ON but never sees a force: CONTACT and SEATED from the geometry, with an alarm, rather
        // than waiting in CLOSE for ever with no Held to the ship.
        CatchSim dead = new CatchSim(CatchSim.ConstDecel(2.4, out double r3)) { DeadSensor = true, PlanUntil = r3 }.Run();
        Caught("a blind sensor (ON, no force)", dead);
        Check("a blind sensor: noticed and said", dead.Core.SensorBlind && dead.Core.SensorAlarm.Length > 0 && dead.ContactAt - dead.LandedAt < 1.0,
            $"contact {dead.ContactAt - dead.LandedAt:0.00} s after the pins landed");
    }

    private static void Clamp()
    {
        // T6: from the seated catch, the clamp's force: peak during the approach <= 1.5 F_cmd, mean within ±10 % by 3 s, δ inside its caps.
        foreach ((string name, Action<CatchSim> set) in new (string, Action<CatchSim>)[]
        {
            ("nominal", _ => { }),
            ("contact count flips 1x/2x every 0.5 s", s => s.ContactFlipS = 0.5),
            ("30 fps", s => s.Fps = 30.0),
            ("hull drift 1 cm/s once held", s => s.HullDriftMps = 0.01),
            ("hull drift 1 cm/s once held, no mid-step prediction", s => { s.HullDriftMps = 0.01; s.Core.PredictPose = false; }),
            ("no pose quantum", s => s.PoseQuantumM = 0.0),
        })
        {
            CatchSim s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest)) { PlanUntil = rest };
            set(s);
            s.Run(60.0, holdS: s.ContactFlipS > 0 ? 12.0 : 4.0);
            Say("clamp " + name, s);
            double fcmd = s.ClampN;
            var trace = s.PadTrace;
            double clampFrom = s.States.Find(x => x.S == CatchState.Hold).T;
            var tail = trace.Where(p => p.T >= clampFrom - 0.0 && p.T <= clampFrom + 3.0).ToList();
            var late = trace.Where(p => p.T > trace.Last().T - (s.ContactFlipS > 0 ? 6.0 : 1.0)).ToList();
            double mean0 = late.Count > 0 ? late.Average(p => p.F0) : double.NaN, mean1 = late.Count > 0 ? late.Average(p => p.F1) : double.NaN;
            bool held = s.Core.State == CatchState.Hold && s.Core.Machine.Clamped;
            Check($"T6 {name}: clamped and holding", held, s.Core.State + " " + s.Core.Machine.Reason);
            if (s.Core.PredictPose)
                Check($"T6 {name}: peak pad force <= 1.5 F_cmd", s.PeakPadForce <= 1.5 * fcmd * (s.ContactFlipS > 0 ? 2.0 : 1.0), $"{s.PeakPadForce / 1000:0.0} kN");
            bool within = Math.Abs(mean0 - fcmd) <= 0.1 * fcmd && Math.Abs(mean1 - fcmd) <= 0.1 * fcmd;
            if (s.Core.PredictPose)
                Check($"T6 {name}: mean clamp within ±10 % at the end", within, $"{mean0 / 1000:0.0} / {mean1 / 1000:0.0} kN");
            else
                Check($"T6 {name}: is off by more than 10 % (why the pose is predicted)", !within, $"{mean0 / 1000:0.0} / {mean1 / 1000:0.0} kN");
            Check($"T6 {name}: δ inside its caps", trace.All(p => p.D0 >= 0 && p.D0 <= s.Arms.Clamp.MaxDeltaM + 1e-12 && p.D1 >= 0 && p.D1 <= s.Arms.Clamp.MaxDeltaM + 1e-12));
        }

        // The regression that documents why the torque is not closed straight through the contact: a torque-driven arm
        // against the solver's spring, read one frame late, runs away at 30 fps (and at 60 fps with two contacts).
        Check("T6: a torque loop closed through the contact goes unstable at 30 fps", TorqueThroughContactDiverges(30.0, 1.0));
        Check("T6: ... and at 60 fps with two contacts", TorqueThroughContactDiverges(60.0, 2.0));
    }

    /// <summary>
    /// T6 against the 20:50 catches of 2026-11-29. p5: seated, Held and the engine cut, the ship rocked on her pins (0-3 deg,
    /// 0.4 m/s) for 75 s in CLAMP with both pads off her (the approach waited for a hull still to 2 mm/s that only the pads
    /// could still) until she broke up. p3 and p6: one pad found the hull short of the other's, the approach ended for both
    /// on its push, the other pad never reached her (the trim reaches 0.25 mm) and CLAMP never settled into HOLD.
    /// </summary>
    private static void SeatedClamp()
    {
        CatchSim Seated(Action<CatchSim> set)
        {
            var s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest)) { PlanUntil = rest };
            set(s);
            // Held on past a whole free swing of hers, so the last one is judged.
            return s.Run(120.0, holdS: 15.0);
        }
        (double Mean0, double Mean1) LateMeans(CatchSim s)
        {
            var late = s.PadTrace.Where(p => p.T > s.Time - 1.0).ToList();
            return late.Count == 0 ? (double.NaN, double.NaN) : (late.Average(p => p.F0), late.Average(p => p.F1));
        }
        void Clamped(string name, CatchSim s)
        {
            Say("seated " + name, s);
            double fcmd = s.ClampN;
            double holdAt = s.States.Exists(x => x.S == CatchState.Hold) ? s.States.Find(x => x.S == CatchState.Hold).T : double.NaN;
            // The approach closes the last of the gap, and any of the hull short of her declared radius, at its slow 1 mm/s.
            double within = 15.0 + Math.Max(0.0, -Math.Min(s.PadHullOffsetM[0], s.PadHullOffsetM[1])) / CatchCore.ApproachSlowMps;
            Check($"T6 {name}: clamped and holding within {within:0} s of SEATED", s.Core.State == CatchState.Hold && s.Core.Machine.Clamped && holdAt - s.SeatedAt <= within,
                $"{s.Core.State} {s.Core.Machine.Reason}, HOLD {holdAt - s.SeatedAt:0.0} s after SEATED, peak pad {s.PeakPadForce / 1000:0} kN");
            (double m0, double m1) = LateMeans(s);
            if (Verbose)
                Console.WriteLine($"    HOLD {holdAt - s.SeatedAt:0.0} s after SEATED, peak pad {s.PeakPadForce / 1000:0} kN at {s.PadTrace.OrderByDescending(p => Math.Max(p.F0, p.F1)).First().T - s.SeatedAt:0.00} s, late pads {m0 / 1000:0.0} / {m1 / 1000:0.0} kN, swing {s.RockRangeDeg:0.000} deg");
            Check($"T6 {name}: both pads on the hull at the command (±10 %)", Math.Abs(m0 - fcmd) <= 0.1 * fcmd && Math.Abs(m1 - fcmd) <= 0.1 * fcmd,
                $"{m0 / 1000:0.0} / {m1 / 1000:0.0} kN");
        }

        // p5: rocking 1.6 deg on her pins once seated (a 10.8 s swing for this hull), the pads' friction μ 0.5.
        CatchSim rock = Seated(s => { s.RockDeg = 1.6; s.PadFriction = 0.5; });
        Clamped("rocking 1.6 deg on her pins once seated", rock);
        // Still by the core's own rule: what she still swings over her last free period, at the pads, under HullStillMps
        // (held by friction near its limit she may creep as the pad force wavers by a pose quantum).
        Check("T6 rocking 1.6 deg: the pads on her still her (her last free period's swing, at the pads, under the core's still)",
            rock.RockPadMps < CatchCore.HullStillMps, $"{rock.RockRangeDeg:0.000000} deg = {rock.RockPadMps * 1000:0.000} mm/s, {rock.RockTiltDeg:0.00} deg over");
        CatchSim slick = Seated(s => s.RockDeg = 1.6);
        Check("T6 rocking 1.6 deg: ... which is the pads' friction (frictionless pads push through her axis and leave her swinging)",
            slick.RockRangeDeg > 2.0, $"{slick.RockRangeDeg:0.00} deg");

        // p3/p6: the hull 3 mm short of her declared radius at the port pad and 3 mm proud of it at the starboard; 10 mm
        // short at one and on it at the other; and both with the rocking.
        Clamped("hull 3 mm short at the port pad, 3 mm proud at the starboard", Seated(s => { s.PadHullOffsetM[0] = -0.003; s.PadHullOffsetM[1] = 0.003; }));
        Clamped("hull 10 mm short at the starboard pad", Seated(s => s.PadHullOffsetM[1] = -0.010));
        Clamped("hull 3 mm short / 3 mm proud, rocking 1.6 deg", Seated(s => { s.PadHullOffsetM[0] = -0.003; s.PadHullOffsetM[1] = 0.003; s.RockDeg = 1.6; s.PadFriction = 0.5; }));

        // A pad the sensor does not see (its contact filed under other): the approach stops at that side's first touch,
        // goes no deeper, and the trim keeps its cap (twice the command), rather than posing on into her.
        CatchSim unseen = Seated(s => s.StbdPadUnseen = true);
        Say("seated, the starboard pad unseen", unseen);
        if (Verbose)
            Console.WriteLine($"    peak stbd {unseen.PeakSeatedPadN[1] / 1000:0} kN, last {unseen.LastPadForce[1] / 1000:0} kN, gap {unseen.Core.Arms[1].GapM * 1000:0.00} mm");
        Check("T6 the starboard pad unseen: it pushes no more than the trim's cap, twice the command (+10 %), to the end",
            unseen.PeakSeatedPadN[1] <= 2.2 * unseen.ClampN && unseen.LastPadForce[1] <= 2.2 * unseen.ClampN,
            $"peak {unseen.PeakSeatedPadN[1] / 1000:0} kN, last {unseen.LastPadForce[1] / 1000:0} kN, gap {unseen.Core.Arms[1].GapM * 1000:0.00} mm, {unseen.Core.State} {unseen.Core.Machine.Reason}");
        Check("T6 the starboard pad unseen: the port pad still on the hull at the command (±10 %)",
            Math.Abs(LateMeans(unseen).Mean0 - unseen.ClampN) <= 0.1 * unseen.ClampN, $"{LateMeans(unseen).Mean0 / 1000:0.0} kN");

        // p5 swung 3 deg: the pads close on a hull swinging nearly twice as fast as at 1.6 deg, and stop her with no more
        // than the clamp's own rating at a pad, over the friction a pad may have.
        foreach (double mu in new[] { 0.5, 0.1, 0.05, 0.02 })
        {
            CatchSim big = Seated(s => { s.RockDeg = 3.0; s.PadFriction = mu; });
            Clamped($"rocking 3 deg on her pins once seated, μ {mu}", big);
            Check($"T6 rocking 3 deg, μ {mu}: no pad past the clamp's rating ({big.Core.Spec.Clamp.MaxN / 1000:0} kN) once seated",
                big.PeakSeatedN <= big.Core.Spec.Clamp.MaxN, $"{big.PeakSeatedN / 1000:0} kN");
            // Friction enough to stop her within the run stills her; less leaves her swinging between pads that keep to the
            // command (the clamp squeezes across her, so only the pads' friction turns her).
            if (mu >= 0.5)
                Check($"T6 rocking 3 deg, μ {mu}: the pads on her still her", big.RockPadMps < CatchCore.HullStillMps,
                    $"{big.RockRangeDeg:0.000000} deg = {big.RockPadMps * 1000:0.000} mm/s, {big.RockTiltDeg:0.00} deg over");
        }
    }

    /// <summary>
    /// The arms3 p3 seat of 2026-11-29 (23:45, profile 3): seated 4.2 deg over, the 107 t ship rocked on her pins (4.2 to
    /// 0.2 deg and over to 3.1, about an 11 s swing) while the pads closed in CLAMP, and at their first touch the pads read
    /// 157 / 164 kN against the 100 kN command and she broke up. Replayed at 30 and 60 fps, the hull short and proud at a
    /// pad as a faceted collider leaves her: each pad's first touch (its push over the half second from its first contact)
    /// stays near the command, the clamp still settles into HOLD in about today's time, and the pads hold at the command.
    /// </summary>
    private static void RockingFirstTouch()
    {
        CatchSim Rock(double fps, double rockDeg, double mu, double shortM, double proudM)
        {
            var s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest))
            {
                PlanUntil = rest, Fps = fps, MassKg = 107e3, InertiaAcross = 107e3 * 50.0 * 50.0 / 12.0, RockDeg = rockDeg, PadFriction = mu,
            };
            s.PadHullOffsetM[0] = -shortM;
            s.PadHullOffsetM[1] = proudM;
            return s.Run(120.0, holdS: 15.0);
        }
        double FirstTouchN(CatchSim s, int i)
        {
            var touched = s.PadTrace.Where(p => p.T >= s.SeatedAt && (i == 0 ? p.F0 : p.F1) > 0.0).ToList();
            if (touched.Count == 0)
                return double.NaN;
            double t0 = touched[0].T;
            return touched.Where(p => p.T <= t0 + 0.5).Max(p => i == 0 ? p.F0 : p.F1);
        }
        foreach ((double fps, double rock, double mu, double shortM, double proudM) in new[]
        {
            (60.0, 4.2, 0.5, 0.0, 0.0), (30.0, 4.2, 0.5, 0.0, 0.0), (60.0, 4.2, 0.1, 0.004, 0.0), (60.0, 4.2, 0.5, 0.0, 0.0015), (30.0, 2.0, 0.5, 0.004, 0.0015),
        })
        {
            string name = $"rocking {rock} deg at {fps:0} fps, μ {mu}, the port pad's hull {shortM * 1000:0.#} mm short, the starboard's {proudM * 1000:0.#} mm proud";
            CatchSim s = Rock(fps, rock, mu, shortM, proudM);
            Say("p3 " + name, s);
            double holdAt = s.States.Exists(x => x.S == CatchState.Hold) ? s.States.Find(x => x.S == CatchState.Hold).T : double.NaN;
            double f0 = FirstTouchN(s, 0), f1 = FirstTouchN(s, 1), fcmd = s.ClampN;
            if (Verbose)
                Console.WriteLine($"    first touch {f0 / 1000:0.0} / {f1 / 1000:0.0} kN, peak seated {s.PeakSeatedN / 1000:0} kN, HOLD {holdAt - s.SeatedAt:0.0} s after SEATED, swing {s.RockRangeDeg:0.00} deg");
            Check($"T6 p3 {name}: each pad's first touch near the command (<= 1.2 F_cmd)", f0 <= 1.2 * fcmd && f1 <= 1.2 * fcmd,
                $"{f0 / 1000:0.0} / {f1 / 1000:0.0} kN against {fcmd / 1000:0} kN");
            Check($"T6 p3 {name}: clamped and holding within 15 s of SEATED", s.Core.State == CatchState.Hold && s.Core.Machine.Clamped && holdAt - s.SeatedAt <= 15.0,
                $"{s.Core.State} {s.Core.Machine.Reason}, HOLD {holdAt - s.SeatedAt:0.0} s after SEATED");
            Check($"T6 p3 {name}: no pad past 1.2 F_cmd once seated", s.PeakSeatedN <= 1.2 * fcmd, $"{s.PeakSeatedN / 1000:0} kN");
        }
    }

    // J θ'' = τ - b θ' - L F(θ), F = k max(0, L θ) read one frame late, τ = L F_cmd: does the interference grow past 10 cm?
    private static bool TorqueThroughContactDiverges(double fps, double contacts)
    {
        ArmDriveSpec d = ArmDriveSpec.Default;
        const double L = 21.5, fcmd = 100e3;
        double k = 44e3 * Math.Pow(2.0 * Math.PI * 30.0, 2) * contacts;
        double theta = 0.0, omega = 0.0, fRead = 0.0, dt = 1.0 / fps;
        for (int frame = 0; frame < (int)(20.0 * fps); frame++)
        {
            int n = (int)Math.Ceiling(dt * 240.0);
            double h = dt / n;
            for (int i = 0; i < n; i++)
            {
                double tau = L * fcmd - L * fRead;
                omega += h * (tau - d.Damping * omega) / d.Inertia;
                theta += h * omega;
            }
            fRead = k * Math.Max(0.0, L * theta);
            if (Math.Abs(L * theta) > 0.1)
                return true;
        }
        return false;
    }

    /// <summary>
    /// S1: a ship outside the capture box whose hull passes the armed tower, from dz 60 down to dz 10 (its hull alongside
    /// the arms from dz 35), 3 to 6 m off to the side. The arms open ahead of it to clear its flaps (R + flapReach + 1 m
    /// off its axis), it is waved off as its hull comes alongside, the abort opens them fully, and no pad or arm face
    /// ever meets the hull or comes inside the flaps' reach. A ship first seen close above the arms needs the time to open
    /// for it: 6 m off the 8.6 m standoff is 6 m to open, 2.4 s at 5 m/s, so that one starts with its base 12 m above the
    /// band (dz 46; dz 40 was enough for the 10.5 m standoff's 4 m).
    /// </summary>
    private static void OffBox()
    {
        foreach ((double ez, double ey, double speed, double startDz) in new (double, double, double, double)[]
        {
            (6.0, 0.0, 5.0, 60.0), (-6.0, 0.0, 5.0, 60.0), (6.0, 0.0, 10.0, 60.0), (3.0, 4.0, 5.0, 60.0), (-3.0, -4.0, 8.0, 60.0),
            (-4.5, -4.0, 5.0, 60.0), (5.5, 2.0, 10.0, 60.0), (4.0, 3.5, 3.0, 60.0), (6.0, 0.0, 5.0, 46.0), (-5.0, 3.5, 5.0, 40.0),
            // Fast, as the 2026-11-29 hulls reached the arms (27 m/s), 6 to 8.5 m off: 6-8.5 m to open, 2.4-3 s, where a
            // lead capped at 50 m gave 1.9 s and the arm face came 0.2-0.6 m inside the flaps' reach at 7.5-8 m off.
            (5.5, 0.0, 27.0, 200.0), (6.5, 0.0, 27.0, 200.0), (-7.5, 0.0, 27.0, 200.0), (8.0, 0.0, 27.0, 200.0), (8.5, 0.0, 20.0, 200.0),
            (-7.5, 0.0, 15.0, 200.0), (7.0, 2.0, 30.0, 200.0),
        })
        {
            string name = $"S1 off-box ship Ez {ez:+0.0;-0.0} Ey {ey:+0.0;-0.0} at {speed} m/s from dz {startDz}";
            double tStop = (startDz - 10.0) / speed;
            ShipScript script = t =>
            {
                double tt = Math.Min(t, tStop);
                return (new TowerVec3(CatchSim.DatumX + startDz - speed * tt, CatchSim.TargetY + ey, ez), new TowerVec3(t < tStop ? -speed : 0.0, 0, 0), CatchSim.Up, CatchSim.PinZ);
            };
            var s = new CatchSim(script) { UsePlan = false, StopWhenReleased = true };
            double minHull = double.PositiveInfinity, minFlaps = double.PositiveInfinity, minPad = double.PositiveInfinity;
            bool heldOpen = false, wavedOff = false;
            double abortDz = double.NaN;
            s.Run(tStop + 8.0, commands: sim =>
            {
                CatchSimShip(sim, out ShipAxis ax);
                CatchPointSpec p = sim.Point;
                double dz = ax.C.X - CatchSim.DatumX;
                heldOpen |= sim.Core.HoldingOpen && sim.Core.State == CatchState.Armed;
                if (sim.Core.State == CatchState.Abort && double.IsNaN(abortDz))
                    abortDz = dz;
                wavedOff |= sim.Core.ReportAt(sim.Time) == CatchReport.WaveOff;
                bool alongside = dz - p.HullBelowM < sim.Arms.ArmTopM && dz + p.HullAboveM > sim.Arms.ArmBottomM;
                for (int i = 0; i < 2; i++)
                {
                    ArmFrame f = i == 0 ? sim.Port : sim.Stbd;
                    double phi = f.PhiOfValue(sim.Value(i));
                    // The hull is finite: the axis line of a ship 6 m off runs 2.6 m from the 8.6 m standoff's pad, 60 m above its base.
                    if (CatchSim.HullSpans(ax, f.PadCentre(phi), p))
                        minPad = Math.Min(minPad, f.PadGap(phi, ax, p.BodyRadiusM));
                    if (!alongside)
                        continue;
                    double face = Math.Min(f.PadDistance(phi, ax.At(f.PadX)), Math.Min(f.RailDistance(phi, ax.At(f.TopX)), f.RailDistance(phi, ax.At(f.BottomX))));
                    minHull = Math.Min(minHull, face - p.BodyRadiusM);
                    minFlaps = Math.Min(minFlaps, face - p.BodyRadiusM - p.FlapReachM);
                }
                return default;
            });
            if (Verbose)
                Console.WriteLine($"  {name}: {string.Join(">", s.States.Select(x => x.S.ToString().Substring(0, 3) + "@" + x.T.ToString("0.0")))} | abort dz {abortDz:0.0} | "
                    + $"min hull {minHull:0.00} flaps {minFlaps:0.00} pad {minPad:0.00} | {s.Core.Machine.Reason} | arms {s.Value(0):0.0}/{s.Value(1):0.0}");
            Check(name + ": never meets a pad", minPad > 0.0 && s.PeakPadForce == 0.0 && double.IsNaN(s.ContactAt), $"{minPad:0.00} m");
            Check(name + ": no arm face inside the flaps' reach while the hull is alongside", minFlaps >= 0.0, $"{minFlaps:0.00} m past the flaps, {minHull:0.00} m off the hull");
            // Beside the target (no along-arm offset) the standoff leaves less than the flaps' reach: the arms open for it.
            if (Math.Abs(ey) < 1.0)
                Check(name + ": the arms held open ahead of the hull", heldOpen);
            Check(name + ": waved off as the hull came alongside, the arms opened fully",
                wavedOff && abortDz <= 35.0 && s.States.Exists(x => x.S == CatchState.Abort) && s.Core.State == CatchState.Standby && s.Value(0) >= -0.5 && s.Value(1) >= -0.5
                && s.States.All(x => x.S is CatchState.Standby or CatchState.Armed or CatchState.Abort),
                $"{string.Join(">", s.States.Select(x => x.S))} {s.Core.Machine.Reason}, arms {s.Value(0):0.0} / {s.Value(1):0.0}");
        }

        // A ship in the box is not held open: the arms wait at the standoff about it, as before.
        var inBox = new CatchSim(CatchSim.ConstDecel(2.4, out double rest, 40.0, ez: 1.0)) { PlanUntil = rest };
        bool everOpen = false;
        inBox.Run(commands: sim =>
        {
            everOpen |= sim.Core.HoldingOpen;
            return default;
        });
        Caught("S1: an in-box ship from dz 40 is still caught", inBox);
        Check("S1: ... with the arms never held open for it", !everOpen);

        // D1: a well-aimed ship leaning in the landing burn, its top toward the target as it corrects, so its axis meets
        // the datum outside the box as its hull comes alongside (from dz 34) while its catch point is inside the box; it
        // rights itself between dz 26 and dz 12. Not waved off, and caught: along the arms 5.5 deg with the point 0.5 m
        // out (the axis 3.8 m out at dz 34), and across them 7 deg with the point 1.5 m out (5.7 m). The lean grows from
        // dz 64 to dz 58, 1.6 s before the hull's base reaches the arms: the 8.6 m standoff leaves the hull 4.1 m, and the
        // base of a hull 7 deg over is 4 m further out than its catch point, so the arms need that long to move over to
        // it (a lean that came in the last 6 m above the band, as this check first had it, put the base 0.8 m into the
        // port rail before any arm could move; the 10.5 m standoff had room for it).
        foreach ((string name, double ez, double ey, double leanDeg, bool across) in new (string, double, double, double, bool)[]
        {
            ("along the arms 5.5 deg, Ey +0.5", 0.0, 0.5, 5.5, false),
            ("across the arms 7 deg, Ez +1.5", 1.5, 0.0, 7.0, true),
        })
        {
            ShipScript b = CatchSim.ConstDecel(2.4, out double rl, 80.0, ez: ez, ey: ey);
            ShipScript leaning = t =>
            {
                (TowerVec3 c, TowerVec3 v, _, _) = b(t);
                double dz = c.X - CatchSim.DatumX;
                double r = leanDeg * TowerKinematics.DegToRad * Math.Clamp((dz - 12.0) / 14.0, 0.0, 1.0) * Math.Clamp((64.0 - dz) / 6.0, 0.0, 1.0);
                // The top toward the target: the axis points up and back toward it.
                TowerVec3 a = across ? new TowerVec3(Math.Cos(r), 0, -Math.Sin(r)) : new TowerVec3(Math.Cos(r), -Math.Sin(r), 0);
                TowerVec3 pin = across ? new TowerVec3(Math.Sin(r), 0, Math.Cos(r)) : CatchSim.PinZ;
                return (c, v, a, pin);
            };
            var lean = new CatchSim(leaning) { PlanUntil = rl };
            bool outByAxis = false;
            lean.Run(commands: sim =>
            {
                outByAxis |= sim.Core.State == CatchState.Armed && sim.Core.HullAlongside
                    && (Math.Abs(sim.Core.Ez) > CatchCore.CaptureLateralM || Math.Abs(sim.Core.Ey) > CatchCore.CaptureAlongM);
                return default;
            });
            Check($"D1: leaning {name}: its axis met the datum outside the box with the hull alongside", outByAxis);
            Check($"D1: leaning {name}: never waved off", !Reached(lean, CatchState.Abort), string.Join(">", lean.States.Select(x => x.S)) + " " + lean.Core.Machine.Reason);
            Caught($"D1: leaning {name}", lean, nominal: false);
        }

        // D1: a ship whose catch point stays on the target while her hull leans 15-25 deg across the arms the whole way
        // down (a late flip, a ship tipping over), from dz 70 at 5 m/s. Past CentreTiltDeg the centre no longer moves over
        // to her axis, and her catch point is in the box, so nothing held the arms open: they waited about the target and
        // met her hull (18 deg: 2 m inside it, still ARMED; 25 deg: 7 m, then UNEXPECTED CONTACT). The measured axis now
        // holds them clear once her hull is alongside, and before it for a lean she is not righting in time.
        foreach (double leanDeg in new[] { 15.0, -18.0, 18.0, 25.0 })
        {
            double r = leanDeg * TowerKinematics.DegToRad;
            const double from = 70.0, speed = 5.0;
            double tStop = (from - 10.0) / speed;
            ShipScript script = t =>
            {
                double tt = Math.Min(t, tStop);
                return (new TowerVec3(CatchSim.DatumX + from - speed * tt, CatchSim.TargetY, 0.0), new TowerVec3(t < tStop ? -speed : 0.0, 0, 0),
                    new TowerVec3(Math.Cos(r), 0, Math.Sin(r)), new TowerVec3(-Math.Sin(r), 0, Math.Cos(r)));
            };
            var s = new CatchSim(script) { UsePlan = false, StopWhenReleased = true };
            double minHull = double.PositiveInfinity, minPad = double.PositiveInfinity;
            var reasons = new List<string>();
            string worst = "";
            s.Run(tStop + 6.0, commands: sim =>
            {
                if (reasons.Count == 0 || reasons[^1] != sim.Core.Machine.Reason)
                    reasons.Add(sim.Core.Machine.Reason);
                CatchSimShip(sim, out ShipAxis ax);
                CatchPointSpec p = sim.Point;
                double dz = ax.C.X - CatchSim.DatumX;
                for (int i = 0; i < 2; i++)
                {
                    ArmFrame f = i == 0 ? sim.Port : sim.Stbd;
                    double phi = f.PhiOfValue(sim.Value(i));
                    if (CatchSim.HullSpans(ax, f.PadCentre(phi), p))
                        minPad = Math.Min(minPad, f.PadGap(phi, ax, p.BodyRadiusM));
                    // The hull's own extent along her leaning axis: alongside an arm where its band's heights meet it.
                    if (dz - p.HullBelowM * Math.Cos(r) >= sim.Arms.ArmTopM || dz + p.HullAboveM * Math.Cos(r) <= sim.Arms.ArmBottomM)
                        continue;
                    double face = Math.Min(f.PadDistance(phi, ax.At(f.PadX)), Math.Min(f.RailDistance(phi, ax.At(f.TopX)), f.RailDistance(phi, ax.At(f.BottomX))));
                    if (face * Math.Cos(r) - p.BodyRadiusM < minHull)
                    {
                        minHull = face * Math.Cos(r) - p.BodyRadiusM;
                        worst = $"arm {i} at dz {dz:0.0}: phi {phi / TowerKinematics.DegToRad:0.00} star {sim.Core.StarDeg(i):0.00} open {sim.Core.HoldingOpen} along {sim.Core.HullAlongside} {sim.Core.State}";
                    }
                }
                return default;
            });
            string name = $"D1: a hull leaning {leanDeg:+0;-0} deg across the arms, catch point on the target, from dz {from:0} at {speed:0} m/s";
            if (Verbose)
                Console.WriteLine($"  {name}: {string.Join(">", s.States.Select(x => x.S.ToString().Substring(0, 3) + "@" + x.T.ToString("0.0")))} | min hull {minHull:0.00} ({worst}) pad {minPad:0.00} | {string.Join(" / ", reasons)}");
            Check(name + ": never meets a pad", minPad > 0.0 && s.PeakPadForce == 0.0, $"{minPad:0.00} m, {s.PeakPadForce:0} N");
            Check(name + ": no arm face inside her hull while it is alongside", minHull > 0.0, $"{minHull:0.00} m");
            Check(name + ": no unexpected contact", !reasons.Exists(x => x.Contains("UNEXPECTED")), string.Join(">", s.States.Select(x => x.S)) + " " + string.Join(" / ", reasons));
        }
    }

    private static void CatchSimShip(CatchSim sim, out ShipAxis ax)
    {
        (TowerVec3 c, TowerVec3 v, TowerVec3 a, TowerVec3 pin) = sim.Script(sim.Time);
        ax = new ShipAxis(c, a, pin, v);
    }

    /// <summary>S1: anything pushing on the arms while ARMED aborts at once to fully open, and the ship is waved off; a sliver's reading does not.</summary>
    private static void ArmedContact()
    {
        CatchSim Knock(Func<CatchSim, CatchForces, CatchForces> hook)
        {
            var s = new CatchSim(CatchSim.Hover(20.0, 30.0)) { UsePlan = false, StopWhenReleased = true, ForceHook = hook };
            return s.Run(20.0, commands: _ => default);
        }
        static bool Window(CatchSim sim) => sim.Time >= 3.0 && sim.Time < 3.0 + 1.5 / 60.0;
        CatchSim knock = Knock((sim, f) => Window(sim) ? f with { PadPort = 80e3 } : f);
        double abortAt = knock.States.Find(x => x.S == CatchState.Abort).T;
        double standbyAt = knock.States.FindLast(x => x.S == CatchState.Standby).T;
        Check("S1: an unexpected contact in ARMED aborts at once", knock.States.Exists(x => x.S == CatchState.Abort) && abortAt >= 3.0 && abortAt < 3.05
            && knock.Core.Machine.Reason.Contains("UNEXPECTED CONTACT WHILE ARMED", StringComparison.Ordinal), $"{abortAt:0.000} {knock.Core.Machine.Reason}");
        Check("S1: ... opens the arms fully, then STANDBY", knock.Core.State == CatchState.Standby && knock.Value(0) >= -0.5 && knock.Value(1) >= -0.5,
            $"{knock.Core.State} {knock.Value(0):0.00} / {knock.Value(1):0.00}");
        Check("S1: ... and reports WaveOff from the abort until 3 s after the arms are open",
            knock.Core.ReportAt(abortAt + 0.01) == CatchReport.WaveOff && knock.Core.ReportAt(standbyAt + 2.9) == CatchReport.WaveOff
            && knock.Core.ReportAt(standbyAt + 3.1) == CatchReport.None, $"abort {abortAt:0.00}, standby {standbyAt:0.00}");
        CatchSim sliver = Knock((sim, f) => Window(sim) ? f with { PadPort = 80e3, ChunkDt = 3e-4 } : f);
        Check("S1: ... but not on a sliver chunk's reading", sliver.Core.State == CatchState.Armed && !sliver.States.Exists(x => x.S == CatchState.Abort),
            string.Join(">", sliver.States.Select(x => x.S)));
    }

    /// <summary>
    /// S2: the sensor reads the frame's last physics chunk, a sliver when the frame runs just over 1/60 s. Three frames in
    /// four end in one here, with a garbage reading (both rails loaded, pads 0 to 4 times their force, 0 to 100 kN on
    /// anything else): they neither make CONTACT before the pins land nor move the clamp's force. With the gate off the
    /// same readings catch on CONTACT early. Every frame a sliver, with the true forces, still catches on the sensor.
    /// </summary>
    private static void Slivers()
    {
        // The rail sensor's own checks: the strips off, so CONTACT is the rails' alone (with the strips it comes 0.4 m higher
        // from the spring, which reads no sensor at all).
        (CatchArmsSpec railArms, CatchPointSpec railPoint) = CatchSim.Specs();
        railArms = railArms with { Strips = CatchSim.NoStrips };
        CatchSim Run(Func<CatchSim, CatchForces, CatchForces>? hook, bool gate = true, int seed = 5)
        {
            var s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest), railArms, railPoint, seed) { PlanUntil = rest, ForceHook = hook };
            s.Core.Gate.Enabled = gate;
            return s.Run(60.0, holdS: 6.0);
        }
        var rng = new Random(11);
        double w = 120e3 * CatchSim.G;
        CatchForces Garbage(CatchSim sim, CatchForces f)
        {
            if (sim.Frame % 4 == 0)
                return f with { ChunkDt = 1.0 / 60.0 };
            return f with
            {
                ChunkDt = 2e-4 + 2e-3 * rng.NextDouble(),
                RailContactPort = true,
                RailContactStbd = true,
                RailPort = 3.0 * w * rng.NextDouble(),
                RailStbd = 3.0 * w * rng.NextDouble(),
                PadPort = f.PadPort * 4.0 * rng.NextDouble(),
                PadStbd = f.PadStbd * 4.0 * rng.NextDouble(),
                Other = 100e3 * rng.NextDouble(),
            };
        }
        CatchSim baseline = Run(null);
        CatchSim noisy = Run(Garbage);
        Caught("S2: slivers 3 frames in 4", noisy);
        Check("S2: ... no CONTACT before the pins land", noisy.ContactAt >= noisy.LandedAt, $"contact {noisy.ContactAt:0.000}, landed {noisy.LandedAt:0.000}");
        Check("S2: ... CONTACT within 0.25 s of the landing (three whole readings)", noisy.ContactAt - noisy.LandedAt <= 0.25, $"{noisy.ContactAt - noisy.LandedAt:0.000} s");
        Check("S2: ... sliver readings were held over", noisy.Core.Gate.HeldCount > 100, noisy.Core.Gate.HeldCount.ToString());
        (double m0, double r0) = ClampStats(baseline);
        (double m1, double r1) = ClampStats(noisy);
        Check("S2: ... the clamp's filtered force as without slivers (mean within 2 %, ripple within 2 % of F_cmd)",
            Math.Abs(m1 - m0) <= 0.02 * baseline.ClampN && r1 <= r0 + 0.02 * baseline.ClampN,
            $"mean {m1 / 1000:0.0} kN against {m0 / 1000:0.0}, ripple {r1 / 1000:0.00} against {r0 / 1000:0.00} kN");
        if (Verbose)
            Console.WriteLine($"  S2: mean {m0 / 1000:0.00}/{m1 / 1000:0.00} kN ripple {r0 / 1000:0.00}/{r1 / 1000:0.00} kN, held {noisy.Core.Gate.HeldCount}, contact-landed {noisy.ContactAt - noisy.LandedAt:0.000}");

        rng = new Random(11);
        CatchSim open = Run(Garbage, gate: false);
        Check("S2: with the gate off the same slivers go wrong (CONTACT before the pins land, or an abort)",
            open.ContactAt < open.LandedAt || double.IsNaN(open.LandedAt) || open.States.Exists(x => x.S == CatchState.Abort),
            $"contact {open.ContactAt:0.000}, landed {open.LandedAt:0.000}, {string.Join(">", open.States.Select(x => x.S))}");

        // The same slivers in the clamped HOLD only: the gate keeps the clamp's force where it was; without it the
        // filtered force swings with them.
        CatchForces InHold(CatchSim sim, CatchForces f) => sim.Core.State == CatchState.Hold && sim.Core.Machine.Clamped ? Garbage(sim, f) : f;
        rng = new Random(13);
        (double mh, double rh) = ClampStats(Run(InHold));
        rng = new Random(13);
        (double mo, double ro) = ClampStats(Run(InHold, gate: false));
        Check("S2: slivers in the clamped HOLD leave the clamp's force as it was", Math.Abs(mh - m0) <= 0.02 * baseline.ClampN && rh <= r0 + 0.02 * baseline.ClampN,
            $"mean {mh / 1000:0.0} kN against {m0 / 1000:0.0}, ripple {rh / 1000:0.00} kN");
        Check("S2: ... where without the gate they move it", ro > 0.05 * baseline.ClampN || Math.Abs(mo - m0) > 0.05 * baseline.ClampN,
            $"mean {mo / 1000:0.0} kN, ripple {ro / 1000:0.00} kN");
        if (Verbose)
            Console.WriteLine($"  S2 hold: gated {mh / 1000:0.00}/{rh / 1000:0.00} kN, ungated {mo / 1000:0.00}/{ro / 1000:0.00} kN");

        CatchSim all = Run((sim, f) => f with { ChunkDt = 3e-4 });
        Caught("S2: every frame a sliver (the true forces)", all);
        Check("S2: ... read on the sensor, not the geometry", !all.Core.SensorBlind && all.ContactAt - all.LandedAt <= 0.15,
            $"blind {all.Core.SensorBlind}, contact {all.ContactAt - all.LandedAt:0.000} s after landing");

        SteadySlivers(52.0);
        SteadySlivers(28.0);
    }

    /// <summary>
    /// D2: at a steady 52 or 28 fps every frame ends in a sliver (2.6 / 2.4 ms after one or two whole chunks), and the
    /// sensor reads only that. Its noise is an impulse, so λ/dt over the sliver carries it 6.5 to 7 times over: here
    /// ±10 % of a whole chunk's impulse on each rail and pad force. Blended by the chunk's share, and the clamp's trim
    /// advanced by that share, the clamp's force on the hull swings no more than with whole readings (60 fps) and the
    /// same impulse noise, and stays within ±10 % of F_cmd; used raw (the blend off), it swings more.
    /// </summary>
    private static void SteadySlivers(double fps)
    {
        double frame = 1.0 / fps;
        double sliverDt = frame - Math.Floor(frame * 60.0) / 60.0;
        CatchSim Run(double runFps, double chunk, bool noise, bool blend = true)
        {
            var rng = new Random(17);
            double w = 120e3 * CatchSim.G;
            double k = CatchForceGate.WholeChunkS / chunk;
            CatchForces Noisy(CatchSim sim, CatchForces f)
            {
                double N(double scale) => noise ? (2.0 * rng.NextDouble() - 1.0) * 0.1 * scale * k : 0.0;
                return f with
                {
                    ChunkDt = chunk,
                    RailPort = f.RailContactPort ? Math.Max(0.0, f.RailPort + N(0.5 * w)) : f.RailPort,
                    RailStbd = f.RailContactStbd ? Math.Max(0.0, f.RailStbd + N(0.5 * w)) : f.RailStbd,
                    PadPort = Math.Max(0.0, f.PadPort + N(f.PadPort)),
                    PadStbd = Math.Max(0.0, f.PadStbd + N(f.PadStbd)),
                };
            }
            (CatchArmsSpec railArms, CatchPointSpec railPoint) = CatchSim.Specs();
            // The rail sensor's own checks: the strips off, as in S2.
            var s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest), railArms with { Strips = CatchSim.NoStrips }, railPoint, 5)
            {
                Fps = runFps,
                PlanUntil = rest,
                ForceHook = Noisy,
            };
            s.Core.Gate.Blend = blend;
            return s.Run(60.0, holdS: 6.0);
        }
        CatchSim noisy = Run(fps, sliverDt, noise: true);
        CatchSim raw = Run(fps, sliverDt, noise: true, blend: false);
        CatchSim whole = Run(60.0, 1.0 / 60.0, noise: true);
        string name = $"D2: a steady {fps:0} fps, every frame a {sliverDt * 1000:0.00} ms sliver with impulse noise";
        Caught(name, noisy, nominal: false);
        Check(name + ": no CONTACT before the pins land", noisy.ContactAt >= noisy.LandedAt, $"contact {noisy.ContactAt:0.000}, landed {noisy.LandedAt:0.000}");
        Check(name + ": the slivers were blended", noisy.Core.Gate.BlendedCount > 100, noisy.Core.Gate.BlendedCount.ToString());
        double fcmd = noisy.ClampN;
        (double m1, double r1) = PadStats(noisy);
        (double mw, double rw) = PadStats(whole);
        (double mr, double rr) = PadStats(raw);
        Check(name + ": the clamp's force on the hull within ±10 % of F_cmd at the end", Math.Abs(m1 - fcmd) <= 0.1 * fcmd, $"{m1 / 1000:0.0} kN");
        Check(name + ": ... swinging no more than with whole readings and the same impulse noise (+2 % of F_cmd)", r1 <= rw + 0.02 * fcmd,
            $"ripple {r1 / 1000:0.00} kN against {rw / 1000:0.00} kN");
        Check(name + ": ... where used raw it swings more", rr > r1 + 0.02 * fcmd, $"ripple raw {rr / 1000:0.00} kN, blended {r1 / 1000:0.00} kN");
        if (Verbose)
            Console.WriteLine($"  D2 {fps:0} fps pad force: blended {m1 / 1000:0.00} +- {r1 / 1000:0.00} kN, whole 60 fps {mw / 1000:0.00} +- {rw / 1000:0.00}, raw {mr / 1000:0.00} +- {rr / 1000:0.00}, blended {noisy.Core.Gate.BlendedCount}");
    }

    // The clamp's force on the hull (the contact model's) on both arms over the last 2 s of the hold: its mean and its largest swing from it, N.
    private static (double Mean, double Ripple) PadStats(CatchSim s)
    {
        var late = s.PadTrace.Where(p => p.T > s.Time - 2.0).ToList();
        if (late.Count == 0)
            return (double.NaN, double.NaN);
        double mean = late.Average(p => 0.5 * (p.F0 + p.F1));
        double ripple = late.Max(p => Math.Max(Math.Abs(p.F0 - mean), Math.Abs(p.F1 - mean)));
        return (mean, ripple);
    }

    // The clamp's filtered force on both arms over the last 2 s of the hold: its mean and its largest swing from it, N.
    private static (double Mean, double Ripple) ClampStats(CatchSim s)
    {
        var late = s.ClampTrace.Where(p => p.T > s.Time - 2.0).ToList();
        if (late.Count == 0)
            return (double.NaN, double.NaN);
        double mean = late.Average(p => 0.5 * (p.F0 + p.F1));
        double ripple = late.Max(p => Math.Max(Math.Abs(p.F0 - mean), Math.Abs(p.F1 - mean)));
        return (mean, ripple);
    }

    private static void Machine()
    {
        // An abort after CONTACT never opens the arms: HOLD at the floor with an alarm.
        CatchSim s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest)) { CutOnHeld = false, PlanUntil = rest };
        s.Run(30.0, commands: sim => new CatchCommands { Abort = !double.IsNaN(sim.ContactAt) && sim.Time > sim.ContactAt + 0.1 && sim.Time < sim.ContactAt + 0.2 });
        Say("abort after contact", s);
        Check("T9: an abort after CONTACT holds (HOLD, alarm, no clamp)", s.Core.State == CatchState.Hold && !s.Core.Machine.Clamped && s.Core.Machine.Alarm.Length > 0 && s.Core.Machine.NoOpen,
            s.Core.State + " " + s.Core.Machine.Alarm);
        Check("T9: ... and never opens the arms", !s.OpenedAfterContact);

        // Released like the game's tracker: once the catch is in STANDBY nothing steps it, and the wave-off still lapses.
        CatchSim gone = new CatchSim(CatchSim.ConstDecel(2.4, out double r5, ez: 4.3, pin: RolledPin(8.0))) { PlanUntil = r5, StopWhenReleased = true }.Run(30.0);
        Check("T9: after an abort the tower is let go and the wave-off lapses 3 s on, though nothing steps the catch",
            double.IsFinite(gone.ReleasedAt) && gone.Core.State == CatchState.Standby && gone.Core.ReportAt(gone.ReleasedAt + 0.5) == CatchReport.WaveOff
            && gone.Core.ReportAt(gone.Time) == CatchReport.None && gone.Core.Machine.Time < gone.Time - 3.0,
            $"released {gone.ReleasedAt:0.00}, end {gone.Time:0.00}, {gone.Core.ReportAt(gone.Time)}");

        // An abort in the force loop: the arms freeze on the hull, the clamp's interference let go.
        CatchSim fa = new CatchSim(CatchSim.ConstDecel(2.4, out double r6)) { PlanUntil = r6 };
        double heldAt = double.NaN;
        fa.Run(40.0, holdS: 4.0, commands: sim =>
        {
            if (sim.Core.State == CatchState.Hold && sim.Core.Machine.Clamped && double.IsNaN(heldAt))
                heldAt = sim.Time;
            return new CatchCommands { Abort = double.IsFinite(heldAt) && sim.Time > heldAt + 1.0 && sim.Time < heldAt + 1.02 };
        });
        Check("T9: an abort while clamped: HOLD, arms frozen on the hull with no pad force left", fa.Core.State == CatchState.Hold && !fa.Core.Machine.Clamped
            && fa.Core.Modes.All(m => m == ArmMode.Frozen) && fa.LastPadForce.All(f => f < 1.0e3),
            $"{fa.Core.State} {fa.LastPadForce[0] / 1000:0.0} / {fa.LastPadForce[1] / 1000:0.0} kN");

        // Wave-off: the ship climbs out from dz 3; the arms reopen and the catch is ARMED again.
        CatchSim climb = new CatchSim(CatchSim.Hover(3.5, 1.0, climb: 2.0)) { UsePlan = false }.Run(25.0);
        Say("wave-off climb", climb);
        Check("T9: a climb away from dz > 3 ends ARMED, the arms waiting wide (no capture under way)", climb.Core.State == CatchState.Armed && !climb.Core.Machine.Capturing
            && double.IsNaN(climb.ContactAt), string.Join(">", climb.States.Select(x => x.S)) + " " + climb.Core.Machine.Reason);

        // Late ARM with the ship already low, the arms starting open at CATCH-READY.
        CatchSim late = new CatchSim(CatchSim.Hover(1.0, 6.0)) { UsePlan = false, ArmAt = 12.0 }.AtCatchReady().Run(60.0);
        Caught("late ARM at dz 1", late);

        // A release from HOLD: the clamp comes off, the arms back off, and NO-OPEN stays until the rails unload.
        CatchSim rel = new CatchSim(CatchSim.ConstDecel(2.4, out double r2)) { PlanUntil = r2 };
        double holdAt = double.NaN;
        rel.Run(40.0, holdS: 12.0, commands: sim =>
        {
            if (sim.Core.State == CatchState.Hold && double.IsNaN(holdAt))
                holdAt = sim.Time;
            return new CatchCommands { Release = double.IsFinite(holdAt) && sim.Time > holdAt + 1.0 && sim.Time < holdAt + 1.1 };
        });
        Say("release", rel);
        Check("T9: RELEASE with the ship on the rails keeps NO-OPEN and backs off to the gap",
            rel.Core.State == CatchState.Release && rel.Core.Machine.NoOpen && rel.Core.Arms.All(a => a.GapM > 0.04 && a.GapM < 0.06),
            rel.Core.State + $" {rel.Core.Arms[0].GapM:0.000}/{rel.Core.Arms[1].GapM:0.000}");
    }
}
