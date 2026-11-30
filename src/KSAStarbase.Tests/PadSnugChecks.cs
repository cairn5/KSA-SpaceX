using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>
/// The snug, the pads' spring and the stall (2026-11-29, after the four strip catches of 13:20-13:36; the user: "the arm
/// should actually make contact with the booster slightly below the pins, and then basically hold position", and "a
/// detection when a pin has stalled just above the rail ... a small fall onto the shock absorber won't matter too much").
/// The spring's function and geometry, the declaration's keys, and the offline catch (<see cref="CatchSim"/>): the pads on
/// the hull below the pins before the pins reach the strips, the colliders kept off it, the hold keeping a ship pushed
/// sideways within the rails' reach, the push gone once SEATED, the stall's CONTACT and drop, and the gates.
/// KSASTARBASE_SNUG=1 prints each case.
/// </summary>
internal static class PadSnugChecks
{
    private static readonly bool Verbose = Environment.GetEnvironmentVariable("KSASTARBASE_SNUG") == "1";
    private const double G = CatchSim.G;

    public static void Run()
    {
        Function();
        Geometry();
        Declaration();
        Nominal();
        OffCentre();
        Hold();
        StallDrop();
        Gates();
        Ends();
    }

    private static PadSpringSpec Spec => PadSpringSpec.Default;

    private static void Function()
    {
        PadSpringSpec s = Spec;
        Check("pads: the defaults (0.07 m range, 300 kN/m and 150 kN s/m a pad, 15 kN cap, 0.02 m snug gap)",
            s.RangeM == 0.07 && s.Stiffness == 300e3 && s.Damping == 150e3 && s.CapN == 15e3 && s.SnugGapM == 0.02 && s.Enabled);
        Check("pads: the spring reaches the snug gap plus the hold's slack (the far arm follows a hull just as its pad lets go)",
            Math.Abs(s.RangeM - s.SnugGapM - CatchCore.HoldSlackM) < 1e-12);
        Check("pads: no push beyond the range", CatchPads.Normal(s, 0.071, 0.5, 1.0) == 0.0 && CatchPads.Normal(s, 1.0, 5.0, 1.0) == 0.0);
        Check("pads: at the snug gap, at rest, 15 kN a pad (the cap: the squeeze a centred ship meets from both sides)",
            Math.Abs(CatchPads.Normal(s, 0.02, 0.0, 1.0) - 15e3) < 1e-6);
        Check("pads: 1 cm further off, 3 kN less (300 kN/m)", Math.Abs(CatchPads.Normal(s, 0.03, 0.0, 1.0) - 12e3) < 1e-6);
        bool never = true, capped = true;
        foreach (double gap in new[] { -0.05, 0.0, 0.02, 0.06, 0.1, 0.119 })
            foreach (double u in new[] { -3.0, -0.5, 0.0, 0.5, 3.0 })
            {
                double f = CatchPads.Normal(s, gap, u, 1.0);
                never &= f >= 0.0;
                capped &= f <= s.CapN + 1e-9;
            }
        Check("pads: the push is never below zero (a hull moving off a pad is not pulled)", never);
        Check("pads: the push is never above the cap (1.5 % of a 100 t ship's weight)", capped);
        Check("pads: the damper ramps in, so 1 mm inside the range at 0.3 m/s is under 2 kN (no force step at the touch)",
            CatchPads.Normal(s, 0.069, 0.3, 1.0) < 2e3, $"{CatchPads.Normal(s, 0.069, 0.3, 1.0):0} N");
        Check("pads: no push at a share of 0, half at 0.5", CatchPads.Normal(s, 0.02, 0.0, 0.0) == 0.0 && Math.Abs(CatchPads.Normal(s, 0.02, 0.0, 0.5) - 7.5e3) < 1e-6);
        Check("pads: a cap of 0 turns the spring off", !(s with { CapN = 0.0 }).Enabled && CatchPads.Normal(s with { CapN = 0.0 }, 0.02, 0.0, 1.0) == 0.0);
    }

    // The pads posed at the snug gap about an upright hull on the target, the pins on the strip tops.
    private static void Geometry()
    {
        (CatchArmsSpec arms, CatchPointSpec p) = CatchSim.Specs();
        var sim = new CatchSim(_ => default);
        double r = p.BodyRadiusM, g = arms.Pads.SnugGapM;
        var hull = new ShipAxis(new TowerVec3(CatchSim.DatumX + arms.Strips.StrokeM - p.OffsetBelowPinsM, CatchSim.TargetY, 0.0), CatchSim.Up, CatchSim.PinZ, default);
        double phiP = sim.Port.Target(r + g, hull, out _), phiS = sim.Stbd.Target(r + g, hull, out _);
        var pads = new CatchPads(arms.Pads);
        pads.Step(hull, p, sim.Port, phiP, 0.0, sim.Stbd, phiS, 0.0, 1.0);
        PadSide a = pads.Sides[0], b = pads.Sides[1];
        Check("pads: posed at the snug gap about the hull, each pad is 0.02 m off it", Math.Abs(a.GapM - g) < 1e-6 && Math.Abs(b.GapM - g) < 1e-6,
            $"{a.GapM:0.000000} / {b.GapM:0.000000} m");
        Check("pads: both push 15 kN, straight across the arms toward the hull's axis, and a centred ship's net push is nil",
            Math.Abs(a.Fn - 15e3) < 1e-3 && Math.Abs(b.Fn - 15e3) < 1e-3 && a.Dir.X == 0.0 && b.Dir.X == 0.0 && a.Dir.Y == 0.0 && b.Dir.Y == 0.0
            && TowerVec3.Dot(a.Dir, hull.C - sim.Port.PadCentre(phiP)) > 0.0 && TowerVec3.Dot(b.Dir, hull.C - sim.Stbd.PadCentre(phiS)) > 0.0
            && pads.Total.Length() < 1.0, $"{a.Fn:0} / {b.Fn:0} N, net {pads.Total.Length():0.0} N");
        double pin = CatchSim.DatumX + CatchGeometry.PinHeight(hull, p, CatchSim.DatumX);
        Check("pads: the push acts on the hull's surface through her axis (no turn about it), below the pins (the pads 4 m under the rail top)",
            Math.Abs(Math.Sqrt(Math.Pow(a.At.Y - hull.C.Y, 2) + a.At.Z * a.At.Z) - r) < 1e-6 && Math.Abs(a.At.Y - hull.C.Y) < 1e-9 && a.At.Z > 0.0 && b.At.Z < 0.0
            && pin - a.At.X > 4.0 && pin - b.At.X > 4.0, $"{pin - a.At.X:0.00} m under the lower pin");
        // A hull 5 cm off toward the port arm: the port pad pushes harder, the pair pushes her back.
        ShipAxis off = hull with { C = hull.C + new TowerVec3(0.0, 0.0, 0.05) };
        pads.Step(off, p, sim.Port, phiP, 0.0, sim.Stbd, phiS, 0.0, 1.0);
        Check("pads: a hull 5 cm toward an arm is pushed back toward the cradle with the cap (the far pad let go)",
            pads.Total.Z < 0.0 && Math.Abs(pads.Total.Z + 15e3) < 100.0, $"{pads.Total.Z:0} N");
        ShipAxis off1 = hull with { C = hull.C + new TowerVec3(0.0, 0.0, 0.01) };
        pads.Step(off1, p, sim.Port, phiP, 0.0, sim.Stbd, phiS, 0.0, 1.0);
        Check("pads: 1 cm off, 3 kN back (the far pad's 300 kN/m easing off)", Math.Abs(pads.Total.Z + 3e3) < 50.0, $"{pads.Total.Z:0} N");
        // Closing at 0.2 m/s on the port pad: the damper adds to its push.
        ShipAxis closing = hull with { V = new TowerVec3(0.0, 0.0, 0.2) };
        pads.Step(closing, p, sim.Port, phiP, 0.0, sim.Stbd, phiS, 0.0, 1.0);
        Check("pads: the damper takes from the pad a hull leaves at 0.2 m/s (to nothing), the one she closes on at its cap",
            pads.Sides[0].Fn == Spec.CapN && pads.Sides[1].Fn == 0.0 && pads.Sides[0].U > 0.0 && pads.Sides[1].U < 0.0,
            $"{pads.Sides[0].Fn:0} / {pads.Sides[1].Fn:0} N");
        // An arm turning with the hull: no closing speed.
        TowerVec3 vPad = sim.Port.PadVelocity(phiP, 0.01);
        pads.Step(hull with { V = vPad }, p, sim.Port, phiP, 0.01, sim.Stbd, phiS, 0.0, 1.0);
        Check("pads: a pad moving with the hull has no closing speed", Math.Abs(pads.Sides[0].U) < 1e-9, $"{pads.Sides[0].U:0.000000} m/s");
        // A pad past the hull's base touches nothing.
        ShipAxis high = hull with { C = hull.C + new TowerVec3(p.HullBelowM + 10.0, 0.0, 0.0) };
        pads.Step(high, p, sim.Port, phiP, 0.0, sim.Stbd, phiS, 0.0, 1.0);
        Check("pads: a pad below the hull's base pushes nothing", pads.Total == TowerVec3.Zero && !pads.Bearing);
    }

    private static void Declaration()
    {
        var arms = new List<CatchArmsSpec>();
        var points = new List<CatchPointSpec>();
        var notes = new List<string>();
        CatchDeclarationFile.Parse(CatchSim.ArmsToml, "test", arms, points, notes);
        Check("pads: a [[catchArms]] that names none of the pad keys takes the defaults", arms.Count == 1 && arms[0].Pads == PadSpringSpec.Default);
        string[] keyed = Insert(CatchSim.ArmsToml, "snugGapM = 0.03", "padSpringRangeM = 0.2", "padSpringK = 50000", "padSpringC = 10000", "padSpringCapN = 0");
        arms.Clear();
        points.Clear();
        notes.Clear();
        CatchDeclarationFile.Parse(keyed, "test", arms, points, notes);
        Check("pads: snugGapM and the padSpring keys are read, a cap of 0 turning the spring off", arms.Count == 1 && arms[0].Pads == new PadSpringSpec(0.2, 50e3, 10e3, 0.0, 0.03)
            && !arms[0].Pads.Enabled && notes.Count == 0, string.Join(" | ", notes));
        arms.Clear();
        notes.Clear();
        CatchDeclarationFile.Parse(Insert(CatchSim.ArmsToml, "snugGapM = 0.06"), "test", arms, points, notes);
        Check("pads: a snugGapM above the gapM leaves the arms out with a note", arms.Count == 0 && notes.Exists(n => n.Contains("snugGapM above its gapM")),
            string.Join(" | ", notes));
        arms.Clear();
        points.Clear();
        notes.Clear();
        CatchDeclarationFile.Parse(LiveLines(), "live", arms, points, notes);
        Check("pads: the live declaration's arms take the snug and the spring's defaults", arms.Count == 1 && arms[0].Pads == PadSpringSpec.Default);
    }

    private static string[] Insert(string[] lines, params string[] extra)
    {
        int at = Array.IndexOf(lines, "[[catchPoint]]");
        return lines.Take(at).Concat(extra).Concat(lines.Skip(at)).ToArray();
    }

    /// <summary>A strip catch with the engine integrated from the strip tops (or the cut), as StripSpringChecks' heave.</summary>
    private static CatchSim Heaved(ShipScript script, double until, double mass = 95e3, double twr = 1.05, double fps = 60.0, bool plan = true,
        CatchArmsSpec? arms = null)
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var s = arms == null ? new CatchSim(script) : new CatchSim(script, arms, p);
        s.Heave = true;
        s.MassKg = mass;
        s.InertiaAcross = mass * 50.0 * 50.0 / 12.0;
        s.ThrustShare = twr;
        s.Fps = fps;
        s.PlanUntil = until;
        s.UsePlan = plan;
        return s;
    }

    private static string Say(CatchSim s)
        => $"snug {s.SnugAt:0.00}, pad {s.FirstPadAt:0.00} (both {s.BothPadsAt:0.00}, {s.PadBelowPinM:0.00} m under the pins), strips {s.FirstStripAt:0.00}, "
           + $"contact {s.ContactAt:0.00}, seated {s.SeatedAt:0.00}; pad peak {s.PeakPadSpringN / 1e3:0.0} kN, net {s.PeakPadNetN / 1e3:0.0} kN; "
           + $"collider gaps pad {s.MinPadColliderGapM * 1000:0.0} mm, faces {s.MinFaceGapM * 1000:0.0} mm; off the cradle {s.MaxOffCradleM:0.000} m; "
           + $"pins past the rail faces {s.MinPinPastFaceInSnugM:0.000} m; rails {s.LandedAt:0.00} at {s.RailArrivalMps:0.000} m/s; "
           + string.Join(">", s.States.Select(x => x.S)) + " " + s.Core.Machine.Reason;

    // What every snugged strip catch holds: the pads on the hull below the pins before the pins reach the strips, the
    // colliders off the hull, the spring within its cap and horizontal, caught, the push gone by HOLD.
    private static void Snugged(string name, CatchSim s, double minColliderM = 0.010, int guardSubsteps = 0)
    {
        if (Verbose)
            Console.WriteLine($"  {name}: {Say(s)}");
        Check(name + ": the snug started before the pins reached the strip tops", s.SnugAt < s.FirstStripAt, $"snug {s.SnugAt:0.000}, strips {s.FirstStripAt:0.000}");
        Check(name + ": both pads on the hull (their spring pushing) before the pins reached the strip tops", s.BothPadsAt < s.FirstStripAt,
            $"pads {s.FirstPadAt:0.000} / both {s.BothPadsAt:0.000}, strips {s.FirstStripAt:0.000}");
        Check(name + ": the pads touch the hull below the pins (over 4 m under the lower pin)", s.PadBelowPinM > 4.0, $"{s.PadBelowPinM:0.00} m");
        Check(name + ": no collider on the hull from CLOSE to the landing: the pads 1 cm off it, every arm face clear",
            s.MinPadColliderGapM >= minColliderM && s.MinFaceGapM >= 0.0, $"pads {s.MinPadColliderGapM * 1000:0.0} mm, faces {s.MinFaceGapM * 1000:0.0} mm");
        Check(name + ": each pad's push within its cap, and none of it vertical", s.PeakPadSpringN <= Spec.CapN + 1e-6 && s.MaxPadVerticalN == 0.0,
            $"{s.PeakPadSpringN:0} N, {s.MaxPadVerticalN:0} N vertical");
        Check(name + ": the pads still on the hull at CONTACT", s.PadsAtContactN > 0.0, $"{s.PadsAtContactN:0} N");
        Check(name + ": caught (HOLD, clamped), never aborted, the arms never opened after CONTACT", s.Core.State == CatchState.Hold && s.Core.Machine.Clamped
            && !s.States.Exists(x => x.S == CatchState.Abort) && !s.OpenedAfterContact, string.Join(">", s.States.Select(x => x.S)) + " " + s.Core.Machine.Reason);
        Check(name + ": the pads' push gone in HOLD (faded out after SEATED, the clamp's own force then)", s.PadsInHoldN == 0.0 && s.Core.Pads.Share == 0.0,
            $"{s.PadsInHoldN:0} N, share {s.Core.Pads.Share:0.00}");
        Check(name + (guardSubsteps == 0 ? ": the floor guard never took over" : $": the floor guard took over at most {guardSubsteps} substeps"),
            s.Core.GuardHits <= guardSubsteps, $"{s.Core.GuardHits} substeps");
    }

    private static void Nominal()
    {
        foreach (double fps in new[] { 60.0, 30.0 })
        {
            foreach (bool plan in new[] { true, false })
            {
                string feed = (plan ? "plan" : "extrapolated") + $", {fps:0} fps";
                Snugged($"snug, 95 t at floor TWR 1.05, 2.4 m/s² ({feed})", Heaved(CatchSim.ConstDecel(2.4, out double r1), r1, fps: fps, plan: plan).Run(40.0));
                Snugged($"snug, 95 t at floor TWR 1.13, 5.5 m/s² ({feed})", Heaved(CatchSim.ConstDecel(5.5, out double r2), r2, twr: 1.13, fps: fps, plan: plan).Run(40.0));
                // At 30 fps the arm's eased close onto the floor (CatchCore.EaseShare), its targets a 33 ms snapshot, runs the
                // plant 0.04 deg past its reference in the last centimetres: the guard takes a few substeps (under 0.04 s) there.
                Snugged($"snug, 108 t hovering in, 0.6 m/s² ({feed})", Heaved(CatchSim.ConstDecel(0.6, out double r3, 20.0), r3, mass: 108e3, twr: 1.0, fps: fps, plan: plan).Run(40.0),
                    guardSubsteps: fps < 60.0 ? 8 : 0);
            }
        }
        // The rails alone (no strips): the snug is the same, the pads on the hull before the pins reach the rail tops.
        (CatchArmsSpec arms, _) = CatchSim.Specs();
        CatchSim rails = new CatchSim(CatchSim.ConstDecel(2.4, out double rr), arms with { Strips = CatchSim.NoStrips }, CatchSim.Specs().Point) { PlanUntil = rr }.Run(40.0);
        if (Verbose)
            Console.WriteLine($"  snug, no strips: {Say(rails)}");
        Check("snug, no strips: the pads on the hull before the pins reach the rails, caught", rails.BothPadsAt < rails.LandedAt && rails.Core.State == CatchState.Hold
            && rails.Core.Machine.Clamped, $"pads {rails.BothPadsAt:0.00}, rails {rails.LandedAt:0.00}, {rails.Core.State}");
        // The spring off (padSpringCapN 0): the arms still close to the snug gap, and nothing pushes.
        CatchSim off = Heaved(CatchSim.ConstDecel(2.4, out double ro), ro, arms: arms with { Pads = arms.Pads with { CapN = 0.0 } }).Run(40.0);
        Check("snug, spring off: the arms close to the snug gap before the strips, and the pads push nothing", off.SnugAt < off.FirstStripAt
            && double.IsNaN(off.FirstPadAt) && off.MinPadColliderGapM >= 0.010 && off.Core.State == CatchState.Hold, Say(off));
    }

    private static void OffCentre()
    {
        foreach ((double ez, double ey) in new[] { (0.8, 0.0), (-0.8, 0.0), (0.5, 0.5), (-1.0, -0.4) })
        {
            CatchSim s = Heaved(CatchSim.ConstDecel(2.4, out double r, ez: ez, ey: ey), r, plan: false).Run(40.0);
            string name = $"snug, catch point {ez:+0.0;-0.0} m across, {ey:+0.0;-0.0;0} m along";
            Snugged(name, s);
            Check(name + ": the cradle latched where the pins put her axis", Math.Abs(s.CradleZAtSnug - s.HullZAtSnug) < 0.01 && Math.Abs(s.CradleYAtSnug - s.HullYAtSnug) < 0.01,
                $"cradle {s.CradleYAtSnug:0.000},{s.CradleZAtSnug:0.000}, hull {s.HullYAtSnug:0.000},{s.HullZAtSnug:0.000}");
            // Against the same catch with no snug (the floor's 0.05 m gap all the way): the far arm, held at the cradle or
            // following at the hold's slack, costs the far pin at most 3 cm of its margin past its rail face.
            CatchSim plain = Heaved(CatchSim.ConstDecel(2.4, out double r0, ez: ez, ey: ey), r0, plan: false);
            plain.Core.SnugEnabled = false;
            plain.Run(40.0);
            double without = plain.PinMarginNearStripsM, with = s.PinMarginNearStripsM;
            Check(name + ": both pins over their rails near the strips, within 3 cm of their margin without the snug", with >= 0.05 && with >= without - 0.03,
                $"{with:0.000} m, {without:0.000} m without the snug");
        }
    }

    // The hold: a ship leaned on sideways once the snug has started (her flight computer aiming off, or a gust), integrated
    // under the pads' push; with the spring and without.
    private static void Hold()
    {
        bool aborts = CatchMachine.Aborts;
        CatchMachine.Aborts = false;
        try
        {
            HoldCases();
        }
        finally
        {
            CatchMachine.Aborts = aborts;
        }
    }

    private static void HoldCases()
    {
        foreach (double lean in new[] { 0.03, 0.08 })
        {
            CatchSim Run(bool spring, out CatchSim s)
            {
                (CatchArmsSpec arms, CatchPointSpec p) = CatchSim.Specs();
                CatchArmsSpec a = spring ? arms : arms with { Pads = arms.Pads with { CapN = 0.0 } };
                // A slow arrival: a hover 0.6 m over the strip tops for 8 s (above the stall's band), then a 0.3 m/s creep. (4 s
                // before the arms closed on the time to go: they now reach her a few seconds into the hover, by the backstop.)
                s = Heaved(CatchSim.Hover(-2.0, 8.0), double.PositiveInfinity, mass: 108e3, twr: 1.0, plan: false, arms: a);
                s.Lateral = true;
                s.LateralAccel = new TowerVec3(0.0, 0.0, lean);
                return s.Run(60.0);
            }
            Run(true, out CatchSim with);
            Run(false, out CatchSim without);
            string name = $"hold, a hovering 108 t ship leaned on at {lean:0.00} m/s² across the arms";
            if (Verbose)
                Console.WriteLine($"  {name}: with the spring {Say(with)}\n    without: {Say(without)}");
            Check(name + ": the pads hold her within 5 cm of the cradle (her push over 300 kN/m)", with.MaxOffCradleM <= 0.05, $"{with.MaxOffCradleM:0.000} m");
            // (The snug starts as the arms reach her on the time to go, a second or two before CONTACT, where it started at
            // the pins' metre over the strips before 2026-11-29: less time to drift, so at least twice as far and 3 cm more.)
            Check(name + ": without the spring she drifts further", without.MaxOffCradleM > 2.0 * with.MaxOffCradleM && without.MaxOffCradleM > with.MaxOffCradleM + 0.03,
                $"{without.MaxOffCradleM:0.000} m against {with.MaxOffCradleM:0.000} m");
            Check(name + ": the rails under both pins while the snug holds (0.08 m past the faces), and as they land", with.MinPinPastFaceInSnugM >= 0.08
                && with.RailGapAtArrival.All(g => g >= 0.0 && g <= 0.2), $"{with.MinPinPastFaceInSnugM:0.000} m, rail gaps {with.RailGapAtArrival[0]:0.000} / {with.RailGapAtArrival[1]:0.000} m");
            Check(name + ": no collider on the hull, the push within its cap", with.MinPadColliderGapM >= 0.005 && with.MinFaceGapM >= 0.0 && with.PeakPadSpringN <= Spec.CapN + 1e-6,
                $"pads {with.MinPadColliderGapM * 1000:0.0} mm, faces {with.MinFaceGapM * 1000:0.0} mm, {with.PeakPadSpringN:0} N");
            Check(name + ": caught", with.Core.State == CatchState.Hold && with.Core.Machine.Clamped, Say(with));
        }
        // Not shoved: a centred hovering ship under the pads for 4 s moves under a centimetre.
        {
            CatchSim s = Heaved(CatchSim.Hover(-2.0, 4.0), double.PositiveInfinity, mass: 108e3, twr: 1.0, plan: false);
            s.Lateral = true;
            s.Run(60.0);
            if (Verbose)
                Console.WriteLine($"  hold, centred hover: {Say(s)}");
            Check("hold, a centred hovering ship: the pads squeeze her evenly and move her under 1 cm", s.MaxOffCradleM < 0.01 && s.BothPadsAt < s.FirstStripAt,
                $"{s.MaxOffCradleM * 1000:0.0} mm");
        }
        // Drifting in at 0.15 m/s across the arms when the snug starts: the arm she comes at yields, nothing touches.
        {
            CatchSim s = Heaved(CatchSim.ConstDecel(1.2, out double r, ez: -0.6, driftZ: 0.15), r, plan: false);
            s.Run(40.0);
            Snugged("hold, a ship drifting in at 0.15 m/s across the arms", s);
        }
    }

    // The stall: a lit ship stopped with her pins over the strips, just above them.
    private static void StallDrop()
    {
        bool aborts = CatchMachine.Aborts;
        try
        {
            CatchMachine.Aborts = false;
            // Pins 0.2 m over the strip tops (0.6 m over the rail top): CONTACT 0.5 s on, Held, the cut, the drop.
            foreach (double over in new[] { 0.05, 0.2, 0.29 })
            {
                // The catch point 3 m under the pins, the strip tops 0.4 m over the rail top.
                double hoverDz = over + 0.4 - 3.0;
                CatchSim s = Heaved(CatchSim.Hover(hoverDz, 20.0), double.PositiveInfinity, mass: 108e3, twr: 1.0, plan: false).Run(60.0);
                double hoverAt = HoverStart(s, hoverDz);
                string name = $"stall, a lit 108 t ship hovering with her pins {over:0.00} m over the strip tops";
                if (Verbose)
                    Console.WriteLine($"  {name}: hover from {hoverAt:0.00}; {Say(s)}; touch {s.StripTouchMps:0.00} m/s, peak {s.PeakStripN / (108e3 * G):0.00} W");
                Check(name + ": CONTACT for the stall, 0.5 s into it (three readings on)", s.Core.Machine.Contact && s.ContactAt - hoverAt >= CatchCore.StallS - 0.02
                    && s.ContactAt - hoverAt <= CatchCore.StallS + 0.1 && s.States.Count > 0, $"contact {s.ContactAt - hoverAt:0.000} s after the hover began");
                Check(name + ": Held with CONTACT, so the engine is cut", Math.Abs(s.HeldAt - s.ContactAt) < 1e-9 && s.CutAt >= s.ContactAt, $"held {s.HeldAt:0.00}, cut {s.CutAt:0.00}");
                Check(name + ": she drops onto the strips under 2.5 m/s and lands on the rails under 0.15 m/s, no separation", s.StripTouchMps < 2.5 && s.RailArrivalMps < 0.15
                    && !s.Separated, $"{s.StripTouchMps:0.00} m/s on the strips, {s.RailArrivalMps:0.000} m/s on the rails");
                Check(name + ": the strips' peak push under 3.3 W", s.PeakStripN < 3.3 * 108e3 * G, $"{s.PeakStripN / (108e3 * G):0.00} W");
                Check(name + ": caught (HOLD, clamped)", s.Core.State == CatchState.Hold && s.Core.Machine.Clamped, Say(s));
            }
            // Above the band (0.5 m over the strips): no CONTACT while she hovers.
            {
                double hoverDz = 0.5 + 0.4 - 3.0;
                CatchSim s = Heaved(CatchSim.Hover(hoverDz, 5.0), double.PositiveInfinity, mass: 108e3, twr: 1.0, plan: false);
                s.CutOnHeld = false;
                s.Run(14.0);
                Check("stall: a ship hovering 0.5 m over the strip tops is not taken for stalled", double.IsNaN(s.ContactAt) || !s.Core.Machine.Reason.Contains("STALLED"),
                    $"contact {s.ContactAt:0.00} {s.Core.Machine.Reason}");
            }
            // Sinking at 0.3 m/s through the band: the strips make CONTACT, not the stall.
            {
                CatchSim s = Heaved(CatchSim.ConstDecel(2.4, out double r), r).Run(40.0);
                Check("stall: a ship sinking at 0.3 m/s onto the strips makes CONTACT on the strips, not the stall", s.Core.State == CatchState.Hold
                    && !s.Core.StallContact && s.StripsCaughtAt <= s.ContactAt, $"{s.Core.Machine.Reason}");
            }
            // The pins not over their rails (rolled 15 deg off them): no stall, however long she hangs there.
            {
                double a = 15.0 * TowerKinematics.DegToRad;
                ShipScript hover = CatchSim.Hover(0.2 + 0.4 - 3.0, 20.0);
                ShipScript rolled = t => { var x = hover(t); return (x.C, x.V, x.A, new TowerVec3(0.0, Math.Sin(a), Math.Cos(a))); };
                var s = new CatchSim(rolled) { UsePlan = false, CutOnHeld = false };
                s.Run(20.0);
                Check("stall: a ship hanging just over the strips with her pins rolled off the rails is not taken for stalled", !s.Core.StallContact && double.IsNaN(s.ContactAt),
                    $"{s.Core.State} {s.Core.Machine.Reason}");
            }
            // Leaning along the pin line: the two-pin rule is bounded by the HIGHER pin, so a ship with one pin just over its
            // strip and the other 0.45 m over its own (2.4 deg, about the 13:36 flight's lean) is not taken for stalled (the
            // high pin would fall 0.45 m, 3 m/s, more as she pivots), while 0.05 / 0.25 m (1.2 deg) still is.
            foreach ((double deg, double midM, bool fires) in new[] { (2.4, 0.25, false), (1.2, 0.15, true) })
            {
                double tilt = deg * TowerKinematics.DegToRad;
                var pin = new TowerVec3(Math.Sin(tilt), 0.0, Math.Cos(tilt));
                ShipScript hover = CatchSim.Hover(midM + 0.4 - 3.0, 20.0);
                ShipScript tilted = t => { var x = hover(t); return (x.C, x.V, x.A, pin); };
                var s = new CatchSim(tilted) { UsePlan = false, CutOnHeld = false };
                s.Run(20.0);
                CatchStrips st = s.Core.Strips;
                double lo = Math.Min(st.Sides[0].HeightM, st.Sides[1].HeightM), hi = Math.Max(st.Sides[0].HeightM, st.Sides[1].HeightM);
                string pins = $"pins {st.Sides[0].HeightM:0.000} / {st.Sides[1].HeightM:0.000} m over the strip tops, {st.Sides[0].PastM:0.00} / {st.Sides[1].PastM:0.00} m past the rail faces";
                string name = $"stall, a {deg:0.0} deg pin-line lean with the pins {lo:0.00} / {hi:0.00} m over the strips";
                // The setup is the case meant: both pins over their strips with margin, the lower within the band, not bearing.
                Check(name + ": the setup (the lower pin 0.0-0.1 m over, the higher " + (fires ? "under" : "over") + " 0.30 m, both past their faces)",
                    lo > 0.0 && lo < 0.1 && (fires ? hi < CatchCore.StallAboveM - 0.02 : hi > CatchCore.StallAboveM + 0.1)
                    && st.Sides[0].Over && st.Sides[1].Over && Math.Min(st.Sides[0].PastM, st.Sides[1].PastM) >= CatchCore.StallPastFaceM, pins);
                if (fires)
                    Check(name + ": CONTACT for the stall", s.Core.StallContact && s.Core.StallWhy.Contains("THE PINS STALLED") && s.Core.Machine.Contact,
                        $"{s.Core.StallWhy}; {pins}");
                else
                    Check(name + ": not taken for stalled, no CONTACT", !s.Core.StallContact && double.IsNaN(s.ContactAt),
                        $"{s.Core.State} {s.Core.StallWhy} {s.Core.Machine.Reason}; {pins}");
            }
            // One pin on its strip, bearing, the other 5 cm over its own (a 0.6 deg pin-line tilt), hanging there: CONTACT 0.3 s on.
            {
                double tilt = 0.6 * TowerKinematics.DegToRad;
                var pin = new TowerVec3(Math.Sin(tilt), 0.0, Math.Cos(tilt));
                // The pins' midpoint on the strip tops: the lower 5 cm into its strip, the higher 5 cm over its own.
                double hoverDz = 0.4 - 3.0;
                ShipScript hover = CatchSim.Hover(hoverDz, 20.0);
                ShipScript tilted = t => { var x = hover(t); return (x.C, x.V, x.A, pin); };
                var s = new CatchSim(tilted) { UsePlan = false, CutOnHeld = false };
                s.Run(20.0);
                CatchStrips st = s.Core.Strips;
                double hoverAt = HoverStart(s, hoverDz);
                // The one-pin rule runs from the first frame the lower strip bears with the other pin within 0.1 m, which is
                // as she comes to rest: CONTACT 0.3 s on, and three readings.
                Check("stall, one pin: one strip bearing and the other pin just over its own makes CONTACT 0.3 s on", s.Core.StallContact
                    && s.Core.StallWhy.Contains("ONE PIN") && s.OnePinFrom >= 0.0 && Math.Abs(s.ContactAt - s.OnePinFrom - CatchCore.OnePinS - 2.0 / s.Fps) <= 1.5 / s.Fps,
                    $"{s.Core.StallWhy}; contact {s.ContactAt - s.OnePinFrom:0.000} s on (the hover from {hoverAt - s.OnePinFrom:+0.000;-0.000}); push {st.Sides[0].Fn / (s.MassKg * G) * 100:0.0} / {st.Sides[1].Fn / (s.MassKg * G) * 100:0.0} % W, "
                    + $"pins {st.Sides[0].HeightM:0.000} / {st.Sides[1].HeightM:0.000} m");
                Check("stall, one pin: CONTACT gives the stall's reason", s.States.Count > 0 && s.Core.Machine.Contact);
            }
        }
        finally
        {
            CatchMachine.Aborts = aborts;
        }
    }

    // When the Hover script comes to rest (its first time at the hover height).
    private static double HoverStart(CatchSim s, double hoverDz)
    {
        for (double t = 0.0; t < 60.0; t += 0.001)
            if (Math.Abs(s.Script(t).C.X - (CatchSim.DatumX + hoverDz)) < 1e-9 && s.Script(t).V.X == 0.0)
                return t;
        return double.NaN;
    }

    private static void Gates()
    {
        bool aborts = CatchMachine.Aborts;
        try
        {
            CatchMachine.Aborts = false;
            // Leaning 7 deg along the arms (past 5): no snug; the catch goes on as before it.
            double s7 = Math.Sin(7.0 * TowerKinematics.DegToRad), c7 = Math.Cos(7.0 * TowerKinematics.DegToRad);
            CatchSim lean = new CatchSim(CatchSim.ConstDecel(2.4, out double r1, 20.0, axis: new TowerVec3(c7, s7, 0.0))) { PlanUntil = r1 }.Run(40.0);
            Check("snug gates: a ship leaning 7 deg is not snugged", double.IsNaN(lean.SnugAt) && double.IsNaN(lean.FirstPadAt), $"snug {lean.SnugAt:0.00}");
            // Changed deliberately 2026-11-29 (the pair swings about her, no carry back): 2.5 m across (13:36's offset) is snugged
            // now, its cradle where she came in (it used to walk her to the axis); 4.3 m across with her pin line rolled 8 deg
            // against the swing is out of the pins' reach of the rails at the snug's gap: no snug.
            CatchSim wide = new CatchSim(CatchSim.ConstDecel(2.4, out double r2, ez: 2.5)) { PlanUntil = r2 }.Run(40.0);
            Check("snug gates: a catch point 2.5 m across the arms is snugged about her, the cradle where she came in", double.IsFinite(wide.SnugAt)
                && Math.Abs(wide.CradleZAtSnug - 2.5) < 0.05, $"snug {wide.SnugAt:0.00}, cradle Z {wide.CradleZAtSnug:0.000}");
            double ra = 8.0 * TowerKinematics.DegToRad;
            CatchSim rolledOut = new CatchSim(CatchSim.ConstDecel(2.4, out double r2b, ez: 4.3, pin: new TowerVec3(0.0, Math.Sin(ra), Math.Cos(ra)))) { PlanUntil = r2b }.Run(40.0);
            Check("snug gates: 4.3 m across rolled 8 deg against the swing (out of the pins' reach) is not snugged", double.IsNaN(rolledOut.SnugAt)
                && double.IsNaN(rolledOut.FirstPadAt), $"snug {rolledOut.SnugAt:0.00}");
            // Rolled 16 deg: no snug (changed deliberately 2026-11-29 from 14: the snug's roll is the pins' reach of the rails at its gap,
            // 14.7 deg with the beams parallel when closed; it was a fixed 12).
            double a = 16.0 * TowerKinematics.DegToRad;
            CatchSim roll = new CatchSim(CatchSim.ConstDecel(2.4, out double r3, pin: new TowerVec3(0.0, Math.Sin(a), Math.Cos(a)))) { PlanUntil = r3 }.Run(40.0);
            Check("snug gates: a ship rolled 16 deg off the rails is not snugged", double.IsNaN(roll.SnugAt), $"snug {roll.SnugAt:0.00}");
            // Leaning 3 deg along the arms: snugged, nothing touching.
            double s3 = Math.Sin(3.0 * TowerKinematics.DegToRad), c3 = Math.Cos(3.0 * TowerKinematics.DegToRad);
            CatchSim l3 = Heaved(CatchSim.ConstDecel(2.4, out double r4, axis: new TowerVec3(c3, s3, 0.0)), r4).Run(40.0);
            if (Verbose)
                Console.WriteLine($"  snug gates, leaning 3 deg: {Say(l3)}");
            Check("snug gates: a ship leaning 3 deg is snugged before the strips, nothing on the hull but the pads' spring", l3.SnugAt < l3.FirstStripAt
                && l3.FirstPadAt < l3.FirstStripAt && l3.MinPadColliderGapM >= 0.01 && l3.MinFaceGapM >= 0.0 && l3.Core.State == CatchState.Hold, Say(l3));
        }
        finally
        {
            CatchMachine.Aborts = aborts;
        }
    }

    // Where the snug and the push end: a ship rising back out of CLOSE, ABORT pressed in the snug, RELEASE.
    private static void Ends()
    {
        // A ship that climbs away from 0.35 m over the strips (where the arms are on her by the backstop and a pad touches):
        // ARMED again, the snug let go and the pads' push gone.
        var climb = new CatchSim(CatchSim.Hover(-2.25, 2.0, climb: 1.0)) { UsePlan = false };
        bool snugged = false, pushedInTrack = false;
        climb.Run(20.0, commands: s =>
        {
            snugged |= s.Core.Snug;
            pushedInTrack |= s.Core.State is CatchState.Armed && s.Core.Pads.Bearing;
            return default;
        });
        Check("snug ends: a ship climbing away out of CLOSE lets the snug go, and the pads push nothing outside CLOSE", snugged && !climb.Core.Snug && !pushedInTrack
            && climb.States.Exists(x => x.S == CatchState.Armed && x.T > climb.SnugAt), $"{string.Join(">", climb.States.Select(x => x.S))} snug {climb.SnugAt:0.00}");
        // ABORT pressed while snug, before CONTACT: the arms open, the push is gone at once.
        var ab = new CatchSim(CatchSim.Hover(-2.0, 6.0)) { UsePlan = false };
        bool pressed = false, pushedAfter = false;
        ab.Run(20.0, commands: s =>
        {
            if (pressed && s.Core.Pads.Bearing)
                pushedAfter = true;
            if (!pressed && s.Core.Snug && s.Core.Pads.BothBearing)
            {
                pressed = true;
                return new CatchCommands { Abort = true };
            }
            return default;
        });
        Check("snug ends: ABORT in the snug opens the arms and the pads push nothing from then", pressed && !pushedAfter && ab.States.Exists(x => x.S == CatchState.Abort),
            string.Join(">", ab.States.Select(x => x.S)));
        // RELEASE from HOLD: nothing of the pads' spring comes back.
        var rel = Heaved(CatchSim.ConstDecel(2.4, out double r), r);
        bool released = false, pushedInRelease = false;
        rel.Run(30.0, commands: s =>
        {
            pushedInRelease |= s.Core.State == CatchState.Release && s.Core.Pads.Bearing;
            if (!released && s.Core.State == CatchState.Hold && s.Core.Machine.Clamped)
            {
                released = true;
                return new CatchCommands { Release = true };
            }
            return default;
        });
        Check("snug ends: RELEASE from HOLD brings no pad push back", released && !pushedInRelease && rel.States.Exists(x => x.S == CatchState.Release),
            string.Join(">", rel.States.Select(x => x.S)));
    }
}
