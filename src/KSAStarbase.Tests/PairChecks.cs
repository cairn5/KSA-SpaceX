using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>
/// The arm modifications (2026-11-29, the user: "the chopsticks sit parallel when they've caught the booster rather than
/// pinching"; the two arms rotate together, so both move without moving relative to one another; no carry back): the
/// beams parallel and snug on the 9 m ship at rest (the hinges where they were), the pair swing toward an off-axis ship,
/// the pins' reach of the turned rails, the pair rule in the core and in the limiter, and the off-axis catches.
/// </summary>
internal static class PairChecks
{
    private const double Deg = TowerKinematics.DegToRad;

    public static void Run()
    {
        Geometry();
        Limiter();
        OffAxis();
        AlongClamp();
    }

    private static ShipAxis Vertical(double y, double z) => new(new TowerVec3(CatchSim.DatumX, y, z), new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), default);

    private static void Geometry()
    {
        (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
        var sim = new CatchSim(CatchSim.ConstDecel(2.4, out _));
        ArmFrame port = sim.Port, stbd = sim.Stbd;
        double r = p.BodyRadiusM;

        // Parallel and snug on the 9 m ship at rest: the rail faces 4.60 m from her axis all along (R + the snug's 0.02 + the
        // pad's 0.08 proud), so the pads' faces sit at the snug gap at yaw 0 (display 0).
        ShipAxis centre = Vertical(CatchSim.TargetY, 0.0);
        double railRoot = port.RailDistance(0.0, new TowerVec3(CatchSim.DatumX, port.HingeY + a.RailRootAlongM, 0.0));
        double railTip = port.RailDistance(0.0, new TowerVec3(CatchSim.DatumX, port.HingeY + a.RailTipAlongM, 0.0));
        Check("A1: at rest (yaw 0) the rail faces run parallel 4.60 m off the catch axis, root to tip", Math.Abs(railRoot - 4.60) < 1e-9 && Math.Abs(railTip - 4.60) < 1e-9,
            $"{railRoot:0.000} / {railTip:0.000} m");
        Check("A1: ... the pads' faces at the snug's gap there", Math.Abs(port.PadGap(0.0, centre, r) - a.Pads.SnugGapM) < 1e-9 && Math.Abs(stbd.PadGap(0.0, centre, r) - a.Pads.SnugGapM) < 1e-9,
            $"{port.PadGap(0.0, centre, r):0.0000} m");
        double floorP = port.Target(r + a.GapM, centre, out ArmReach rf), floorS = stbd.Target(r + a.GapM, centre, out _);
        // The closed pose, the floor's 5 cm gap: both arms 0.08 deg open of rest, the beams 0.16 deg off parallel (they converged
        // 6.9 deg on the old wide beams, the tips 1.6 m nearer the hull than the roots).
        double spread = (floorP + floorS) / Deg;
        Check("A1: the floor (R + 0.05) on her is +0.08 deg each, the pair 0.16 deg off parallel", Math.Abs(floorP / Deg - 0.08) < 0.005 && Math.Abs(floorS - floorP) < 1e-12
            && rf == ArmReach.None && spread < 0.2, $"{floorP / Deg:0.000} deg each");

        // The Blender sweep's pair gap (tools/blender/starbase/pair_sweep.py, 2026-11-29: nearest the limit at port 15 / stbd
        // -28, 1.136 m) is this one: the same faces, root and tip and pad.
        double g15 = CatchGeometry.PairGap(port, 15.0 * Deg, stbd, -28.0 * Deg);
        Check("A2: the pair gap is the clash sweep's (port 15 / starboard -28: 1.136 m)", Math.Abs(g15 - 1.136) < 0.002, $"{g15:0.0000} m");
        double g0 = CatchGeometry.PairGap(port, 0.0, stbd, 0.0);
        Check("A2: at rest the pair gap is the pads' faces across the rails, 9.12 m", Math.Abs(g0 - 9.12) < 1e-6, $"{g0:0.0000} m");
        // Both closed in together the tips meet at 7.49 deg; the pair rule holds them a metre apart, at 6.68.
        double sym = 0.0;
        for (double k = 0.0; k < 10.0; k += 0.001)
            if (CatchGeometry.PairGap(port, -k * Deg, stbd, -k * Deg) < a.PairClearM)
            {
                sym = k;
                break;
            }
        Check("A2: both arms closing in together stop 6.68 deg in (the tips a metre apart; they meet at 7.49)", Math.Abs(sym - 6.68) < 0.02, $"{sym:0.000} deg");
        // The pair rule's limit: an arm's own -28 while the other opens with it (a swing), nearer as the other closes; on the
        // rule's line the gap is the clearance.
        double withOpen = CatchGeometry.PairMin(port, stbd, 28.0 * Deg, true);
        double withRest = CatchGeometry.PairMin(port, stbd, 0.0, true);
        double withClosed = CatchGeometry.PairMin(port, stbd, -5.0 * Deg, true);
        Check("A2: the port arm may swing to its own -28 with the starboard opening with it", Math.Abs(withOpen - port.PhiMin) < 1e-12, $"{withOpen / Deg:0.00} deg");
        Check("A2: ... less with the starboard at rest, less again with it closed in, the gap on the rule's line",
            withRest > port.PhiMin && withClosed > withRest && Math.Abs(CatchGeometry.PairGap(port, withRest, stbd, 0.0) - a.PairClearM) < 1e-6,
            $"{withRest / Deg:0.00} / {withClosed / Deg:0.00} deg");
        bool rising = true;
        for (double phi = -28.0; phi < 30.0; phi += 0.5)
            rising &= CatchGeometry.PairGap(port, (phi + 0.5) * Deg, stbd, -10.0 * Deg) > CatchGeometry.PairGap(port, phi * Deg, stbd, -10.0 * Deg);
        Check("A2: the pair gap grows as an arm opens (the rule's solve)", rising);

        // The pair swing toward an off-axis ship: each arm's floor about her, the pair turned together, spread nil, the beams
        // parallel to each other and to her, and the pins over both rails out to 5 m across; 6 m is past them.
        foreach (double e in new[] { 2.0, -3.0, 4.3, -4.3, 5.0, -5.0 })
        {
            ShipAxis off = Vertical(CatchSim.TargetY, e);
            double fp = port.Target(r + a.GapM, off, out ArmReach rp), fs = stbd.Target(r + a.GapM, off, out ArmReach rs);
            double swing = (fp - fs) / 2.0 / Deg, kappa = (fp + fs) / 2.0 / Deg;
            double pp = port.PinPastFace(fp, off, p), ps = stbd.PinPastFace(fs, off, p);
            // The faces' distance from her axis line along each beam, root to tip: the same all along (parallel to her).
            double worst = 0.0;
            foreach ((ArmFrame f, double phi) in new[] { (port, fp), (stbd, fs) })
                for (double u = a.RailRootAlongM; u <= a.RailTipAlongM; u += 2.0)
                {
                    TowerVec3 face = f.FacePoint(phi, u, a.RailFaceM);
                    worst = Math.Max(worst, Math.Abs(f.RailDistance(phi, off.C) - Math.Abs(TowerVec3.Dot(face - off.C, f.Inward(phi)))));
                }
            Check($"A3: {e:+0.0;-0.0} m across: the pair swings {swing:0.00} deg together (spread under 0.25 deg), in reach, the pins over both rails",
                rp == ArmReach.None && rs == ArmReach.None && Math.Abs(kappa) < 0.25 && Math.Sign(swing) == Math.Sign(e) && pp >= CatchCore.RailOverlapM && ps >= CatchCore.RailOverlapM,
                $"spread {kappa:0.000} deg, pins {pp:0.000} / {ps:0.000} m past the faces");
        }
        // How far across the pins reach the turned rails, both ways: past the 5 m capture box (past about 4.8 m off the pads
        // meet her off their station and the rail line sets the floor, R + 0.05 from the face, so the rail comes in), and an
        // unrolled ship's pins leave a rail short of 7.5 m. The old arms reached 1.6-1.85 m, on their -8 deg stops.
        double reach = double.PositiveInfinity;
        foreach (int side in new[] { 1, -1 })
            for (double e = 0.0; e < 9.0; e += 0.01)
            {
                ShipAxis off = Vertical(CatchSim.TargetY, side * e);
                double fp = port.Target(r + a.GapM, off, out ArmReach rp), fs = stbd.Target(r + a.GapM, off, out ArmReach rs);
                if (rp != ArmReach.None || rs != ArmReach.None || Math.Min(port.PinPastFace(fp, off, p), stbd.PinPastFace(fs, off, p)) < CatchCore.RailOverlapM)
                {
                    reach = Math.Min(reach, e);
                    break;
                }
            }
        Check("A3: an unrolled ship's pins reach the turned rails to past the 5 m capture box, short of 7.5 m (the reach is the pins')",
            reach > CatchCore.CaptureLateralM && reach < 7.5, $"{reach:0.00} m");
        // A ship rolled with the swing (her pin line along the turned rails) has the reach back; against it, none.
        double rho = Math.Atan2(4.3, 21.5);
        var rolledWith = new ShipAxis(new TowerVec3(CatchSim.DatumX, CatchSim.TargetY, 4.3), new TowerVec3(1, 0, 0), new TowerVec3(0, -Math.Sin(rho), Math.Cos(rho)), default);
        var rolledAgainst = rolledWith with { Pin = new TowerVec3(0, Math.Sin(rho), Math.Cos(rho)) };
        double fw = port.Target(r + a.GapM, rolledWith, out _), fws = stbd.Target(r + a.GapM, rolledWith, out _);
        Check("A3: the roll is to the arms: 0 for a ship 4.3 m off rolled with the swing, twice the swing rolled against it",
            CatchGeometry.RollDeg(rolledWith, port, fw, stbd, fws) < 0.2 && Math.Abs(CatchGeometry.RollDeg(rolledAgainst, port, fw, stbd, fws) - 2.0 * rho / Deg) < 0.3,
            $"{CatchGeometry.RollDeg(rolledWith, port, fw, stbd, fws):0.00} / {CatchGeometry.RollDeg(rolledAgainst, port, fw, stbd, fws):0.00} deg");
    }

    // The live tower (mod/KSAStarbaseTowers.toml as Bundle writes it) with its arms' pair rule.
    private static TowerSpec? LiveTower()
    {
        string[] live = LiveLines();
        TowerSpec? tower = ParseOne(live, "live", out _);
        var arms = new List<CatchArmsSpec>();
        CatchDeclarationFile.Parse(live, "live", arms, [], []);
        return tower == null || arms.Count != 1 ? null : TowerRegistry.WithPairs(tower, arms[0]);
    }

    private static void Limiter()
    {
        TowerSpec? tower = LiveTower();
        if (tower == null || tower.Pairs.Length != 1)
        {
            Check("A4: the live tower reads with its arms' pair rule", false);
            return;
        }
        PairLimitSpec pair = tower.Pairs[0];
        int port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD");
        Check("A4: the live arms close to -28 each (value -88) and open to 60, with the pair rule on them",
            pair.Port == port && pair.Starboard == stbd && tower.Actuators[port].Min == -88.0 && tower.Actuators[stbd].Min == -88.0
            && tower.Actuators[port].Display(tower.Actuators[port].Min) == -28.0 && Math.Abs(pair.PortFrame.Spec.PairClearM - 1.0) < 1e-12);
        Check("A4: the live CLOSE preset is the parallel pose (yaw 0 each)", tower.Preset("CLOSE") is { } close && close.Values.Contains((port, -60.0)) && close.Values.Contains((stbd, -60.0)));

        // Both commanded fully closed by hand: the limiter never lets the pair past its rule, and they come to rest on it.
        var m = new TowerMotion(tower.Actuators.Length);
        TowerLimiter.SetCommand(tower, m, port, -88.0);
        TowerLimiter.SetCommand(tower, m, stbd, -88.0);
        bool kept = true;
        double least = double.PositiveInfinity;
        for (int k = 0; k < 60 * 60; k++)
        {
            TowerLimiter.Step(tower, m, 1.0 / 60.0);
            double g = CatchGeometry.PairGap(pair.PortFrame, pair.PortFrame.PhiOfValue(m.Current[port]), pair.StbdFrame, pair.StbdFrame.PhiOfValue(m.Current[stbd]));
            least = Math.Min(least, g);
            kept &= g >= 1.0 - 1e-6;
        }
        Check("A4: both arms closed by hand stop on the pair rule, never past it", kept && Math.Abs(least - 1.0) < 0.01 && !m.Moving,
            $"least gap {least:0.000} m, at {tower.Actuators[port].Display(m.Current[port]):0.00} / {tower.Actuators[stbd].Display(m.Current[stbd]):0.00} deg");
        Check("A4: ... and InterlocksAllow judges the pair the same", tower.InterlocksAllow(m.Current) && !tower.InterlocksAllow(SetPair(m.Current, port, stbd, -75.0, -75.0)));

        // A swing by hand: port to -28 (yaw), starboard to +28: the pair turns together and reaches it, unclamped.
        var s = new TowerMotion(tower.Actuators.Length);
        TowerLimiter.SetCommand(tower, s, port, -88.0);
        TowerLimiter.SetCommand(tower, s, stbd, -32.0);
        for (int k = 0; k < 60 * 60; k++)
            TowerLimiter.Step(tower, s, 1.0 / 60.0);
        Check("A4: a swing by hand (port to -28, starboard to +28) is reached: the pair turned together",
            Math.Abs(s.Current[port] - -88.0) < 1e-9 && Math.Abs(s.Current[stbd] - -32.0) < 1e-9, $"{s.Current[port]:0.00} / {s.Current[stbd]:0.00}");

        // A pose the catch drives into the other arm is held on the rule.
        var d = new TowerMotion(tower.Actuators.Length);
        d.Current[port] = -70.0;
        d.Current[stbd] = -70.0;
        d.Driven[port] = d.Driven[stbd] = true;
        TowerLimiter.Step(tower, d, 1.0 / 60.0);
        double gd = CatchGeometry.PairGap(pair.PortFrame, pair.PortFrame.PhiOfValue(d.Current[port]), pair.StbdFrame, pair.StbdFrame.PhiOfValue(d.Current[stbd]));
        Check("A4: driven poses into each other (yaw -10 each) are held on the rule", gd >= 1.0 - 1e-6 && d.DrivenClamped[port], $"gap {gd:0.000} m");

        // A save from before the beams moved in, both arms on the old -8 deg stop (value -68): restored inside the rule.
        var r = new TowerMotion(tower.Actuators.Length);
        double[] saved = new double[tower.Actuators.Length];
        saved[port] = saved[stbd] = -68.0;
        bool changed = TowerLimiter.Restore(tower, r, saved);
        Check("A4: a save with both arms at the old -8 deg stop is restored inside the pair rule", changed && tower.InterlocksAllow(r.Current) && r.Current[stbd] == -68.0,
            $"{r.Current[port]:0.00} / {r.Current[stbd]:0.00}, gap {CatchGeometry.PairGap(pair.PortFrame, pair.PortFrame.PhiOfValue(r.Current[port]), pair.StbdFrame, pair.StbdFrame.PhiOfValue(r.Current[stbd])):0.000000}");
    }

    private static double[] SetPair(double[] v, int p, int s, double pv, double sv)
    {
        double[] c = (double[])v.Clone();
        c[p] = pv;
        c[s] = sv;
        return c;
    }

    // The off-axis catches: the pair swings to her, the arms parallel on her, the pins on both rails, no carry back.
    private static void OffAxis()
    {
        foreach (double e in new[] { 2.0, -2.0, 3.0, -3.0, 4.3, -4.3, 5.0 })
        {
            string name = $"A5: lateral miss {e:+0.0;-0.0} m";
            ShipScript script = CatchSim.ConstDecel(2.4, out double rest, 30.0, 3.0, ez: e);
            var s = new CatchSim(script) { PlanUntil = rest };
            double maxSpread = 0.0, minPair = double.PositiveInfinity, cradleMove = 0.0, cradleY = double.NaN, cradleZ = double.NaN, pinMin = double.PositiveInfinity;
            s.Observe = (sim, truth, st) =>
            {
                double pp = sim.Port.PhiOfValue(sim.Value(0)), ps = sim.Stbd.PhiOfValue(sim.Value(1));
                minPair = Math.Min(minPair, CatchGeometry.PairGap(sim.Port, pp, sim.Stbd, ps));
                if (st is CatchState.Close or CatchState.Clamp or CatchState.Hold && truth.C.X - CatchSim.DatumX < 1.0)
                    maxSpread = Math.Max(maxSpread, Math.Abs(pp + ps) / 2.0 / Deg);
                // The pins in the strips' stroke and on down: over their rails.
                if (st is CatchState.Close or CatchState.Clamp or CatchState.Hold && sim.Core.PinHeight <= sim.Arms.Strips.StrokeM)
                {
                    pinMin = Math.Min(pinMin, Math.Min(sim.Port.PinPastFace(pp, truth, sim.Point), sim.Stbd.PinPastFace(ps, truth, sim.Point)));
                }
                if (sim.Core.Snug && double.IsFinite(sim.Core.CradleY))
                {
                    if (double.IsNaN(cradleY))
                    {
                        cradleY = sim.Core.CradleY;
                        cradleZ = sim.Core.CradleZ;
                    }
                    cradleMove = Math.Max(cradleMove, Math.Abs(sim.Core.CradleZ - cradleZ) + Math.Abs(sim.Core.CradleY - cradleY));
                }
            };
            s.Run();
            string states = string.Join(">", s.States.Select(x => x.S));
            Check($"{name}: caught (HOLD)", s.Core.State == CatchState.Hold && s.Core.Machine.Clamped, $"{states} {s.Core.Machine.Reason}");
            Check($"{name}: the arms closed parallel on her (spread under 0.25 deg from the pins 1 m up)", maxSpread < 0.25, $"{maxSpread:0.000} deg");
            Check($"{name}: the pins over both rails from the strip tops down", pinMin >= CatchCore.RailOverlapM - 1e-3, $"{pinMin:0.000} m past the faces");
            Check($"{name}: the rail faces never within the pair rule's metre of each other", minPair >= 1.0 - 1e-6, $"{minPair:0.000} m");
            Check($"{name}: no carry back: the cradle stays where it latched (she stays off the axis)", double.IsFinite(cradleY) && cradleMove < 1e-6 && Math.Abs(cradleZ - e) < 0.05, $"cradle at {cradleZ:0.000}, moved {cradleMove:0.000} m");
        }

        // Her pin line rolled against the swing (relative roll twice it): out of the pins' reach, so no catch on it.
        {
            double rho = 8.0 * Deg;
            ShipScript script = CatchSim.ConstDecel(2.4, out double rest, 30.0, 3.0, ez: 4.3, pin: new TowerVec3(0, Math.Sin(rho), Math.Cos(rho)));
            var s = new CatchSim(script) { PlanUntil = rest }.Run();
            Check("A5: 4.3 m across rolled 8 deg against the swing: not caught (the pins off the rails)",
                s.Core.State != CatchState.Hold && double.IsNaN(s.ContactAt), $"{string.Join(">", s.States.Select(x => x.S))} {s.Core.Machine.Reason}");
        }

        // The roll abort's limit is the pins' at each rail's face where the arm stands on its floor (review 2026-11-30): near
        // the target the pads set the floor and it is about 13.2 deg; past about 4.8 m across the rail line does (its face
        // R + gap off her at the arm's top or bottom, nearer at the datum than the pad's station put it), and the limit grows:
        // about 14.4 deg at 5 m, 14.6 deg at 5.2 m. The old fixed face (R + gap + the pad's proud) put it at 13.17 deg
        // everywhere, under the 13.1-13.6 deg swing of an unrolled ship 5.0-5.2 m out whose pins were over both rails.
        {
            (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
            var sim = new CatchSim(CatchSim.ConstDecel(2.4, out _));
            ArmFrame port = sim.Port, stbd = sim.Stbd;
            double r = p.BodyRadiusM;
            double Limit(double e, out double roll, out bool agree)
            {
                ShipAxis off = Vertical(CatchSim.TargetY, e);
                double lim = double.PositiveInfinity;
                roll = 0.0;
                agree = true;
                foreach (ArmFrame f in new[] { port, stbd })
                {
                    double phi = Math.Clamp(f.Target(r + a.GapM, off, out _), f.PhiMin, f.PhiMax);
                    double l = f.PinRollLimitDeg(phi, off, p, CatchCore.RailOverlapM);
                    lim = Math.Min(lim, l);
                    roll = Math.Max(roll, f.RollToDeg(phi, off));
                    // The limit and the pins' own measure agree: rolled either side of the limit, the pin is on or off.
                    foreach (double d in new[] { -0.05, 0.05 })
                    {
                        // The pin line at l + d from this arm's normal: the normal turned by that in the horizontal.
                        double rho = (l + d) * Deg;
                        TowerVec3 n = f.Inward(phi);
                        TowerVec3 pin = new(0.0, n.Y * Math.Cos(rho) - n.Z * Math.Sin(rho), n.Z * Math.Cos(rho) + n.Y * Math.Sin(rho));
                        bool on = f.PinPastFace(phi, off with { Pin = pin }, p) >= CatchCore.RailOverlapM;
                        agree &= on == d < 0.0;
                    }
                }
                return lim;
            }
            double l0 = Limit(0.0, out _, out bool g0), l5 = Limit(5.0, out double s5, out bool g5), l52 = Limit(-5.2, out double s52, out bool g52);
            Check("A5: the roll limit is the pins' at each rail's face on its floor: about 13.2 deg on target, more where the rail line sets the floor, over the swing",
                Math.Abs(l0 - 13.17) < 0.1 && l5 > s5 + 1.0 && l52 > s52 + 0.5 && l5 > 13.17 + 1.0 && g0 && g5 && g52,
                $"{l0:0.00} on target; {l5:0.00} at +5.0 (swing {s5:0.00}); {l52:0.00} at -5.2 (swing {s52:0.00}) deg; agree {g0}/{g5}/{g52}");
        }
        // The box's edge, with the aborts on: 5 m across, her pin line along the tower and rolled 0.8 deg against the swing
        // (13.9 deg to the arms, over the old 13.17, under the rails' 14.4): her pins over both rails, so caught, not waved
        // off on ROLL; unrolled, with over a degree to spare (it was 0.08 deg).
        foreach ((double rollDeg, double margin) in new[] { (0.0, 1.0), (0.8, 0.3) })
        {
            double rho = rollDeg * Deg;
            ShipScript script = CatchSim.ConstDecel(2.4, out double rest, 30.0, 3.0, ez: 5.0, pin: new TowerVec3(0, Math.Sin(rho), Math.Cos(rho)));
            double worstMargin = double.PositiveInfinity;
            var s = new CatchSim(script) { PlanUntil = rest };
            s.Observe = (x, truth, st) =>
            {
                if (double.IsFinite(x.Core.RollLimitDeg) && x.Core.Dz < CatchCore.RollBelowDz)
                    worstMargin = Math.Min(worstMargin, x.Core.RollLimitDeg - x.Core.RollDeg);
            };
            s.Run();
            Check($"A5: 5.0 m across rolled {rollDeg:0.0} deg against the swing, aborts on: caught, the roll inside its limit by {margin:0.0} deg",
                s.Core.State == CatchState.Hold && s.Core.Machine.Clamped && worstMargin > margin,
                $"{string.Join(">", s.States.Select(x => x.S))} {s.Core.Machine.Reason}; least margin {worstMargin:0.00} deg");
        }

        // r3 p4 (20:50 on 2026-11-29): the ship off along the arms toward the tower (ey -2.7 at the arms' band, -4.4 by the
        // end), 1 m across. On the old pinched beams the rail face 4 m toward the tower stood 4.85 m off her axis at the
        // floor, past the pins' 4.79; parallel, it is the floor's 4.63 there too.
        {
            (CatchArmsSpec a, CatchPointSpec p) = CatchSim.Specs();
            var sim = new CatchSim(CatchSim.ConstDecel(2.4, out _));
            ShipAxis toward = Vertical(CatchSim.TargetY - 4.0, -1.0);
            double fp = sim.Port.Target(p.BodyRadiusM + a.GapM, toward, out _), fs = sim.Stbd.Target(p.BodyRadiusM + a.GapM, toward, out _);
            double rp = sim.Port.RailDistance(fp, toward.C), rs = sim.Stbd.RailDistance(fs, toward.C);
            Check("A6: 4 m along the arms toward the tower, 1 m across: the rail faces at the floor 4.63 m off her axis or nearer, the pins over both",
                rp < 4.65 && rs < 4.65 && sim.Port.PinPastFace(fp, toward, p) >= CatchCore.RailOverlapM
                && sim.Stbd.PinPastFace(fs, toward, p) >= CatchCore.RailOverlapM, $"{rp:0.000} / {rs:0.000} m");
            // In the capture box along the arms (2.6 m toward the tower, 1 m across), the aborts off as in the game: caught, the
            // pins over both rails from the strip tops down.
            bool aborts = CatchMachine.Aborts;
            try
            {
                CatchMachine.Aborts = false;
                var s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest, 30.0, 3.0, ez: -1.0, ey: -2.6)) { PlanUntil = rest };
                double pinMin = double.PositiveInfinity;
                s.Observe = (x, truth, st) =>
                {
                    if (st is CatchState.Close or CatchState.Clamp or CatchState.Hold && x.Core.PinHeight <= x.Arms.Strips.StrokeM)
                        pinMin = Math.Min(pinMin, Math.Min(x.Port.PinPastFace(x.Port.PhiOfValue(x.Value(0)), truth, x.Point),
                            x.Stbd.PinPastFace(x.Stbd.PhiOfValue(x.Value(1)), truth, x.Point)));
                };
                s.Run();
                // (Held, the pins on the rails: the pads, 2.6 m off her station, never meet her, so the clamp has nothing to press
                // and CLAMP does not settle to HOLD; see the 2026-11-29 arm-modifications report.)
                Check("A6: 2.6 m along toward the tower, 1 m across (aborts off): Held on the rails, the pins over both from the strip tops down",
                    double.IsFinite(s.HeldAt) && pinMin >= CatchCore.RailOverlapM - 1e-3, $"{string.Join(">", s.States.Select(x => x.S))} pins {pinMin:0.000} m");
            }
            finally
            {
                CatchMachine.Aborts = aborts;
            }
        }
    }

    // arms2 (23:13 on 2026-11-29): a ship seated 0.88 m along the arms with a 2 deg rock. The pad is round and 0.08 m proud
    // of the rail, so past about 0.89 m along the rail's face meets her first: the pads read nothing, the force loop posed
    // the rail off her by the pad's gap, and CLAMP never settled (560 s, the run's budget). The rail's push (filed under
    // other on its side) is now the clamp's reading there, its touch is taken at the rail's gap, and the clamp holds.
    private static void AlongClamp()
    {
        bool aborts = CatchMachine.Aborts;
        try
        {
            CatchMachine.Aborts = false;
            foreach (double ey in new[] { -0.5, -0.88, -0.92, -1.3, 0.9 })
            {
                var s = new CatchSim(CatchSim.ConstDecel(2.4, out double rest, 30.0, 3.0, ez: -0.3, ey: ey)) { PlanUntil = rest };
                s.Run(60.0, 8.0);
                double held = s.States.Find(x => x.S == CatchState.Hold).T;
                bool hold = s.Core.State == CatchState.Hold;
                double push0 = s.LastPadForce[0] + s.LastRailFaceForce[0], push1 = s.LastPadForce[1] + s.LastRailFaceForce[1];
                double cmd = s.Core.Clamps[0].Command;
                Check($"A7: seated {ey:+0.00;-0.00} m along the arms (aborts off): CLAMP settles to HOLD, each arm pushing its command (by the pad or the rail)",
                    hold && Math.Abs(push0 - cmd) <= 0.15 * cmd && Math.Abs(push1 - cmd) <= 0.15 * cmd,
                    $"{string.Join(">", s.States.Select(x => x.S + "@" + x.T.ToString("0.0")))}; pads {s.LastPadForce[0] / 1000:0.0}/{s.LastPadForce[1] / 1000:0.0} kN, rails {s.LastRailFaceForce[0] / 1000:0.0}/{s.LastRailFaceForce[1] / 1000:0.0} kN, command {cmd / 1000:0.0} kN");
            }
        }
        finally
        {
            CatchMachine.Aborts = aborts;
        }
    }
}
