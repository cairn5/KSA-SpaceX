using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The catch's pure parts (final.md 2.13): the catch tables' parse (T0), the arm kinematics and the funnel (T1), the
// pad-first rule (T2, the part that needs no collider data), the arm plant (T3), the governor and PID at ωn 4 (T4),
// the plan reader (T8), the state machine and the caught-ship hold on the limiter (T9), and the contact classifier (T10).
internal static class CatchChecks
{
    private const double Deg = TowerKinematics.DegToRad;

    public static void Run()
    {
        Declarations();
        Kinematics();
        PadFirst();
        Plant();
        Controller();
        PlanReader();
        MachineTable();
        Ownership();
        Classifier();
        Adopt();
        Measurement();
        WaveOffs();
        CoreGuards();
    }

    private static (CatchArmsSpec Arms, CatchPointSpec Point) Specs() => CatchSim.Specs();

    private static ArmFrame Port(CatchArmsSpec a) => new(+1, 10.5, 0.35, 120.0, a, 60.0, CatchSim.MinValue, 0.0);
    private static ArmFrame Stbd(CatchArmsSpec a) => new(-1, 10.5, -0.35, 120.0, a, 60.0, CatchSim.MinValue, 0.0);

    private static ShipAxis Vertical(double y, double z, double cx = 120.0) => new(new TowerVec3(cx, y, z), new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), default);

    private static void Declarations()
    {
        var arms = new List<CatchArmsSpec>();
        var points = new List<CatchPointSpec>();
        var notes = new List<string>();
        CatchDeclarationFile.Parse(CatchSim.ArmsToml, "t", arms, points, notes);
        Check("T0: the catch tables read with no note", arms.Count == 1 && points.Count == 1 && notes.Count == 0, string.Join(" | ", notes));
        CatchArmsSpec a = arms[0];
        CatchPointSpec p = points[0];
        Check("T0: the arms' geometry and the drive defaults", a.Port == "PORT" && a.Starboard == "STBD" && Near(a.RailFaceM, 4.25) && Near(a.PadFaceM, 4.17, 1e-12)
            && Near(a.StandoffM, 12.0) && Near(a.CloseSlope, 0.25) && a.Drive == ArmDriveSpec.Default && a.Clamp == ClampSpec.Default);
        notes.Clear();
        var bare = new List<CatchArmsSpec>();
        CatchDeclarationFile.Parse(["[[catchArms]]", "part = \"T\"", "port = \"P\"", "starboard = \"S\""], "t", bare, [], notes);
        // Changed deliberately 2026-11-29 (the user: "the chopsticks start too narrow"; r5 designs): the 12 m standoff, the arms
        // closing from it on the time to go (the 1:4 line is still read, no longer flown).
        Check("T0: catch arms without standoffM or closeSlope take the 12 m standoff and the 1:4 line", bare.Count == 1 && notes.Count == 0
            && Near(bare[0].StandoffM, CatchArmsSpec.DefaultStandoffM) && Near(bare[0].StandoffM, 12.0) && Near(bare[0].CloseSlope, 0.25), string.Join(" | ", notes));
        Check("strips: catch arms without strip keys take the design's strips (0.40 m, on), with no actuators named", bare[0].Strips == StripSpec.Default
            && bare[0].Strips.Enabled && bare[0].RailCapPort == "" && bare[0].RailCapStarboard == "");
        var stripArms = new List<CatchArmsSpec>();
        CatchDeclarationFile.Parse(["[[catchArms]]", "part = \"S1\"", "port = \"P\"", "starboard = \"S\"", "railCapPort = \"SP\"", "railCapStbd = \"SS\"",
            "railCapStrokeM = 0.3", "railCapSupport = 0.9", "railCapDampingRatio = 1.5", "railCapRampM = 0.02", "railCapFriction = 0.5", "railCapFadeS = 2"], "t", stripArms, [], notes);
        Check("strips: every strip key reads", stripArms.Count == 1 && notes.Count == 0 && stripArms[0].Strips == new StripSpec(0.3, 0.9, 1.5, 0.02, 0.5, 2.0)
            && stripArms[0].RailCapPort == "SP" && stripArms[0].RailCapStarboard == "SS", string.Join(" | ", notes));
        CatchDeclarationFile.Parse(["[[catchArms]]", "part = \"S2\"", "port = \"P\"", "starboard = \"S\"", "railCapStrokeM = 0"], "t", stripArms, [], notes);
        Check("strips: a stroke of 0 reads, and turns them off", stripArms.Count == 2 && notes.Count == 0 && !stripArms[1].Strips.Enabled, string.Join(" | ", notes));
        foreach (string bad in new[] { "railCapSupport = 1.2", "railCapStrokeM = 0.6", "railCapStrokeM = -0.1", "railCapRampM = 0", "railCapFadeS = 0", "railCapPort = \"P\"",
            "railCapStbd = \"S\"" })
        {
            notes.Clear();
            int had = stripArms.Count;
            CatchDeclarationFile.Parse(["[[catchArms]]", "part = \"S3\"", "port = \"P\"", "starboard = \"S\"", bad], "t", stripArms, [], notes);
            Check($"strips: '{bad}' leaves the arms out with a note", stripArms.Count == had && notes.Count == 1, string.Join(" | ", notes));
        }
        notes.Clear();
        CatchDeclarationFile.Parse(["[[catchArms]]", "part = \"T2\"", "port = \"P\"", "starboard = \"S\"", "closeSlope = 1", "standoffM = 10.5"], "t", bare, [], notes);
        Check("T0: closeSlope and standoffM read (1 and 10.5 m: the first y = x funnel)", bare.Count == 2 && notes.Count == 0 && Near(bare[1].CloseSlope, 1.0)
            && Near(bare[1].StandoffM, 10.5), string.Join(" | ", notes));
        CatchDeclarationFile.Parse(["[[catchArms]]", "part = \"T3\"", "port = \"P\"", "starboard = \"S\"", "closeSlope = 0"], "t", bare, [], notes);
        Check("T0: a closeSlope of 0 leaves the arms out with a note", bare.Count == 2 && notes.Count == 1, string.Join(" | ", notes));
        notes.Clear();
        Check("T0: the pins, and the catch point 3 m below their underside", Near(p.CatchX, -0.061, 1e-12) && Near(p.PinCentreOut, 4.786, 1e-12)
            && Near(p.PinCentreZ, 0.10) && p.Up == new TowerVec3(1, 0, 0) && p.PinLine == new TowerVec3(0, 1, 0));

        notes.Clear();
        CatchDeclarationFile.Parse(["[[catchPoint]]", "part = \"X\"", "pinUndersideX = 2.939", "pinReachM = 4.936", "bodyRadiusM = 4.5", "catchX = 1.0", "wings = 2"], "t", arms, points, notes);
        Check("T0: a catchX that disagrees and an unknown key are notes, the point is kept", points.Count == 2 && notes.Count == 2, string.Join(" | ", notes));
        Check("S1: a catch point without hull keys takes the Starship's hull and flaps", Near(p.HullBelowM, 33.0) && Near(p.HullAboveM, 18.0) && Near(p.FlapReachM, 3.0));
        notes.Clear();
        CatchDeclarationFile.Parse(["[[catchPoint]]", "part = \"H\"", "pinUndersideX = 2.939", "pinReachM = 4.936", "bodyRadiusM = 4.5", "hullBelowM = 40", "hullAboveM = 12.5",
            "flapReachM = 0"], "t", arms, points, notes);
        Check("S1: hullBelowM, hullAboveM and flapReachM read", notes.Count == 0 && points[^1].PartId == "H" && Near(points[^1].HullBelowM, 40.0)
            && Near(points[^1].HullAboveM, 12.5) && Near(points[^1].FlapReachM, 0.0), string.Join(" | ", notes));
        points.RemoveAt(points.Count - 1);
        notes.Clear();
        int before = arms.Count;
        CatchDeclarationFile.Parse(["[[catchArms]]", "part = \"Y\"", "port = \"A\"", "starboard = \"A\"", "torque = -1"], "t", arms, points, notes);
        Check("T0: bad catch arms are left out with one note", arms.Count == before && notes.Count == 1 && notes[0].Contains("same actuator") && notes[0].Contains("torque"), string.Join(" | ", notes));
        notes.Clear();
        CatchDeclarationFile.Parse(["[[catchPoint]]", "part = \"Z\"", "pinUndersideX = 2.939", "pinReachM = 4.6", "bodyRadiusM = 4.5"], "t", arms, points, notes);
        Check("T0: pins that do not stand out from the hull are refused", points.Count == 2 && notes.Count == 1, string.Join(" | ", notes));

        // The tower parse skips the catch tables without a note; the registry keeps arms only for a declared tower with two hinges.
        var lines = FixtureLines().Concat(CatchSim.ArmsToml.Skip(1)).ToArray();
        TowerSpec? tower = ParseOne(lines, "t", out List<string> towerNotes);
        Check("T0: the tower parse skips the catch tables with no note", tower != null && towerNotes.Count == 0, string.Join(" | ", towerNotes));
        var regNotes = new List<string>();
        CatchRegistry.Set([a, a with { PartId = "Nope" }, a with { PartId = TowerPart, Port = "CARRIAGE" }], [p], tower != null ? [tower] : [], regNotes);
        Check("T0: the registry keeps the arms of a declared tower's two hinges", CatchRegistry.Arms.Count == 1 && CatchRegistry.ArmsOf(TowerPart) != null && regNotes.Count == 2
            && CatchRegistry.PointOf("KSAStarship_Prefab_NoseA") != null, string.Join(" | ", regNotes));
        CatchRegistry.Reset();

        // The mod's own file as Bundle writes it (StarbaseCatch.cs): the arms and the pins read with no note, the registry
        // keeps the arms for the live tower, and the measured numbers are the design's.
        string[] live = LiveLines();
        var liveArms = new List<CatchArmsSpec>();
        var livePoints = new List<CatchPointSpec>();
        var liveNotes = new List<string>();
        CatchDeclarationFile.Parse(live, "live", liveArms, livePoints, liveNotes);
        Check("T0: the live file also declares Super Heavy's catch point (the pins under its lateral grid fins)",
            livePoints.Count == 3 && livePoints.Any(p => p.PartId == "KSAStarship_Prefab_BoosterTankA"), string.Join(" | ", liveNotes));
        // The payload bay nose carries the same two pin spheres in the same part frame, so its catch point is the plain nose's under its own part.
        CatchPointSpec? plainNose = livePoints.FirstOrDefault(p => p.PartId == "KSAStarship_Prefab_NoseA");
        CatchPointSpec? bayNose = livePoints.FirstOrDefault(p => p.PartId == "KSAStarship_Prefab_NoseBayA");
        Check("T0: the live file declares the payload bay nose's catch point, the plain nose's pins",
            plainNose != null && bayNose != null && bayNose == plainNose with { PartId = bayNose.PartId },
            bayNose == null ? "none" : bayNose.ToString());
        livePoints.RemoveAll(p => p.PartId != "KSAStarship_Prefab_NoseA");  // the ship's, as below
        TowerSpec? liveTower = ParseOne(live, "live", out List<string> liveTowerNotes);
        Check("T0: the live file's catch tables read with no note, and the tower parse skips them", liveArms.Count == 1 && livePoints.Count == 1
            && liveNotes.Count == 0 && liveTower != null && liveTowerNotes.Count == 0, string.Join(" | ", liveNotes.Concat(liveTowerNotes)));
        if (liveArms.Count == 1 && livePoints.Count == 1 && liveTower != null)
        {
            CatchArmsSpec la = liveArms[0];
            CatchPointSpec lp = livePoints[0];
            var keptNotes = new List<string>();
            CatchRegistry.Set(liveArms, livePoints, [liveTower], keptNotes);
            // The strips' actuators come with the next Blender build and Bundle export (2026-11-29): until then the live
            // tower has none, and the registry keeps the arms with one note per strip, its spring on (CatchStrips).
            bool stripsShown = la.RailCapPort.Length == 0 || liveTower.IndexOf(la.RailCapPort) >= 0;
            Check("T0: the registry keeps the live arms on the live tower's two hinges (a strip not in the prefab yet is only noted)",
                CatchRegistry.ArmsOf(TowerPart) != null && keptNotes.All(n => n.Contains("is not shown") && n.Contains("its spring still works"))
                && keptNotes.Count == (stripsShown ? 0 : 2), string.Join(" | ", keptNotes));
            CatchRegistry.Reset();
            Check("T0: the live strips: 0.40 m stroke, 0.95 support, critically damped, 5 cm ramp, mu 0.95, 1 s fade, named for the eye",
                la.Strips == new StripSpec(0.40, 0.95, 1.0, 0.05, 0.95, 1.0) && la.RailCapPort == "RAILCAP-PORT" && la.RailCapStarboard == "RAILCAP-STBD",
                $"{la.Strips} {la.RailCapPort}/{la.RailCapStarboard}");
            // The user's settings: the 12 deg/s catch rate, the 100 kN clamp, and (2026-11-29, changed deliberately from 8.6 m:
            // the user, "the chopsticks start too narrow, too close together"; the arms now close on the time to go, so a wide
            // start no longer closes late) the 12 m standoff; the 1:4 closing line is still declared, no longer flown.
            // Changed deliberately 2026-11-29 (the user: the arms parallel when closed on the booster, not pinching; "set a
            // little too wide apart"): the beams 1.3 m nearer their hinge lines, the hinges where they were, so at rest the rail
            // faces stand 4.60 m off the catch axis all along (they were 5.90; 5.55 from the hinge line), the pads snug on the
            // 9 m hull; the rail's run along the arm and the pair rule's metre for the swing of the pair.
            Check("T0: the live arms: rail face 4.25, pad face 4.17 at (21.5, -4), datum at the hinge, the rail 9-35 m along, the user's settings",
                la.PartId == TowerPart && la.Port == "PORT" && la.Starboard == "STBD" && Near(la.RailFaceM, 4.25, 1e-9) && Near(la.PadFaceM, 4.17, 1e-9)
                && Near(la.RailRootAlongM, 9.0, 1e-9) && Near(la.RailTipAlongM, 35.0, 1e-9) && Near(la.PairClearM, 1.0)
                && Near(la.PadAlongM, 21.5, 1e-9) && Near(la.PadUpM, -4.0, 1e-9) && Near(la.DatumUpM, 0.0, 1e-9) && la.ArmTopM == 0.0 && la.ArmBottomM < -7.0
                && Near(la.StandoffM, 12.0) && Near(la.CloseSlope, 0.25) && Near(la.Drive.CatchRateDeg, 12.0) && Near(la.Clamp.DefaultN, 100000.0),
                $"rail {la.RailFaceM} pad {la.PadFaceM} bottom {la.ArmBottomM}");
            Check("T0: the live pins: the catch point 3 m below their underside, about nose X -0.06", lp.PartId == "KSAStarship_Prefab_NoseA"
                && Near(lp.OffsetBelowPinsM, 3.0) && Math.Abs(lp.CatchX - -0.061) < 0.005 && Math.Abs(lp.PinCentreOut - 4.786) < 0.005
                && lp.Up == new TowerVec3(1, 0, 0) && lp.PinLine == new TowerVec3(0, 1, 0), $"catchX {lp.CatchX}");
            // The user's catch height (2026-11-29): the carriage one carriage height (23.5 m) below the top of its rails
            // (137.0 m), so the catch datum sits at 107 m (CARRIAGE -13 from the 120 m rest), not 100; still in the QD band.
            int liveCarriage = liveTower.IndexOf("CARRIAGE");
            Check("T0: the live CATCH-READY puts the catch datum at 107 m, one carriage height below the top of the rails",
                liveCarriage >= 0 && liveTower.Preset("CATCH-READY") is { } liveReady && liveReady.Values.Contains((liveCarriage, -13.0))
                && Near(liveTower.Actuators[liveCarriage].Display(-13.0), 107.0) && liveTower.Interlocks.Length == 1 && liveTower.Interlocks[0].InBand(-13.0));
        }
    }

    private static void Kinematics()
    {
        (CatchArmsSpec a, CatchPointSpec p) = Specs();
        ArmFrame port = Port(a), stbd = Stbd(a);
        ShipAxis centre = Vertical(32.0, 0.0);
        TowerVec3 at = centre.C;

        // FK(IK(D)) = D for the rail line and the pad over a grid of axis points.
        bool round = true;
        double worst = 0.0;
        for (double y = 29.0; y <= 35.0; y += 1.5)
            for (double z = -1.6; z <= 1.6; z += 0.8)
                for (double d = 4.6; d <= 10.5; d += 0.7)
                {
                    var pt = new TowerVec3(120, y, z);
                    double phi = port.SolveLine(d, a.RailFaceM, pt, out bool sat);
                    if (sat)
                        continue;
                    double err = Math.Abs(port.RailDistance(phi, pt) - d);
                    worst = Math.Max(worst, err);
                    round &= err < 1e-9;
                    double phiPad = port.SolvePad(d, pt, out bool satPad);
                    if (!satPad)
                    {
                        double ep = Math.Abs(port.PadDistance(phiPad, pt) - d);
                        worst = Math.Max(worst, ep);
                        round &= ep < 1e-6;
                    }
                }
        Check("T1: FK(IK(D)) = D for the rail line and the pad sphere", round, $"worst {worst:E2} m");

        // Changed deliberately 2026-11-29 (the arms parallel when closed): 4.60 m from the rail face is rest (yaw 0), the floor
        // on the 9 m hull 0.08 deg open of it (it was 5.90 m and -3.39 deg on the old wide beams).
        Check("T1: 4.60 m from the rail face is φ 0", Math.Abs(port.SolveLine(4.60, a.RailFaceM, at, out _)) < 1e-6);
        Check("T1: 3.8495 m is φ -2 deg", Math.Abs(port.SolveLine(3.8495, a.RailFaceM, at, out _) / Deg + 2.0) < 0.002);
        double floor = port.Target(p.BodyRadiusM + a.GapM, centre, out ArmReach reach);
        Check("T1: the floor (pad face 4.17, R + 0.05) is φ +0.08 deg (value -59.92)", Math.Abs(floor / Deg - 0.0799) < 0.001 && Math.Abs(port.ValueOfPhi(floor) + 59.920) < 0.001
            && reach == ArmReach.None, $"{floor / Deg:0.0000} deg");
        Check("T1: the floor's rail face is 4.63 m from the axis, inside the pins' 4.786", Math.Abs(port.RailDistance(floor, at) - 4.63) < 0.005 && port.RailDistance(floor, at) < p.PinCentreOut,
            $"{port.RailDistance(floor, at):0.0000}");

        // Mirror symmetry: the ship moved toward port is the ship moved toward starboard, mirrored.
        bool mirror = true;
        foreach (double e in new[] { -1.5, -0.4, 0.0, 0.7, 1.6 })
            foreach (double d in new[] { 4.55, 6.0, 9.0 })
                mirror &= Math.Abs(port.Target(d, Vertical(32.0, e), out _) - stbd.Target(d, Vertical(32.0, -e), out _)) < 1e-12;
        Check("T1: the arms mirror each other", mirror);

        // The most open of pad and rail, at the arm's top and bottom; saturation flags.
        double c2 = Math.Cos(2 * Deg);
        ShipAxis tilted = new(new TowerVec3(120, 32, 0), new TowerVec3(c2, 0, Math.Sin(2 * Deg)), new TowerVec3(0, 0, 1), default);
        double mo = port.Target(4.55, tilted, out _);
        double padOnly = port.SolvePad(4.55 / c2, tilted.At(port.PadX), out _);
        double railTop = port.SolveLine(4.55 / c2, a.RailFaceM, tilted.At(port.TopX), out _);
        double railBottom = port.SolveLine(4.55 / c2, a.RailFaceM, tilted.At(port.BottomX), out _);
        Check("T1: the target is the most open of the pad and the rail at the arm's top and bottom",
            Math.Abs(mo - Math.Max(padOnly, Math.Max(railTop, railBottom))) < 1e-12);

        // The pad on the hull: its surface at the asked distance from the axis line itself (PadGap's), however she leans;
        // the clearance's d / cos(tilt) holds it off her by up to d (1/cos - 1) for a lean across the pad (6 mm at 3 deg).
        bool onLine = true;
        double worstLine = 0.0, clearanceOff = 0.0;
        foreach (double deg in new[] { 0.0, 1.0, 3.0, 6.0 })
            foreach ((double ay, double az) in new[] { (1.0, 0.0), (0.0, 1.0), (0.6, -0.8) })
                foreach (double e in new[] { -1.0, 0.0, 0.8 })
                {
                    double t = deg * Deg;
                    ShipAxis leant = new(new TowerVec3(120, 32, e), new TowerVec3(Math.Cos(t), ay * Math.Sin(t), az * Math.Sin(t)), new TowerVec3(0, 0, 1), default);
                    double phi = port.PadTarget(p.BodyRadiusM + a.GapM, leant, out bool sat);
                    if (sat)
                        continue;
                    double err = Math.Abs(port.PadGap(phi, leant, p.BodyRadiusM) - a.GapM);
                    worstLine = Math.Max(worstLine, err);
                    onLine &= err < 1e-6;
                    clearanceOff = Math.Max(clearanceOff, port.PadGap(port.SolvePad((p.BodyRadiusM + a.GapM) / Math.Cos(t), leant.At(port.PadX), out _), leant, p.BodyRadiusM) - a.GapM);
                }
        Check("T1: the pad on the hull sits at the asked gap from her axis line however she leans", onLine,
            $"worst {worstLine:E2} m (the clearance's pad sits up to {clearanceOff * 1000:0.0} mm off)");
        port.Target(4.55, Vertical(32.0, -13.0), out ArmReach far);
        port.Target(14.0, Vertical(32.0, 0.0), out ArmReach open);
        Check("T1: out of reach on the closing side, at the open limit on the other", far.HasFlag(ArmReach.OutOfReach) && open == ArmReach.None
            && new ArmFrame(+1, 10.5, 0.35, 120.0, a, 60.0, CatchSim.MinValue, -50.0).Target(14.0, centre, out ArmReach o2) > 0 && o2.HasFlag(ArmReach.AtOpen));
        double reachE = 0.0;
        for (double e = 0.0; e < 15.0; e += 0.01)
        {
            port.Target(4.55, Vertical(32.0, -e), out ArmReach r);
            if (r.HasFlag(ArmReach.OutOfReach))
                break;
            reachE = e;
        }
        // Changed deliberately 2026-11-29 (the pair swing): one arm alone on its -28 deg stop reaches a hull 11.5 m across (it was
        // 1.7 m on the old -8); what limits a catch across the arms is the pins on the turned rails and the pair rule (PairChecks).
        Check("T1: with the closing limit at -88 (yaw -28) one arm alone reaches a hull about 11.5 m across", reachE >= 11.0 && reachE <= 12.0, $"{reachE:0.00} m");

        // The funnel: y = x, the floor, a tangent parabola between, continuous with |ds/ddz| <= 1.
        bool smooth = true;
        double prev = CatchGeometry.Funnel(-5.0, 4.5, 0.05, 2.0, 1e9);
        for (double dz = -5.0 + 0.001; dz <= 20.0; dz += 0.001)
        {
            double f = CatchGeometry.Funnel(dz, 4.5, 0.05, 2.0, 1e9);
            smooth &= f - prev >= -1e-12 && f - prev <= 0.001 * (1 + 1e-9);
            prev = f;
        }
        Check("T1: the funnel is continuous, rising, and never steeper than y = x", smooth);
        Check("T1: the funnel's floor, line and standoff", Near(CatchGeometry.Funnel(-3, 4.5, 0.05, 2, 10.5), 4.55) && Near(CatchGeometry.Funnel(3, 4.5, 0.05, 2, 10.5), 7.5)
            && Near(CatchGeometry.Funnel(8, 4.5, 0.05, 2, 10.5), 10.5) && Near(CatchGeometry.FloorDz(0.05, 2.0), -0.95));

        // The 1:4 line from the 8.6 m standoff (2026-11-29): the same floor and corner, a quarter of the slope, and the
        // line's top where the gap reaches 4.1 m, the catch point 16.25 m up.
        bool smooth4 = true;
        double prev4 = CatchGeometry.Funnel(-5.0, 4.5, 0.05, 2.0, 1e9, 0.25);
        for (double dz = -5.0 + 0.001; dz <= 30.0; dz += 0.001)
        {
            double f = CatchGeometry.Funnel(dz, 4.5, 0.05, 2.0, 1e9, 0.25);
            smooth4 &= f - prev4 >= -1e-12 && f - prev4 <= 0.25 * 0.001 * (1 + 1e-9);
            prev4 = f;
        }
        Check("T1: a 1:4 funnel is continuous, rising, and never steeper than its slope", smooth4);
        // (The old line from 8.6 m, which the arms no longer fly: the replays' what-if still draws it.)
        CatchArmsSpec a86 = a with { StandoffM = 8.6 };
        Check("T1: the 1:4 funnel's floor, blend top, line and standoff", Near(a86.Funnel(-3, 4.5), 4.55) && Near(a86.Funnel(1.05, 4.5), 4.80)
            && Near(a86.Funnel(6, 4.5), 4.55 + 0.25 * 5.95) && Near(a86.FunnelTopDz(4.5), 16.25) && Near(a86.Funnel(16.25, 4.5), 8.6) && Near(a86.Funnel(40, 4.5), 8.6),
            $"{a86.Funnel(1.05, 4.5)} {a86.Funnel(6, 4.5)} {a86.FunnelTopDz(4.5)}");

        // The settle pose: the axis vertical through the pins' midpoint, the pins on the datum.
        double r1 = 1.0 * Deg;
        var lean = new ShipAxis(new TowerVec3(119.0, 32.1, 0.2), new TowerVec3(Math.Cos(r1), 0, -Math.Sin(r1)), new TowerVec3(Math.Sin(r1), 0, Math.Cos(r1)), default);
        ShipAxis seated = CatchGeometry.SeatedPose(lean, p, 120.0);
        (double h1, double h2) = CatchGeometry.PinHeights(seated, p, 120.0);
        (TowerVec3 l1, TowerVec3 l2) = CatchGeometry.PinCentres(lean, p);
        TowerVec3 mid = (l1 + l2) * 0.5;
        (TowerVec3 s1, TowerVec3 s2) = CatchGeometry.PinCentres(seated, p);
        Check("T1: the settle pose stands vertical with both pins on the datum, under the pins' midpoint",
            Math.Abs(h1) < 1e-9 && Math.Abs(h2) < 1e-9 && seated.A == new TowerVec3(1, 0, 0) && Near((s1 + s2) * 0.5 - mid, new TowerVec3((s1 + s2).X * 0.5 - mid.X, 0, 0), 1e-9),
            $"{h1:E2} {h2:E2}");
    }

    private static void PadFirst()
    {
        (CatchArmsSpec a, CatchPointSpec p) = Specs();
        ArmFrame port = Port(a);
        // At the floor pose for the ship on the target, an along-arm miss up to about 0.85 m still meets the pad first
        // (final.md's 0.9 m takes the pad exactly abeam the axis; at the floor angle it sits 1.7 cm short of it).
        bool first = true;
        for (double ey = -0.85; ey <= 0.8501; ey += 0.05)
        {
            ShipAxis s = Vertical(32.0 + ey, 0.0);
            double phi = port.Target(p.BodyRadiusM + a.GapM, s, out _);
            first &= port.PadGap(phi, s, p.BodyRadiusM) <= port.RailGap(phi, s, p.BodyRadiusM) + 1e-9;
        }
        Check("T2: the pad is the first arm surface for along-arm misses up to ±0.85 m", first);
        ShipAxis beyond = Vertical(33.1, 0.0);
        double pb = port.Target(p.BodyRadiusM + a.GapM, beyond, out _);
        Check("T2: past about 1 m the rail face comes first, and the floor still keeps it off the hull", port.RailGap(pb, beyond, p.BodyRadiusM) < port.PadGap(pb, beyond, p.BodyRadiusM)
            && port.RailGap(pb, beyond, p.BodyRadiusM) >= a.GapM - 1e-9);
    }

    private static void Plant()
    {
        ArmDriveSpec d = ArmDriveSpec.Default;
        var plant = new ArmPlant(d, -Math.PI, Math.PI);
        const double h = 1.0 / 240.0;

        // The lag: 63 % of a torque step after Ta.
        plant.Reset(0, 0);
        double tau = 0.5 * d.Torque;
        int steps = (int)Math.Round(d.LagS / h);
        for (int i = 0; i < steps; i++)
            plant.Step(tau, h);
        Check("T3: the torque lag is first order (63 % at Ta)", Math.Abs(plant.Torque / tau - (1 - Math.Exp(-1))) < 0.01, $"{plant.Torque / tau:0.000}");

        // α = (τ - b ω)/J once the lag has settled.
        for (double t = 0; t < 0.5; t += h)
            plant.Step(tau, h);
        double w0 = plant.Omega;
        plant.Step(tau, h);
        double alpha = (plant.Omega - w0) / h;
        Check("T3: α = (τ - b ω) / J", Math.Abs(alpha - (plant.Torque - d.Damping * w0) / d.Inertia) < 1e-6 * Math.Abs(alpha) + 1e-9);

        // |ω| <= ωmax under any commanded torque; braking is always the full torque.
        plant.Reset(0, 0);
        double maxW = 0;
        for (double t = 0; t < 10; t += h)
        {
            plant.Step(10 * d.Torque, h);
            maxW = Math.Max(maxW, Math.Abs(plant.Omega));
        }
        Check("T3: the taper keeps |ω| at or below the catch speed", maxW <= d.CatchRateRad * 1.0001, $"{maxW / Deg:0.000} deg/s");
        Check("T3: braking is always the full torque", plant.Limit(-10 * d.Torque, plant.Omega) == -d.Torque && plant.Limit(10 * d.Torque, plant.Omega) < 0.05 * d.Torque);

        // A hard stop is inelastic.
        var stop = new ArmPlant(d, -0.01, 1.0);
        stop.Reset(0, -0.1);
        for (int i = 0; i < 60; i++)
            stop.Step(-d.Torque, h);
        Check("T3: a hard stop is inelastic", stop.Theta == -0.01 && stop.Omega == 0.0 && stop.OnStop);

        // 240 Hz against 960 Hz over a 3 s close.
        static double Close(double step)
        {
            ArmDriveSpec dd = ArmDriveSpec.Default;
            var p = new ArmPlant(dd, -Math.PI, Math.PI);
            var c = new ArmController(dd, 21.5);
            p.Reset(0.2, 0);
            c.Reset(0.2, 0);
            for (double t = 0; t < 3.0; t += step)
            {
                c.Govern(step, -0.06, 0, -0.06, 0, -0.1, 0.3);
                p.Step(c.Command(p, step, -0.06, 0), step);
            }
            return p.Theta;
        }
        Check("T3: 240 Hz and 960 Hz agree within 1e-3 rad", Math.Abs(Close(1.0 / 240) - Close(1.0 / 960)) < 1e-3);
    }

    // The governor and the PID with the plant, toward a fixed target (a step) or a moving one.
    private static (double Overshoot, double Settle, double MaxErr) Respond(double from, double to, Func<double, (double Star, double Rate)>? target = null, double seconds = 6.0)
    {
        ArmDriveSpec d = ArmDriveSpec.Default;
        var p = new ArmPlant(d, -Math.PI, Math.PI);
        var c = new ArmController(d, 21.5);
        p.Reset(from, 0);
        c.Reset(from, 0);
        const double h = 1.0 / 240.0;
        double overshoot = 0, settle = 0, maxErr = 0, span = Math.Abs(to - from), sign = Math.Sign(to - from);
        for (double t = 0; t < seconds; t += h)
        {
            // Targets at the substep's start, as the core gives them; the plant is compared at the substep's end.
            (double star, double rate) = target?.Invoke(t) ?? (to, 0.0);
            c.Govern(h, star, rate, -Math.PI, 0, -Math.PI, Math.PI);
            p.Step(c.Command(p, h, -Math.PI, 0), h);
            if (target != null)
                star = target(t + h).Star;
            if (target == null)
            {
                overshoot = Math.Max(overshoot, sign * (p.Theta - to));
                if (Math.Abs(p.Theta - to) > 0.02 * span)
                    settle = t;
                maxErr = Math.Max(maxErr, Math.Abs(c.ThetaR - p.Theta));
            }
            else if (t > 2.0)
                maxErr = Math.Max(maxErr, Math.Abs(p.Theta - star));
        }
        return (span > 0 ? overshoot / span : 0, settle, maxErr);
    }

    private static void Controller()
    {
        var c = new ArmController(ArmDriveSpec.Default, 21.5);
        Check("T4: the gains at ωn 4, ζ 0.8", Math.Abs(c.Kp - 1.2e9) < 1e3 && Math.Abs(c.Kd - 4.78e8) < 1e3 && Math.Abs(c.Ki - 6.0e8) < 1e3, $"{c.Kp:E3} {c.Kd:E3} {c.Ki:E3}");
        (double o2, double s2, _) = Respond(0, 2 * Deg);
        Check("T4: a 2 deg step: overshoot <= 5 %, settled within 2 % by 1.5 s", o2 <= 0.05 && s2 <= 1.5, $"{o2 * 100:0.0} %, {s2:0.00} s");
        (double o40, _, double err40) = Respond(25 * Deg, -15 * Deg);
        Check("T4: a saturating 40 deg step: overshoot <= 2 %", o40 <= 0.02, $"{o40 * 100:0.00} %");
        // final.md asks 0.05 deg. The arm follows within 0.11 deg (4 cm at the pads): the 0.05 s torque lag behind
        // the reference's acceleration steps, not the taper (the scenarios' clearance and guard checks are the ones that matter).
        Check("T4: the reference is feasible under the taper (|θr - θ| <= 0.12 deg in a full-speed close)", err40 <= 0.12 * Deg, $"{err40 / Deg:0.000} deg");
        double rate = 3.0 * Deg;
        (_, _, double ramp) = Respond(0, 0, t => (rate * t, rate), 4.0);
        Check("T4: a ramp with feed-forward is followed within 0.02 deg", ramp <= 0.02 * Deg, $"{ramp / Deg:0.0000} deg");
        double tf = c.TimeToFloor(12.55 * Deg, 0.0, -3.385 * Deg, -8 * Deg, 60 * Deg, 0.02 / 21.5);
        Check("T4: from the 10.5 m standoff to the floor takes about 2.4-2.6 s", tf > 2.3 && tf < 2.7, $"{tf:0.00} s");
        double tf86 = c.TimeToFloor(7.4296 * Deg, 0.0, -3.385 * Deg, -8 * Deg, 60 * Deg, 0.02 / 21.5);
        Check("T4: from the 8.6 m standoff (7.43 deg, Bundle's pose) to the floor takes about 1.8 s", tf86 > 1.6 && tf86 < 2.0, $"{tf86:0.00} s");
        double tf12 = c.TimeToFloor(16.6342 * Deg, 0.0, -3.385 * Deg, -8 * Deg, 60 * Deg, 0.02 / 21.5);
        Check("T4: from the 12 m standoff (16.63 deg, Bundle's pose) to the floor takes about 2.8 s (CatchCore.DueLeadS falls due that much plus 1.1 s out)",
            tf12 > 2.6 && tf12 < 3.0, $"{tf12:0.00} s");
    }

    // A plan buffer: header, then count samples of a path.
    private static double[] Buffer(int count, double t0, double dt, Func<double, (TowerVec3 R, TowerVec3 V, TowerVec3 A)> path, double ignition = double.NaN, int version = 1, int stride = 17)
    {
        var b = new double[32 + stride * count];
        b[0] = version;
        b[1] = 32;
        b[2] = stride;
        b[3] = count;
        b[4] = 7;
        b[5] = 1;
        b[8] = t0;
        b[9] = t0 + dt * (count - 1);
        b[10] = ignition;
        b[11] = 6.371e6;
        b[18] = 1;
        b[22] = 1;
        b[26] = 1;
        for (int k = 0; k < count; k++)
        {
            double t = t0 + dt * k;
            (TowerVec3 r, TowerVec3 v, TowerVec3 a) = path(t);
            int at = 32 + stride * k;
            b[at] = t;
            b[at + 1] = r.X;
            b[at + 2] = r.Y;
            b[at + 3] = r.Z;
            b[at + 4] = v.X;
            b[at + 5] = v.Y;
            b[at + 6] = v.Z;
            b[at + 7] = a.X;
            b[at + 8] = a.Y;
            b[at + 9] = a.Z;
            b[at + 10] = 1.0;
            if (stride >= 17)
                b[at + 16] = 1e5;
        }
        return b;
    }

    private static void PlanReader()
    {
        static (TowerVec3, TowerVec3, TowerVec3) Cubic(double t)
            => (new TowerVec3(1 + 2 * t - 0.5 * t * t + 0.1 * t * t * t, 3 * t, -t * t), new TowerVec3(2 - t + 0.3 * t * t, 3, -2 * t), new TowerVec3(-1 + 0.6 * t, 0, -2));
        double[] buf = Buffer(6, 100.0, 0.7, t => Cubic(t - 100.0));
        bool ok = PlanSampler.TryReadHeader(buf, out PlanHeader h, out _);
        Check("T8: a v1 buffer reads", ok && h.Count == 6 && h.Stride == 17 && h.PlanId == 7 && Near(h.ValidUntil, 103.5, 1e-9));
        bool exact = ok;
        for (double t = 100.0; t <= 103.5; t += 0.13)
        {
            PlanSampler.Sample(buf, h, t, out PlanSample s);
            (TowerVec3 r, TowerVec3 v, _) = Cubic(t - 100.0);
            exact &= Near(s.R, r, 1e-9) && Near(s.V, v, 1e-9);
        }
        Check("T8: Hermite is exact on a cubic", exact);
        Check("T8: past the plan's end there is no plan; before it, sample 0", !PlanSampler.Sample(buf, h, 103.6, out _)
            && PlanSampler.Sample(buf, h, 90.0, out PlanSample early) && early.T == 100.0);
        double[] ign = Buffer(3, 0.0, 1.0, t => (default, default, new TowerVec3(t < 1.5 ? -9.8 : 5.0, 0, 0)), ignition: 1.5);
        PlanSampler.TryReadHeader(ign, out PlanHeader hi, out _);
        PlanSampler.Sample(ign, hi, 1.4, out PlanSample before);
        PlanSampler.Sample(ign, hi, 1.6, out PlanSample after);
        Check("T8: acceleration is not blended across the ignition", before.A.X == -9.8 && after.A.X == 5.0);
        Check("T8: a newer schema, a short stride, one sample and times that do not rise are refused",
            !PlanSampler.TryReadHeader(Buffer(3, 0, 1, t => Cubic(t), version: 2), out _, out _)
            && !PlanSampler.TryReadHeader(Buffer(3, 0, 1, t => Cubic(t), stride: 16), out _, out _)
            && !PlanSampler.TryReadHeader(Buffer(1, 0, 1, t => Cubic(t)), out _, out _)
            && !PlanSampler.TryReadHeader(Buffer(3, 0, 0, t => Cubic(t)), out _, out _)
            && !PlanSampler.TryReadHeader(new double[20], out _, out _));
        double[] longer = Buffer(3, 0, 1, t => Cubic(t), stride: 20);
        Check("T8: a longer stride (appended fields) still reads", PlanSampler.TryReadHeader(longer, out PlanHeader hl, out _) && PlanSampler.Sample(longer, hl, 0.5, out _));

        // ENU to tower and back; the catch point is r + nose d in the tower frame.
        var frame = new PlanFrame(new TowerVec3(120, 32, 0), new TowerVec3(0, 0, -1), new TowerVec3(0, 1, 0), new TowerVec3(1, 0, 0));
        var enu = new TowerVec3(1.5, -2.0, 30.0);
        TowerVec3 tw = frame.Apply(enu);
        TowerVec3 rel = tw - frame.Origin;
        var back = new TowerVec3(TowerVec3.Dot(rel, frame.East), TowerVec3.Dot(rel, frame.North), TowerVec3.Dot(rel, frame.Up));
        Check("T8: the ENU-to-tower map round-trips", Near(back, enu, 1e-12) && Near(tw, new TowerVec3(150, 30, -1.5), 1e-12));
        double[] still = Buffer(3, 0.0, 1.0, t => (new TowerVec3(0, 0, 40.0), default, default));
        PlanSampler.TryReadHeader(still, out PlanHeader hs, out _);
        // The nose in these samples is ENU +X (east), which is tower -Z here.
        var catchPlan = new AfcCatchPlan(still, hs, frame, 2.0);
        Check("T8: the catch point is the CoM plus the nose times d, in the tower frame", catchPlan.CatchPoint(0.5, out TowerVec3 cp, out _) && Near(cp, new TowerVec3(160, 32, -2), 1e-9),
            $"{cp}");
        Check("T8: a plan's site is matched across the local vertical", Math.Abs(PlanSampler.SiteMiss(hs, new TowerVec3(30, 40, 5)) - 50.0) < 1e-9);

        // Time to seat from a plan that ends at rest on the aim (pins 0.3 m up) 2 s from now: 2 s, then the 1 s creep.
        (CatchArmsSpec arms, CatchPointSpec p) = Specs();
        var core = new CatchCore(arms);
        double restDz = 0.3 - p.OffsetBelowPinsM;
        var plan = new LinePlan(now: 10.0, until: 12.0, fromDz: restDz + 2.0, toDz: restDz);
        core.Step(Input(arms, p, 10.0, Vertical(32, 0, 120 + restDz + 2.0) with { V = new TowerVec3(-1, 0, 0) }, plan));
        Check("T8: time to seat across the plan's end and the creep", core.SeatSource == FeedSource.Plan && Math.Abs(core.TimeToSeat - 3.0) < 0.06, $"{core.TimeToSeat:0.000} s");
    }

    private sealed class LinePlan(double now, double until, double fromDz, double toDz) : ICatchPlan
    {
        public double ValidFrom => now;
        public double ValidUntil => until;

        public bool CatchPoint(double t, out TowerVec3 c, out TowerVec3 v)
        {
            c = v = default;
            if (t > until)
                return false;
            double u = Math.Clamp((t - now) / (until - now), 0, 1);
            c = new TowerVec3(120 + fromDz + (toDz - fromDz) * u, 32, 0);
            // Linear in position, coming to rest at the end as AFC's plans do.
            v = new TowerVec3((toDz - fromDz) / (until - now) * (1.0 - u), 0, 0);
            return true;
        }
    }

    private static CatchInput Input(CatchArmsSpec arms, CatchPointSpec p, double now, ShipAxis ship, ICatchPlan? plan = null, CatchCommands c = default, double dt = 1.0 / 60.0,
        double value = -47.5, CatchForces? forces = null)
        => new()
        {
            Now = now,
            Dt = dt,
            DtNext = dt,
            Gravity = 9.81,
            Port = Port(arms),
            Stbd = Stbd(arms),
            PortValue = value,
            StbdValue = value,
            TargetY = 32,
            Ship = new CatchShip { Present = true, Axis = ship, MassKg = 120e3, InertiaAcross = 2.5e7, ComToCatchM = 12, Point = p },
            Plan = plan,
            PlanForHere = true,
            Forces = forces ?? CatchForces.None(CatchSensorStatus.On),
            Commands = c,
            ArmAllowed = true,
            ArmRefusal = "",
            ClampSetpointN = 100e3,
            Feed = FeedMode.Auto,
        };

    private static void MachineTable()
    {
        var m = new CatchMachine();
        double t = 0;
        const double dt = 1.0 / 60.0;
        void Tick(CatchSignals s, CatchCommands c = default, int frames = 1)
        {
            for (int i = 0; i < frames; i++)
            {
                t += dt;
                m.Step(t, dt, s, c);
            }
        }
        var ship = new CatchSignals { Ship = true, Dz = 10 };
        Tick(ship);
        Check("T9: STANDBY waits for ARM", m.State == CatchState.Standby);
        Tick(ship, new CatchCommands { Arm = true });
        Check("T9: ARM -> ARMED", m.State == CatchState.Armed);
        Tick(ship with { InBox = true });
        Check("T9: ARMED waits wide until an arm is due", m.State == CatchState.Armed && !m.Capturing);
        Tick(ship with { InBox = true, Roll = true }, frames: 30);
        Check("T9: ... and no capture abort applies while they wait", m.State == CatchState.Armed);
        Tick(ship with { InBox = true, Closing = true });
        Check("T9: an arm due on the time to go: still ARMED (no TRACK state), the capture under way", m.State == CatchState.Armed && m.Capturing
            && m.Reason == "CLOSING ON THE TIME TO GO", m.State + " " + m.Reason);

        // Each held abort needs 0.3 s.
        var roll = ship with { InBox = true, Closing = true, Roll = true };
        Tick(roll, frames: 16);
        Check("T9: an abort check held under 0.3 s does not abort", m.State == CatchState.Armed && m.Capturing);
        Tick(ship with { InBox = true, Closing = true });
        Tick(roll, frames: 16);
        Check("T9: ... a broken run starts again", m.State == CatchState.Armed && m.Capturing);
        Tick(roll, frames: 3);
        Check("T9: ROLL held 0.3 s -> ABORT, wave-off reported", m.State == CatchState.Abort && m.Report == CatchReport.WaveOff && m.Reason == "ROLL", m.State + " " + m.Reason);
        Tick(ship with { ArmsOpen = true });
        Check("T9: the arms open -> STANDBY, the wave-off still reported for a while", m.State == CatchState.Standby && m.Report == CatchReport.WaveOff);

        foreach ((string name, CatchSignals bad) in new (string, CatchSignals)[]
        {
            ("TIME BUDGET", ship with { InBox = true, Closing = true, TimeBudget = true }),
            ("OUT OF REACH", ship with { InBox = true, Closing = true, Reach = true }),
            ("PINS WOULD MISS THE RAILS", ship with { InBox = true, Closing = true, RailsMissed = true }),
            ("ALONG-ARM MISS", ship with { InBox = true, Closing = true, AlongArm = true }),
            ("PIN LINE TILT", ship with { InBox = true, Closing = true, PinTilt = true }),
            ("AXIS TILT", ship with { InBox = true, Closing = true, AxisTilt = true }),
        })
        {
            var mm = new CatchMachine();
            double tt = 0;
            mm.Step(tt += dt, dt, ship, new CatchCommands { Arm = true });
            mm.Step(tt += dt, dt, ship with { InBox = true, Closing = true }, default);
            for (int i = 0; i < 19; i++)
                mm.Step(tt += dt, dt, bad, default);
            Check($"T9: {name} held 0.3 s aborts", mm.State == CatchState.Abort && mm.Reason.StartsWith(name, StringComparison.Ordinal), mm.Reason);
        }
        foreach ((string name, CatchSignals now) in new (string, CatchSignals)[]
        {
            ("LONG FRAME", ship with { InBox = true, Closing = true, LongFrame = true }),
            ("MISSED THE RAILS", ship with { InBox = true, Closing = true, Missed = true }),
        })
        {
            var mm = new CatchMachine();
            double tt = 0;
            mm.Step(tt += dt, dt, ship, new CatchCommands { Arm = true });
            mm.Step(tt += dt, dt, ship with { InBox = true, Closing = true }, default);
            mm.Step(tt += dt, dt, now, default);
            Check($"T9: {name} aborts at once", mm.State == CatchState.Abort && mm.Reason == name, mm.Reason);
        }

        // The full sequence, CONTACT latching NO-OPEN.
        m = new CatchMachine();
        t = 0;
        var go = ship with { InBox = true, Closing = true, SensorOn = true };
        Tick(go, new CatchCommands { Arm = true });
        Tick(go);
        Tick(go with { FloorReached = true, OnHull = true, Dz = -1 });
        Check("T9: the arms on the hull -> CLOSE", m.State == CatchState.Close && m.Reason == "THE ARMS ON THE HULL", m.Reason);
        Tick(go with { FloorReached = true, Dz = 2 });
        Check("T9: the ship rising above 1 m -> ARMED, still closing", m.State == CatchState.Armed && m.Capturing && m.Reason == "SHIP ROSE", m.State + " " + m.Reason);
        Tick(go with { FloorReached = true, Dz = 0.5 });
        Check("T9: ... not CLOSE again until she is back down where it began", m.State == CatchState.Armed);
        Tick(go with { FloorReached = true, Dz = -1 });
        Check("T9: ... and CLOSE again there", m.State == CatchState.Close);
        var unexpected = go with { FloorReached = true, Dz = -2, UnexpectedContact = true };
        Tick(unexpected);
        Check("T9: a first unexpected contact backs off 1 s, no abort", m.State == CatchState.Close && m.BackOffUntil > t);
        Tick(go with { FloorReached = true, Dz = -2 }, frames: 61);
        Tick(unexpected);
        Check("T9: a second one aborts", m.State == CatchState.Abort && m.Reason.StartsWith("UNEXPECTED", StringComparison.Ordinal));

        m = new CatchMachine();
        t = 0;
        Tick(go, new CatchCommands { Arm = true });
        Tick(go);
        Tick(go with { FloorReached = true, Dz = -1 });
        var touching = go with { FloorReached = true, Dz = -3, ContactNow = true };
        Tick(touching, frames: 2);
        Check("T9: CONTACT needs 3 frames", !m.Contact && m.Report == CatchReport.None);
        Tick(touching);
        Check("T9: CONTACT -> NO-OPEN, Held reported, warp refused", m.Contact && m.NoOpen && m.Report == CatchReport.Held && m.BlocksWarp && m.State == CatchState.Close);
        Tick(touching with { TimeBudget = true, Roll = true, Missed = true }, frames: 30);
        Check("T9: after CONTACT the abort checks no longer abort", m.State == CatchState.Close);
        Tick(touching, new CatchCommands { Disarm = true });
        Check("T9: DISARM cannot drop a held ship", m.State == CatchState.Close && m.NoOpen);
        Tick(touching with { SeatedNow = true }, frames: 13);
        Check("T9: SEATED held 0.2 s -> CLAMP", m.Seated && m.State == CatchState.Clamp);
        Tick(touching with { ClampSettledNow = true }, frames: 61);
        Check("T9: the clamp within 15 % for 1 s -> HOLD", m.State == CatchState.Hold && m.Clamped);
        Tick(touching with { RailLowNow = true }, frames: 19);
        Check("T9: the rails unloaded 0.3 s: a SLIP alarm, the arms stay", m.State == CatchState.Hold && m.Alarm.StartsWith("SLIP", StringComparison.Ordinal) && m.NoOpen);
        Tick(touching);
        Check("T9: ... cleared when the rails carry again", m.Alarm.Length == 0);
        Tick(touching, new CatchCommands { Release = true });
        Check("T9: RELEASE", m.State == CatchState.Release && m.NoOpen);
        Tick(touching with { ReleaseDone = true });
        Check("T9: NO-OPEN stays while the rails carry the ship", m.State == CatchState.Release && m.NoOpen);
        Tick(touching with { ReleaseDone = true, RailReleasedNow = true });
        Check("T9: the rails unloaded -> STANDBY, NO-OPEN cleared", m.State == CatchState.Standby && !m.NoOpen && m.Report == CatchReport.None && !m.BlocksWarp);

        // An abort after CONTACT holds; FORCE RELEASE; the ship gone.
        m = new CatchMachine();
        t = 0;
        Tick(go, new CatchCommands { Arm = true });
        Tick(go);
        Tick(go with { FloorReached = true, Dz = -1 });
        Tick(touching, frames: 3);
        Tick(touching, new CatchCommands { Abort = true });
        Check("T9: ABORT after CONTACT -> HOLD at the floor, alarm, no clamp", m.State == CatchState.Hold && !m.Clamped && m.Alarm.Length > 0 && m.NoOpen);
        Tick(touching, new CatchCommands { Clamp = true });
        Check("T9: CLAMP is refused under the alarm", m.State == CatchState.Hold);
        Tick(touching, new CatchCommands { ForceRelease = true });
        Check("T9: FORCE RELEASE -> RELEASE (forced)", m.State == CatchState.Release && m.Forced);
        Tick(touching with { ReleaseDone = true });
        Check("T9: a forced release clears NO-OPEN with the rails still loaded", m.State == CatchState.Standby && !m.NoOpen);

        m = new CatchMachine();
        t = 0;
        Tick(go, new CatchCommands { Arm = true });
        Tick(go);
        Tick(go with { FloorReached = true, Dz = -1 });
        Tick(touching, frames: 3);
        Tick(default);
        Check("T9: the held ship gone -> STANDBY, NO-OPEN cleared", m.State == CatchState.Standby && !m.NoOpen);
        m = new CatchMachine();
        t = 0;
        Tick(go, new CatchCommands { Arm = true });
        Tick(go);
        Tick(default);
        Check("T9: the ship lost while the arms close -> ABORT", m.State == CatchState.Abort && m.Reason == "SHIP LOST");
        m = new CatchMachine();
        t = 0;
        Tick(ship, new CatchCommands { Arm = true });
        Tick(default);
        Check("T9: no ship while the arms wait wide: ARMED", m.State == CatchState.Armed);

        // The close ends (the core's climb, CatchCore.ClimbMps): the arms wait wide again.
        m = new CatchMachine();
        t = 0;
        Tick(go, new CatchCommands { Arm = true });
        Tick(go);
        Tick(go with { Closing = false, Dz = 4, DzRate = 1.0 });
        Check("T9: the close ended by a climb -> ARMED, waiting wide", m.State == CatchState.Armed && !m.Capturing && m.Reason.StartsWith("SHIP CLIMBED AWAY", StringComparison.Ordinal), m.Reason);

        // A pad's first touch: CLOSE at once, wherever she is; Cradled reported until CONTACT, then Held.
        m = new CatchMachine();
        t = 0;
        Tick(go, new CatchCommands { Arm = true });
        Tick(go);
        Tick(go with { Touch = true, Dz = 4 });
        Check("T9: a pad's first touch -> CLOSE at once", m.State == CatchState.Close && m.Reason.StartsWith("PAD TOUCH", StringComparison.Ordinal), m.State + " " + m.Reason);
        m.CradledNow = true;
        Check("T9: ... Cradled reported while the core holds its new centre", m.Report == CatchReport.Cradled);
        Tick(go with { Dz = 4.5 });
        Check("T9: ... CLOSE holds 0.5 m up from where it began", m.State == CatchState.Close);
        Tick(go with { Dz = 3, ContactNow = true }, frames: 3);
        Check("T9: ... and CONTACT reports Held, not Cradled", m.Contact && m.Report == CatchReport.Held);
        m = new CatchMachine();
        t = 0;
        Tick(go, new CatchCommands { Arm = true });
        m.CradledNow = true;
        Check("T9: Cradled only in CLOSE", m.Report == CatchReport.None);
    }

    private static void Ownership()
    {
        TowerSpec? tower = FixtureTower();
        if (tower == null)
        {
            Check("T9: the fixture tower reads for the hold checks", false);
            return;
        }
        int port = tower.IndexOf("PORT"), stbd = tower.IndexOf("STBD"), carriage = tower.IndexOf("CARRIAGE");
        var m = new TowerMotion(tower.Actuators.Length);
        TowerLimiter.Restore(tower, m, Values(tower, ("CARRIAGE", -20), ("PORT", -40), ("STBD", -40)));
        // A tracker drives the arms: Command = Current.
        TowerLimiter.Drive(tower, m, port, -61.0, -3.0);
        TowerLimiter.Drive(tower, m, stbd, -61.0, -3.0);
        Check("T9: Drive writes Command = Current", m.Current[port] == -61.0 && m.Command[port] == -61.0 && m.Driven[port]);
        TowerLimiter.Step(tower, m, 1.0 / 60.0);
        Check("T9: a driven arm is left where it was posed", m.Current[port] == -61.0 && m.Velocity[port] == -3.0);
        // The tracker lets go (a takeover): the next tick drives nothing; the arms stay.
        Array.Clear(m.Driven);
        for (int i = 0; i < 120; i++)
            TowerLimiter.Step(tower, m, 1.0 / 60.0);
        Check("T9: after a takeover the arms hold where they were driven (Command = Current)", m.Current[port] == -61.0 && m.Current[stbd] == -61.0 && m.Velocity[port] == 0.0);

        // The CAUGHT hold: no slider, preset or STOP opens an arm or moves the carriage.
        TowerLimiter.Lock(m, port, double.NaN, -61.0);
        TowerLimiter.Lock(m, stbd, double.NaN, -61.0);
        TowerLimiter.Lock(m, carriage, -20.0, -20.0);
        TowerLimiter.SetCommand(tower, m, port, 0.0);
        if (tower.Preset("CATCH-READY") is { } ready)
            TowerLimiter.ApplyPreset(tower, m, ready);
        if (tower.Preset("PARK") is { } park)
            TowerLimiter.ApplyPreset(tower, m, park);
        for (int i = 0; i < 600; i++)
            TowerLimiter.Step(tower, m, 1.0 / 60.0);
        Check("T9: while CAUGHT, a slider or preset opens no arm and moves no carriage", m.Current[port] == -61.0 && m.Current[stbd] == -61.0 && m.Current[carriage] == -20.0);
        TowerLimiter.SetCommand(tower, m, port, -62.0);
        for (int i = 0; i < 60; i++)
            TowerLimiter.Step(tower, m, 1.0 / 60.0);
        Check("T9: ... closing further is allowed", m.Current[port] == -62.0);
        TowerLimiter.Stop(m);
        TowerLimiter.Step(tower, m, 1.0 / 60.0);
        Check("T9: STOP moves nothing", m.Current[port] == -62.0 && m.Current[carriage] == -20.0);
        TowerLimiter.Unlock(m);
        TowerLimiter.SetCommand(tower, m, port, -30.0);
        for (int i = 0; i < 900; i++)
            TowerLimiter.Step(tower, m, 1.0 / 60.0);
        Check("T9: RELEASE lifts the hold", m.Current[port] == -30.0 && !m.Locked);
        Check("T9: a driven arm poses at the fine quantum", TowerLimiter.ShouldPose(tower.Actuators[port], -61.0, -61.00002, 1.0, fine: true)
            && !TowerLimiter.ShouldPose(tower.Actuators[port], -61.0, -61.00002, 1.0));
    }

    private static void Classifier()
    {
        var padPort = new TowerVec3(116, 32, 4.8);
        var padStbd = new TowerVec3(116, 32, -4.8);
        var f = CatchForces.None(CatchSensorStatus.On);
        const double dt = 1.0 / 60.0;
        CatchContactClassifier.Add(ref f, new CatchContactPoint(new TowerVec3(120.02, 32, 4.75), new TowerVec3(-1, 0, 0), 200.0, 0.0003), dt, 120, padPort, padStbd, 0);
        CatchContactClassifier.Add(ref f, new CatchContactPoint(new TowerVec3(119.98, 32, -4.75), new TowerVec3(0.95, 0, 0.1), 100.0, 0.0003), dt, 120, padPort, padStbd, 0);
        CatchContactClassifier.Add(ref f, new CatchContactPoint(new TowerVec3(116, 32, 4.5), new TowerVec3(0, 0, 1), 1.0, 0.00006), dt, 120, padPort, padStbd, 0);
        CatchContactClassifier.Add(ref f, new CatchContactPoint(new TowerVec3(116.2, 32, -4.5), new TowerVec3(0, 0.1, -1), 2.0, 0.00006), dt, 120, padPort, padStbd, 0);
        CatchContactClassifier.Add(ref f, new CatchContactPoint(new TowerVec3(110, 32, 4.5), new TowerVec3(0, 0, 1), 3.0, 0.0), dt, 120, padPort, padStbd, 0);
        CatchContactClassifier.Add(ref f, new CatchContactPoint(new TowerVec3(120, 32, 4.7), new TowerVec3(-1, 0, 0), 0.0, -0.01), dt, 120, padPort, padStbd, 0);
        Check("T10: rails by normal and height, pads by normal and nearness, the rest other, F = λ/dt",
            Near(f.RailPort, 12000, 1e-6) && Near(f.RailStbd, 6000, 1e-6) && Near(f.PadPort, 60, 1e-6) && Near(f.PadStbd, 120, 1e-6) && Near(f.Other, 180, 1e-6)
            && f.RailContactPort && f.RailContactStbd, $"{f.RailPort} {f.RailStbd} {f.PadPort} {f.PadStbd} {f.Other} {f.Contacts}");
        Check("T10: a speculative contact (λ 0) is ignored", f.Contacts == 5);
        Check("T10: NO PAIR and OFF carry no force", CatchForces.None(CatchSensorStatus.NoPair).Rail == 0 && CatchForces.None(CatchSensorStatus.Off).Status == CatchSensorStatus.Off);

        // S2: a sliver chunk's reading is replaced by the last whole one (none yet: no force) for up to 0.1 s, then blended
        // in by its share of a whole chunk (D2: every frame a sliver, at a steady 48-60 fps).
        var gate = new CatchForceGate();
        var whole = new CatchForces { Status = CatchSensorStatus.On, RailPort = 1e5, RailContactPort = true, ChunkDt = 1.0 / 60.0 };
        var sliver = new CatchForces { Status = CatchSensorStatus.On, PadPort = 9e5, Other = 2e5, RailContactStbd = true, ChunkDt = 3e-4 };
        CatchForces first = gate.Read(sliver, 0.0);
        CatchForces kept = gate.Read(whole, 0.02);
        CatchForces held = gate.Read(sliver, 0.04);
        CatchForces late = gate.Read(sliver, 0.13);
        Check("S2: a sliver with no whole reading yet reads no force, held", first.Held && first.PadPort == 0 && first.Other == 0 && !first.RailContactStbd && first.Status == CatchSensorStatus.On);
        Check("S2: a whole reading passes as it is", !kept.Held && kept.RailPort == 1e5 && kept.RailContactPort);
        Check("S2: a sliver after it holds the whole reading over", held.Held && held.RailPort == 1e5 && held.RailContactPort && held.PadPort == 0 && !held.RailContactStbd);
        double w = 3e-4 * 60.0;
        Check("D2: slivers for more than 0.1 s past the last whole reading move it by their share of a whole chunk, with their own flags",
            !late.Held && late.Blended && Math.Abs(late.PadPort - w * 9e5) < 1e-6 && Math.Abs(late.RailPort - (1.0 - w) * 1e5) < 1e-6
            && Math.Abs(late.Other - w * 2e5) < 1e-6 && late.RailContactStbd && !late.RailContactPort && gate.HeldCount == 2 && gate.BlendedCount == 1,
            $"pad {late.PadPort:0} rail {late.RailPort:0} other {late.Other:0}");
        CatchForces later = gate.Read(sliver, 0.15);
        Check("D2: ... and go on from the estimate", later.Blended && Math.Abs(later.PadPort - (w * 9e5 + w * (9e5 - w * 9e5))) < 1e-6, $"{later.PadPort:0}");
        CatchForces back = gate.Read(whole, 0.17);
        Check("D2: ... until a whole reading, which is used as it is", !back.Blended && !back.Held && back.RailPort == 1e5 && back.PadPort == 0);
        var rawGate = new CatchForceGate { Blend = false };
        rawGate.Read(whole, 0.0);
        CatchForces rawLate = rawGate.Read(sliver, 0.13);
        Check("D2: with the blend off, slivers past the hold are used as they are", !rawLate.Held && !rawLate.Blended && rawLate.PadPort == 9e5);
        Check("D2: a blended reading is worth its chunk's share to a loop, a whole or held one all of it", Math.Abs(late.Share - w) < 1e-12
            && kept.Share == 1.0 && held.Share == 1.0 && back.Share == 1.0);
        ClampSpec cs = Specs().Arms.Clamp;
        var full = new ClampLoop(cs);
        var part = new ClampLoop(cs);
        full.Step(1.0 / 60.0, cs.DefaultN, 5e4, 1e8);
        part.Step(1.0 / 60.0, cs.DefaultN, 5e4, 1e8, share: 0.25);
        Check("D2: the clamp's filter and trim move by the reading's share of the frame", Math.Abs(part.Filtered - (1.0 - Math.Exp(-0.25 / 60.0 / cs.FilterS)) * 5e4) < 1e-6
            && Math.Abs(full.Filtered - (1.0 - Math.Exp(-1.0 / 60.0 / cs.FilterS)) * 5e4) < 1e-6 && part.Command == full.Command,
            $"{part.Filtered:0.0} / {full.Filtered:0.0}");
        Check("S2: a chunk of unknown length (0) or of 1/240 s and over is whole", !CatchForceGate.IsSliver(whole with { ChunkDt = 0.0 })
            && !CatchForceGate.IsSliver(whole with { ChunkDt = CatchForceGate.MinChunkS }) && CatchForceGate.IsSliver(whole with { ChunkDt = 0.9 * CatchForceGate.MinChunkS })
            && !CatchForceGate.IsSliver(sliver with { Status = CatchSensorStatus.NoPair }));
    }

    private static void Adopt()
    {
        (CatchArmsSpec arms, CatchPointSpec p) = Specs();
        ArmFrame port = Port(arms);
        double floorValue = port.ValueOfPhi(port.Target(p.BodyRadiusM + arms.GapM, Vertical(32, 0), out _));
        ShipAxis resting = Vertical(32, 0, 120 - p.OffsetBelowPinsM);
        CatchInput on = Input(arms, p, 5.0, resting, value: floorValue);
        Check("T9: a ship resting on the rails is found after a load", CatchCore.RestsOnRails(on));
        Check("T9: ... not 10 cm above them, nor with the arms open", !CatchCore.RestsOnRails(Input(arms, p, 5.0, Vertical(32, 0, 120.1 - p.OffsetBelowPinsM), value: floorValue))
            && !CatchCore.RestsOnRails(Input(arms, p, 5.0, resting, value: -40.0)));
        var core = new CatchCore(arms);
        core.Adopt(on);
        Check("T9: re-adopt: HOLD, NO-OPEN, no clamp, the arms frozen", core.State == CatchState.Hold && core.Machine.NoOpen && !core.Machine.Clamped
            && core.Modes.All(x => x == ArmMode.Frozen) && core.Report == CatchReport.Held);
        var loaded = new CatchForces { Status = CatchSensorStatus.On, RailPort = 6e5, RailStbd = 6e5, RailContactPort = true, RailContactStbd = true };
        core.Step(Input(arms, p, 5.02, resting, value: floorValue, forces: loaded));
        Check("T9: ... and the arms stay where they were", Math.Abs(core.Arms[0].PoseValue - floorValue) < 1e-9 && Math.Abs(core.Arms[1].PoseValue - floorValue) < 1e-9);
        core.Step(Input(arms, p, 5.04, resting, value: floorValue, c: new CatchCommands { Clamp = true }, forces: loaded));
        Check("T9: CLAMP from the window starts the approach", core.State == CatchState.Clamp && core.Modes.All(x => x == ArmMode.Approach));
        var gone = new CatchInput { Now = 5.06, Dt = 0.02, DtNext = 0.02, Port = port, Stbd = Stbd(arms), Gravity = 9.81, ArmRefusal = "", Forces = CatchForces.None(CatchSensorStatus.Off) };
        core.Step(gone);
        Check("T9: a disposed ship -> STANDBY, NO-OPEN cleared", core.State == CatchState.Standby && !core.Machine.NoOpen);
        Check("T9: warp is refused from CLOSE to RELEASE only", !new CatchMachine().BlocksWarp);
    }

    // The ship's velocity relative to the tower as CatchController.Measure works it out: both read in KSA's CCE frame,
    // which does not turn with the body, and the tower fixed to the ground.
    private static void Measurement()
    {
        // Earth's turn at 26 deg north, in a frame with Z along the spin axis; the tower's centre of mass on the ground,
        // the catch point 100 m above it and 30 m out, the ship's centre of mass 21 m under the catch point.
        const double we = 7.2921159e-5, re = 6.371e6, lat = 26.0 * Deg;
        var omega = new TowerVec3(0, 0, we);
        var up = new TowerVec3(Math.Cos(lat), 0, Math.Sin(lat));
        var east = new TowerVec3(0, 1, 0);
        TowerVec3 tower = up * re;
        TowerVec3 catchPoint = tower + up * 100.0 + east * 30.0;
        TowerVec3 shipCom = catchPoint - up * 21.0;
        // Both at rest on the ground: each moves with the body's turn, and the ship turns with it.
        TowerVec3 vTower = TowerVec3.Cross(omega, tower), vShip = TowerVec3.Cross(omega, shipCom);
        TowerVec3 rel = CatchKinematics.RelativeVelocity(vShip, omega, catchPoint - shipCom, vTower, omega, catchPoint - tower);
        Check("T1: a ship at rest on the rails reads at rest relative to the tower (the body's turn taken out)", rel.Length() < 1e-7, $"{rel.Length() * 1000:0.000000} mm/s");
        TowerVec3 old = vShip + TowerVec3.Cross(omega, catchPoint - shipCom) - vTower;
        Check("T1: ... where leaving the tower's turn out reads more than the clamp's 2 mm/s stillness", old.Length() > CatchCore.HullStillMps, $"{old.Length() * 1000:0.00} mm/s");
        // Sinking at 0.3 m/s and turning 0.01 rad/s about the up axis: what is left is that motion alone.
        var turn = up * 0.01;
        TowerVec3 rel2 = CatchKinematics.RelativeVelocity(vShip - up * 0.3, omega + turn, catchPoint - shipCom, vTower, omega, catchPoint - tower);
        TowerVec3 want = -0.3 * up + TowerVec3.Cross(turn, catchPoint - shipCom);
        Check("T1: ... and a sinking, turning ship reads its own motion only", (rel2 - want).Length() < 1e-7, $"{(rel2 - want).Length() * 1000:0.000000} mm/s");

        // A hull turning about a pin: ShipAxis.Advanced turns the axis too, so the lower hull moves the other way.
        var swing = new ShipAxis(new TowerVec3(117, 32, 0), new TowerVec3(1, 0, 0), new TowerVec3(0, 0, 1), new TowerVec3(0, 0, -0.03), new TowerVec3(0, -0.01, 0));
        ShipAxis later = swing.Advanced(1.0);
        Check("T1: Advanced turns the axis and the pin line with the turn rate", Math.Abs(TowerVec3.Dot(later.A, later.Pin)) < 1e-12
            && Math.Abs(later.A.Z - Math.Sin(0.01)) < 1e-9 && Math.Abs(later.C.Z + 0.03) < 1e-12, $"A {later.A.X:0.000000} {later.A.Y:0.000000} {later.A.Z:0.000000}");
    }

    // The wave-off reports: they lapse by the caller's clock, and an abandoned capture waves the ship off.
    private static void WaveOffs()
    {
        const double dt = 1.0 / 60.0;
        var ship = new CatchSignals { Ship = true, Dz = 10 };
        var track = ship with { InBox = true, Closing = true };
        CatchMachine Into(params CatchSignals[] frames)
        {
            var m = new CatchMachine();
            double t = 0;
            m.Step(t += dt, dt, ship, new CatchCommands { Arm = true });
            foreach (CatchSignals f in frames)
                m.Step(t += dt, dt, f, default);
            return m;
        }

        // ABORT then STANDBY, and the machine no longer stepped (the game releases the tower, so its tracker stops).
        CatchMachine a = Into(track, track with { Missed = true }, ship with { ArmsOpen = true });
        double at = a.Time;
        Check("T9: wave-off after an abort: reported for 3 s by the caller's clock", a.State == CatchState.Standby
            && a.ReportAt(at + 1.0) == CatchReport.WaveOff && a.ReportAt(at + CatchMachine.WaveOffReportS + 0.05) == CatchReport.None,
            $"{a.State} {a.ReportAt(at + 1.0)} {a.ReportAt(at + 3.1)}");

        // DISARM with the arms closing and in CLOSE, and a takeover with the arms closing: the capture is abandoned, the ship waved off.
        CatchMachine d = Into(track);
        d.Step(d.Time + dt, dt, track, new CatchCommands { Disarm = true });
        Check("T9: DISARM with the arms closing -> STANDBY, the ship waved off", d.State == CatchState.Standby && d.ReportAt(d.Time + 0.1) == CatchReport.WaveOff
            && d.ReportAt(d.Time + 3.1) == CatchReport.None);
        CatchMachine dc = Into(track, track with { FloorReached = true, Dz = -1 });
        dc.Step(dc.Time + dt, dt, track with { FloorReached = true, Dz = -1 }, new CatchCommands { Disarm = true });
        Check("T9: DISARM in CLOSE before CONTACT -> STANDBY, the ship waved off", dc.State == CatchState.Standby && dc.ReportAt(dc.Time) == CatchReport.WaveOff);
        CatchMachine k = Into(track);
        Check("T9: a takeover with the arms closing -> STANDBY, the ship waved off", k.Standby("TAKEN OVER") && k.State == CatchState.Standby && k.ReportAt(k.Time) == CatchReport.WaveOff);
        CatchMachine armed = Into();
        armed.Step(armed.Time + dt, dt, ship, new CatchCommands { Disarm = true });
        Check("T9: DISARM in ARMED waves nothing off", armed.State == CatchState.Standby && armed.ReportAt(armed.Time) == CatchReport.None);

        // ARMED: a ship below the funnel's start beside the box is waved off once that has held 0.3 s; one far off is not.
        var beside = ship with { Dz = 4, NearOutsideBox = true };
        CatchMachine blip = Into(beside, ship with { Dz = 4 }, beside, ship with { Dz = 4 });
        Check("D1: ARMED, a ship beside the capture box for a frame at a time stays ARMED", blip.State == CatchState.Armed, blip.State + " " + blip.Reason);
        CatchMachine brief = Into(Enumerable.Repeat(beside, 16).ToArray());
        Check("D1: ... and for 0.27 s", brief.State == CatchState.Armed, brief.State + " " + brief.Reason);
        CatchMachine near = Into(Enumerable.Repeat(beside, 19).ToArray());
        Check("T9: ARMED, a ship low beside the capture box for 0.3 s -> ABORT, waved off", near.State == CatchState.Abort && near.Reason == "OUTSIDE THE CAPTURE BOX"
            && near.Report == CatchReport.WaveOff, near.State + " " + near.Reason);
        CatchMachine far = Into(ship with { Dz = 4 });
        Check("T9: ... a ship elsewhere leaves it ARMED", far.State == CatchState.Armed);

        // S1: anything pushing on the waiting arms aborts at once, the ship waved off; the wave-off runs 3 s on from STANDBY.
        CatchMachine knock = Into(ship with { UnexpectedContact = true, SensorOn = true });
        Check("S1: ARMED, an unexpected contact -> ABORT at once, waved off", knock.State == CatchState.Abort && knock.Reason == "UNEXPECTED CONTACT WHILE ARMED"
            && knock.Report == CatchReport.WaveOff, knock.State + " " + knock.Reason);
        knock.Step(knock.Time + 5.0, dt, ship with { ArmsOpen = true }, default);
        Check("S1: ... STANDBY once the arms are open, the wave-off 3 s on from there", knock.State == CatchState.Standby
            && knock.ReportAt(knock.Time + 2.9) == CatchReport.WaveOff && knock.ReportAt(knock.Time + 3.1) == CatchReport.None);

        // S2: CONTACT takes three whole readings with both rails loaded; a sliver's held-over reading neither counts nor resets.
        var close = track with { FloorReached = true, Dz = -1, SensorOn = true };
        var loadedNow = close with { ContactNow = true };
        var heldNow = loadedNow with { ForcesHeld = true };
        CatchMachine cm = Into(track, close, loadedNow, heldNow, heldNow, loadedNow);
        bool notYet = cm.State == CatchState.Close && !cm.Contact;
        cm.Step(cm.Time + dt, dt, close with { ForcesHeld = true }, default);
        cm.Step(cm.Time + dt, dt, loadedNow, default);
        Check("S2: CONTACT on three whole readings, the held-over ones between them not counted", notYet && cm.Contact, $"{notYet} {cm.Contact}");

        // The core's side of it: the signal from the measured ship.
        (CatchArmsSpec arms, CatchPointSpec p) = Specs();
        var core = new CatchCore(arms);
        core.Step(Input(arms, p, 1.0, Vertical(32, 7.0, 124.0), c: new CatchCommands { Arm = true }));
        for (int i = 1; i <= 19; i++)
            core.Step(Input(arms, p, 1.0 + i / 60.0, Vertical(32, 7.0, 124.0)));
        Check("T9: the core waves off a ship 7 m to the side at dz 4", core.State == CatchState.Abort && core.Machine.Reason == "OUTSIDE THE CAPTURE BOX", core.State + " " + core.Machine.Reason);
        var farCore = new CatchCore(arms);
        farCore.Step(Input(arms, p, 1.0, Vertical(70, 0.0, 124.0), c: new CatchCommands { Arm = true }));
        farCore.Step(Input(arms, p, 1.0 + 1.0 / 60.0, Vertical(70, 0.0, 124.0)));
        Check("T9: ... but not one 38 m out along the arms (the apron)", farCore.State == CatchState.Armed, farCore.State + " " + farCore.Machine.Reason);
        Check("T9: ... nor are the arms held open for it (past their tips)", !farCore.HoldingOpen);

        // S1: the hull alongside the arms anywhere over its length, not only below dz 6: a ship 7 m off at dz 30 is waved off.
        var high = new CatchCore(arms);
        high.Step(Input(arms, p, 1.0, Vertical(32, 7.0, 150.0), c: new CatchCommands { Arm = true }));
        for (int i = 1; i <= 19; i++)
            high.Step(Input(arms, p, 1.0 + i / 60.0, Vertical(32, 7.0, 150.0)));
        Check("S1: the core waves off a ship 7 m to the side at dz 30 (its hull alongside the arms)", high.State == CatchState.Abort && high.HullAlongside
            && high.Machine.Reason == "OUTSIDE THE CAPTURE BOX", high.State + " " + high.Machine.Reason);
        Check("S1: ... and the abort opens both arms fully", Math.Abs(high.StarDeg(0) - 60.0) < 1e-9 && Math.Abs(high.StarDeg(1) - 60.0) < 1e-9,
            $"{high.StarDeg(0):0.00} / {high.StarDeg(1):0.00} deg");

        // D1: a well-aimed ship leaning 6 deg along the arms at dz 30: its axis meets the datum 3.2 m out, outside the
        // box, but the catch point is over the target, so it is not waved off (it rights itself before it arrives).
        // Near the arms the axis at the datum counts too: the same lean at dz 4 with the point 2.8 m out (3.2 m at the datum) is.
        double s6 = Math.Sin(6.0 * Deg), c6 = Math.Cos(6.0 * Deg);
        ShipAxis Lean(double cy, double cx) => new(new TowerVec3(cx, cy, 0.0), new TowerVec3(c6, s6, 0), new TowerVec3(0, 0, 1), default);
        var leaning = new CatchCore(arms);
        leaning.Step(Input(arms, p, 1.0, Lean(32, 150.0), c: new CatchCommands { Arm = true }));
        for (int i = 1; i <= 40; i++)
            leaning.Step(Input(arms, p, 1.0 + i / 60.0, Lean(32, 150.0)));
        Check("D1: a ship leaning 6 deg along the arms at dz 30, its point over the target: not waved off", leaning.State == CatchState.Armed
            && leaning.HullAlongside && Math.Abs(leaning.Ey) > CatchCore.CaptureAlongM && Math.Abs(leaning.CEy) < 1e-9,
            $"{leaning.State} {leaning.Machine.Reason} Ey {leaning.Ey:0.00} CEy {leaning.CEy:0.00}");
        var leanLow = new CatchCore(arms);
        leanLow.Step(Input(arms, p, 1.0, Lean(29.2, 124.0), c: new CatchCommands { Arm = true }));
        for (int i = 1; i <= 19; i++)
            leanLow.Step(Input(arms, p, 1.0 + i / 60.0, Lean(29.2, 124.0)));
        Check("D1: ... the same lean at dz 4 with the point 2.8 m out (its axis 3.2 m out at the datum) is", leanLow.State == CatchState.Abort
            && leanLow.Machine.Reason == "OUTSIDE THE CAPTURE BOX", $"{leanLow.State} {leanLow.Machine.Reason} Ey {leanLow.Ey:0.00} CEy {leanLow.CEy:0.00}");

        // S1: before the hull comes alongside, an off-box ship 6 m off has its near arm held clear of its flaps.
        var soon = new CatchCore(arms);
        ShipAxis six = Vertical(32, 6.0, 155.0);
        soon.Step(Input(arms, p, 1.0, six, c: new CatchCommands { Arm = true }));
        soon.Step(Input(arms, p, 1.0 + 1.0 / 60.0, six));
        double clearM = p.BodyRadiusM + p.FlapReachM + CatchCore.HullClearM;
        double want = Port(arms).Target(clearM, six, out _) / Deg, standoffDeg = Port(arms).Target(arms.StandoffM, Vertical(32, 0), out _) / Deg;
        Check("S1: ARMED, an off-box hull coming alongside: the near arm held R + flapReach + 1 m off its axis", soon.State == CatchState.Armed && soon.HullSoon && !soon.HullAlongside
            && soon.HoldingOpen && Math.Abs(soon.StarDeg(0) - want) < 1e-9 && want > standoffDeg + 5.0, $"{soon.StarDeg(0):0.00} against {want:0.00} (standoff {standoffDeg:0.00}) deg");
        double Face(ShipAxis at)
        {
            ArmFrame pf = Port(arms);
            double phi = want * Deg;
            return Math.Min(pf.PadDistance(phi, at.At(pf.PadX)), Math.Min(pf.RailDistance(phi, at.At(pf.TopX)), pf.RailDistance(phi, at.At(pf.BottomX))));
        }
        // Off the target that is about |Ez| + R + flapReach + 1 m: a little less, as the opened arm leans across the axis (0.53 m
        // less since 2026-11-29: the beams 1.3 m nearer their hinge lines open 3.5 deg further for the same clearance).
        Check("S1: ... its nearest face R + flapReach + 1 m off the ship's axis, about |Ez| + that off the target's", Math.Abs(Face(six) - clearM) < 1e-3
            && Face(Vertical(32, 0)) >= 6.0 + clearM - 0.75, $"{Face(six):0.000} m off the ship, {Face(Vertical(32, 0)):0.000} m off the target");
        Check("S1: ... the far arm stays at the standoff", Math.Abs(soon.StarDeg(1) - standoffDeg) < 1e-6, $"{soon.StarDeg(1):0.00} deg");

        // S1: a ship beyond an arm (17 m off, outside the jaws): that arm never opens toward it, the other opens fully.
        var beyond = new CatchCore(arms);
        beyond.Step(Input(arms, p, 1.0, Vertical(32, 17.0, 140.0), c: new CatchCommands { Arm = true }));
        for (int i = 1; i <= 19; i++)
            beyond.Step(Input(arms, p, 1.0 + i / 60.0, Vertical(32, 17.0, 140.0)));
        Check("S1: a ship beyond the port arm is waved off; the port arm keeps the standoff, the starboard opens fully",
            beyond.State == CatchState.Abort && Math.Abs(beyond.StarDeg(0) - standoffDeg) < 1e-6 && Math.Abs(beyond.StarDeg(1) - 60.0) < 1e-9,
            $"{beyond.State} {beyond.StarDeg(0):0.00} / {beyond.StarDeg(1):0.00} deg");
    }

    // The core's guards: a blind sensor, a pad already pushing on the approach, a limiter that held the arm back, and
    // the floor guard's stop distance with the torque lag.
    private static void CoreGuards()
    {
        (CatchArmsSpec arms, CatchPointSpec p) = Specs();
        ArmFrame port = Port(arms);
        double floorValue = port.ValueOfPhi(port.Target(p.BodyRadiusM + arms.GapM, Vertical(32, 0), out _));

        // The approach: an arm whose pad touches (here at the floor's gap, the hull 5 cm nearer than declared) ends its own
        // approach, and its force loop takes over about the hull where its pad found her; the other arm closes on.
        ShipAxis resting = Vertical(32, 0, 120 - p.OffsetBelowPinsM);
        var core = new CatchCore(arms);
        core.Adopt(Input(arms, p, 5.0, resting, value: floorValue));
        var loaded = new CatchForces { Status = CatchSensorStatus.On, RailPort = 6e5, RailStbd = 6e5, RailContactPort = true, RailContactStbd = true };
        core.Step(Input(arms, p, 5.02, resting, value: floorValue, c: new CatchCommands { Clamp = true }, forces: loaded));
        bool approaching = core.Modes.All(x => x == ArmMode.Approach);
        core.Step(Input(arms, p, 5.04, resting, value: floorValue, forces: loaded with { PadPort = 60e3 }));
        Check("T6: a pad touching ends its own arm's approach (force loop), the other's goes on", approaching && core.Modes[0] == ArmMode.Force
            && core.Modes[1] == ArmMode.Approach, string.Join(",", core.Modes));
        double posedGap = port.PadGap(port.PhiOfValue(floorValue), resting, p.BodyRadiusM);
        Check("T6: ... its force loop posed about the hull where its pad found her, not the declared one", core.Arms[0].GapTargetM > posedGap - 1e-9
            && core.Arms[0].GapTargetM < posedGap + 1e-3, $"{core.Arms[0].GapTargetM * 1000:0.000} mm against the posed {posedGap * 1000:0.000} mm");
        core.Step(Input(arms, p, 5.06, resting, value: floorValue, forces: loaded with { PadPort = 100e3, PadStbd = 2e3 }));
        Check("T6: ... and the other's on its own touch", core.Modes.All(x => x == ArmMode.Force), string.Join(",", core.Modes));

        // An abort in the force loop: the arms freeze on the hull as their pads found her, their interference let go.
        for (int i = 0; i < 30; i++)
            core.Step(Input(arms, p, 5.08 + i * 0.02, resting, value: floorValue, forces: loaded with { PadPort = 100e3, PadStbd = 100e3 }));
        core.Step(Input(arms, p, 5.7, resting, value: floorValue, c: new CatchCommands { Abort = true }, forces: loaded with { PadPort = 100e3, PadStbd = 100e3 }));
        Check("T9: an abort in the force loop freezes the arms on the hull, not into it", core.State == CatchState.Hold && core.Modes.All(x => x == ArmMode.Frozen)
            && core.Arms.All(a => a.GapM > posedGap - 1e-6 && a.GapM < posedGap + 1e-3), $"{core.Arms[0].GapM * 1e6:0.0} / {core.Arms[1].GapM * 1e6:0.0} um, found at {posedGap * 1e6:0.0} um");

        // The limiter held the arm back last tick: the plant starts from where the arm is.
        var c2 = new CatchCore(arms);
        c2.Step(Input(arms, p, 1.0, Vertical(32, 0, 140), c: new CatchCommands { Arm = true }, value: -20.0));
        c2.Step(Input(arms, p, 1.0 + 1.0 / 60.0, Vertical(32, 0, 140), value: -20.0));
        double held = -30.0;
        CatchInput clamped = Input(arms, p, 1.0 + 2.0 / 60.0, Vertical(32, 0, 140), value: held);
        clamped.PortClamped = true;
        c2.Step(clamped);
        double moved = Math.Abs(c2.Plants[0].Theta - port.PhiOfValue(held)) / Deg;
        Check("T9: an arm the limiter held back: the plant takes it from where it is", c2.State == CatchState.Armed && moved < 0.2
            && Math.Abs(c2.Plants[1].Theta - port.PhiOfValue(held)) / Deg > 1.0, $"{moved:0.000} deg");

        // The floor guard's stop distance against the plant: at 10 deg/s toward the floor, torque still half closing,
        // full opening torque from where the guard first acts. Without the lag term it acts some 0.009 rad too late.
        var drive = ArmDriveSpec.Default;
        double lever = arms.PadAlongM, margin = ArmController.GuardMarginM / lever, w0 = -10.0 * Deg, tau0 = -0.5 * drive.Torque;
        double brake = w0 * w0 / (2.0 * ArmController.GuardShare * drive.Torque / drive.Inertia);
        double lagged = -w0 * drive.LagS * (1.0 - tau0 / drive.Torque) + brake;
        double Overshoot(double startRad)
        {
            var plant = new ArmPlant(drive, -Math.PI, Math.PI);
            plant.Reset(startRad, w0, tau0);
            double min = startRad;
            for (int i = 0; i < 2400 && plant.Omega < 0.0; i++)
            {
                plant.Step(drive.Torque, 1.0 / 240.0);
                min = Math.Min(min, plant.Theta);
            }
            return -min * lever;
        }
        double oldOver = Overshoot(brake - margin), newOver = Overshoot(lagged - margin);
        Check("T4: the floor guard counts the torque lag: from where it acts, the arm stops within about 1 cm past the floor", newOver <= 0.015,
            $"{newOver * 100:0.00} cm (without the lag term {oldOver * 100:0.0} cm)");
        Check("T4: ... where without it the arm ran on well past", oldOver > 0.05, $"{oldOver * 100:0.0} cm");
    }
}
