using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>
/// The two in-game catch flights of 2026-11-29 (AFC 6-DOF logs 20261129-104612 and -105053, the last 25 s of each trimmed into
/// Fixtures/catch-flight-*.csv), replayed through the catch core offline, so that what the arms did can be seen without the game:
/// the game's own log has no tower lines.
///
/// THE MAPPING. AFC logs the centre of mass in its 6-DOF site frame (KsaFrameBridge.BuildSiteFrame: x east, y north, z up, origin
/// at the LAND AT site, which a catch puts on the catch point: the tower's catch axis at the rail top), and the attitude as model
/// body to site with model +Z the thrust axis and model +X KSA body +Y, which is the line the Starship's pins stand out along. The
/// tower's frame is +X up, +Y from the tower out along the arms, +Z lateral (port +Z). The site vehicle stands the tower 32 m to the
/// west of the mount's axis (the tower part at asmb Y -32 and the launch puts the mount's axis "about 21 m east" of the centre of
/// mass, KSAStarbaseLaunchSite.xml), so tower +Y is east and, right-handed with +X up, tower +Z is north: tower (X, Y, Z) is site
/// (z, x, y), with the catch point at (datum, 32, 0). Checked below against the log itself: the tilt of the logged attitude, the pins on
/// the rail top at the 10:50 log's end, and the pin line along tower Z there (AFC lays the fitting line along the catch's line).
/// The catch point is the pins' underside less offsetBelowPinsM down the axis, the pins' underside being fitM above the centre of
/// mass (the plan ends AFC published, between them). Present (in the tower's pick range) once the centre of mass is within
/// CatchController.PickRangeM of the site craft's own centre of mass, which is taken 21 m west of the axis and 80 m below the rail
/// top (an assumption: the carriage's height in the flights was not logged; it only sets when the ship is first seen).
///
/// The arms start at the standoff about the target, ARMED from the fixture's first row, at 60 Hz, with the aborts off as the game
/// starts them (CatchMachine.Aborts); with no contact model: a replay ends when the lowest pin reaches the rail top (the log's
/// last row continues at its velocity, sinking at least 0.3 m/s, for up to 3 s). Each flight runs twice: with no plan (the feed
/// extrapolated, as when AFC's plan is not trusted: it must pass within 1 m of the measured catch point), and with the replay
/// itself as a perfect plan, which bounds what AFC's real plan could have given.
///
/// KSASTARBASE_REPLAY=1 prints the report: the state timeline, the arms against their targets, their lag and its cause, the gap
/// when the pins reach the rails, the closing slope's demand at the recorded descent rate, and a what-if of other funnels on the
/// same plant and governor (<see cref="WhatIf"/>).
/// </summary>
internal static class ReplayChecks
{
    private static readonly bool Report = Environment.GetEnvironmentVariable("KSASTARBASE_REPLAY") == "1";

    /// <summary>KSASTARBASE_REPLAY_TRACE=&lt;flight&gt; (and KSASTARBASE_REPLAY_TRACEPLAN=0 for the extrapolated feed) prints that replay's last 12 s every 0.05 s.</summary>
    private static readonly string? TraceName = Environment.GetEnvironmentVariable("KSASTARBASE_REPLAY_TRACE");
    private static readonly bool TracePlan = Environment.GetEnvironmentVariable("KSASTARBASE_REPLAY_TRACEPLAN") != "0";

    public const string Flight1046 = "20261129-104612", Flight1050 = "20261129-105053";

    /// <summary>
    /// The four catches of 13:20-13:36 on 2026-11-29 (AFC 6-DOF logs 20261129-132052, -132449, -132833, -133600; the
    /// last 30 s of each trimmed, or all of it from the hand-over where that is shorter), flown with the sprung strips,
    /// the 8.6 m standoff, the 1:4 line and no ARMED chase. All four ended in AFC's TOUCHDOWN AFTER PLAN END and the
    /// engine cut 0.03 s after the log's last row: replayed, they show where the pins met the strips, when both bore
    /// (CONTACT and Held) and where the hull was against the arms while it sank the last metres (<see cref="Terminal"/>).
    /// </summary>
    public const string Flight1320 = "20261129-132052", Flight1324 = "20261129-132449", Flight1328 = "20261129-132833", Flight1336 = "20261129-133600";

    public static readonly string[] StripFlights = [Flight1320, Flight1324, Flight1328, Flight1336];

    /// <summary>
    /// The two catches of 15:01 and 15:11 (AFC 6-DOF logs 20261129-150055 and -151100, their last 15 s), flown with the
    /// strips, the 8.6 m standoff and the 1:4 line. 15:01 was lost: its plans drifted the ship 2.5 to 6.7 m across the arms,
    /// out of the far arm's reach, the near arm hugged her hull, and AFC cut the engine over empty space (r6-drift). 15:11
    /// was caught, the ship waiting on the arms: ARMED until the pins were 19 m up, CLOSE at 1.9 m, Held 3 s after the arms
    /// first moved.
    /// </summary>
    public const string Flight1501 = "20261129-150055", Flight1511 = "20261129-151100";

    /// <summary>
    /// The flights whose hull came down out of the far arm's reach, where the arms are to hold off her (CatchCore.ReachCommitS):
    /// 15:01. Changed deliberately 2026-11-29 (the pair swings toward an off-axis ship, its reach the pins' on the turned rails,
    /// about 6.2 m): 10:46 (2-4 m across) is in reach now and caught; 15:01 drifted out past 6.2 m in its last second.
    /// </summary>
    public static readonly HashSet<string> OutOfReach = [Flight1501];

    /// <summary>
    /// When AFC's engine went out in each strip flight, s before the log's end (the cycle log's first zero-throttle row;
    /// its events.log: TOUCHDOWN AT PLAN END WITHOUT CONTACT, FLYING TO CONTACT, the drop rule's cut, at -0.08, -0.05 and
    /// -0.21; at 13:24 STOPPED SHORT. NO PLAN: STOPPING ON PAD AT 41 % THROTTLE from -1.22, cut at -0.13). The log ends
    /// with TOUCHDOWN AFTER PLAN END at +0.03 in all four (AFC's own contact: KSA's, or the tower's Held).
    /// </summary>
    public static readonly Dictionary<string, double> AfcCutAt = new()
    {
        [Flight1320] = -0.08, [Flight1324] = -0.13, [Flight1328] = -0.05, [Flight1336] = -0.21,
    };

    /// <summary>AFC's TOUCHDOWN AFTER PLAN END in the strip flights, s after the log's last row.</summary>
    public const double AfcTouchdownAt = 0.03;

    public static void Run()
    {
        bool aborts = CatchMachine.Aborts;
        try
        {
            CatchMachine.Aborts = false;
            var arms = new List<CatchArmsSpec>();
            var points = new List<CatchPointSpec>();
            var notes = new List<string>();
            CatchDeclarationFile.Parse(LiveLines(), "live", arms, points, notes);
            points.RemoveAll(p => p.PartId != "KSAStarship_Prefab_NoseA");     // the ship's (Super Heavy's is beside it)
            if (arms.Count != 1 || points.Count != 1)
            {
                Check("replay: the mod's catch arms and catch point read", false, string.Join(" | ", notes));
                return;
            }
            // KSASTARBASE_REPLAY_FLIGHTS=<name part>[,...] (e.g. 151100,133600) replays only those flights, for a quick pass.
            string[] onlyFlights = (Environment.GetEnvironmentVariable("KSASTARBASE_REPLAY_FLIGHTS") ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
            foreach (string name in new[] { Flight1046, Flight1050 }.Concat(StripFlights).Concat([Flight1501, Flight1511])
                .Where(n => onlyFlights.Length == 0 || onlyFlights.Any(o => n.Contains(o, StringComparison.Ordinal))))
            {
                bool strips = StripFlights.Contains(name);
                FlightLog? log = FlightLog.Read(name);
                Check($"replay {name}: the fixture reads", log is { Rows: >= 180 }, log?.Rows.ToString() ?? "missing");
                if (log == null)
                    continue;
                Mapping(log, arms[0], points[0]);
                Replay ex = Replay.Run(log, arms[0], points[0], plan: false);
                Replay pl = Replay.Run(log, arms[0], points[0], plan: true);
                Check($"replay {name}: the replay ran to the pins' arrival at the rail top", ex.Arrived && pl.Arrived, $"{ex.Arrived} / {pl.Arrived}");
                Check($"replay {name}: the arms closed on the time to go (an arm due)", ex.Frames.Exists(f => f.Capture) && pl.Frames.Exists(f => f.Capture),
                    ex.Timeline() + " | " + pl.Timeline());
                foreach (Replay rp in new[] { ex, pl })
                    Tuned(rp);
                foreach (Replay rp in new[] { ex, pl })
                    Snugged(rp, Replay.Run(log, arms[0], points[0], rp.Plan, snug: false));
                if (strips)
                {
                    foreach (Replay rp in new[] { ex, pl })
                        Terminal(rp);
                    if (Report)
                    {
                        if (name == StripFlights[0])
                            ReachSweep(ex.Port, ex.Stbd, arms[0], points[0]);
                        ex.Print("extrapolated feed");
                        ex.PrintTerminal("extrapolated feed", trace: true);
                        pl.PrintTerminal("perfect plan", trace: false);
                    }
                    continue;
                }
                if (Report)
                {
                    ex.Print("extrapolated feed");
                    pl.Print("perfect plan");
                    // The same flight with the tower's aborts on (the window's TOWER ABORTS box): which would have waved it off, and where.
                    CatchMachine.Aborts = true;
                    Replay ab = Replay.Run(log, arms[0], points[0], plan: false);
                    CatchMachine.Aborts = false;
                    Console.WriteLine($"  REPLAY {name} (extrapolated feed), aborts on: {ab.Timeline()} | " + string.Join("; ", ab.States.Select(x => $"{x.S} at dz {x.Dz:0.00}: {x.Why}")));
                    WhatIf.Sweep(log, arms[0], points[0]);
                }
            }
        }
        finally
        {
            CatchMachine.Aborts = aborts;
        }
    }

    /// <summary>
    /// What the user asked of the arms, held on the flights themselves (2026-11-29: "the arms chase the booster high, then
    /// can't catch up in time"; then "the arms should just start wide and then come in at their own rate with the time to
    /// go"; "they come in, they brush the sides of the ship, and then it settles straight onto them"): no chase while the
    /// ship is high, the first arm due in time on the time to go, the aft flaps clear of every arm face while they pass
    /// the arms; within reach, both arms on their floor (or their closing stop, where the floor is past it) by the time
    /// the pins reach the strip tops and the rails under the pins; out of the far arm's reach (<see cref="OutOfReach"/>),
    /// both arms held off her (the reach hold) and never closed onto her hull.
    /// </summary>
    private static void Tuned(Replay rp)
    {
        string who = $"replay {rp.Log.Name} ({(rp.Plan ? "perfect plan" : "extrapolated feed")})";
        double drift = rp.HighDriftDeg(HighDzM);
        if (double.IsNaN(drift))
        {
            // The 15:01 fixture is its last 15 s: the ship is already under 100 m.
        }
        else if (rp.Plan)
            Check($"{who}: no chase: the arms hold the standoff about the target while the catch point is over {HighDzM:0} m up (within 0.5 deg)",
                drift < 0.5, $"{drift:0.00} deg");
        else
        {
            // Extrapolated, the tower cannot know AFC will steer a ship that is off the box into it, and an off-box hull
            // arriving fast needs the arms opening seconds before (10:46: 7 m off at 40 m/s from 124 m up, 2.6 s out):
            // there the arms may move above 100 m only to hold open for a ship off the box, and not otherwise.
            double before = rp.HighDriftDeg(HighDzM, beforeHold: true);
            List<Frame> holds = rp.HighHolds(HighDzM);
            bool allOff = holds.All(f => Math.Abs(f.CEz) > CatchCore.CaptureLateralM || Math.Abs(f.CEy) > CatchCore.CaptureAlongM);
            Check($"{who}: no chase: over {HighDzM:0} m up the arms hold the standoff about the target (within 0.5 deg) but to hold open for a ship off the box",
                before < 0.5 && allOff, $"{before:0.00} deg before any hold, {drift:0.00} deg in all; {holds.Count} hold frames, "
                + (holds.Count > 0 ? $"from dz {holds[0].Dz:0} m, catch point {holds[0].CEz:0.0} / {holds[0].CEy:0.0} m off" : "none"));
        }
        int due = rp.Frames.FindIndex(f => f.Present && f.Due != null && (f.Due[0] || f.Due[1]));
        double dueT = due < 0 ? double.NaN : rp.Frames[due].T, dueDz = due < 0 ? double.NaN : rp.Frames[due].Dz;
        double strips = rp.StripT();
        Check($"{who}: the first arm due on the time to go at least {CatchCore.DueLeadS + CatchCore.DueMarginS:0.0} s before the pins reach the strip tops",
            strips - dueT >= CatchCore.DueLeadS + CatchCore.DueMarginS - 1e-6, $"due {dueT:0.00} s at dz {dueDz:0.0} m, strips {strips:0.00} s");
        double flaps = rp.FlapClearM();
        Check($"{who}: the aft flaps clear of every arm face while they pass the arms", flaps >= 0.0, $"{flaps:0.00} m");
        double onFloor = rp.BothOnFloorT();
        Frame last = rp.Frames.Count > 0 ? rp.Frames[^1] : default;
        string floorDetail = last.Phi == null ? "no frames" : $"both on {onFloor:0.00} s, strips {strips:0.00} s; at the end phi {last.Phi[0]:0.00}/{last.Phi[1]:0.00} floor {last.Floor[0]:0.00}/{last.Floor[1]:0.00} deg in {last.S}";
        string rails = $"rail gaps {rp.RailGapAtArrival[0]:0.000} / {rp.RailGapAtArrival[1]:0.000} m";
        if (OutOfReach.Contains(rp.Log.Name))
        {
            // Never onto a hull the far arm cannot reach (15:01: the near arm hugged her 0.03-0.15 m off, the flaps and pins
            // had no room, and she was lost onto it): both held off her once the close was near.
            // Changed deliberately 2026-11-29 (the pair swing): 15:01 is in reach until her last second, so the arms are on her
            // when she drifts out; the hold is judged once it has had the arms' time to open off her (HullOpenMarginS plus a
            // second at the arms' speed), or by the wave-off coming first.
            List<Frame> held = rp.Frames.Where(f => f.Present && f.ReachHold && f.Alongside).ToList();
            double from = held.Count == 0 ? double.NaN : held[0].T + 1.0 + CatchCore.HullOpenMarginS;
            List<Frame> settled = held.Where(f => f.T >= from).ToList();
            double face = settled.Count == 0 ? double.NaN : settled.Min(f => f.FaceGap);
            var wavedAt = rp.States.FirstOrDefault(x => x.S == CatchState.Abort);
            Check($"{who}: out of the far arm's reach: the reach hold keeps every arm face at least 1 m off her hull once it has had the arms' time to open",
                held.Count > 0 && (settled.Count == 0 ? wavedAt.S == CatchState.Abort && wavedAt.T < from : face >= 1.0),
                $"{held.Count / Replay.Fps:0.00} s held, nearest face {face:0.00} m from {from:0.00} s, waved off at {wavedAt.T:0.00} s");
            Check($"{who}: out of the far arm's reach: neither rail closed under her as the pins come down",
                rp.Arrived && Math.Min(rp.RailGapAtArrival[0], rp.RailGapAtArrival[1]) >= 1.0, rails);
            // Waved off with the aborts off too, before the pins reach the strips (review 2026-11-29: nothing told AFC,
            // which flew to its plan end and cut the engine over open arms).
            var waved = rp.States.FirstOrDefault(x => x.S == CatchState.Abort);
            Check($"{who}: out of the far arm's reach: waved off (OUT OF REACH AT THE RAIL CAPS) before the pins reach the strip tops",
                waved.Why == "OUT OF REACH AT THE RAIL CAPS" && waved.T < rp.StripT(), rp.Timeline() + $" | {waved.S} at {waved.T:0.00} s (strips {rp.StripT():0.00} s), dz {waved.Dz:0.00}: {waved.Why}");
        }
        else
        {
            // (13:24 with the perfect plan is held to this too since the review of 2026-11-29: a due arm's schedule no
            // longer opens it past where it fell due, CatchCore._dueStar; the standoff about her swinging hull had dragged
            // the starboard arm open to 28 deg and it was still closing as the pins landed.)
            // With the plan, by the strip tops; extrapolated (no plan trusted) the time to go is the filtered state's, said
            // nothing over 40 m up (CatchCore.ExtrapolatedTopM), so a fast ship gives the arms less: by the rail top, the
            // strips' 0.4 m stroke later (15:11: 0.15 s past the strip tops).
            if (rp.Plan)
                Check($"{who}: both arms on the hull by the time the pins reach the strip tops", onFloor <= strips + 1e-6, floorDetail);
            else
                Check($"{who}: both arms on the hull by the time the pins reach the rail tops (the strips pressed)", onFloor <= (rp.Arrived ? rp.Frames[^1].T : double.NaN) + 1e-6, floorDetail);
            Check($"{who}: the rails under both pins as they land", rp.Arrived && rp.RailInReachAtArrival.All(x => x), rails);
        }
        if (Report)
            Console.WriteLine($"  TUNED {who}: the arms moved {drift:0.00} deg while the catch point was over {HighDzM:0} m up; first due {strips - dueT:0.00} s before the strips (dz {dueDz:0.00} m); "
                + $"aft flaps {flaps:0.00} m clear; both arms on their floor {strips - onFloor:0.00} s before the strips; {rails}");
    }

    /// <summary>
    /// The arms' reach and the rails' overlap for an upright hull, for the report: how far across the arms (tower Z) and
    /// along them (Y) a hull can sit with each arm still able to close to R + gap (the floor, gap 0.05 m now) or onto
    /// it (gap 0, the pads touching), and the pin line's heading off the rails (roll) at which a pin's centre leaves its
    /// rail face (the strips' Over), with the arms at that gap about the hull.
    /// </summary>
    private static void ReachSweep(ArmFrame port, ArmFrame stbd, CatchArmsSpec arms, CatchPointSpec p)
    {
        double r = p.BodyRadiusM;
        ShipAxis Hull(double ey, double ez, double rollDeg)
        {
            double a = rollDeg * TowerKinematics.DegToRad;
            return new ShipAxis(new TowerVec3(CatchSim.DatumX - p.OffsetBelowPinsM, CatchSim.TargetY + ey, ez), CatchSim.Up,
                new TowerVec3(0.0, Math.Sin(a), Math.Cos(a)), default);
        }
        foreach (double gap in new[] { arms.GapM, 0.0 })
        {
            var said = new List<string>();
            foreach (double ey in new[] { 0.0, -1.0, 1.0 })
            {
                // Toward starboard (-Z) the port arm closes further, and the other way round.
                double Limit(ArmFrame f, double sign)
                {
                    for (double e = 0.0; e <= 4.0; e += 0.01)
                    {
                        double phi = f.Target(r + gap, Hull(ey, sign * e, 0.0), out _);
                        if (phi < f.PhiMin)
                            return e;
                    }
                    return double.PositiveInfinity;
                }
                said.Add($"along {ey:+0;-0;0} m: the port arm reaches a hull up to {Limit(port, -1.0):0.00} m to starboard, the starboard arm one up to {Limit(stbd, +1.0):0.00} m to port");
            }
            // The roll at which the first pin's centre leaves its rail face, and at which it is only 5 cm past it.
            double RollLimit(double margin)
            {
                for (double roll = 0.0; roll <= 45.0; roll += 0.1)
                {
                    ShipAxis h = Hull(0.0, 0.0, roll);
                    (TowerVec3 a, TowerVec3 b) = CatchGeometry.PinCentres(h, p);
                    TowerVec3 pp = a.Z >= b.Z ? a : b, ps = a.Z >= b.Z ? b : a;
                    double past = Math.Min(-port.RailDistance(port.Target(r + gap, h, out _), pp), -stbd.RailDistance(stbd.Target(r + gap, h, out _), ps));
                    if (past < margin)
                        return roll;
                }
                return double.PositiveInfinity;
            }
            ShipAxis up = Hull(0.0, 0.0, 0.0);
            double phiP = port.Target(r + gap, up, out _);
            Console.WriteLine($"  REACH at gap {gap:0.00} m (upright hull on the axis: port arm {phiP / TowerKinematics.DegToRad:0.00} deg, closing stop {port.PhiMin / TowerKinematics.DegToRad:0.00}; "
                + $"pad gap {port.PadGap(phiP, up, r):0.000} m, rail gap {port.RailGap(phiP, up, r):0.000} m): " + string.Join("; ", said)
                + $"; a pin's centre leaves its rail face at {RollLimit(0.0):0.0} deg of roll, is under 5 cm past it from {RollLimit(0.05):0.0} deg");
        }
    }

    /// <summary>The strip flights' own checks (<see cref="StripFlights"/>).</summary>
    private static void Terminal(Replay rp)
    {
        string who = $"replay {rp.Log.Name} ({(rp.Plan ? "perfect plan" : "extrapolated feed")})";
        Check($"{who}: CLOSE reached", rp.Reached(CatchState.Close), rp.Timeline());
        // The replayed strips make CONTACT (both bearing 5 %, three readings) when AFC saw its touchdown: the fixture's
        // fitting height and the site-to-tower map put the pins where the game had them, to the strips' few centimetres.
        int held = rp.First(f => f.Held);
        double heldAt = held < 0 ? double.NaN : rp.Frames[held].T;
        Check($"{who}: the strips' CONTACT (Held) within 0.15 s of AFC's touchdown (+{AfcTouchdownAt:0.00} s)", Math.Abs(heldAt - AfcTouchdownAt) <= 0.15, $"{heldAt:0.00} s");
        int caught = rp.First(f => f.Caught);
        Check($"{who}: both pins over their strips when both bore", caught >= 0 && rp.Frames[caught].StripOver.All(x => x),
            caught < 0 ? "never caught" : string.Join("/", rp.Frames[caught].StripOver));
    }

    /// <summary>
    /// The snug on the recorded flights (the user, 2026-11-29: "the arm should actually make contact with the booster
    /// slightly below the pins, and then basically hold position"), against the same replay with no snug: a pad on the
    /// hull below the pins before the pins reach the strip tops wherever the ship came within the snug's gates (CatchCore:
    /// in reach (her pins over both rails at the snug's gap, the pair swung about her), within 0.8 m along, leaning at most
    /// 5 deg; 10:46 came down 2-4 m across the arms, out of the old arms' reach), both pads in the flights listed in
    /// <see cref="SnugBothBefore"/> (13:20 leaned 1.8-4 deg to the last 0.3 m, so the floor kept the far pad the room to
    /// right herself; 13:24's starboard arm was still closing onto her from ARMED), nothing of the arms on the hull but the
    /// pads' spring (their colliders and every inner face kept off it), the push within its cap, and the hold costing the
    /// pins none of their margin past the rail faces. The replay flies the ship as logged: what the push would have done
    /// to her is CatchSim's (PadSnugChecks).
    /// </summary>
    private static void Snugged(Replay rp, Replay plain)
    {
        string who = $"replay {rp.Log.Name} ({(rp.Plan ? "perfect plan" : "extrapolated feed")})";
        int touch = rp.First(f => f.StripX[0] > 0.0 || f.StripX[1] > 0.0);
        double touchT = touch < 0 ? double.PositiveInfinity : rp.Frames[touch].T;
        int both = rp.First(f => f.PadFn[0] > 0.0 && f.PadFn[1] > 0.0);
        int one = rp.First(f => f.PadFn[0] > 0.0 || f.PadFn[1] > 0.0);
        double bothT = both < 0 ? double.NaN : rp.Frames[both].T, oneT = one < 0 ? double.NaN : rp.Frames[one].T;
        // Within the snug's gates at some frame of CLOSE before CONTACT with the lower pin within a metre of its strip top.
        bool gates = rp.Frames.Exists(f => f.Present && f.StripX != null && f.S == CatchState.Close && !f.Contact && f.T < touchT
            && Math.Min(f.StripH[0], f.StripH[1]) <= CatchCore.SnugAboveStripM && f.SnugInReach && Math.Abs(f.CEy) <= CatchCore.SnugAlongM
            && f.TiltDeg <= CatchCore.SnugTiltDeg && !f.Flags[0].HasFlag(ArmFlags.OutOfReach) && !f.Flags[1].HasFlag(ArmFlags.OutOfReach));
        Check($"{who}: the snug's gates met before the strips in the flights expected to meet them", gates == !SnugOutOfGates.Contains(rp.Log.Name), $"gates met: {gates}");
        if (gates)
            Check($"{who}: a pad on the hull (its spring pushing) before the pins reach the strip tops", oneT < touchT, $"pad {oneT:0.00} s, strips {touchT:0.00} s");
        else if (Report)
            Console.WriteLine($"  NOTE {who}: never within the snug's gates before the strips (from {touchT:0.00} s): no pad on her");
        if (SnugBothBefore.Contains(rp.Log.Name))
            Check($"{who}: both pads on the hull before the pins reach the strip tops", bothT < touchT, $"pads {bothT:0.00} s, strips {touchT:0.00} s");
        else if (Report)
            Console.WriteLine($"  NOTE {who}: both pads on the hull only from {bothT:0.00} s, the strips from {touchT:0.00} s");
        if (gates)
            Check($"{who}: the pads meet the hull below the pins (over 4 m under the lower pin)", one >= 0 && rp.Frames[one].PadBelowPin > 4.0,
                one < 0 ? "never" : $"{rp.Frames[one].PadBelowPin:0.00} m");
        // Every arm face off the hull (where the hull is) from the close's start to the arrival: the pads' colliders at least 1 cm (their touch is the spring's).
        List<Frame> near = rp.Frames.Where(f => f.Present && f.Capture && f.Alongside && f.FaceGap < double.PositiveInfinity).ToList();
        double face = near.Count == 0 ? double.NaN : near.Min(f => f.FaceGap);
        double padCollider = near.Count == 0 ? double.NaN : near.Min(f => Math.Min(f.PadGap[0], f.PadGap[1]));
        Check($"{who}: nothing of the arms on the hull from the close to the arrival (every face clear, the pads' colliders 1 cm off)", face >= 0.0 && padCollider >= 0.01,
            $"faces {face * 1000:0.0} mm, pads {padCollider * 1000:0.0} mm");
        double peak = rp.Frames.Where(f => f.PadFn != null).Max(f => Math.Max(f.PadFn[0], f.PadFn[1]));
        Check($"{who}: each pad's push within its cap", peak <= rp.Arms.Pads.CapN + 1e-6, $"{peak:0} N");
        // The hold costs the pins nothing past their rail faces near the strips (within 1 cm of the same flight without the snug).
        double Margin(Replay r) => r.Frames.Where(f => f.Present && f.S == CatchState.Close && f.StripX != null && Math.Min(f.StripH[0], f.StripH[1]) <= 1.0)
            .Select(f => Math.Min(-f.PinRail[0], -f.PinRail[1])).DefaultIfEmpty(double.NaN).Min();
        double with = Margin(rp), without = Margin(plain);
        // (Not the flights out of the far arm's reach: they are waved off before the strips, CatchCore.ReachLost.)
        if (!OutOfReach.Contains(rp.Log.Name))
            Check($"{who}: the snug's hold costs the pins no margin past their rail faces near the strips (within 1 cm of the replay without it)",
                with >= without - 0.01, $"{with:0.000} m, {without:0.000} m without the snug");
        if (!OutOfReach.Contains(rp.Log.Name))
            Check($"{who}: the rails under both pins as they land, with the snug", rp.Arrived && rp.RailInReachAtArrival.All(x => x),
                $"rail gaps {rp.RailGapAtArrival[0]:0.000} / {rp.RailGapAtArrival[1]:0.000} m");
        if (Report)
            Console.WriteLine($"  SNUG {who}: a pad from {oneT:0.00} s, both from {bothT:0.00} s, strips from {touchT:0.00} s; faces {face * 1000:0.0} mm, pads {padCollider * 1000:0.0} mm off; "
                + $"peak {peak / 1e3:0.0} kN; pin margin near the strips {with:0.000} m ({without:0.000} m without the snug)");
    }

    /// <summary>The flights whose ship came in upright and aligned enough for both pads to be on her before the strips (see <see cref="Snugged"/>).</summary>
    public static readonly HashSet<string> SnugBothBefore = [Flight1050, Flight1328, Flight1336];

    /// <summary>The flights never within the snug's gates before the strips: 15:01, 2.5-6.7 m across (10:46, 2-4 m across, is in the pair swing's reach since 2026-11-29).</summary>
    public static readonly HashSet<string> SnugOutOfGates = [Flight1501];

    /// <summary>
    /// The ship counts as high above this catch point height, m: above the 86 m where the centre's capped lead first moves
    /// the arms for her (the hull's base 52 m over their band). The hold-open for an off-box hull goes by her predicted
    /// path instead, and with the plan holds them still above it too.
    /// </summary>
    public const double HighDzM = 100.0;

    /// <summary>The site frame to tower frame map, checked against the flight's own numbers.</summary>
    private static void Mapping(FlightLog log, CatchArmsSpec arms, CatchPointSpec p)
    {
        double worstTilt = 0.0;
        for (int k = 0; k < log.Rows; k++)
        {
            ShipAxis ax = log.Axis(log.T[k], p, out _);
            double logTilt = Math.Acos(Math.Clamp(1.0 - 2.0 * (log.Qx[k] * log.Qx[k] + log.Qy[k] * log.Qy[k]), -1.0, 1.0)) / TowerKinematics.DegToRad;
            worstTilt = Math.Max(worstTilt, Math.Abs(CatchGeometry.AxisTiltDeg(ax) - logTilt));
        }
        Check($"replay {log.Name}: the tower frame's axis tilt is the logged attitude's (within 0.01 deg)", worstTilt < 0.01, $"{worstTilt:0.0000} deg");
        if (log.Name != Flight1050)
            return;
        // 10:50 came to the plan's end on the catch axis: the pins on the rail top, the catch point on the target, the pins along tower Z.
        ShipAxis end = log.Axis(0.0, p, out _);
        double pins = CatchGeometry.PinHeight(end, p, CatchSim.DatumX);
        Check($"replay {log.Name}: the pins are on the rail top at the log's end (within 0.15 m)", Math.Abs(pins) < 0.15, $"{pins:0.000} m");
        double off = Math.Sqrt(Math.Pow(end.C.Y - CatchSim.TargetY, 2) + end.C.Z * end.C.Z);
        Check($"replay {log.Name}: the catch point is on the target at the log's end (within 0.2 m)", off < 0.2, $"{off:0.000} m");
        double pinFromZ = Math.Acos(Math.Min(1.0, Math.Abs(end.Pin.Z))) / TowerKinematics.DegToRad;
        Check($"replay {log.Name}: the pin line lies along tower Z at the log's end (within 5 deg)", pinFromZ < 5.0, $"{pinFromZ:0.00} deg");
    }

    // The site frame's vector (x east, y north, z up) in the tower frame (+X up, +Y east, +Z north).
    public static TowerVec3 Dir(TowerVec3 site) => new(site.Z, site.X, site.Y);

    public static TowerVec3 Point(TowerVec3 site) => Dir(site) + new TowerVec3(CatchSim.DatumX, CatchSim.TargetY, 0.0);

    // The scalar-first Hamilton rotation of v by q.
    public static TowerVec3 Rotate(double w, double x, double y, double z, TowerVec3 v)
    {
        var u = new TowerVec3(x, y, z);
        TowerVec3 t = 2.0 * TowerVec3.Cross(u, v);
        return v + w * t + TowerVec3.Cross(u, t);
    }

    /// <summary>One trimmed flight log, in AFC's site frame.</summary>
    internal sealed class FlightLog
    {
        public string Name = "";
        public double[] T = [], Rx = [], Ry = [], Rz = [], Vx = [], Vy = [], Vz = [], Qw = [], Qx = [], Qy = [], Qz = [], Wx = [], Wy = [], Wz = [], Mass = [], Fit = [];
        public int Rows => T.Length;
        public double Start => T[0];

        /// <summary>The site craft's centre of mass in the site frame, assumed (see <see cref="ReplayChecks"/>): what the pick range is measured from.</summary>
        public static readonly TowerVec3 SiteComSite = new(-21.0, 0.0, -80.0);

        public static FlightLog? Read(string name)
        {
            string path = Path.Combine(AppContext.BaseDirectory, "Fixtures", "catch-flight-" + name + ".csv");
            if (!File.Exists(path))
                return null;
            var cols = new List<double>[16];
            for (int i = 0; i < cols.Length; i++)
                cols[i] = new List<double>();
            foreach (string line in File.ReadLines(path))
            {
                if (line.Length == 0 || line[0] == '#' || line[0] == 't')
                    continue;
                string[] f = line.Split(',');
                if (f.Length != cols.Length)
                    return null;
                for (int i = 0; i < cols.Length; i++)
                    cols[i].Add(double.Parse(f[i], System.Globalization.CultureInfo.InvariantCulture));
            }
            return new FlightLog
            {
                Name = name,
                T = cols[0].ToArray(), Rx = cols[1].ToArray(), Ry = cols[2].ToArray(), Rz = cols[3].ToArray(),
                Vx = cols[4].ToArray(), Vy = cols[5].ToArray(), Vz = cols[6].ToArray(),
                Qw = cols[7].ToArray(), Qx = cols[8].ToArray(), Qy = cols[9].ToArray(), Qz = cols[10].ToArray(),
                Wx = cols[11].ToArray(), Wy = cols[12].ToArray(), Wz = cols[13].ToArray(), Mass = cols[14].ToArray(), Fit = cols[15].ToArray(),
            };
        }

        /// <summary>
        /// The ship at <paramref name="t"/> (s before the log's end) as the tower measures it: the centre of mass Hermite between rows
        /// (with the logged velocities), the attitude normalised-lerped, the rates and the fitting height linear. Past the last row it
        /// goes on at its velocity, sinking at least 0.3 m/s, the attitude held.
        /// </summary>
        public ShipAxis Axis(double t, CatchPointSpec p, out double massKg, out bool present, out double comToCatch)
        {
            int n = Rows;
            TowerVec3 r, v, w;
            double qw, qx, qy, qz, fit;
            if (t >= T[n - 1])
            {
                int k = n - 1;
                double s = t - T[k];
                v = new TowerVec3(Vx[k], Vy[k], Math.Min(Vz[k], -0.3));
                r = new TowerVec3(Rx[k], Ry[k], Rz[k]) + v * s;
                w = default;
                (qw, qx, qy, qz, fit, massKg) = (Qw[k], Qx[k], Qy[k], Qz[k], Fit[k], Mass[k]);
            }
            else
            {
                int k = Math.Max(0, Array.BinarySearch(T, t) is int i && i >= 0 ? Math.Min(i, n - 2) : ~i - 1);
                k = Math.Min(k, n - 2);
                double h = T[k + 1] - T[k], u = Math.Clamp((t - T[k]) / h, 0.0, 1.0);
                double h00 = 2 * u * u * u - 3 * u * u + 1, h10 = u * u * u - 2 * u * u + u, h01 = -2 * u * u * u + 3 * u * u, h11 = u * u * u - u * u;
                double Herm(double[] x, double[] dx) => h00 * x[k] + h10 * h * dx[k] + h01 * x[k + 1] + h11 * h * dx[k + 1];
                double Lin(double[] x) => x[k] + u * (x[k + 1] - x[k]);
                r = new TowerVec3(Herm(Rx, Vx), Herm(Ry, Vy), Herm(Rz, Vz));
                v = new TowerVec3(Lin(Vx), Lin(Vy), Lin(Vz));
                w = new TowerVec3(Lin(Wx), Lin(Wy), Lin(Wz));
                double sign = Qw[k] * Qw[k + 1] + Qx[k] * Qx[k + 1] + Qy[k] * Qy[k + 1] + Qz[k] * Qz[k + 1] < 0.0 ? -1.0 : 1.0;
                qw = Qw[k] + u * (sign * Qw[k + 1] - Qw[k]);
                qx = Qx[k] + u * (sign * Qx[k + 1] - Qx[k]);
                qy = Qy[k] + u * (sign * Qy[k + 1] - Qy[k]);
                qz = Qz[k] + u * (sign * Qz[k + 1] - Qz[k]);
                double qn = Math.Sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
                (qw, qx, qy, qz) = (qw / qn, qx / qn, qy / qn, qz / qn);
                fit = Lin(Fit);
                massKg = Lin(Mass);
            }
            TowerVec3 a = Rotate(qw, qx, qy, qz, new TowerVec3(0, 0, 1));
            TowerVec3 pin = Rotate(qw, qx, qy, qz, new TowerVec3(1, 0, 0));
            TowerVec3 omega = Rotate(qw, qx, qy, qz, w);
            comToCatch = fit - p.OffsetBelowPinsM;
            TowerVec3 arm = a * comToCatch;
            TowerVec3 c = r + arm;
            TowerVec3 vc = v + TowerVec3.Cross(omega, arm);
            present = (r - SiteComSite).Length() < 500.0;
            return new ShipAxis(Point(c), Dir(a), Dir(pin), Dir(vc), Dir(omega));
        }

        public ShipAxis Axis(double t, CatchPointSpec p, out double massKg) => Axis(t, p, out massKg, out _, out _);
    }

    /// <summary>The replay as a perfect plan: the catch point where the replay puts it, to the log's end.</summary>
    private sealed class ReplayPlan(FlightLog log, CatchPointSpec p) : ICatchPlan
    {
        public double ValidFrom => log.Start;
        public double ValidUntil => 0.0;

        public bool CatchPoint(double t, out TowerVec3 c, out TowerVec3 v)
        {
            c = v = default;
            if (t > ValidUntil)
                return false;
            ShipAxis ax = log.Axis(Math.Max(t, ValidFrom), p, out _);
            c = ax.C;
            v = ax.V;
            return true;
        }
    }

    /// <summary>One frame of a replay, for the report.</summary>
    internal struct Frame
    {
        public double T, Dz, PinH, Vz, Ez, Ey, CEz, CEy, FunnelD, TiltDeg;
        public CatchState S;
        public bool Present, InBox, HoldingOpen;

        // The schedule (CatchCore.DueLeadS): a capture under way (the arms closing, or CLOSE), each arm due, the reach hold, a pad's touch, the time to go (s).
        public bool Capture, ReachHold, Touched, Alongside;
        public bool[] Due;
        public double Tau;
        public double[] Phi, Omega, Star, Floor, Gap, GapTarget, Hull;
        public ArmFlags[] Flags;

        // The strips and the hull against each arm, port then starboard (see Terminal): the strip's compression (m), push
        // (N) and the pin's underside above its top (m); the pin over the strip; the pad's and the rail's gap to the hull
        // (m, the arm as posed); the pin centre's place along the arm from the pad's station (m) and from the rail's inner
        // face (m, negative over the rail); the arm's mode.
        public double[] StripX, StripFn, StripH, PadGap, RailGap, PinAlong, PinRail;
        public bool[] StripOver;
        public ArmMode[] Mode;
        public double WeightN, RollDeg, PinTiltDeg;
        public bool Caught, Contact, Held, Latched;

        // The pins within reach of both rails at the snug's gap (the core's SnugInReach: across the arms the pair swings about her).
        public bool SnugInReach;

        // The snug and the pads (PadSnugChecks): the snug holding, each pad's spring push (N), the gap the arms close by,
        // the pads' contact points under the lower pin (m, the lesser), the least gap of every arm face to the hull (the
        // pads' colliders and the inner faces at the arm's top, the datum and its bottom, m), the stall's CONTACT.
        public bool Snug, Stall;
        public double[] PadFn;
        public double CloseGap, PadBelowPin, FaceGap;
    }

    /// <summary>A flight through <see cref="CatchCore"/>.</summary>
    internal sealed class Replay
    {
        public const double Fps = 60.0;
        public FlightLog Log = null!;
        public bool Plan, Arrived, SnugOn = true;
        public readonly List<Frame> Frames = new();
        public readonly List<(double T, CatchState S, string Why, double Dz, double Vz)> States = new();
        public CatchArmsSpec Arms = null!;
        public CatchPointSpec Point = null!;
        public ArmFrame Port, Stbd;
        public ShipAxis AtArrival;
        public double[] RailGapAtArrival = new double[2], PadGapAtArrival = new double[2], FloorGapAtArrival = new double[2];
        public bool[] RailInReachAtArrival = new bool[2];

        public bool Reached(CatchState s) => States.Exists(x => x.S == s);

        /// <summary>
        /// How far either arm moved from where it was when the ship was first seen, while the catch point was over
        /// <paramref name="dz"/> up, deg; with <paramref name="beforeHold"/>, only until an arm first held open for her.
        /// </summary>
        public double HighDriftDeg(double dz, bool beforeHold = false)
        {
            List<Frame> high = Frames.Where(f => f.Present && f.Dz > dz).ToList();
            if (high.Count == 0)
                return double.NaN;
            if (beforeHold)
                high = high.TakeWhile(f => !(f.HoldingOpen && f.S == CatchState.Armed)).ToList();
            return high.Count == 0 ? 0.0 : high.Max(f => Math.Max(Math.Abs(f.Phi[0] - high[0].Phi[0]), Math.Abs(f.Phi[1] - high[0].Phi[1])));
        }

        /// <summary>The frames over <paramref name="dz"/> up in which ARMED held an arm open for her.</summary>
        public List<Frame> HighHolds(double dz) => Frames.Where(f => f.Present && f.Dz > dz && f.HoldingOpen && f.S == CatchState.Armed).ToList();

        /// <summary>The least clearance past flapReachM from any arm face to the hull while the aft flaps pass the arms (<see cref="WhatIf.FlapsFromDzM"/> to <see cref="WhatIf.FlapsToDzM"/>, upright), m.</summary>
        public double FlapClearM()
        {
            List<Frame> by = Frames.Where(f => f.Present && f.Dz > WhatIf.FlapsFromDzM && f.Dz < WhatIf.FlapsToDzM && f.TiltDeg < WhatIf.NearTiltDeg).ToList();
            return by.Count == 0 ? double.NaN : by.Min(f => Math.Min(f.Hull[0], f.Hull[1])) - Point.FlapReachM;
        }

        /// <summary>
        /// How long before the pins land both arms first came onto their floor (within 0.06 deg, 2 cm at the pads) or, where
        /// the floor is past the closing stop, within 0.25 deg of the stop (the governor's gain creeps the last of the way onto
        /// it), s; 0 when they never did. After that they follow the floor, CloseLeadS behind a hull that drifts (10:46 drifts
        /// 1 m/s across the arms in its last second), and the rails under the pins at landing are their own check.
        /// </summary>
        public double FloorLeadS()
        {
            if (!Arrived)
                return 0.0;
            bool On(in Frame f, int i)
            {
                double stop = (i == 0 ? Port : Stbd).PhiMin / TowerKinematics.DegToRad;
                return f.Floor[i] > stop ? f.Phi[i] <= f.Floor[i] + 0.06 : f.Phi[i] <= stop + 0.25;
            }
            int k = Frames.FindIndex(f => f.Capture && On(f, 0) && On(f, 1));
            return k < 0 ? 0.0 : Frames[^1].T - Frames[k].T;
        }

        public string Timeline() => string.Join(" > ", States.Select(x => $"{x.S} {x.T:0.00}"));

        /// <summary>When the lower pin's underside first reached its strip top, s (the arrival's time if never).</summary>
        public double StripT()
        {
            int k = First(f => Math.Min(f.StripH[0], f.StripH[1]) <= 0.0);
            return k >= 0 ? Frames[k].T : Arrived ? Frames[^1].T : double.NaN;
        }

        /// <summary>
        /// When both arms were first on the hull with the capture under way and the hull alongside: each pad within the
        /// floor's gap plus the snug's slack and 3 cm of her, or the arm on its closing stop where the floor is past it, s;
        /// infinity if never. (By the gap, not the controller's floor: the reach hold raises that floor 3.5 m off her.)
        /// </summary>
        public double BothOnFloorT()
        {
            bool On(in Frame f, int i)
            {
                double stop = (i == 0 ? Port : Stbd).PhiMin / TowerKinematics.DegToRad;
                return f.PadGap[i] <= Arms.GapM + CatchCore.HoldSlackM + 0.03 || (f.Floor[i] <= stop + 1e-6 && f.Phi[i] <= stop + 0.25);
            }
            int k = Frames.FindIndex(f => f.Present && f.Capture && f.Alongside && On(f, 0) && On(f, 1));
            return k < 0 ? double.PositiveInfinity : Frames[k].T;
        }

        public static Replay Run(FlightLog log, CatchArmsSpec arms, CatchPointSpec p, bool plan, bool snug = true)
        {
            var rp = new Replay { Log = log, Plan = plan, Arms = arms, Point = p, SnugOn = snug };
            rp.Port = new ArmFrame(+1, 10.5, 0.35, CatchSim.DatumX, arms, 60.0, CatchSim.MinValue, 0.0);
            rp.Stbd = new ArmFrame(-1, 10.5, -0.35, CatchSim.DatumX, arms, 60.0, CatchSim.MinValue, 0.0);
            var core = new CatchCore(arms) { SnugEnabled = snug };
            var target = new ShipAxis(new TowerVec3(CatchSim.DatumX, CatchSim.TargetY, 0), CatchSim.Up, CatchSim.PinZ, default);
            double[] values = [rp.Port.ValueOfPhi(rp.Port.Target(arms.StandoffM, target, out _)), rp.Stbd.ValueOfPhi(rp.Stbd.Target(arms.StandoffM, target, out _))];
            double[] velocities = new double[2];
            ICatchPlan? feed = plan ? new ReplayPlan(log, p) : null;
            double dt = 1.0 / Fps;
            CatchState last = (CatchState)(-1);
            for (double t = log.Start + dt; t <= 3.0; t += dt)
            {
                ShipAxis ax = log.Axis(t, p, out double mass, out bool present, out double comToCatch);
                var input = new CatchInput
                {
                    Now = t,
                    Dt = dt,
                    DtNext = dt,
                    Gravity = CatchSim.G,
                    Port = rp.Port,
                    Stbd = rp.Stbd,
                    PortValue = values[0],
                    StbdValue = values[1],
                    PortVelocity = velocities[0],
                    StbdVelocity = velocities[1],
                    TargetY = CatchSim.TargetY,
                    TargetZ = 0.0,
                    Ship = present ? new CatchShip
                    {
                        Present = true,
                        Axis = ax,
                        MassKg = mass,
                        InertiaAcross = mass * 50.0 * 50.0 / 12.0,
                        ComToCatchM = comToCatch,
                        Point = p,
                    } : default,
                    Forces = CatchForces.None(CatchSensorStatus.On),
                    ArmAllowed = true,
                    ArmRefusal = "",
                    ClampSetpointN = 100e3,
                    Feed = FeedMode.Auto,
                    PlanForHere = true,
                    Plan = feed,
                    Commands = new CatchCommands { Arm = core.State == CatchState.Standby && rp.States.Count == 0 },
                };
                core.Step(input);
                if (core.Machine.Drives)
                {
                    for (int i = 0; i < 2; i++)
                    {
                        values[i] = core.Arms[i].PoseValue;
                        velocities[i] = core.Arms[i].PoseVelocity;
                    }
                }
                if (core.State != last)
                {
                    rp.States.Add((t, core.State, core.Machine.Reason, core.Dz, ax.V.X));
                    last = core.State;
                }
                var fr = new Frame
                {
                    T = t, S = core.State, Present = present, Dz = core.Dz, PinH = core.PinHeight, Vz = ax.V.X, Ez = core.Ez, Ey = core.Ey, CEz = core.CEz, CEy = core.CEy,
                    TiltDeg = CatchGeometry.AxisTiltDeg(ax),
                    InBox = present && Math.Abs(core.Ez) <= CatchCore.CaptureLateralM && Math.Abs(core.Ey) <= CatchCore.CaptureAlongM,
                    HoldingOpen = core.HoldingOpen,
                    Capture = core.State == CatchState.Close || core.Machine.Capturing, Alongside = core.HullAlongside, ReachHold = core.ReachHolding, Touched = core.Touched,
                    Due = [core.Due[0], core.Due[1]], Tau = core.StripTau,
                    FunnelD = present ? arms.Funnel(core.Dz, p.BodyRadiusM) : double.NaN,
                    Phi = new double[2], Omega = new double[2], Star = new double[2], Floor = new double[2], Gap = new double[2], GapTarget = new double[2], Hull = new double[2], Flags = new ArmFlags[2],
                };
                for (int i = 0; i < 2; i++)
                {
                    fr.Phi[i] = core.Plants[i].Theta / TowerKinematics.DegToRad;
                    fr.Omega[i] = core.Plants[i].Omega / TowerKinematics.DegToRad;
                    fr.Star[i] = core.StarDeg(i);
                    fr.Floor[i] = core.FloorDeg(i);
                    fr.Gap[i] = core.Arms[i].GapM;
                    fr.GapTarget[i] = core.Arms[i].GapTargetM;
                    ArmFrame af = i == 0 ? rp.Port : rp.Stbd;
                    double posed = af.PhiOfValue(values[i]);
                    fr.Hull[i] = present ? Math.Min(af.PadGap(posed, ax, p.BodyRadiusM), af.RailGap(posed, ax, p.BodyRadiusM)) : double.NaN;
                    fr.Flags[i] = core.Arms[i].Flags;
                }
                rp.Strip(ref fr, core, ax, values, present, mass);
                rp.Frames.Add(fr);
                if (TraceName == log.Name && TracePlan == plan && present && t > -12.0 && (int)(t * 20.0) != (int)((t - dt) * 20.0))
                    Console.WriteLine($"    {log.Name} {(plan ? "plan" : "extr")} t {t,6:0.00} {core.State,-6} pins {core.PinHeight,6:0.00} vz {ax.V.X,6:0.00} tilt {fr.TiltDeg,4:0.0} CEz {core.CEz,5:0.00} Ez {core.Ez,5:0.00} "
                        + $"togo {core.StripTau,5:0.00} due {(core.Due[0] ? "Y" : "n")}{(core.Due[1] ? "Y" : "n")} sched {core.SchedGapM[0],5:0.00}/{core.SchedGapM[1],5:0.00} pad {fr.PadGap[0],6:0.00}/{fr.PadGap[1],6:0.00} "
                        + $"face {fr.FaceGap,6:0.00} phi {fr.Phi[0],6:0.0}/{fr.Phi[1],6:0.0} star {fr.Star[0],6:0.0}/{fr.Star[1],6:0.0} fl {fr.Floor[0],6:0.0}/{fr.Floor[1],6:0.0} "
                        + $"{(core.HoldingOpen ? "OPEN " : "")}{(core.ReachHolding ? "REACH " : "")}{(core.Touched ? "TOUCH " : "")}{(core.Snug ? "SNUG " : "")}{(core.FlapsAlongside ? "FLAPS " : "")}{core.Machine.Reason}");
                if (present && CatchGeometry.PinHeight(ax, p, CatchSim.DatumX) <= 0.0)
                {
                    rp.Arrived = true;
                    rp.AtArrival = ax;
                    for (int i = 0; i < 2; i++)
                    {
                        ArmFrame f = i == 0 ? rp.Port : rp.Stbd;
                        double phi = f.PhiOfValue(values[i]);
                        rp.RailGapAtArrival[i] = f.RailGap(phi, ax, p.BodyRadiusM);
                        rp.PadGapAtArrival[i] = f.PadGap(phi, ax, p.BodyRadiusM);
                        double floor = f.Target(p.BodyRadiusM + arms.GapM, ax, out ArmReach reach);
                        rp.FloorGapAtArrival[i] = f.RailGap(Math.Max(floor, f.PhiMin), ax, p.BodyRadiusM);
                        double face = f.RailDistance(phi, ax.At(CatchSim.DatumX));
                        rp.RailInReachAtArrival[i] = face >= p.BodyRadiusM - 0.01 && face < p.PinCentreOut - CatchCore.RailOverlapM;
                    }
                    break;
                }
            }
            return rp;
        }

        /// <summary>The strips and the hull against each arm this frame, into <paramref name="fr"/> (see <see cref="Frame"/>).</summary>
        public void Strip(ref Frame fr, CatchCore core, in ShipAxis ax, double[] values, bool present, double mass)
        {
            fr.StripX = new double[2];
            fr.StripFn = new double[2];
            fr.StripH = new double[2];
            fr.PadGap = new double[2];
            fr.RailGap = new double[2];
            fr.PinAlong = new double[2];
            fr.PinRail = new double[2];
            fr.StripOver = new bool[2];
            fr.Mode = new ArmMode[2];
            fr.WeightN = mass * CatchSim.G;
            fr.RollDeg = core.RollDeg;
            fr.SnugInReach = core.SnugInReach;
            fr.PinTiltDeg = core.PinTiltDeg;
            fr.Caught = core.Strips.Caught;
            fr.Latched = core.Strips.Latched;
            fr.Contact = core.Machine.Contact;
            fr.Held = core.Report == CatchReport.Held;
            (TowerVec3 a, TowerVec3 b) = CatchGeometry.PinCentres(ax, Point);
            fr.Snug = core.Snug;
            fr.Stall = core.StallContact;
            fr.CloseGap = core.CloseGapM;
            fr.PadFn = [core.Pads.Sides[0].Fn, core.Pads.Sides[1].Fn];
            double lowPin = Math.Min(a.X, b.X) - Point.PinSphereR;
            fr.PadBelowPin = present ? lowPin - Math.Max(core.Pads.Sides[0].At.X, core.Pads.Sides[1].At.X) : double.NaN;
            fr.FaceGap = double.PositiveInfinity;
            if (present)
            {
                double rh = Point.BodyRadiusM / Math.Max(0.5, ax.A.X);
                for (int i = 0; i < 2; i++)
                {
                    ArmFrame af = i == 0 ? Port : Stbd;
                    double phi = af.PhiOfValue(values[i]);
                    // Only where the hull is: a ship still far above the arms has no hull at their heights (her axis
                    // projected down to them from 80 m up, leaning 13 deg, runs 15 m off).
                    if (CatchSim.HullSpans(ax, af.PadCentre(phi), Point))
                        fr.FaceGap = Math.Min(fr.FaceGap, af.PadGap(phi, ax, Point.BodyRadiusM));
                    foreach (double x in new[] { af.TopX, af.DatumX, af.BottomX })
                        if (CatchSim.HullSpans(ax, ax.At(x), Point))
                            fr.FaceGap = Math.Min(fr.FaceGap, af.RailDistance(phi, ax.At(x)) - rh);
                }
            }
            for (int i = 0; i < 2; i++)
            {
                StripSide s = core.Strips.Sides[i];
                fr.StripX[i] = s.X;
                fr.StripFn[i] = s.Fn;
                fr.StripH[i] = s.HeightM;
                fr.StripOver[i] = s.Over;
                fr.Mode[i] = core.Modes[i];
                ArmFrame af = i == 0 ? Port : Stbd;
                double phi = af.PhiOfValue(values[i]);
                // Port is the +Z side, as the strips take it.
                TowerVec3 pin = (i == 0) == (a.Z >= b.Z) ? a : b;
                fr.PadGap[i] = present ? af.PadGap(phi, ax, Point.BodyRadiusM) : double.NaN;
                fr.RailGap[i] = present ? af.RailGap(phi, ax, Point.BodyRadiusM) : double.NaN;
                fr.PinAlong[i] = present ? af.Qu(phi, pin) - Arms.PadAlongM : double.NaN;
                fr.PinRail[i] = present ? af.RailDistance(phi, pin) : double.NaN;
            }
        }

        /// <summary>The first frame from which <paramref name="when"/> holds, or -1.</summary>
        public int First(Func<Frame, bool> when) => Frames.FindIndex(f => f.Present && f.StripX != null && when(f));

        /// <summary>The frames from the first in which the lower pin is within <paramref name="aboveM"/> of its strip's top, with the arms closing or in CLOSE: the last of the sink.</summary>
        public List<Frame> Sink(double aboveM)
        {
            int k = First(f => f.Capture && Math.Min(f.StripH[0], f.StripH[1]) <= aboveM);
            return k < 0 ? new List<Frame>() : Frames.Skip(k).Where(f => f.Present && f.T <= 0.0).ToList();
        }

        /// <summary>
        /// The stall what-if's settings: both pins this far past their rail faces (over the strips with margin), both
        /// pins' undersides (the higher pin's) within <see cref="StallAboveM"/> of their strips' tops (a drop from there meets the strip at
        /// sqrt(2 g 0.3) = 2.4 m/s, under AFC's 3 m/s safe drop), the pins sinking slower than <see cref="StallSinkMps"/>
        /// (their height's rate over <see cref="StallRateS"/>), held <see cref="StallS"/>.
        /// </summary>
        public const double StallPastFaceM = 0.05, StallAboveM = 0.30, StallSinkMps = 0.05, StallRateS = 0.2, StallS = 0.5;

        /// <summary>The frame at which the stall what-if would have made CONTACT (before the strips did), or -1.</summary>
        public int StalledAt(out string why)
        {
            why = "";
            int lag = (int)Math.Round(StallRateS * Fps);
            double held = 0.0;
            for (int k = lag; k < Frames.Count; k++)
            {
                Frame f = Frames[k], b = Frames[k - lag];
                if (f.StripX == null || b.StripX == null || f.Contact)
                    return -1;
                // As CatchCore.Stall: the higher pin within StallAboveM (so both), the faster-sinking pin under StallSinkMps.
                double high = Math.Max(f.StripH[0], f.StripH[1]);
                double sink = Math.Max(b.StripH[0] - f.StripH[0], b.StripH[1] - f.StripH[1]) / StallRateS;
                bool now = f.S == CatchState.Close && -f.PinRail[0] >= StallPastFaceM && -f.PinRail[1] >= StallPastFaceM
                    && high <= StallAboveM && sink < StallSinkMps;
                held = now ? held + 1.0 / Fps : 0.0;
                if (held >= StallS - 1e-9)
                {
                    why = $"the pins sinking {sink:0.000} m/s there, the strips' push {f.StripFn[0] / f.WeightN * 100:0.0}/{f.StripFn[1] / f.WeightN * 100:0.0} % W";
                    return k;
                }
            }
            return -1;
        }

        /// <summary>The frame nearest the log's last row (t = 0).</summary>
        public Frame AtLogEnd() => Frames.Where(f => f.Present).MinBy(f => Math.Abs(f.T));

        public void PrintTerminal(string feed, bool trace)
        {
            double stroke = Arms.Strips.StrokeM;
            Console.WriteLine($"  TERMINAL {Log.Name} ({feed}): {Timeline()}");
            foreach (var s in States)
                Console.WriteLine($"    {s.T,7:0.00} s  {s.S,-6} dz {s.Dz,7:0.00} m  vz {s.Vz,7:0.00} m/s  {s.Why}");
            string At(int k) => k < 0 ? "never"
                : $"{Frames[k].T:0.00} s, pins {Frames[k].StripH[0]:0.00}/{Frames[k].StripH[1]:0.00} m over the strip tops, vz {Frames[k].Vz:0.00} m/s, {Frames[k].S}";
            for (int i = 0; i < 2; i++)
            {
                int j = i;
                Console.WriteLine($"    {(i == 0 ? "port" : "stbd")} strip: first over it {At(First(f => f.Capture && f.StripOver[j]))}; first pressed {At(First(f => f.StripX[j] > 0.0))}; "
                    + $"first bearing 5 % {At(First(f => f.Latched && f.StripFn[j] >= CatchStrips.BearingShare * f.WeightN))}");
            }
            Console.WriteLine($"    both bearing (Caught) {At(First(f => f.Caught))}; CONTACT {At(First(f => f.Contact))}; Held {At(First(f => f.Held))}");
            Console.WriteLine($"    AFC: engine out at {AfcCutAt[Log.Name]:0.00} s, TOUCHDOWN AFTER PLAN END at +{AfcTouchdownAt:0.00} s (the log's last row at 0)");
            List<Frame> holds = Frames.Where(f => f.Present && f.S == CatchState.Armed && f.HoldingOpen).ToList();
            int tk = Frames.FindIndex(f => f.Capture);
            if (holds.Count > 0)
                Console.WriteLine($"    ARMED held an arm open for an off-box hull {holds.Count / Fps:0.00} s, from {holds[0].T:0.00} s (dz {holds[0].Dz:0}, catch point Ey {holds[0].CEy:0.0} Ez {holds[0].CEz:0.0} m) to {holds[^1].T:0.00} s (dz {holds[^1].Dz:0})");
            if (tk >= 0)
                Console.WriteLine($"    the close begins ({Frames[tk].T:0.00} s): arms {Frames[tk].Phi[0]:0.00}/{Frames[tk].Phi[1]:0.00} deg, pad gaps {Frames[tk].PadGap[0]:0.00}/{Frames[tk].PadGap[1]:0.00} m, catch point Ey {Frames[tk].CEy:0.00} Ez {Frames[tk].CEz:0.00} m");

            // The ship as the lower pin passes heights over its strip's top.
            foreach (double h in new[] { 6.0, 3.0, 1.0, 0.6, 0.3, 0.1, 0.0 })
            {
                int k = First(f => f.Capture && Math.Min(f.StripH[0], f.StripH[1]) <= h);
                if (k < 0)
                    continue;
                Frame f = Frames[k];
                Console.WriteLine($"    pins {h,3:0.0} m over the strip tops at {f.T,6:0.00} s ({f.S}): vz {f.Vz,6:0.00}, roll {f.RollDeg,4:0.0} deg, tilt {f.TiltDeg,4:0.0} deg, pin line tilt {f.PinTiltDeg,4:0.00} deg, "
                    + $"catch point Ey {f.CEy,5:0.00} Ez {f.CEz,5:0.00} m, pad gaps {f.PadGap[0],5:0.00}/{f.PadGap[1],5:0.00} m, pins past the rail faces {-f.PinRail[0],5:0.00}/{-f.PinRail[1],5:0.00} m, flags {f.Flags[0]}/{f.Flags[1]}");
            }
            // The snug and the pads.
            int sn = First(f => f.Snug), pad1 = First(f => f.PadFn[0] > 0.0 || f.PadFn[1] > 0.0), pad2 = First(f => f.PadFn[0] > 0.0 && f.PadFn[1] > 0.0);
            int touch = First(f => f.StripX[0] > 0.0 || f.StripX[1] > 0.0);
            string Pads(int k) => k < 0 ? "" : $"; pads {Frames[k].PadFn[0] / 1e3:0.0}/{Frames[k].PadFn[1] / 1e3:0.0} kN, {Frames[k].PadBelowPin:0.00} m under the lower pin, pad gaps {Frames[k].PadGap[0]:0.000}/{Frames[k].PadGap[1]:0.000} m, closing to {Frames[k].CloseGap:0.000}";
            Console.WriteLine($"    snug from {At(sn)}{Pads(sn)}");
            Console.WriteLine($"    a pad on the hull from {At(pad1)}; both from {At(pad2)}{Pads(pad2)}; the strips first pressed {At(touch)}{Pads(touch)}");
            List<Frame> snugged = Frames.Where(f => f.Present && f.Snug && f.T <= 0.05).ToList();
            if (snugged.Count > 0)
                Console.WriteLine($"    while snug ({snugged.Count / Fps:0.00} s): pad push {snugged.Min(f => Math.Min(f.PadFn[0], f.PadFn[1])) / 1e3:0.0}..{snugged.Max(f => Math.Max(f.PadFn[0], f.PadFn[1])) / 1e3:0.0} kN a pad, "
                    + $"net up to {snugged.Max(f => Math.Abs(f.PadFn[0] - f.PadFn[1])) / 1e3:0.0} kN; pad gaps {snugged.Min(f => Math.Min(f.PadGap[0], f.PadGap[1])):0.000}..{snugged.Max(f => Math.Max(f.PadGap[0], f.PadGap[1])):0.000} m; "
                    + $"pins past their rail faces down to {snugged.Min(f => Math.Min(-f.PinRail[0], -f.PinRail[1])):0.000} m; every arm face {snugged.Min(f => f.FaceGap) * 1000:0.0} mm off the hull at least");
            int stk = First(f => f.Stall);
            if (stk >= 0)
                Console.WriteLine($"    the stall's CONTACT source from {At(stk)}");

            // What-if, no production change: CONTACT for pins stopped over the strips (Stalled).
            int st = StalledAt(out string stallWhy);
            Console.WriteLine($"    stall what-if (CLOSE, both pins {StallPastFaceM:0.00} m past their rail faces, both within {StallAboveM:0.00} m of their strip tops, the pins sinking under {StallSinkMps:0.00} m/s for {StallS:0.0} s): "
                + (st < 0 ? "never" : $"{At(st)}; {stallWhy}"));

            // The arms and the hull as the pins come down through the last metres.
            List<Frame> sink = Sink(3.0);
            if (sink.Count > 0)
            {
                double dur = sink[^1].T - sink[0].T;
                double slow = sink.Count(f => Math.Abs(f.Vz) < 0.3) / Fps;
                string R(Func<Frame, double> g, string fmt = "0.00") => $"{sink.Min(g).ToString(fmt)}..{sink.Max(g).ToString(fmt)}";
                Console.WriteLine($"    the sink, pins 3 m over the strip tops to the log's end ({sink[0].T:0.00} to {sink[^1].T:0.00} s, {dur:0.00} s; under 0.3 m/s for {slow:0.00} s): "
                    + $"vz {R(f => f.Vz)} m/s; catch point Ey {R(f => f.CEy)} m (along the arms), Ez {R(f => f.CEz)} m (across); axis at the rail top Ey {R(f => f.Ey)}, Ez {R(f => f.Ez)} m; "
                    + $"pin heading off the rail line (roll) {R(f => f.RollDeg, "0.0")} deg; tilt {R(f => f.TiltDeg, "0.0")} deg");
                for (int i = 0; i < 2; i++)
                {
                    int j = i;
                    ArmFlags fl = sink.Aggregate(ArmFlags.None, (x, f) => x | f.Flags[j]);
                    Console.WriteLine($"      {(i == 0 ? "port" : "stbd")}: pad gap {R(f => f.PadGap[j])} m, rail gap {R(f => f.RailGap[j])} m, pin centre past the rail face {R(f => -f.PinRail[j])} m, "
                        + $"pin along the arm from the station {R(f => f.PinAlong[j])} m (the rail cap runs {Arms.RailRootAlongM - Arms.PadAlongM:0.0} to +{Arms.RailTipAlongM - Arms.PadAlongM:0.0}), over its strip {sink.Count(f => f.StripOver[j]) / Fps:0.00} s of {sink.Count / Fps:0.00}; "
                        + $"phi {R(f => f.Phi[j])} deg against the floor {R(f => f.Floor[j])}; modes {string.Join(",", sink.Select(f => f.Mode[j]).Distinct())}; flags {fl}");
                }
            }
            Frame e = AtLogEnd();
            if (e.StripX != null)
                Console.WriteLine($"    at the log's end ({e.T:0.00} s, {e.S}): pins {e.StripH[0]:0.000}/{e.StripH[1]:0.000} m over the strip tops (pressed {e.StripX[0]:0.000}/{e.StripX[1]:0.000} m of {stroke:0.00}), "
                    + $"push {e.StripFn[0] / e.WeightN * 100:0.0}/{e.StripFn[1] / e.WeightN * 100:0.0} % W, over {e.StripOver[0]}/{e.StripOver[1]}; catch point Ey {e.CEy:0.00} Ez {e.CEz:0.00} m, "
                    + $"vz {e.Vz:0.00} m/s; pad gaps {e.PadGap[0]:0.000}/{e.PadGap[1]:0.000} m, rail gaps {e.RailGap[0]:0.000}/{e.RailGap[1]:0.000} m; roll {e.RollDeg:0.0} deg, pin line tilt {e.PinTiltDeg:0.00} deg");
            if (!trace)
                return;
            int k0 = First(f => Math.Min(f.StripH[0], f.StripH[1]) <= 6.0);
            if (k0 < 0)
                return;
            Console.WriteLine("      t       state  pinsOverStrip   vz     CEy    CEz    Ey     Ez   roll  tilt  padGap        railGap       pinPastFace   pinAlong     pressed      push%W   flags");
            for (int k = k0; k < Frames.Count; k += 12)
            {
                Frame f = Frames[k];
                Console.WriteLine($"    {f.T,7:0.00} {f.S,-6} {f.StripH[0],6:0.00}/{f.StripH[1],6:0.00} {f.Vz,6:0.00} {f.CEy,6:0.00} {f.CEz,6:0.00} {f.Ey,6:0.00} {f.Ez,6:0.00} {f.RollDeg,5:0.0} {f.TiltDeg,5:0.0} "
                    + $"{f.PadGap[0],6:0.000}/{f.PadGap[1],6:0.000} {f.RailGap[0],6:0.000}/{f.RailGap[1],6:0.000} {-f.PinRail[0],6:0.000}/{-f.PinRail[1],6:0.000} {f.PinAlong[0],5:0.00}/{f.PinAlong[1],5:0.00} "
                    + $"{f.StripX[0],5:0.000}/{f.StripX[1],5:0.000} {f.StripFn[0] / f.WeightN * 100,5:0.0}/{f.StripFn[1] / f.WeightN * 100,5:0.0} {f.Flags[0]}/{f.Flags[1]}{(f.Contact ? " CONTACT" : "")}");
            }
        }

        public void Print(string feed)
        {
            Console.WriteLine($"  REPLAY {Log.Name} ({feed}), aborts {(CatchMachine.Aborts ? "on" : "off")}: {Timeline()}");
            foreach (var s in States)
                Console.WriteLine($"    {s.T,7:0.00} s  {s.S,-8} dz {s.Dz,7:0.00} m  vz {s.Vz,7:0.00} m/s  {s.Why}");
            Frame? firstSeen = Frames.Where(f => f.Present).Select(f => (Frame?)f).FirstOrDefault();
            Console.WriteLine($"    ship first seen at {firstSeen?.T:0.00} s, dz {firstSeen?.Dz:0.0} m");

            // ARMED while the ship is high: what the arms did before the funnel (the chase).
            List<Frame> armed = Frames.Where(f => f.Present && f.S == CatchState.Armed).ToList();
            if (armed.Count > 0)
            {
                int flips = 0;
                for (int k = 1; k < armed.Count; k++)
                    flips += armed[k].InBox != armed[k - 1].InBox ? 1 : 0;
                double holding = armed.Count(f => f.HoldingOpen) / Fps;
                for (int i = 0; i < 2; i++)
                {
                    double travel = 0.0;
                    for (int k = 1; k < armed.Count; k++)
                        travel += Math.Abs(armed[k].Phi[i] - armed[k - 1].Phi[i]);
                    double lo = armed.Min(f => f.Phi[i]), hi = armed.Max(f => f.Phi[i]);
                    double wmax = armed.Max(f => Math.Abs(f.Omega[i]));
                    Console.WriteLine($"    ARMED, ship seen ({armed.First().T:0.00} to {armed.Last().T:0.00} s, dz {armed.First().Dz:0} to {armed.Last().Dz:0.0} m), {(i == 0 ? "port" : "stbd")}: "
                        + $"phi {lo:0.00} to {hi:0.00} deg, travel {travel:0.0} deg, |w| up to {wmax:0.0} deg/s");
                }
                Console.WriteLine($"    ARMED: the axis at the datum in and out of the capture box {flips} times, held open {holding:0.00} s; "
                    + $"|Ez| at datum up to {armed.Max(f => Math.Abs(f.Ez)):0.0} m, |Ey| up to {armed.Max(f => Math.Abs(f.Ey)):0.0} m (catch point itself: {armed.Max(f => Math.Abs(f.CEz)):0.0} / {armed.Max(f => Math.Abs(f.CEy)):0.0} m)");
                // A 10 Hz trace of the ARMED arms while the ship is high, every 0.5 s.
                foreach (Frame f in armed.Where((f, k) => k % 30 == 0))
                    Console.WriteLine($"      {f.T,7:0.00} dz {f.Dz,7:0.0} Ez {f.Ez,8:0.0} Ey {f.Ey,8:0.0} box {(f.InBox ? 1 : 0)} open {(f.HoldingOpen ? 1 : 0)} phi {f.Phi[0],6:0.00}/{f.Phi[1],6:0.00} star {f.Star[0],6:0.00}/{f.Star[1],6:0.00} floor {f.Floor[0],7:0.00}/{f.Floor[1],7:0.00} w {f.Omega[0],5:0.0}/{f.Omega[1],5:0.0}");
                // When the arms first left the standoff about the target, and what moved them: the floor above the target, or the target itself.
                double standoffDeg = armed.First().Star[0];
                for (int i = 0; i < 2; i++)
                {
                    int k0 = armed.FindIndex(f => Math.Abs(f.Phi[i] - armed.First().Phi[i]) > 0.5);
                    if (k0 >= 0)
                    {
                        Frame f0 = armed[k0];
                        Console.WriteLine($"    {(i == 0 ? "port" : "stbd")} first moved 0.5 deg at {f0.T:0.00} s, dz {f0.Dz:0} m, axis tilt there {f0.TiltDeg:0.0} deg: "
                            + $"star {f0.Star[i]:0.00}, floor {f0.Floor[i]:0.00} deg ({(f0.Floor[i] > f0.Star[i] + 0.01 ? "the floor above the target pushed it" : "the target moved")})");
                    }
                }
            }

            // The close and CLOSE: the arms against their targets.
            List<Frame> close = Frames.Where(f => f.Capture).ToList();
            if (close.Count > 0)
            {
                Frame t0 = close.First();
                Console.WriteLine($"    the close from {t0.T:0.00} s at dz {t0.Dz:0.00} m, vz {t0.Vz:0.00} m/s; arms {t0.Phi[0]:0.00}/{t0.Phi[1]:0.00} deg against the floor {t0.Floor[0]:0.00}/{t0.Floor[1]:0.00}");
                double limit = ArmController.SpeedShare * Arms.Drive.CatchRateDeg;
                for (int i = 0; i < 2; i++)
                {
                    double atSpeed = close.Count(f => Math.Abs(f.Omega[i]) >= 0.97 * limit) / Fps;
                    int worst = 0;
                    for (int k = 0; k < close.Count; k++)
                        if (close[k].Gap[i] - close[k].GapTarget[i] > close[worst].Gap[i] - close[worst].GapTarget[i])
                            worst = k;
                    Frame fw = close[worst];
                    Frame floorAt = close.FirstOrDefault(f => f.Phi[i] <= f.Floor[i] + 0.06);
                    Console.WriteLine($"    {(i == 0 ? "port" : "stbd")}: at the speed limit ({limit:0.0} deg/s) {atSpeed:0.00} s of {close.Count / Fps:0.00} s; worst lag {fw.Gap[i] - fw.GapTarget[i]:0.00} m "
                        + $"(gap {fw.Gap[i]:0.00} against {fw.GapTarget[i]:0.00}) at {fw.T:0.00} s, dz {fw.Dz:0.00}, vz {fw.Vz:0.00}; "
                        + (floorAt.Phi != null ? $"on the floor from {floorAt.T:0.00} s (pins {floorAt.PinH:0.00} m up)" : "never on the floor"));
                }
                foreach (Frame f in close.Where((f, k) => k % 6 == 0 && f.T - t0.T < 4.0))
                    Console.WriteLine($"      {f.T,7:0.00} {f.S,-5} dz {f.Dz,6:0.00} vz {f.Vz,6:0.00} funnel {f.FunnelD,5:0.00} gap {f.Gap[0],5:0.00}/{f.Gap[1],5:0.00} target {f.GapTarget[0],5:0.00}/{f.GapTarget[1],5:0.00} "
                        + $"phi {f.Phi[0],6:0.00}/{f.Phi[1],6:0.00} star {f.Star[0],6:0.00}/{f.Star[1],6:0.00} floor {f.Floor[0],6:0.00}/{f.Floor[1],6:0.00} w {f.Omega[0],5:0.0}/{f.Omega[1],5:0.0} {f.Flags[0]}/{f.Flags[1]}");
            }

            // The funnel's demand: the closing line asks the pads for its slope times the ship's descent rate.
            double lineTop = Arms.FunnelTopDz(Point.BodyRadiusM), lineBottom = Arms.GapM + Arms.BlendM / 2.0, slope = Arms.CloseSlope;
            List<Frame> line = Frames.Where(f => f.Present && f.Dz <= lineTop && f.Dz >= lineBottom).ToList();
            if (line.Count > 0)
            {
                double dur = line.Count / Fps, vmean = line.Average(f => -f.Vz), vmax = line.Max(f => -f.Vz);
                double padSpeed = ArmController.SpeedShare * Arms.Drive.CatchRateRad * Arms.PadAlongM;
                double over = line.Count(f => -slope * f.Vz > padSpeed) / Fps;
                Console.WriteLine($"    the 1:{1.0 / slope:0.#} line (dz {lineTop:0.00} to {lineBottom:0.00} m): {dur:0.00} s, descent {vmean:0.0} m/s mean, {vmax:0.0} max: "
                    + $"it asks the pads for {slope * vmean:0.0} m/s mean, {slope * vmax:0.0} max ({slope * vmax / Arms.PadAlongM / TowerKinematics.DegToRad:0.0} deg/s), the arms give {padSpeed:0.00} m/s "
                    + $"({ArmController.SpeedShare * Arms.Drive.CatchRateDeg:0.0} deg/s); over it for {over:0.00} s");
            }
            // The arms' clearance to the hull as the aft flaps pass them (WhatIf.FlapsFromDzM to FlapsToDzM), the flaps' own reach taken off.
            List<Frame> flapsBy = Frames.Where(f => f.Present && f.Dz > WhatIf.FlapsFromDzM && f.Dz < WhatIf.FlapsToDzM && f.TiltDeg < WhatIf.NearTiltDeg).ToList();
            if (flapsBy.Count > 0)
                Console.WriteLine($"    the aft flaps passing the arms (dz {WhatIf.FlapsFromDzM:0.0} to {WhatIf.FlapsToDzM:0} m, {flapsBy.First().T:0.00} to {flapsBy.Last().T:0.00} s): least clearance past flapReachM "
                    + $"{flapsBy.Min(f => f.Hull[0]) - Point.FlapReachM:0.00}/{flapsBy.Min(f => f.Hull[1]) - Point.FlapReachM:0.00} m, states {string.Join(",", flapsBy.Select(f => f.S).Distinct())}");
            // How near the catch point flew to the target, by the pins' height: what a tighter start must leave room for.
            double[] bands = [0.0, 5.0, 10.0, 20.0, 40.0, 100.0, 400.0];
            var said = new List<string>();
            for (int b = 0; b + 1 < bands.Length; b++)
            {
                List<Frame> inBand = Frames.Where(f => f.Present && f.Dz + Point.OffsetBelowPinsM >= bands[b] && f.Dz + Point.OffsetBelowPinsM < bands[b + 1]).ToList();
                if (inBand.Count > 0)
                    said.Add($"pins {bands[b]:0}-{bands[b + 1]:0} m: |Ez| {inBand.Max(f => Math.Abs(f.CEz)):0.00}, |Ey| {inBand.Max(f => Math.Abs(f.CEy)):0.00}, tilt {inBand.Max(f => f.TiltDeg):0.0} deg");
            }
            Console.WriteLine("    the catch point's own offset from the target: " + string.Join("; ", said));
            if (Arrived)
            {
                Frame a = Frames.Last();
                Console.WriteLine($"    pins on the rail top at {a.T:0.00} s in {a.S}: catch point Ez {AtArrival.C.Z:0.00} m, Ey {AtArrival.C.Y - CatchSim.TargetY:0.00} m; "
                    + $"rail gap {RailGapAtArrival[0]:0.000}/{RailGapAtArrival[1]:0.000} m (floor {FloorGapAtArrival[0]:0.000}/{FloorGapAtArrival[1]:0.000}), pad gap {PadGapAtArrival[0]:0.000}/{PadGapAtArrival[1]:0.000} m, "
                    + $"rails under the pins {RailInReachAtArrival[0]}/{RailInReachAtArrival[1]}, flags {a.Flags[0]}/{a.Flags[1]}");
            }
        }
    }

    /// <summary>
    /// Other funnels on the same arms, offline, no production change: each arm's own <see cref="ArmPlant"/> and
    /// <see cref="ArmController"/> (the core's, 240 Hz substeps) driven toward a target set here, against the core's floor (R + gap
    /// about the ship, the hard limit the governor brakes onto). The target puts each arm's surfaces a distance from an axis: the
    /// pins' height h above the rail top sets the gap, gap = clamp(g + slope (h - hFloor), g, start), and the axis is the catch
    /// point's own vertical while the pins are above centreHighM, the ship's axis below centreLowM, blended between (so the arms do
    /// not follow the ship's swings while it is high; equal heights switch there). The ship counts only once it is near and
    /// upright (<see cref="NearDzM"/>, <see cref="NearTiltDeg"/>): above that the arms wait at the start about the target with no
    /// floor. The rates are taken from the measured state 20 ms on (the core's Rate), so no plan is assumed. "as flown" is the
    /// funnel the two flights had (the 10.5 m standoff and the y = x line) without its ARMED excursions: start 6, slope 1, hFloor
    /// 2.05 (dz -0.95), about the ship once the funnel starts. The core now flies close to "4.0 m, 1:4, about the ship" with a 4.1 m start (standoffM 8.6,
    /// closeSlope 0.25; its corner at dz 0.05 with the 2 m blend rather than at the floor).
    /// </summary>
    internal static class WhatIf
    {
        public readonly record struct Funnel(string Name, double StartGapM, double Slope, double FloorPinsM, double CentreHighM, double CentreLowM);

        public readonly record struct Result(double StartPinsM, double WorstLagM, double ApproachGapM, double FlapClearM, double FloorMarginS, double FloorPinsM, double[] RailGap, bool InReach, double MaxOmegaDeg, double AtSpeedS);

        /// <summary>The ship counts for the what-if's arms below this catch point height, m (its hull's base within HullLeadM + 1 m of the arms' top: CatchPointSpec.DefaultHullBelowM + 3), and within this tilt, deg.</summary>
        public const double NearDzM = 36.0, NearTiltDeg = 20.0;

        /// <summary>The aft flaps are taken to be alongside the arms while the catch point is this high above the rail top, m: the hull's lowest 12 m (base 33 m under the catch point) inside the arms' band (7.5 m deep) with its 1 m margins.</summary>
        public const double FlapsFromDzM = 15.5, FlapsToDzM = 34.0;

        public static readonly Funnel[] Funnels =
        [
            new("as flown, no ARMED chase: 6.0 m, 1:1", 6.0, 1.0, 2.05, 9.05, 9.05),
            new("4.0 m, 1:1, about the ship", 4.0, 1.0, 2.05, 40.0, 40.0),
            new("4.0 m, 1:2, about the ship", 4.0, 0.5, 2.05, 40.0, 40.0),
            new("4.0 m, 1:4, about the ship", 4.0, 0.25, 2.05, 40.0, 40.0),
            new("4.0 m, 1:4, centre blended 20-8 m", 4.0, 0.25, 2.05, 20.0, 8.0),
            new("4.0 m, 1:5, about the ship", 4.0, 0.2, 2.05, 40.0, 40.0),
            new("3.0 m, 1:6, about the ship", 3.0, 1.0 / 6.0, 2.05, 40.0, 40.0),
            new("3.0 m, 1:6, centre blended 20-8 m", 3.0, 1.0 / 6.0, 2.05, 20.0, 8.0),
            new("3.0 m, 1:8, about the ship", 3.0, 0.125, 2.05, 40.0, 40.0),
            new("2.0 m, 1:10, about the ship", 2.0, 0.1, 2.05, 40.0, 40.0),
        ];

        public static void Sweep(FlightLog log, CatchArmsSpec arms, CatchPointSpec p)
        {
            Console.WriteLine($"  WHAT-IF {log.Name}: start gap and slope (gap per m of the pins' descent); the line's top (pins above the rail top); the worst lag behind"
                + " the target on the line; the most an arm came inside its target toward the hull (negative); the aft flaps' clearance (gap less flapReachM) while they pass the arms;"
                + " how long before the pins land both arms are within 5 cm of the floor, and the pins' height then; the rail gaps at landing, in the pins' reach; top speed, time at the limit");
            foreach (Funnel f in Funnels)
            {
                Result r = Run(log, arms, p, f);
                Console.WriteLine($"    {f.Name,-36} top {r.StartPinsM,5:0.0} m | lag {r.WorstLagM,5:0.00} m | inside {Math.Min(0.0, r.ApproachGapM),5:0.00} m | flaps {r.FlapClearM,5:0.00} m | "
                    + $"floor {r.FloorMarginS,5:0.00} s early, pins {r.FloorPinsM,5:0.00} m | rails {r.RailGap[0],6:0.000}/{r.RailGap[1],6:0.000} m {(r.InReach ? "in reach" : "OUT OF REACH")} | "
                    + $"w {r.MaxOmegaDeg,4:0.0} deg/s, {r.AtSpeedS:0.00} s at the limit");
            }
        }

        public static double GapAt(in Funnel f, double pinsM, double g) => Math.Clamp(g + f.Slope * (pinsM - f.FloorPinsM), g, f.StartGapM);

        private static ShipAxis Centre(in Funnel f, in ShipAxis ship, double pinsM)
        {
            double w = f.CentreHighM <= f.CentreLowM ? (pinsM <= f.CentreLowM ? 1.0 : 0.0) : Math.Clamp((f.CentreHighM - pinsM) / (f.CentreHighM - f.CentreLowM), 0.0, 1.0);
            if (w >= 1.0)
                return ship;
            TowerVec3 at = ship.At(CatchSim.DatumX);
            var c = new TowerVec3(CatchSim.DatumX, CatchSim.TargetY + w * (at.Y - CatchSim.TargetY), w * at.Z);
            TowerVec3 a = CatchSim.Up + (ship.A - CatchSim.Up) * w;
            a = a * (1.0 / a.Length());
            return new ShipAxis(c, a, ship.Pin, default);
        }

        public static Result Run(FlightLog log, CatchArmsSpec arms, CatchPointSpec p, Funnel f)
        {
            ArmFrame[] frames = [new ArmFrame(+1, 10.5, 0.35, CatchSim.DatumX, arms, 60.0, CatchSim.MinValue, 0.0), new ArmFrame(-1, 10.5, -0.35, CatchSim.DatumX, arms, 60.0, CatchSim.MinValue, 0.0)];
            var plants = new ArmPlant[2];
            var ctrls = new ArmController[2];
            double r = p.BodyRadiusM, g = arms.GapM;
            var target = new ShipAxis(new TowerVec3(CatchSim.DatumX, CatchSim.TargetY, 0), CatchSim.Up, CatchSim.PinZ, default);
            for (int i = 0; i < 2; i++)
            {
                double phi0 = frames[i].Target(r + f.StartGapM, target, out _);
                plants[i] = new ArmPlant(arms.Drive, frames[i].PhiMin, frames[i].PhiMax);
                plants[i].Reset(phi0, 0.0);
                ctrls[i] = new ArmController(arms.Drive, arms.PadAlongM);
                ctrls[i].Reset(phi0, 0.0);
            }
            double dt = 1.0 / Replay.Fps, e = 0.02, startPins = f.FloorPinsM + (f.StartGapM - g) / f.Slope;
            double worstLag = 0.0, approach = double.PositiveInfinity, flaps = double.PositiveInfinity, maxW = 0.0, atSpeed = 0.0;
            double onFloorAt = double.NaN, onFloorPins = double.NaN, landedAt = double.NaN;
            double[] railGap = [double.NaN, double.NaN];
            bool inReach = false;
            double limit = ArmController.SpeedShare * arms.Drive.CatchRateRad;
            for (double t = log.Start + dt; t <= 3.0; t += dt)
            {
                ShipAxis ship = log.Axis(t, p, out _, out bool seen, out _);
                double dz = ship.C.X - CatchSim.DatumX;
                bool present = seen && dz < NearDzM && CatchGeometry.AxisTiltDeg(ship) < NearTiltDeg;
                double pins = dz + p.OffsetBelowPinsM;
                ShipAxis later = ship.Advanced(e);
                double pinsLater = pins + ship.V.X * e;
                double gap = GapAt(f, pins, g), gapLater = GapAt(f, pinsLater, g);
                bool bothOnFloor = present;
                for (int i = 0; i < 2; i++)
                {
                    ArmFrame fr = frames[i];
                    double star = present ? fr.Target(r + gap, Centre(f, ship, pins), out _) : fr.Target(r + f.StartGapM, target, out _);
                    double starRate = present ? (fr.Target(r + gapLater, Centre(f, later, pinsLater), out _) - star) / e : 0.0;
                    double floor = present ? fr.Target(r + g, ship, out _) : fr.PhiMin;
                    double floorRate = present ? (fr.Target(r + g, later, out _) - floor) / e : 0.0;
                    const int n = 4;
                    double h = dt / n;
                    for (int k = 0; k < n; k++)
                    {
                        double s = k * h;
                        ctrls[i].Govern(h, star + starRate * s, starRate, floor + floorRate * s, floorRate, fr.PhiMin, fr.PhiMax);
                        double tau = ctrls[i].Command(plants[i], h, floor + floorRate * s, floorRate);
                        plants[i].Step(tau, h);
                    }
                    maxW = Math.Max(maxW, Math.Abs(plants[i].Omega) / TowerKinematics.DegToRad);
                    if (Math.Abs(plants[i].Omega) >= 0.97 * limit)
                        atSpeed += dt / 2.0;
                    if (!present)
                        continue;
                    double hull = Math.Min(fr.PadGap(plants[i].Theta, ship, r), fr.RailGap(plants[i].Theta, ship, r));
                    double want = fr.PadGap(Math.Clamp(star, fr.PhiMin, fr.PhiMax), ship, r);
                    // The lag on the closing line only (the target's jump from the catch point to the ship as it comes near is not the line's).
                    if (gap < f.StartGapM - 1e-9)
                        worstLag = Math.Max(worstLag, fr.PadGap(plants[i].Theta, ship, r) - want);
                    // How far inside its own target an arm came: the governor's overshoot toward the hull, 0 when it never passed it.
                    approach = Math.Min(approach, hull - Math.Max(gap, g));
                    if (dz > FlapsFromDzM && dz < FlapsToDzM)
                        flaps = Math.Min(flaps, hull - p.FlapReachM);
                    double floorGap = fr.RailGap(Math.Max(floor, fr.PhiMin), ship, r);
                    bothOnFloor &= fr.RailGap(plants[i].Theta, ship, r) - floorGap < 0.05;
                }
                if (bothOnFloor && double.IsNaN(onFloorAt))
                {
                    onFloorAt = t;
                    onFloorPins = pins;
                }
                else if (!bothOnFloor && present)
                    onFloorAt = onFloorPins = double.NaN;
                if (present && CatchGeometry.PinHeight(ship, p, CatchSim.DatumX) <= 0.0)
                {
                    landedAt = t;
                    inReach = true;
                    for (int i = 0; i < 2; i++)
                    {
                        ArmFrame fr = frames[i];
                        railGap[i] = fr.RailGap(plants[i].Theta, ship, r);
                        double face = fr.RailDistance(plants[i].Theta, ship.At(CatchSim.DatumX));
                        inReach &= face >= r - 0.01 && face < p.PinCentreOut - CatchCore.RailOverlapM;
                    }
                    break;
                }
            }
            return new Result(startPins, worstLag, approach, flaps, landedAt - onFloorAt, onFloorPins, railGap, inReach, maxW, atSpeed);
        }
    }
}
