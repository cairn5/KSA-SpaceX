using System.Globalization;
using System.Text;
using System.Xml.Linq;
using Brutal.Numerics;
using KSA;

/// AFC's approach corridor and wave-off for a tower's catch, written into AfcCatchPoints.toml with its [[catch]]
/// (StarbaseCatch.cs). AFC reads them as general keys and names no tower; the tower's values are here:
///
/// * In the [[catch]] table: the open side (tower +Y, from the tower toward the catch axis and the arm tips: the side a
///   ship comes in from and leaves by), the overfly and wave-off distances (the wave-off ground point from the site
///   record's divertPad offset, now taken from the catch axis), the approach funnel (a neck at the arms, flaring above),
///   the capture box KSAStarbase.dll waves off outside of (copied from CatchCore), the upright window and the approach
///   speed envelope.
/// * [[keepOut]] tables: oriented boxes AFC's plan keeps the hull out of, each in its declaring part's (or subpart's)
///   own frame so it moves with it, measured from the bundled colliders as the smallest box over the colliders' own
///   frames that has one axis up: the tower part (lattice and crown), the carriage, each catch arm (its beam with the
///   rail and pad, and its root) at its pre-closed pose (the standoff about an upright ship on the catch axis, where
///   CatchCore holds it when ARMED; declared on the carriage, which the arms ride), every other actuator's subpart (the
///   QD arm, on its own subpart, so it moves with it), and the site part on the tower's pad (the launch mount). There
///   is no box across the gap between the arms.
/// * One [[approachKeepOut]] table, the tower hat: air over the tower's top, not structure, that has a ship flip further
///   out and come back in under it (TowerHat). AFC's plans keep the hull out of it; its wave-offs do not count it.
///
/// Checks (PROBLEMs): every box has positive half sizes; the funnel at the arms, with the ship's lever to its pins at
/// the upright limit, stays inside the capture box (the check AFC makes, final.md B.1); the ship hanging in the catch
/// at the carriage's rest, and coming straight down the catch axis to it, clears every box by its margin (an arm box
/// over the axis fails here); the late wave-off's hover point and the wave-off ground point clear every box. A NOTE
/// gives the lowest catch height at which the ship hangs clear (AFC refuses a SET below it), and the CoM gap AFC's
/// inflation leaves between the arm boxes.
static partial class StarbaseActuators
{
    // The corridor and wave-off values for this tower (final.md B.1 and design.md 1.4: the user's agreed catch fixes).
    const double OverflyM = 0.0;              // bellyflop falls this far past the catch point on the open side: 0, the ground landing's approach (2026-11-29: 150 m doubled the burn and ran the tank dry)
    const double WaveOffLateM = 80.0;         // a wave-off is late (climb first) with the burn lit or the CoM under this
    const double WaveOffHoverUpM = 40.0;      // a late wave-off climbs to rest with its CoM this far above the catch point
    const double WaveOffHoverOutM = 30.0;     // ...and this far out on the open side
    // The funnel's radius at the catch point (the CoM's distance from the catch's vertical, as AFC bounds it): 3 m, and
    // no capture box written (2026-11-29, r5-afc-design c2, the user: "we are over-constrained: forcing into a narrow
    // funnel rather than moving the starship to where it needs to be and then moving the arms closed"). The capture box
    // was AFC's only for its capture check (CatchCorridor.CaptureChecked), which shrank the 2 m funnel to about 1.6 m at
    // the catch point and 2.25 m where the hull meets the arms: the plans rode that wall down and crept in over the arms.
    // Without it the 3 m funnel is 3.7 m at the arms, inside the 12 m standoff's 3.5 m CoM gap plus AFC's 0.25 m cap on
    // the arm boxes' growth. Not near the 0.5 m that, with the 3 deg upright window, made late plans carry phantom velocity.
    // 2026-11-30 (catch optimisation): 0.8 m at the catch point (the arms), the wave-off's own gate, not 3 m: nothing priced
    // centring above the arms, so plans came down 3 m off and centred late. The upright window that once made a narrow funnel
    // carry phantom velocity is off (UprightTiltDeg 0). The slope and flare above are unchanged.
    // 2026-12-12: a 14 deg cone from 10 m (slope 0.25, neck 10 m; was 0.02 and 40 m) and five times the flare on the open side (FunnelOpenFlare). The
    // user: "the funnel is still way too tight". The flip throws the ship past the axis to the open side (20 m at 120 m on the 10:57 catch), where the
    // old wall was 2.5 m at 60 m: the plan braked to 8 m/s by 90 m to get back in, and the three-engine floor (about a hover) never let it speed up again.
    // Off-axis toward the open side is fine as long as the ship ends up in the right place; the arms and tower are kept out by their own boxes. The catch
    // point's 0.8 m is unchanged. The open side's wall is FunnelOpenFlare times as far out from that 0.8 m as the far side's (the whole growth, not only the
    // flare: the 11:45 catch rode a flare-only open wall at 31 m from 75 to 87 m up, braked hard to turn back and crawled 35 s at about a hover).
    // Pins height above the catch point -> far side / open side: 20 m 5.8 / 25.9, 40 m 11.0 / 51.6, 60 m 16.2 / 78.0, 100 m 27.2 / 132.6.
    const double FunnelRadiusM = 0.8, FunnelSlope = 0.25, FunnelNeckM = 10.0, FunnelTopM = 300.0, FunnelRadiusTopM = 90.0;
    const double FunnelOpenFlare = 5.0;   // AFC's funnelOpenFlare: the open side's wall is this many times as far from the catch point's radius as the far side's (1: round)
    static readonly bool WriteCaptureBox = false;   // AFC reads the capture box only to narrow the funnel at the arms
    static readonly double UprightTiltDeg = 0.0;      // no upright window: the plan already ends upright (2026-11-29: the 3 deg window made the late plans carry phantom velocity)
    const double UprightRampM = 30.0;
    const double ApproachDecelMs2 = 0.0, ApproachEndSpeedMs = 1.0;   // no speed envelope: the ground landing has none

    // KSAStarbase.dll's catch (src/KSAStarbase/Core), copied: Bundle does not reference the DLL.
    const double CaptureAlongM = 3.0;         // CatchCore.CaptureAlongM: the catch point's tolerance along the arms (tower Y)
    const double CaptureAcrossM = 5.0;        // CatchCore.CaptureLateralM: across them (tower Z)
    const double HullBandMarginM = 1.0;       // CatchCore.HullBandMarginM: the arms' band is their inner faces' extent plus this
    const double ShipHullBelowM = 33.0;       // CatchPointSpec.DefaultHullBelowM: hull below the DLL's catch point
    const double ShipHullAboveM = 18.0;       // CatchPointSpec.DefaultHullAboveM
    const double ShipFlapReachM = 3.0;        // CatchPointSpec.DefaultFlapReachM: the flaps past the 4.5 m hull radius

    // The ship for the checks: its CoM below the pins' underside near the end of a landing (final.md A.6, 12.83 m; the
    // 2026-11-28 flight's plan ended with it 12.53 m under the catch point).
    const double ShipCoMBelowPinsM = 12.83;
    const double CaptureCheckMarginM = 0.75;  // AFC's capture check (final.md B.1): f + lever sin(tilt) + this <= the box

    // Keep-out margins: what AFC keeps clear of each box on top of the hull's own size.
    const double TowerMarginM = 5.0, CarriageMarginM = 3.0, ArmMarginM = 1.0, MountMarginM = 3.0, OtherMarginM = 3.0;

    // The tower hat (2026-12-11, the user: "add a cube around the top of the tower, like a hat. the real ship flips earlier and
    // moves further out, before moving back in for catch. we are also blasting the tower with our engines"). It stands on the
    // tower box's top; its catch-side face starts at the tower's catch-side edge and leans out over the catch, so the way back in
    // to the arms stays as it was. The size is what AFC flew offline (24 starts): 100 m caught all 24 at 8 deg and 21 at 5 deg, 150 m
    // (the user's first size) 21 at 8 deg and 16 upright; at 17 deg no plan held. Flown in the game: 4 of 4 caught at 8 deg, 3 of 3
    // at 5 deg; the user kept 8 ("5 is fine, 8 better").
    // 2026-12-12, the user: 50 m high, leaning 5 deg. At 100 m / 8 deg the leaning face reached to about 5 m short of the catch axis 123 m up,
    // so a ship falling on the tower side had to be on the axis or past it from about 150 m down to 80 m: a forced sideways move at floor
    // thrust, a throw 27-34 m past the axis and a crawl back.
    const double HatHeightM = 50.0, HatWidthM = 150.0, HatLeanDeg = 5.0;
    const double HatClearAboveM = 40.0;       // AFC's CatchCorridorBuilder.ApproachCheckAboveM: the CoM on the catch axis clears the hat up to this far above the plan's end

    readonly record struct Extent(double3 P, double R);

    /// <summary>A keep-out box in its declaring part's frame (as AFC reads it) and in the tower frame at rest (the checks).</summary>
    sealed record KeepOut(string Part, string Name, string Note, double MarginM, double3 Centre, double3 Up, double3 Along,
        double HalfAlong, double HalfAcross, double HalfUp, double3 TowerCentre, double3 TowerUp, double3 TowerAlong, bool RidesCarriage, bool ApproachOnly = false);

    sealed class Gathered
    {
        public readonly List<Extent> Points = [];
        public readonly List<(double3 X, double3 Y, double3 Z)> Frames = [];
    }

    readonly record struct Fit(double3 Centre, double3 Up, double3 Along, double HalfAlong, double HalfAcross, double HalfUp);

    /// <summary>
    /// The corridor keys into the [[catch]] table <paramref name="f"/> (after its heights), then the [[keepOut]] tables.
    /// Frames: the tower part's at rest; <paramref name="car"/> places the carriage the arms ride; <paramref name="axis"/>
    /// is the catch axis in the tower frame, its X the datum (the rail top, AFC's catch point).
    /// </summary>
    static void CatchCorridor(StringBuilder f, CatchFiles files, System.Text.Json.JsonElement tower, string part, List<Act> acts,
        Act port, Act stbd, Act carriage, ArmGeometry gp, Placement car, double3 axis, XDocument assets, string tname,
        List<string> problems)
    {
        doubleQuat toCar = doubleQuat.Inverse(car.Rot);
        double3 up = double3.UnitX, open = double3.UnitY, across = double3.Cross(up, open);   // tower frame
        string pad = tower.TryGetProperty("pad", out var padEl) ? padEl.GetString() ?? "" : "";
        files.SiteOfPad.TryGetValue(pad, out SiteRecord? site);

        // The wave-off ground point: the site record's divertPad offset (east, north of the pad's axis), taken from the
        // catch axis. The tower part stands as placed upright (KSA part frame +Y east, +Z north; vehicles/starbase
        // places it unturned on the mount), so east is tower +Y and north tower +Z.
        double waveOffM = 0.0, waveOffAcrossM = 0.0;
        if (site?.DivertAt is { } at)
        {
            waveOffM = at[0] * open.Y + at[1] * open.Z;
            waveOffAcrossM = at[0] * across.Y + at[1] * across.Z;
        }
        else
            problems.Add($"catch corridor of {part}: no site record with a divertPad at its pad '{pad}' (the wave-off ground point)");

        double standoff = tower.GetProperty("catchArms").TryGetProperty("standoffM", out var so) ? so.GetDouble() : 12.0;   // CatchDeclarationFile's default (CatchArmsSpec.DefaultStandoffM)
        double3 openCar = open.Transform(toCar);
        double bandBottom = gp.ArmBottomM - HullBandMarginM, bandTop = gp.ArmTopM + HullBandMarginM;

        f.AppendLine("# AFC's approach corridor and wave-off (StarbaseCatch*.cs constants; no capture box, so AFC does not narrow the funnel");
        f.AppendLine("# at the arms). open: tower +Y, from the tower toward the catch axis and the arm tips, carriage frame. Funnel heights");
        f.AppendLine("# are of the ship's fitting above the catch point");
        Kv(f, "openX", openCar.X); Kv(f, "openY", openCar.Y); Kv(f, "openZ", openCar.Z);
        Kv(f, "overflyM", OverflyM);
        Kv(f, "waveOffM", waveOffM);
        Kv(f, "waveOffAcrossM", waveOffAcrossM);
        Kv(f, "waveOffLateM", WaveOffLateM);
        Kv(f, "waveOffHoverUpM", WaveOffHoverUpM);
        Kv(f, "waveOffHoverOutM", WaveOffHoverOutM);
        Kv(f, "funnelRadiusM", FunnelRadiusM);
        Kv(f, "funnelSlope", FunnelSlope);
        Kv(f, "funnelNeckM", FunnelNeckM);
        Kv(f, "funnelTopM", FunnelTopM);
        Kv(f, "funnelRadiusTopM", FunnelRadiusTopM);
        Kv(f, "funnelOpenFlare", FunnelOpenFlare);
        if (WriteCaptureBox)
        {
            Kv(f, "captureAlongM", CaptureAlongM);
            Kv(f, "captureAcrossM", CaptureAcrossM);
            Kv(f, "captureBandBottomM", bandBottom);
            Kv(f, "captureBandTopM", bandTop);
        }
        if (UprightTiltDeg > 0.0)
        {
            Kv(f, "uprightTiltDeg", UprightTiltDeg);
            Kv(f, "uprightRampM", UprightRampM);
        }
        Kv(f, "approachDecelMs2", ApproachDecelMs2);
        Kv(f, "approachEndSpeedMs", ApproachEndSpeedMs);

        // --- the boxes ---
        var boxes = new List<KeepOut>();
        XElement root = assets.Root!;
        XElement? towerPart = root.Elements("Part").FirstOrDefault(e => (string?)e.Attribute("Id") == part);
        var moving = acts.Where(a => a.Part == part).Select(a => a.Subpart).ToHashSet(StringComparer.Ordinal);

        // The tower: the part's own colliders and those of every subpart that does not move.
        var tg = new Gathered();
        Gather(towerPart?.Element("Components"), p => p, v => v, _ => true, tg);
        foreach (XElement sp in towerPart?.Element("SubParts")?.Elements("SubPart") ?? [])
        {
            string r = (string?)sp.Attribute("Ref") ?? "";
            if (moving.Contains(r))
                continue;
            (double3 pos, doubleQuat rot) = PlacementOf(sp);
            Gather(SubpartComponents(root, r), p => pos + p.Transform(rot), v => v.Transform(rot), _ => true, tg);
        }
        AddBox(boxes, part, TowerBoxName, "the tower part's colliders and its fixed subparts'", TowerMarginM, tg, up,
            p => p, v => v, false, problems);

        // The carriage, in its own frame.
        var cg = new Gathered();
        Gather(SubpartComponents(root, carriage.Subpart), p => p, v => v, _ => true, cg);
        AddBox(boxes, carriage.Subpart, "carriage", "the carriage subpart's colliders", CarriageMarginM, cg, up.Transform(toCar),
            p => car.Pos + p.Transform(car.Rot), v => v.Transform(car.Rot), true, problems);

        // Each arm at the standoff about an upright ship on the catch axis, declared on the carriage.
        foreach ((Act arm, int sigma, string side) in new[] { (port, +1, "port"), (stbd, -1, "starboard") })
        {
            if (SubpartPlacement(assets, part, arm.Subpart) is not { } placed)
                continue;   // ArmOf has said so
            double phiRest = (arm.DisplayBase + arm.Rest) * Math.PI / 180.0;
            double phi = StandoffAngle(gp, arm, sigma, axis.Y, axis.Z, standoff);
            double3 hinge = new(arm.Pivot[0], arm.Pivot[1], arm.Pivot[2]);
            doubleQuat turn = doubleQuat.CreateFromAxisAngle(double3.Normalize(new double3(arm.Axis[0], arm.Axis[1], arm.Axis[2])), phi - phiRest);
            double3 Pose(double3 local) => hinge + (placed.Pos + local.Transform(placed.Rot) - hinge).Transform(turn);   // tower frame
            double3 PoseVec(double3 local) => local.Transform(placed.Rot).Transform(turn);
            double3 PoseCar(double3 local) => (Pose(local) - car.Pos).Transform(toCar);   // the carriage frame
            // The pose is the one the DLL's arm frame gives (ArmFrame.PadCentre at the angle).
            XElement? sub = SubpartComponents(root, arm.Subpart);
            XElement? sphere = sub?.Descendants("Sphere").FirstOrDefault();
            if (sphere != null)
            {
                double3 got = Pose(Vec3(sphere.Element("LocationAsmb")));
                double c = Math.Cos(phi), s = Math.Sin(phi);
                var want = new double3(gp.DatumX + gp.PadUpM, arm.Pivot[1] + gp.PadAlongM * c - gp.PadOffsetM * s,
                    arm.Pivot[2] + sigma * (gp.PadAlongM * s + gp.PadOffsetM * c));
                if (Len(got - want) > 0.01)
                    problems.Add($"catch arm {arm.Name}: posed at {Num(phi * 180 / Math.PI)} deg its pad is at {S(got)}, and the DLL's arm frame puts it at {S(want)}");
            }
            static bool Straight(XElement b) => b.Name == "Sphere" || Len(Vec3(b.Element("Collider2Asmb"))) < 1e-6;
            string posed = $"posed {Num(phi * 180 / Math.PI)} deg (display), its pad face {Num(standoff)} m from an upright ship on the catch axis";
            var beam = new Gathered();
            Gather(sub, PoseCar, v => PoseVec(v).Transform(toCar), Straight, beam);
            AddBox(boxes, carriage.Subpart, $"{side} arm", "the arm's beam, rail and pad, " + posed, ArmMarginM, beam, up.Transform(toCar),
                p => car.Pos + p.Transform(car.Rot), v => v.Transform(car.Rot), true, problems);
            var rootG = new Gathered();
            Gather(sub, PoseCar, v => PoseVec(v).Transform(toCar), b => !Straight(b), rootG);
            if (rootG.Points.Count > 0)
                AddBox(boxes, carriage.Subpart, $"{side} arm root", "the arm's turned members at its hinge, " + posed, ArmMarginM, rootG, up.Transform(toCar),
                    p => car.Pos + p.Transform(car.Rot), v => v.Transform(car.Rot), true, problems);
        }

        // Every other moving subpart (the QD arm), on its own subpart: the box moves with it.
        foreach (Act a in acts.Where(a => a.Part == part && a != carriage && a != port && a != stbd))
        {
            if (SubpartPlacement(assets, part, a.Subpart) is not { } placed)
                continue;
            var g = new Gathered();
            Gather(SubpartComponents(root, a.Subpart), p => p, v => v, _ => true, g);
            if (g.Points.Count == 0)
                continue;
            bool rides = a.Rides == carriage.Name;
            AddBox(boxes, a.Subpart, a.Label, $"the {a.Name} subpart's colliders, moving with it", OtherMarginM, g,
                up.Transform(doubleQuat.Inverse(placed.Rot)), p => placed.Pos + p.Transform(placed.Rot), v => v.Transform(placed.Rot), rides, problems);
        }

        // The site part on the tower's pad (the launch mount under the catch axis), in its own frame. It meets the tower
        // with its booster axis on the tower's (the catch axis), unturned (vehicles/starbase/vehicle.xml).
        if (site != null && root.Elements("Part").FirstOrDefault(e => (string?)e.Attribute("Id") == site.Part) is { } mount)
        {
            double3 siteAxis = new(site.Axis[0], site.Axis[1], site.Axis[2]);
            double3 towerAxis = new(0.0, axis.Y, axis.Z);
            double3 ToTower(double3 p) => p - siteAxis + towerAxis;
            if (ConnectorPosition(assets, site.Part, "_connectorTower") is { } ct && ConnectorPosition(assets, part, "_connectorMount") is { } cm
                && Len(ToTower(new double3(ct[0], ct[1], ct[2])) - new double3(cm[0], cm[1], cm[2])) > 0.01)
                problems.Add($"catch corridor: {site.Part}'s _connectorTower, put on the catch axis, is not at {part}'s _connectorMount (the checks place the mount by the axis)");
            var mg = new Gathered();
            Gather(mount.Element("Components"), p => p, v => v, _ => true, mg);
            foreach (XElement sp in mount.Element("SubParts")?.Elements("SubPart") ?? [])
            {
                (double3 pos, doubleQuat rot) = PlacementOf(sp);
                Gather(SubpartComponents(root, (string?)sp.Attribute("Ref") ?? ""), p => pos + p.Transform(rot), v => v.Transform(rot), _ => true, mg);
            }
            AddBox(boxes, site.Part, "launch mount", "the site part on the tower's pad, under the catch axis", MountMarginM, mg, up, ToTower, v => v, false, problems);
        }
        else
            problems.Add($"catch corridor of {part}: no site part on its pad '{pad}' (the launch mount's keep-out box)");

        CheckCorridor(boxes, carriage, gp, axis, standoff, waveOffM, waveOffAcrossM, bandTop, tname, problems);
        if (boxes.FirstOrDefault(b => b.Name == TowerBoxName) is { } lattice)
        {
            KeepOut hat = TowerHat(lattice, open);
            CheckHat(hat, axis, tname, problems);
            boxes.Add(hat);
        }

        foreach (KeepOut b in boxes)
        {
            f.AppendLine().AppendLine(b.ApproachOnly ? "[[approachKeepOut]]" : "[[keepOut]]");
            f.AppendLine($"# {b.Name}: {b.Note}; the declaring part's frame");
            Kv(f, "part", b.Part);
            Kv(f, "catch", tname);
            Kv(f, "name", b.Name);
            Kv(f, "centerX", b.Centre.X); Kv(f, "centerY", b.Centre.Y); Kv(f, "centerZ", b.Centre.Z);
            Kv(f, "upX", b.Up.X); Kv(f, "upY", b.Up.Y); Kv(f, "upZ", b.Up.Z);
            Kv(f, "alongX", b.Along.X); Kv(f, "alongY", b.Along.Y); Kv(f, "alongZ", b.Along.Z);
            Kv(f, "halfAlongM", b.HalfAlong);
            Kv(f, "halfAcrossM", b.HalfAcross);
            Kv(f, "halfUpM", b.HalfUp);
            Kv(f, "marginM", b.MarginM);
        }
        files.KeepOuts += boxes.Count;
    }

    const string TowerBoxName = "tower lattice and crown";

    /// <summary>How far a box reaches from its centre toward <paramref name="d"/> (a unit vector, tower frame).</summary>
    static double Reach(KeepOut b, double3 d) =>
        b.HalfUp * Math.Abs(double3.Dot(b.TowerUp, d)) + b.HalfAlong * Math.Abs(double3.Dot(b.TowerAlong, d))
        + b.HalfAcross * Math.Abs(double3.Dot(double3.Cross(b.TowerUp, b.TowerAlong), d));

    /// <summary>
    /// The hat on the tower box <paramref name="tower"/> (the tower part's frame, in which the box is upright): a box
    /// HatWidthM wide turned HatLeanDeg about the line of the tower's top, catch-side edge, HatHeightM high along that edge.
    /// </summary>
    static KeepOut TowerHat(KeepOut tower, double3 open)
    {
        double t = HatLeanDeg * Math.PI / 180.0, c = Math.Cos(t), s = Math.Sin(t), half = HatHeightM / c / 2;
        double3 x = double3.UnitX, edge = tower.TowerCentre + x * Reach(tower, x) + open * Reach(tower, open);
        static double3 Unit(double3 v) => double3.Normalize(new double3(Math.Round(v.X, 4), Math.Round(v.Y, 4), Math.Round(v.Z, 4)));
        double3 up = Unit(x * c + open * s), along = Unit(open * c - x * s);
        double3 centre = edge + up * half - along * (HatWidthM / 2);
        return new KeepOut(tower.Part, "tower hat", $"air over the tower's top, not structure: {Num(HatHeightM)} m high, its catch-side face leaning out {Num(HatLeanDeg)} deg from the tower's edge",
            TowerMarginM, centre, up, along, HatWidthM / 2, HatWidthM / 2, half, centre, up, along, false, ApproachOnly: true);
    }

    /// <summary>The hat closes the catch axis high up, but not over the arms: the upright ship with its CoM up to HatClearAboveM over where it hangs clears it by its margin, as AFC checks it.</summary>
    static void CheckHat(KeepOut hat, double3 axis, string tname, List<string> problems)
    {
        double hullBelowPins = ShipHullBelowM + OffsetBelowPinsM;
        var bottom = new double3(axis.X - hullBelowPins, axis.Y, axis.Z);
        (double clear, double at) = HullClearance(hat.TowerCentre, hat, bottom, ShipHullBelowM + ShipHullAboveM + HatClearAboveM, ShipHullRadiusM + ShipFlapReachM);
        if (clear < 0.0)
            problems.Add($"catch corridor of {tname}: the ship on the catch axis within {Num(HatClearAboveM)} m over the catch is {Num(-clear)} m inside the {hat.Name} box's margin ({Num(hat.MarginM)} m) at {Num(at)} m up");
        Console.WriteLine($"  NOTE catch corridor of {tname}: the {hat.Name}, {Num(HatHeightM)} m high and leaning {Num(HatLeanDeg)} deg, clears the ship over the arms by {Num(clear)} m past its margin");
    }

    /// <summary>The checks of the corridor against the boxes, in the tower frame at rest (a carriage value moves the riding boxes).</summary>
    static void CheckCorridor(List<KeepOut> boxes, Act carriage, ArmGeometry gp, double3 axis, double standoff, double waveOffM,
        double waveOffAcrossM, double bandTop, string tname, List<string> problems)
    {
        string who = $"catch corridor of {tname}";
        foreach (KeepOut b in boxes.Where(b => !(b.HalfAlong > 0.0 && b.HalfAcross > 0.0 && b.HalfUp > 0.0)))
            problems.Add($"{who}: the {b.Name} box has a half size that is not positive ({Num(b.HalfAlong)}, {Num(b.HalfAcross)}, {Num(b.HalfUp)})");

        // The funnel: convex (c >= 0) with its neck below its top, and inside the capture box where the hull meets the arms.
        double fc = FunnelC();
        if (!(FunnelNeckM < FunnelTopM) || fc < 0.0)
            problems.Add($"{who}: the funnel does not flare (c {fc:0.######}, neck {Num(FunnelNeckM)} m, top {Num(FunnelTopM)} m)");
        double hullBelowPins = ShipHullBelowM + OffsetBelowPinsM;          // the tail under the fitting (the pins' underside)
        double lever = ShipCoMBelowPinsM * Math.Sin(UprightTiltDeg * Math.PI / 180.0);
        (double atArms, double etaBand) = CaptureCheck(TowerFunnel, bandTop, UprightTiltDeg);   // eta: the tail at the band top, for the notes
        // No capture-box check on the funnel, and none written: AFC no longer narrows it at the arms (2026-11-29, see FunnelRadiusM).

        // The ship, upright on the catch axis: the hanging hull (with the flaps) and the line it comes down.
        double r = ShipHullRadiusM + ShipFlapReachM;
        double hullAbovePins = ShipHullAboveM - OffsetBelowPinsM;
        double top = boxes.Max(b => b.TowerCentre.X + b.HalfUp + b.HalfAlong + b.HalfAcross) + 50.0;
        (double clear, KeepOut? near, double nearX) Worst(double3 bottom, double height, double shift)
        {
            (double, KeepOut?, double) worst = (double.PositiveInfinity, null, double.NaN);
            foreach (KeepOut b in boxes)
            {
                double3 c = b.RidesCarriage ? b.TowerCentre + double3.UnitX * shift : b.TowerCentre;
                (double clear, double x) = HullClearance(c, b, bottom, height, r);
                if (clear < worst.Item1)
                    worst = (clear, b, x);
            }
            return worst;
        }
        double3 OnAxis(double x) => new(x, axis.Y, axis.Z);
        (double hangClear, KeepOut? hangBox, double hangX) = Worst(OnAxis(axis.X - hullBelowPins), top - (axis.X - hullBelowPins), 0.0);
        if (hangClear < 0.0)
            problems.Add($"{who}: the ship hanging in the catch at the carriage's rest, or coming down the catch axis to it, is {Num(-hangClear)} m inside the {hangBox!.Name} box's margin ({Num(hangBox.MarginM)} m) at {Num(hangX)} m up");

        // The lowest catch height the ship hangs clear at (AFC refuses a SET below it).
        double lowest = double.NaN;
        for (double v = carriage.Min; v <= carriage.Max + 1e-9; v += 0.5)
        {
            double shift = v - carriage.Rest, x = axis.X + shift;
            if (Worst(OnAxis(x - hullBelowPins), hullBelowPins + hullAbovePins, shift).clear >= 0.0)
            {
                lowest = x;
                break;
            }
        }
        Console.WriteLine(double.IsNaN(lowest)
            ? $"  NOTE {who}: the ship hangs clear of the keep-out boxes at no carriage height"
            : $"  NOTE {who}: the ship hangs clear of every keep-out box from a catch height of {Num(lowest)} m (heightMin {Num(axis.X + carriage.Min - carriage.Rest)}); below it AFC's SET check should refuse the catch");

        // A late wave-off's hover point, and the wave-off ground point (the landing hull standing on the ground, grade at
        // the tower part's X = 0).
        double3 open = double3.UnitY, across = double3.UnitZ;
        double3 com = OnAxis(axis.X + WaveOffHoverUpM) + open * WaveOffHoverOutM;
        double comBelowTail = hullBelowPins - ShipCoMBelowPinsM, comToNose = hullAbovePins + ShipCoMBelowPinsM;
        (double hoverClear, KeepOut? hoverBox, _) = Worst(com - double3.UnitX * comBelowTail, comBelowTail + comToNose, 0.0);
        if (hoverClear < 0.0)
            problems.Add($"{who}: the wave-off hover point ({Num(WaveOffHoverUpM)} m up, {Num(WaveOffHoverOutM)} m out) is {Num(-hoverClear)} m inside the {hoverBox!.Name} box's margin");
        double3 ground = new double3(0.0, axis.Y, axis.Z) + open * waveOffM + across * waveOffAcrossM;
        (double groundClear, KeepOut? groundBox, _) = Worst(ground, ShipHullBelowM + ShipHullAboveM, 0.0);
        if (groundClear < 0.0)
            problems.Add($"{who}: the wave-off ground point ({Num(waveOffM)} m out, {Num(waveOffAcrossM)} m across) is {Num(-groundClear)} m inside the {groundBox!.Name} box's margin");

        // The gap AFC's inflation leaves between the arm boxes at the datum (AFC caps it at the funnel there plus 0.25 m).
        double lMax = Math.Max(comBelowTail, comToNose);
        foreach (KeepOut b in boxes.Where(b => b.RidesCarriage && b.Name.EndsWith(" arm", StringComparison.Ordinal)))
        {
            double d = PointDistance(b.TowerCentre, b, OnAxis(axis.X));
            double gap = d - r - lMax * Math.Sin(UprightTiltDeg * Math.PI / 180.0) - b.MarginM;
            Console.WriteLine($"  NOTE {who}: the {b.Name} box is {Num(d)} m from the catch axis at the datum: AFC's inflation (R {Num(r)}, L {Num(lMax)}, {Num(UprightTiltDeg)} deg, margin {Num(b.MarginM)}) leaves the CoM {Num(gap)} m, the funnel is {Num(Funnel(etaBand))} m there (AFC caps the inflation at it plus 0.25 m)");
        }
        Console.WriteLine($"  catch corridor of {tname}: {boxes.Count} keep-out boxes; funnel {Num(Funnel(etaBand))} m at the arms ({Num(atArms)} of +/-{Num(Math.Min(CaptureAlongM, CaptureAcrossM))} m with lever and margin), hanging clear by {Num(hangClear)} m, hover {Num(hoverClear)} m, wave-off ground {Num(groundClear)} m");
    }

    /// <summary>A funnel as AFC reads it (fitting heights above the catch point, m).</summary>
    readonly record struct FunnelWall(double R0, double S0, double NeckM, double TopM, double RTopM)
    {
        /// <summary>c = (rTop - r0 - s0 H) / (H - neck)^2; the wall flares (is convex) for c >= 0.</summary>
        public double C => (RTopM - R0 - S0 * TopM) / ((TopM - NeckM) * (TopM - NeckM));

        /// <summary>The wall at eta: r0 + s0 eta + c max(0, eta - neck)^2 up to the top, straight at its slope there above.</summary>
        public double At(double eta)
        {
            double c = C;
            if (eta <= TopM)
                return R0 + S0 * eta + c * Math.Pow(Math.Max(0.0, eta - NeckM), 2);
            return R0 + S0 * TopM + c * Math.Pow(TopM - NeckM, 2) + (S0 + 2.0 * c * (TopM - NeckM)) * (eta - TopM);
        }
    }

    static readonly FunnelWall TowerFunnel = new(FunnelRadiusM, FunnelSlope, FunnelNeckM, FunnelTopM, FunnelRadiusTopM);

    static double FunnelC() => TowerFunnel.C;

    static double Funnel(double eta) => TowerFunnel.At(eta);

    /// <summary>
    /// AFC's capture check (final.md B.1) for the Starship's pins: the funnel where the tail enters the arms' band top,
    /// plus the pins' lever at the upright limit and the margin, inside the capture box. Returns that sum and the height.
    /// </summary>
    static (double AtArms, double Eta) CaptureCheck(FunnelWall wall, double bandTopM, double tiltDeg)
    {
        double eta = bandTopM + ShipHullBelowM + OffsetBelowPinsM;
        return (wall.At(eta) + ShipCoMBelowPinsM * Math.Sin(tiltDeg * Math.PI / 180.0) + CaptureCheckMarginM, eta);
    }

    /// <summary>
    /// For `-- check`: the corridor keys of the AfcCatchPoints.toml written, read back as AFC reads them (the funnel, the
    /// capture box and band, open, the keep-out boxes' sizes and axes and the catch each names). One line per problem;
    /// none when it is sound.
    /// </summary>
    static List<string> CheckCorridorFile(string afcPath)
    {
        var problems = new List<string>();
        var tables = new List<(string Kind, int Line, Dictionary<string, string> Keys)>();
        string[] lines = File.ReadAllLines(afcPath);
        for (int i = 0; i < lines.Length; i++)
        {
            string line = lines[i];
            int hash = line.IndexOf('#');
            if (hash >= 0 && line.IndexOf('"') is var q && (q < 0 || q > hash))
                line = line[..hash];
            line = line.Trim();
            if (line.StartsWith("[[", StringComparison.Ordinal))
                tables.Add((line.Trim('[', ']', ' '), i + 1, new Dictionary<string, string>(StringComparer.Ordinal)));
            else if (line.Contains('=') && tables.Count > 0)
            {
                int eq = line.IndexOf('=');
                tables[^1].Keys[line[..eq].Trim()] = line[(eq + 1)..].Trim().Trim('"');
            }
        }
        double N(Dictionary<string, string> t, string k) =>
            t.TryGetValue(k, out string? v) && double.TryParse(v, NumberStyles.Float, CultureInfo.InvariantCulture, out double x) ? x : double.NaN;
        double3 V3(Dictionary<string, string> t, string k) => new(N(t, k + "X"), N(t, k + "Y"), N(t, k + "Z"));
        var catches = new HashSet<string>(StringComparer.Ordinal);
        foreach ((string kind, int at, var t) in tables)
        {
            string where = $"{Path.GetFileName(afcPath)}:{at}";
            if (kind == "catch")
            {
                catches.Add(t.GetValueOrDefault("name", ""));
                if (!t.ContainsKey("funnelRadiusM"))
                    continue;
                var wall = new FunnelWall(N(t, "funnelRadiusM"), N(t, "funnelSlope"), N(t, "funnelNeckM"), N(t, "funnelTopM"), N(t, "funnelRadiusTopM"));
                if (!(wall.NeckM < wall.TopM) || !(wall.C >= 0.0))
                    problems.Add($"{where}: the funnel does not flare (c {wall.C:0.######})");
                if (t.ContainsKey("funnelOpenFlare") && !(N(t, "funnelOpenFlare") >= 1.0))
                    problems.Add($"{where}: funnelOpenFlare is under 1");
                if (t.ContainsKey("captureBandBottomM") || t.ContainsKey("captureBandTopM"))
                {
                    double bottom = N(t, "captureBandBottomM"), top = N(t, "captureBandTopM");
                    if (!(top > bottom))
                        problems.Add($"{where}: captureBandTopM is not above captureBandBottomM");
                }
                double3 up = V3(t, "up"), open = V3(t, "open");
                if (!(Len(double3.Cross(double3.Normalize(up), double3.Normalize(open))) > 0.2))
                    problems.Add($"{where}: open is not across up");
            }
            else if (kind is "keepOut" or "approachKeepOut")
            {
                string name = t.GetValueOrDefault("name", "?");
                if (!(N(t, "halfAlongM") > 0.0 && N(t, "halfAcrossM") > 0.0 && N(t, "halfUpM") > 0.0 && N(t, "marginM") >= 0.0))
                    problems.Add($"{where}: the {name} box has a size or margin that is not positive");
                double3 up = V3(t, "up"), along = V3(t, "along");
                if (!(Len(up) > 0.5 && Len(along) > 0.5 && Len(double3.Cross(double3.Normalize(up), double3.Normalize(along))) > 0.99))
                    problems.Add($"{where}: the {name} box's up and along are not unit and square");
                if (!catches.Contains(t.GetValueOrDefault("catch", "")))
                    problems.Add($"{where}: the {name} box names no catch above it ('{t.GetValueOrDefault("catch", "")}')");
            }
        }
        return problems;
    }

    /// <summary>
    /// The angle (display, rad) at which an arm stands <paramref name="d"/> from an upright ship on the axis (y, z):
    /// ArmFrame.Target (src/KSAStarbase/Core/CatchGeometry.cs) for a straight ship, the most open of the pad (SolvePad)
    /// and the rail line (SolveLine; the axis point is the same at the arm's top and bottom).
    /// </summary>
    static double StandoffAngle(ArmGeometry g, Act arm, int sigma, double y, double z, double d)
    {
        double ly = y - arm.Pivot[1], lz = sigma * (z - arm.Pivot[2]);
        double rho = Math.Sqrt(ly * ly + lz * lz), beta = Math.Atan2(lz, ly);
        double Asin(double s) => Math.Asin(Math.Clamp(s, -1.0, 1.0));
        double line = beta + Asin((d - g.RailFaceM) / rho);
        double phi = beta + Asin((d - (g.PadOffsetM - g.PadRadiusM)) / rho), rr = d + g.PadRadiusM;
        for (int i = 0; i < 6; i++)
        {
            double e = ly * Math.Cos(phi) + lz * Math.Sin(phi) - g.PadAlongM;
            phi = beta + Asin((Math.Sqrt(Math.Max(0.0, rr * rr - e * e)) - g.PadOffsetM) / rho);
        }
        return Math.Max(line, phi);
    }

    /// <summary>The corners of the boxes and the spheres <paramref name="take"/> takes, and the frames they lie in, mapped into a frame.</summary>
    static void Gather(XElement? components, Func<double3, double3> pos, Func<double3, double3> vec, Func<XElement, bool> take, Gathered into)
    {
        if (components == null)
            return;
        into.Frames.Add((vec(double3.UnitX), vec(double3.UnitY), vec(double3.UnitZ)));
        foreach (XElement b in components.Descendants("Box").Where(take))
        {
            double3 c = Vec3(b.Element("LocationAsmb"));
            doubleQuat q = QuaternionEx.CreateFromXyzRadians(Vec3(b.Element("Collider2Asmb")));
            double3 s = new(Attr(b.Element("LengthX"), "M"), Attr(b.Element("LengthY"), "M"), Attr(b.Element("LengthZ"), "M"));
            for (int i = 0; i < 8; i++)
            {
                var corner = new double3((i & 1) == 0 ? -s.X / 2 : s.X / 2, (i & 2) == 0 ? -s.Y / 2 : s.Y / 2, (i & 4) == 0 ? -s.Z / 2 : s.Z / 2);
                into.Points.Add(new Extent(pos(c + corner.Transform(q)), 0.0));
            }
            into.Frames.Add((vec(double3.UnitX.Transform(q)), vec(double3.UnitY.Transform(q)), vec(double3.UnitZ.Transform(q))));
        }
        foreach (XElement s in components.Descendants("Sphere").Where(take))
            into.Points.Add(new Extent(pos(Vec3(s.Element("LocationAsmb"))), Attr(s.Element("Radius"), "M")));
    }

    /// <summary>The smallest box over the gathered frames that have an axis along <paramref name="up"/> holding every point.</summary>
    static Fit? Bound(Gathered g, double3 up)
    {
        up = double3.Normalize(up);
        Fit? best = null;
        double bestVolume = double.PositiveInfinity;
        foreach ((double3 x, double3 y, double3 z) in g.Frames)
        {
            double3[] axes = [x, y, z];
            int k = Array.FindIndex(axes, a => Math.Abs(double3.Dot(a, up)) > 1.0 - 1e-6);
            if (k < 0)
                continue;
            double3 a0 = axes[(k + 1) % 3];
            double3 along = double3.Normalize(a0 - up * double3.Dot(a0, up));
            double3 across = double3.Cross(up, along);
            double[] lo = [double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity];
            double[] hi = [double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity];
            double3[] frame = [along, across, up];
            foreach (Extent p in g.Points)
                for (int i = 0; i < 3; i++)
                {
                    double t = double3.Dot(p.P, frame[i]);
                    lo[i] = Math.Min(lo[i], t - p.R);
                    hi[i] = Math.Max(hi[i], t + p.R);
                }
            double volume = (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]);
            if (volume < bestVolume - 1e-9)
            {
                bestVolume = volume;
                double3 centre = along * ((lo[0] + hi[0]) / 2) + across * ((lo[1] + hi[1]) / 2) + up * ((lo[2] + hi[2]) / 2);
                double ha = (hi[0] - lo[0]) / 2, hw = (hi[1] - lo[1]) / 2, hu = (hi[2] - lo[2]) / 2;
                // along is the longer horizontal side (an arm's length, not its depth); across = up x along then
                best = ha >= hw ? new Fit(centre, up, along, ha, hw, hu) : new Fit(centre, up, across, hw, ha, hu);
            }
        }
        return best;
    }

    static void AddBox(List<KeepOut> boxes, string part, string name, string note, double margin, Gathered g, double3 up,
        Func<double3, double3> toTower, Func<double3, double3> vecToTower, bool rides, List<string> problems)
    {
        if (g.Points.Count == 0 || Bound(g, up) is not { } fit)
        {
            problems.Add($"catch corridor: no colliders with an upright frame for the {name} box ({part})");
            return;
        }
        // Round the axes as written, so the checks see the box AFC reads.
        static double3 Unit(double3 v) => double3.Normalize(new double3(Math.Round(v.X, 4), Math.Round(v.Y, 4), Math.Round(v.Z, 4)));
        double3 u = Unit(fit.Up), a = Unit(fit.Along);
        boxes.Add(new KeepOut(part, name, note, margin, fit.Centre, u, a, fit.HalfAlong, fit.HalfAcross, fit.HalfUp,
            toTower(fit.Centre), double3.Normalize(vecToTower(u)), double3.Normalize(vecToTower(a)), rides));
    }

    /// <summary>A point's distance from the box (0 inside), the box centred at <paramref name="c"/> in the tower frame.</summary>
    static double PointDistance(double3 c, KeepOut b, double3 p)
    {
        double3 d = p - c, w = double3.Cross(b.TowerUp, b.TowerAlong);
        double ea = Math.Max(0.0, Math.Abs(double3.Dot(d, b.TowerAlong)) - b.HalfAlong);
        double ew = Math.Max(0.0, Math.Abs(double3.Dot(d, w)) - b.HalfAcross);
        double eu = Math.Max(0.0, Math.Abs(double3.Dot(d, b.TowerUp)) - b.HalfUp);
        return Math.Sqrt(ea * ea + ew * ew + eu * eu);
    }

    /// <summary>
    /// How far an upright hull (a vertical cylinder of radius <paramref name="r"/> and <paramref name="height"/> from
    /// <paramref name="bottom"/>) clears the box past its margin, and at what height: for an upright box the larger of the
    /// vertical and the horizontal gaps (clear when either is), for a tilted one the capsule's distance.
    /// </summary>
    static (double Clear, double X) HullClearance(double3 c, KeepOut b, double3 bottom, double height, double r)
    {
        if (Math.Abs(b.TowerUp.X) < 1.0 - 1e-6)
        {
            (double d, double x) = SegmentDistance(c, b, bottom, height);
            return (d - r - b.MarginM, x);
        }
        double boxLow = c.X - b.HalfUp, boxHigh = c.X + b.HalfUp, hullLow = bottom.X, hullHigh = bottom.X + height;
        double vertical = Math.Max(hullLow - boxHigh, boxLow - hullHigh) - b.MarginM;
        double horizontal = PointDistance(c, b, new double3(Math.Clamp(c.X, hullLow, hullHigh), bottom.Y, bottom.Z)) - r - b.MarginM;
        double at = hullLow > boxHigh ? hullLow : hullHigh < boxLow ? hullHigh : Math.Clamp(c.X, hullLow, hullHigh);
        return (Math.Max(vertical, horizontal), at);
    }

    /// <summary>The least distance from the box of a vertical segment (tower +X) of <paramref name="height"/> from <paramref name="bottom"/>, and where (golden section: the distance is convex along a line).</summary>
    static (double D, double X) SegmentDistance(double3 c, KeepOut b, double3 bottom, double height)
    {
        double lo = 0.0, hi = height, g = (Math.Sqrt(5.0) - 1.0) / 2.0;
        double At(double t) => PointDistance(c, b, bottom + double3.UnitX * t);
        double t1 = hi - g * (hi - lo), t2 = lo + g * (hi - lo), f1 = At(t1), f2 = At(t2);
        for (int i = 0; i < 80; i++)
        {
            if (f1 <= f2) { hi = t2; t2 = t1; f2 = f1; t1 = hi - g * (hi - lo); f1 = At(t1); }
            else { lo = t1; t1 = t2; f1 = f2; t2 = lo + g * (hi - lo); f2 = At(t2); }
        }
        double t = (lo + hi) / 2;
        double best = Math.Min(At(t), Math.Min(At(0.0), At(height)));
        double x = best == At(0.0) ? 0.0 : best == At(height) ? height : t;
        return (best, bottom.X + x);
    }

    static XElement? SubpartComponents(XElement root, string id) =>
        root.Elements("SubPart").FirstOrDefault(e => (string?)e.Attribute("Id") == id)?.Element("Components");

    static (double3 Pos, doubleQuat Rot) PlacementOf(XElement subpartRef)
    {
        XElement? tf = subpartRef.Element("Transform");
        return (Vec3(tf?.Element("Position")), QuaternionEx.CreateFromXyzRadians(Vec3(tf?.Element("Rotation"))));
    }
}
