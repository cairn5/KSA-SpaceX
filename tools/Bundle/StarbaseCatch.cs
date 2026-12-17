using System.Globalization;
using System.Text;
using System.Text.Json;
using System.Xml.Linq;
using Brutal.Numerics;
using KSA;

/// The ship catch's declarations, written with the tower's (StarbaseActuators.Write, `-- starbase`):
///
/// * KSAStarbaseTowers.toml [[catchArms]]: the tower's two catch arms, for KSAStarbase.dll's catch controller
///   (src/KSAStarbase/Core/CatchDeclarationFile.cs). The hinges and the chosen settings come from the tower record
///   (build_starbase.py, ksa_tower "catchArms"); the geometry is measured from the bundled arm colliders: the catch
///   rail (the highest axis-aligned box over the vehicle station: its top is the datum, its inner face the rail
///   face), the catch pad (the arm's one sphere), and the arm's inner-face extent (every axis-aligned box over the
///   hull's span whose inner face is within FaceLineM of the rail face).
/// * KSAStarbaseTowers.toml [[catchPoint]]: the ship's catch pins, from the two pin spheres on the nose part in
///   mod/KSAStarshipAssets.xml (the ship's own bundle; this only reads it); and Super Heavy's, from the two pin spheres
///   on the booster tank under its two lateral grid fins (the fins rest on the arms), when the tank has them.
/// * AfcCatchPoints.toml: AdvancedFlightComputer's [[catch]] on the carriage subpart (the catch axis at the rail
///   top, so the point rides with the carriage) with its approach corridor and wave-off, the tower's [[keepOut]] boxes
///   (StarbaseCatchCorridor.cs), and [[fitting]] on the ship's nose (the pins' underside on the axis).
/// * AfcLandingSites.toml: the wave-off pad AFC diverts a ship to (the site record's "divertPad"), placed from the
///   stock landmark's latitude and longitude: for the LAND AT list, and for an AFC that does not read the catch's
///   waveOffM (a newer one lands that far from the catch axis as the tower stands).
///
/// Checks (PROBLEMs): the pad stands proud of the rail face; the two arms mirror; the pad centre, mapped through the
/// prefab with KSA's own Euler convention, is where the DLL's arm frame puts it at the rest angle (the DLL's
/// conventions: arm +Y up = tower +X, port on +Z, display angle from tower +Y); the pins mirror and stand out of the
/// hull; every chosen key is one the DLL reads; a named rail cap (the arm's whole catch rail on its struts, the sprung
/// part) is a translate riding its arm with no collider whose travel is the railCapStrokeM (the cap's spring is a force on
/// the ship: its mesh is for the eye, the arm's own catch-rail collider is the hard stop the geometry above is measured
/// from, and the corridor's keep-outs skip a colliderless subpart, so AfcCatchPoints.toml does not change with it). A rail
/// cap the export does not have yet is a note, not a PROBLEM.
static partial class StarbaseActuators
{
    public const string AfcCatchFileName = "AfcCatchPoints.toml";
    public const string AfcSitesFileName = "AfcLandingSites.toml";

    const string ShipPinPart = "KSAStarship_Prefab_NoseA";
    // Every ship nose with the catch pins, each its own [[catchPoint]] and [[fitting]] (both are keyed on the part):
    // the plain nose and the payload bay nose, whose pins are the same two spheres in the same part frame.
    static readonly string[] ShipPinParts = [ShipPinPart, "KSAStarship_Prefab_NoseBayA"];
    const string ShipName = "Starship";
    // Super Heavy: the pins are the lateral grid fins' bottom at zero deflection (the fins are the pins, 2026-12-12), on the tank part (super_heavy.py); the fins reach
    // BoosterFinReachM out from the hull (the DLL's flapReachM: lateral clearance from the arms). Tank frame: its centre,
    // 35 m to each end; below it the 4 m engine section, above it the 1.8 m hot stage ring.
    const string BoosterPinPart = "KSAStarship_Prefab_BoosterTankA";
    const string BoosterName = "Super Heavy";
    internal const double BoosterFinReachM = 3.25;
    internal const double BoosterTankHalfM = 35.0;
    const double BoosterSkirtM = 4.0, BoosterRingM = 1.8;
    const double ShipHullRadiusM = 4.5;     // the 9 m hull
    const double OffsetBelowPinsM = 3.0;    // the user's catch point: 3.0 m below the pins' underside
    const double FaceLineM = 0.05;          // a box whose inner face is this near the rail face counts as on its line
    const double MeanRadiusEarthM = 6.371e6; // only scales the 38 m pad offset to degrees (0.1 % of 38 m = 4 cm)

    // The [[catchArms]] keys KSAStarbase.dll reads (CatchDeclarationFile.ArmsKeys), for the record's chosen settings.
    static readonly HashSet<string> ArmsSettingKeys = new(StringComparer.Ordinal)
    {
        "standoffM", "gapM", "blendM", "closeSlope", "inertia", "torque", "damping", "catchRate", "actuatorLagS", "clampN", "clampMaxN",
        "clampGain", "clampFilterS", "clampMaxDeltaM", "clampMaxDeltaRate", "contactHz", "clampRampS",
        "railCapStrokeM", "railCapSupport", "railCapDampingRatio", "railCapRampM", "railCapFriction", "railCapFadeS", "pairClearM",
    };

    // The [[catchArms]] keys that name an actuator (the sprung rail caps' translates, for the eye), with the arm each rides.
    static readonly Dictionary<string, string> ArmsActuatorKeys = new(StringComparer.Ordinal)
    {
        ["railCapPort"] = "port",
        ["railCapStbd"] = "starboard",
    };

    record ArmGeometry(double DatumUpM, double RailFaceM, double PadAlongM, double PadUpM, double PadOffsetM, double PadRadiusM,
        double ArmTopM, double ArmBottomM, double DatumX, double RailRootAlongM, double RailTipAlongM);

    record Pins(double UndersideX, double ReachM, double SphereR, double CentreZ);

    /// <summary>The catch outputs that go in their own files, built with the towers file and written after it.</summary>
    sealed class CatchFiles
    {
        public readonly StringBuilder Afc = new();
        public readonly StringBuilder Sites = new();
        public int Catches, Fittings, SiteCount, KeepOuts;

        /// <summary>The site part on each pad landmark (the launch mount), for the tower's keep-out boxes and wave-off.</summary>
        public readonly Dictionary<string, SiteRecord> SiteOfPad = new(StringComparer.Ordinal);
    }

    /// <summary>A site part: its booster axis (its own frame) and its divertPad's offset east and north of the pad, m (null for none).</summary>
    sealed record SiteRecord(string Part, double[] Axis, double[]? DivertAt);

    /// <summary>The tower's [[catchArms]], and its AFC [[catch]] (the catch point on the carriage subpart).</summary>
    static void CatchArms(StringBuilder sb, CatchFiles files, JsonElement tower, string part, List<Act> acts, XDocument assets,
        Dictionary<string, string> divertIdOfPad, List<string> problems)
    {
        if (!tower.TryGetProperty("catchArms", out JsonElement rec))
            return;
        string portName = rec.GetProperty("port").GetString()!, stbdName = rec.GetProperty("starboard").GetString()!;
        Act? port = acts.FirstOrDefault(a => a.Part == part && a.Name == portName);
        Act? stbd = acts.FirstOrDefault(a => a.Part == part && a.Name == stbdName);
        if (port == null || stbd == null || port.Kind != "hinge" || stbd.Kind != "hinge")
        {
            problems.Add($"catchArms of {part}: {portName} and {stbdName} must be hinge actuators of it");
            return;
        }
        if (!(port.Pivot[2] > 0.0 && stbd.Pivot[2] < 0.0))
            problems.Add($"catchArms of {part}: the port arm's hinge must be on +Z and the starboard's on -Z (the DLL's sides)");
        ArmGeometry? gp = ArmOf(assets, port, +1, problems), gs = ArmOf(assets, stbd, -1, problems);
        if (gp == null || gs == null)
            return;
        double[] a = [gp.DatumUpM, gp.RailFaceM, gp.PadAlongM, gp.PadUpM, gp.PadOffsetM, gp.PadRadiusM, gp.ArmTopM, gp.ArmBottomM, gp.RailRootAlongM, gp.RailTipAlongM];
        double[] b = [gs.DatumUpM, gs.RailFaceM, gs.PadAlongM, gs.PadUpM, gs.PadOffsetM, gs.PadRadiusM, gs.ArmTopM, gs.ArmBottomM, gs.RailRootAlongM, gs.RailTipAlongM];
        if (a.Zip(b, (x, y) => Math.Abs(x - y)).Max() > 0.01)
            problems.Add($"catchArms of {part}: the arms do not mirror (port {Fmt(a)}, starboard {Fmt(b)})");

        sb.AppendLine().AppendLine("[[catchArms]]");
        sb.AppendLine("# the ship catch's two arms (KSAStarbase.dll). Geometry measured from the arms' colliders, in the arm's frame");
        sb.AppendLine("# about its hinge line: rail top (datum) above the hinge, rail inner face and pad from the hinge line, arm inner-face");
        sb.AppendLine("# extent about the datum");
        Kv(sb, "part", part);
        Kv(sb, "port", portName);
        Kv(sb, "starboard", stbdName);
        Kv(sb, "datumUpM", gp.DatumUpM);
        Kv(sb, "railFaceM", gp.RailFaceM);
        Kv(sb, "padAlongM", gp.PadAlongM);
        Kv(sb, "padUpM", gp.PadUpM);
        Kv(sb, "padOffsetM", gp.PadOffsetM);
        Kv(sb, "padRadiusM", gp.PadRadiusM);
        Kv(sb, "armTopM", gp.ArmTopM);
        Kv(sb, "armBottomM", gp.ArmBottomM);
        // the rail's run along the arm from the hinge (its collider's ends), for the DLL's pair rule (CatchGeometry.PairGap)
        Kv(sb, "railRootAlongM", gp.RailRootAlongM);
        Kv(sb, "railTipAlongM", gp.RailTipAlongM);
        foreach (JsonProperty p in rec.EnumerateObject())
        {
            if (p.Name is "port" or "starboard")
                continue;
            if (ArmsActuatorKeys.TryGetValue(p.Name, out string? armKey) && p.Value.ValueKind == JsonValueKind.String)
            {
                // A rail cap: a translate riding its arm, down its stroke from rest. One the export does not have yet is only
                // a note: the DLL runs the cap's spring with nothing to show it (CatchRegistry.Set), so the catch file and the
                // arms are unchanged.
                string cap = p.Value.GetString()!, arm = armKey == "port" ? portName : stbdName;
                Act? s = acts.FirstOrDefault(x => x.Part == part && x.Name == cap);
                double stroke = rec.TryGetProperty("railCapStrokeM", out JsonElement se) && se.ValueKind == JsonValueKind.Number ? se.GetDouble() : 0.40;
                if (s == null)
                    Console.WriteLine($"  note: catchArms of {part}: {p.Name} '{cap}' is no actuator of the export yet; the DLL runs that rail cap force-only");
                else if (s.Kind != "translate" || s.Rides != arm)
                    problems.Add($"catchArms of {part}: {p.Name} '{cap}' must be a translate actuator riding {arm}");
                else if (assets.Root!.Elements("SubPart").FirstOrDefault(e => (string?)e.Attribute("Id") == s.Subpart) is { } sx
                    && (sx.Descendants("Box").Any() || sx.Descendants("Sphere").Any()))
                    problems.Add($"catchArms of {part}: {p.Name} '{cap}' has a collider (the rail cap is a force on the ship, its mesh only for the eye)");
                else if (Math.Abs(s.Max - s.Min - stroke) > 0.005 || Math.Abs(s.Max - s.Rest) > 0.005)
                    problems.Add($"catchArms of {part}: {p.Name} '{cap}' travels {s.Min:0.###}..{s.Max:0.###} m from rest {s.Rest:0.###}, not down the railCapStrokeM {stroke:0.###} m from it");
                Kv(sb, p.Name, cap);
                continue;
            }
            if (!ArmsSettingKeys.Contains(p.Name) || p.Value.ValueKind != JsonValueKind.Number)
            {
                problems.Add($"catchArms of {part}: '{p.Name}' is no catch setting KSAStarbase reads");
                continue;
            }
            Kv(sb, p.Name, p.Value.GetDouble());
        }

        // AFC's catch point: the catch axis (the tower's booster axis) at the rail top, in the frame of the subpart the
        // arms ride (the carriage), so AFC's site follows the carriage; up = tower +X, the pins' line = tower +Z (one pin
        // on each arm's rail).
        Act? carriage = port.Rides != null ? acts.FirstOrDefault(x => x.Part == part && x.Name == port.Rides) : null;
        if (carriage == null || stbd.Rides != port.Rides)
        {
            problems.Add($"catchArms of {part}: both arms must ride one carriage, for AFC's catch point");
            return;
        }
        if (!tower.TryGetProperty("boosterAxis", out JsonElement axisEl))
        {
            problems.Add($"catchArms of {part}: the tower has no boosterAxis (the catch axis)");
            return;
        }
        double[] axis = Ksa(Vec(axisEl));
        if (SubpartPlacement(assets, part, carriage.Subpart) is not { } car)
        {
            problems.Add($"catchArms of {part}: no subpart {carriage.Subpart} on it");
            return;
        }
        doubleQuat toCar = doubleQuat.Inverse(car.Rot);
        double3 point = (new double3(gp.DatumX, axis[1], axis[2]) - car.Pos).Transform(toCar);
        double3 up = double3.UnitX.Transform(toCar), line = double3.UnitZ.Transform(toCar);
        string tname = tower.GetProperty("name").GetString()!;
        StringBuilder f = files.Afc;
        f.AppendLine().AppendLine("[[catch]]");
        f.AppendLine($"# {tname}'s chopsticks: the catch axis at the rail top (tower {Fmt([gp.DatumX, axis[1], axis[2]])} at rest), in the");
        f.AppendLine("# carriage's own frame, so it rides with the carriage; the pins lie along tower Z (one on each arm's rail)");
        Kv(f, "part", carriage.Subpart);
        Kv(f, "name", tname);
        Kv(f, "pointX", point.X); Kv(f, "pointY", point.Y); Kv(f, "pointZ", point.Z);
        Kv(f, "upX", up.X); Kv(f, "upY", up.Y); Kv(f, "upZ", up.Z);
        Kv(f, "lineX", line.X); Kv(f, "lineY", line.Y); Kv(f, "lineZ", line.Z);
        string pad = tower.TryGetProperty("pad", out JsonElement padEl) ? padEl.GetString() ?? "" : "";
        if (divertIdOfPad.TryGetValue(pad, out string? divert))
            Kv(f, "divertSite", divert);
        else
            problems.Add($"catchArms of {part}: no site record with a divertPad at its pad '{pad}' (where AFC lands a waved-off ship)");
        // the catch heights the carriage gives, above the tower's base, for AFC's list
        Kv(f, "heightMin", gp.DatumX + carriage.Min - carriage.Rest);
        Kv(f, "heightMax", gp.DatumX + carriage.Max - carriage.Rest);
        // the approach corridor, the wave-off and the keep-out boxes (StarbaseCatchCorridor.cs)
        CatchCorridor(f, files, tower, part, acts, port, stbd, carriage, gp, car, new double3(gp.DatumX, axis[1], axis[2]), assets, tname, problems);
        files.Catches++;
    }

    /// <summary>One arm's catch geometry from its subpart's colliders, checked against the DLL's arm frame at rest.</summary>
    static ArmGeometry? ArmOf(XDocument assets, Act arm, int sigma, List<string> problems)
    {
        string who = $"catch arm {arm.Name}";
        XElement? sub = assets.Root!.Elements("SubPart").FirstOrDefault(e => (string?)e.Attribute("Id") == arm.Subpart);
        if (sub == null || SubpartPlacement(assets, arm.Part, arm.Subpart) is not { } placed)
        {
            problems.Add($"{who}: no subpart {arm.Subpart}");
            return null;
        }
        var spheres = sub.Descendants("Sphere").ToList();
        if (spheres.Count != 1)
        {
            problems.Add($"{who}: {spheres.Count} sphere colliders on {arm.Subpart}, not one (the catch pad)");
            return null;
        }
        double3 pad = Vec3(spheres[0].Element("LocationAsmb"));
        double padR = Attr(spheres[0].Element("Radius"), "M");
        // Axis-aligned boxes only (the rail, beam, bumpers, stabilizers); the turned root members sit at the hinge.
        var boxes = sub.Descendants("Box").Where(b => Len(Vec3(b.Element("Collider2Asmb"))) < 1e-6).Select(b =>
        {
            double3 c = Vec3(b.Element("LocationAsmb"));
            double3 s = new(Attr(b.Element("LengthX"), "M"), Attr(b.Element("LengthY"), "M"), Attr(b.Element("LengthZ"), "M"));
            return (X0: c.X - s.X / 2, X1: c.X + s.X / 2, Bottom: c.Y - s.Y / 2, Top: c.Y + s.Y / 2, Inner: Math.Abs(c.Z) - s.Z / 2,
                Side: Math.Sign(c.Z), Straddles: Math.Abs(c.Z) < s.Z / 2);
        }).ToList();
        var rail = boxes.Where(b => b.X0 <= pad.X && pad.X <= b.X1 && !b.Straddles).OrderByDescending(b => b.Top).FirstOrDefault();
        if (rail == default)
        {
            problems.Add($"{who}: no axis-aligned box over the vehicle station (the catch rail)");
            return null;
        }
        double datumY = rail.Top, railFace = rail.Inner;
        if (Math.Sign(pad.Z) != rail.Side)
            problems.Add($"{who}: the pad and the rail are on opposite sides of the hinge line");
        double padOffset = Math.Abs(pad.Z);
        if (!(padOffset - padR < railFace - 0.01))
            problems.Add($"{who}: the pad's face ({Num(padOffset - padR)}) does not stand proud of the rail face ({Num(railFace)})");
        // The arm's inner faces over the hull's span along the arm: the rail line's extent, and nothing else proud of it.
        double span0 = pad.X - ShipHullRadiusM - 0.5, span1 = pad.X + ShipHullRadiusM + 0.5;
        var near = boxes.Where(b => b.X1 >= span0 && b.X0 <= span1 && !b.Straddles && b.Side == rail.Side).ToList();
        foreach (var b in near.Where(b => b.Inner < railFace - 1e-3))
            problems.Add($"{who}: a box's inner face ({Num(b.Inner)}) stands proud of the rail face ({Num(railFace)}) over the hull's span");
        var onLine = near.Where(b => b.Inner <= railFace + FaceLineM).ToList();
        double top = onLine.Max(b => b.Top) - datumY, bottom = onLine.Min(b => b.Bottom) - datumY;

        // Into the tower frame: the arm's +Y must be tower +X (up), and the pad centre where the DLL's arm frame puts it.
        if (Len(double3.UnitY.Transform(placed.Rot) - double3.UnitX) > 1e-3)
            problems.Add($"{who}: the arm's +Y is not tower +X");
        double datumUp = (new double3(0, datumY, 0).Transform(placed.Rot)).X;
        double3 padTower = placed.Pos + pad.Transform(placed.Rot);
        double phi = (arm.DisplayBase + arm.Rest) * Math.PI / 180.0;   // the prefab stands at rest: display angle displayBase + rest
        double padUp = pad.Y - datumY;
        var expect = new double3(arm.Pivot[0] + datumUp + padUp,
            arm.Pivot[1] + pad.X * Math.Cos(phi) - padOffset * Math.Sin(phi),
            arm.Pivot[2] + sigma * (pad.X * Math.Sin(phi) + padOffset * Math.Cos(phi)));
        if (Len(padTower - expect) > 0.01)
            problems.Add($"{who}: the pad centre is at {S(padTower)} in the tower frame at rest, and the DLL's arm frame puts it at {S(expect)}");
        return new ArmGeometry(datumUp, railFace, pad.X, padUp, padOffset, padR, top, bottom, arm.Pivot[0] + datumUp, rail.X0, rail.X1);
    }

    /// <summary>The ship's [[catchPoint]] (towers file) and AFC [[fitting]], from the nose part's two pin spheres.</summary>
    static void CatchPoint(StringBuilder sb, CatchFiles files, string shipAssetsPath, List<string> problems)
    {
        if (CatchPins(shipAssetsPath, out string why) is not { } pins)
        {
            problems.Add("catch point: " + why);
            return;
        }
        sb.Append(CatchPointBlock(pins));
        files.Afc.Append(FittingBlock(pins));
        files.Fittings++;
        foreach (string nose in ShipPinParts.Skip(1))
        {
            if (CatchPins(shipAssetsPath, out string noseWhy, nose) is { } np)
            {
                sb.Append(CatchPointBlock(np, nose));
                files.Afc.Append(FittingBlock(np, nose));
                files.Fittings++;
            }
            else
                Console.WriteLine($"  NOTE no catch point on {nose}: {noseWhy}");
        }
        if (CatchPins(shipAssetsPath, out string boosterWhy, BoosterPinPart) is { } bp)
        {
            sb.Append(CatchPointBlock(bp, BoosterPinPart));
            files.Afc.Append(FittingBlock(bp, BoosterPinPart));
            files.Fittings++;
        }
        else
            Console.WriteLine($"  NOTE no Super Heavy catch point: {boosterWhy}");
    }

    static string CatchPointBlock(Pins p, string part = ShipPinPart)
    {
        bool booster = part == BoosterPinPart;
        var sb = new StringBuilder();
        sb.AppendLine().AppendLine("[[catchPoint]]");
        if (booster)
        {
            sb.AppendLine($"# Super Heavy's catch pins (KSAStarbase.dll), from the two pin spheres on {part} in KSAStarshipAssets.xml, at");
            sb.AppendLine("# the bottom of the two lateral grid fins at zero deflection, the fins being the pins (part frame); the catch point is offsetBelowPinsM below their underside;");
            sb.AppendLine("# the hull runs down to the engine section's foot and up to the hot stage ring's top; flapReachM is the fins' reach");
        }
        else
        {
            sb.AppendLine($"# the ship's catch pins (KSAStarbase.dll), from the two pin spheres on {part} in KSAStarshipAssets.xml");
            sb.AppendLine("# (part frame); the catch point is offsetBelowPinsM below their underside");
        }
        Kv(sb, "part", part);
        Kv(sb, "name", booster ? BoosterName : ShipName);
        Kv(sb, "axisY", 0.0); Kv(sb, "axisZ", 0.0);
        Kv(sb, "upX", 1.0); Kv(sb, "upY", 0.0); Kv(sb, "upZ", 0.0);
        Kv(sb, "pinLineX", 0.0); Kv(sb, "pinLineY", 1.0); Kv(sb, "pinLineZ", 0.0);
        Kv(sb, "pinUndersideX", p.UndersideX);
        Kv(sb, "pinReachM", p.ReachM);
        Kv(sb, "pinSphereR", p.SphereR);
        Kv(sb, "pinCentreZ", p.CentreZ);
        Kv(sb, "bodyRadiusM", ShipHullRadiusM);
        Kv(sb, "offsetBelowPinsM", OffsetBelowPinsM);
        Kv(sb, "catchX", p.UndersideX - OffsetBelowPinsM);
        if (booster)
        {
            double catchX = p.UndersideX - OffsetBelowPinsM;
            Kv(sb, "hullBelowM", catchX + BoosterTankHalfM + BoosterSkirtM);
            Kv(sb, "hullAboveM", BoosterTankHalfM + BoosterRingM - catchX);
            Kv(sb, "flapReachM", BoosterFinReachM);
        }
        return sb.ToString();
    }

    static string FittingBlock(Pins p, string part = ShipPinPart)
    {
        bool booster = part == BoosterPinPart;
        var sb = new StringBuilder();
        sb.AppendLine().AppendLine("[[fitting]]");
        sb.AppendLine(booster
            ? "# Super Heavy's catch pins, the bottom of its two lateral grid fins at zero deflection: their underside on the axis, booster tank part frame; out along part Y"
            : $"# the ship's catch pins: their underside on the ship's axis, {(part == ShipPinPart ? "nose" : "payload bay nose")} part frame; they stand out along part Y");
        Kv(sb, "part", part);
        Kv(sb, "name", (booster ? BoosterName : ShipName) + " catch pins");
        Kv(sb, "pointX", p.UndersideX); Kv(sb, "pointY", 0.0); Kv(sb, "pointZ", 0.0);
        Kv(sb, "lineX", 0.0); Kv(sb, "lineY", 1.0); Kv(sb, "lineZ", 0.0);
        return sb.ToString();
    }

    /// <summary>The pins from the nose part's sphere colliders: two, mirrored across the part's XZ plane, out along Y.</summary>
    static Pins? CatchPins(string shipAssetsPath, out string why, string part = ShipPinPart)
    {
        why = "";
        if (!File.Exists(shipAssetsPath))
        {
            why = $"no {Path.GetFileName(shipAssetsPath)} (bundle the ship first)";
            return null;
        }
        XDocument ship = XDocument.Load(shipAssetsPath);
        XElement? nose = ship.Root!.Elements("Part").FirstOrDefault(e => (string?)e.Attribute("Id") == part);
        var spheres = nose?.Element("Components")?.Elements("Collider").SelectMany(c => c.Descendants("Sphere")).ToList() ?? [];
        if (spheres.Count != 2)
        {
            why = $"{spheres.Count} sphere colliders on {part}, not two (the catch pins: tools/blender/catch_pin.py, super_heavy.py)";
            return null;
        }
        double3 a = Vec3(spheres[0].Element("LocationAsmb")), b = Vec3(spheres[1].Element("LocationAsmb"));
        double ra = Attr(spheres[0].Element("Radius"), "M"), rb = Attr(spheres[1].Element("Radius"), "M");
        if (Math.Abs(a.X - b.X) > 1e-3 || Math.Abs(a.Z - b.Z) > 1e-3 || Math.Abs(a.Y + b.Y) > 1e-3 || Math.Abs(ra - rb) > 1e-4 || Math.Abs(a.Y) < 1.0)
        {
            why = $"the pin spheres {S(a)} r {Num(ra)} and {S(b)} r {Num(rb)} are not a pair mirrored across the part's XZ plane";
            return null;
        }
        var pins = new Pins(a.X - ra, Math.Abs(a.Y) + ra, ra, a.Z);
        if (!(pins.ReachM - 2 * pins.SphereR > ShipHullRadiusM))
        {
            why = $"the pins (reach {Num(pins.ReachM)}, r {Num(pins.SphereR)}) do not stand out of the {Num(ShipHullRadiusM)} m hull";
            return null;
        }
        return pins;
    }

    /// <summary>AFC's wave-off pad for a site record with a "divertPad", placed from the stock landmark it names.</summary>
    static void DivertPad(CatchFiles files, JsonElement site, string ksaDir, Dictionary<string, string> divertIdOfPad, List<string> problems)
    {
        bool hasDivert = site.TryGetProperty("divertPad", out JsonElement d);
        if (site.TryGetProperty("pad", out JsonElement padEl) && padEl.GetString() is { } padName)
            files.SiteOfPad[padName] = new SiteRecord(site.GetProperty("part").GetString()!, Ksa(Vec(site.GetProperty("boosterAxis"))),
                hasDivert ? Vec(d.GetProperty("at")) : null);
        if (!hasDivert)
            return;
        string landmark = site.GetProperty("pad").GetString()!;
        string astro = Path.Combine(ksaDir, "Content", "Core", "Astronomicals.xml");
        if (!File.Exists(astro))
        {
            problems.Add($"divert pad: no {astro} (set KSA_DIR)");
            return;
        }
        XElement? mark = XDocument.Load(astro).Descendants("Landmark").FirstOrDefault(e => (string?)e.Attribute("Key") == landmark);
        string? body = mark?.Ancestors().FirstOrDefault(e => e.Attribute("Id") != null)?.Attribute("Id")?.Value;
        if (mark == null || body == null)
        {
            problems.Add($"divert pad: no landmark '{landmark}' on a body in the stock Astronomicals.xml");
            return;
        }
        double lat0 = Attr(mark.Element("Latitude"), "Degrees"), lon0 = Attr(mark.Element("Longitude"), "Degrees");
        double[] at = Vec(d.GetProperty("at"));
        double lat = lat0 + at[1] / MeanRadiusEarthM * 180.0 / Math.PI;
        double lon = lon0 + at[0] / (MeanRadiusEarthM * Math.Cos(lat0 * Math.PI / 180.0)) * 180.0 / Math.PI;
        string id = d.GetProperty("id").GetString()!;
        StringBuilder f = files.Sites;
        f.AppendLine().AppendLine("[[site]]");
        f.AppendLine($"# the wave-off apron: on the base slab at \"{landmark}\", {Num(at[0])} m east and {Num(at[1])} m north of the mount's");
        f.AppendLine("# axis (the landmark); the slab top is 0.3 m above the terrain AFC queries. An AFC that reads the catch's waveOffM");
        f.AppendLine("# lands a waved-off ship that far from the catch axis as the tower stands (AfcCatchPoints.toml), not here; this");
        f.AppendLine("# site stays for the LAND AT list and for older AFCs (the catch's divertSite)");
        Kv(f, "id", id);
        Kv(f, "name", d.GetProperty("name").GetString()!);
        if (d.TryGetProperty("group", out JsonElement g))
            Kv(f, "group", g.GetString()!);
        Kv(f, "body", body);
        f.AppendLine($"latitude = {Deg(lat)}");
        f.AppendLine($"longitude = {Deg(lon)}");
        Kv(f, "height", "terrain");
        if (d.TryGetProperty("usableRadius", out JsonElement ur))
            Kv(f, "usableRadius", ur.GetDouble());
        divertIdOfPad[landmark] = id;
        files.SiteCount++;
    }

    static void WriteCatchFiles(CatchFiles files, string modDir)
    {
        if (files.Catches + files.Fittings > 0)
        {
            var sb = new StringBuilder();
            sb.AppendLine("# AfcCatchPoints.toml: catch points and fittings for AdvancedFlightComputer (TARGETS > CATCHES).");
            sb.AppendLine("# Written by KSAStarship tools/Bundle (StarbaseCatch.cs) from model/KSAStarbase.blend and the ship's assets;");
            sb.AppendLine("# edit those, not this. Points in the part's (or subpart's) own assembly frame, KSA +X up, metres.");
            sb.AppendLine("format = 1");
            sb.Append(files.Afc);
            Save(modDir, AfcCatchFileName, sb);
        }
        if (files.SiteCount > 0)
        {
            var sb = new StringBuilder();
            sb.AppendLine("# AfcLandingSites.toml: landing sites for AdvancedFlightComputer (LAND AT, TARGETS > PADS).");
            sb.AppendLine("# Written by KSAStarship tools/Bundle (StarbaseCatch.cs) from model/KSAStarbase.blend; edit that, not this.");
            sb.Append(files.Sites);
            Save(modDir, AfcSitesFileName, sb);
        }
        Console.WriteLine($"  writing {AfcCatchFileName} ({files.Catches} catch, {files.KeepOuts} keep-out, {files.Fittings} fitting) and {AfcSitesFileName} ({files.SiteCount} site)");
    }

    /// <summary>
    /// After a ship bundle: whether the towers file's [[catchPoint]] and AFC's [[fitting]] still match the pins just
    /// written (they are written by `-- starbase`). A note, not a failure: the ship build does not rewrite the tower's files.
    /// </summary>
    public static void NoteStaleCatchPoint(string modDir)
    {
        string towers = Path.Combine(modDir, FileName), afc = Path.Combine(modDir, AfcCatchFileName);
        if (!File.Exists(towers))
            return;
        if (CatchPins(Path.Combine(modDir, "KSAStarshipAssets.xml"), out string why) is not { } pins)
        {
            Console.WriteLine($"  NOTE catch point: {why}; the catch reads the pins from {FileName} (`-- starbase` writes it)");
            return;
        }
        string Norm(string s) => s.Replace("\r\n", "\n");
        bool ok = Norm(File.ReadAllText(towers)).Contains(Norm(CatchPointBlock(pins)))
            && File.Exists(afc) && Norm(File.ReadAllText(afc)).Contains(Norm(FittingBlock(pins)));
        foreach (string nose in ShipPinParts.Skip(1))
            if (CatchPins(Path.Combine(modDir, "KSAStarshipAssets.xml"), out _, nose) is { } np)
                ok &= Norm(File.ReadAllText(towers)).Contains(Norm(CatchPointBlock(np, nose)))
                    && File.Exists(afc) && Norm(File.ReadAllText(afc)).Contains(Norm(FittingBlock(np, nose)));
        if (CatchPins(Path.Combine(modDir, "KSAStarshipAssets.xml"), out _, BoosterPinPart) is { } bp)
            ok &= Norm(File.ReadAllText(towers)).Contains(Norm(CatchPointBlock(bp, BoosterPinPart)))
                && File.Exists(afc) && Norm(File.ReadAllText(afc)).Contains(Norm(FittingBlock(bp, BoosterPinPart)));
        if (!ok)
            Console.WriteLine($"  NOTE the catch pins moved: run `-- starbase` to rewrite {FileName}'s [[catchPoint]] and {AfcCatchFileName}'s [[fitting]]");
        // The corridor as AFC reads it back (`-- starbase` fails on these; here they are notes: the file was edited by hand).
        if (File.Exists(afc))
            foreach (string p in CheckCorridorFile(afc))
                Console.WriteLine($"  NOTE catch corridor: {p}");
    }

    static void Save(string modDir, string name, StringBuilder sb)
        => File.WriteAllText(Path.Combine(modDir, name), sb.ToString().Replace("\r\n", "\n"), new UTF8Encoding(false));

    readonly record struct Placement(double3 Pos, doubleQuat Rot);

    static Placement? SubpartPlacement(XDocument assets, string part, string subpart)
    {
        XElement? p = assets.Root!.Elements("Part").FirstOrDefault(e => (string?)e.Attribute("Id") == part);
        XElement? s = p?.Element("SubParts")?.Elements("SubPart").FirstOrDefault(e => (string?)e.Attribute("Ref") == subpart);
        if (s == null)
            return null;
        XElement? tf = s.Element("Transform");
        return new Placement(Vec3(tf?.Element("Position")), QuaternionEx.CreateFromXyzRadians(Vec3(tf?.Element("Rotation"))));
    }

    static double Attr(XElement? e, string name) =>
        e?.Attribute(name) is { } a ? double.Parse(a.Value, CultureInfo.InvariantCulture) : 0.0;

    static double3 Vec3(XElement? e) => new(Attr(e, "X"), Attr(e, "Y"), Attr(e, "Z"));

    static double Len(double3 v) => Math.Sqrt(v.X * v.X + v.Y * v.Y + v.Z * v.Z);

    static string S(double3 v) => Fmt([v.X, v.Y, v.Z]);

    static string Deg(double v) => v.ToString("0.0#########", CultureInfo.InvariantCulture);
}
