using System.Globalization;

namespace KSAStarbase;

/// <summary>
/// Reads the catch tables of a mod's <see cref="TowerDeclarationFile.FileName"/>: [[catchArms]] (a tower's two catch
/// arms and their drive and clamp) and [[catchPoint]] (a ship part's catch pins; [[catchpoint]] is read the same).
/// <see cref="TowerDeclarationFile"/> skips these tables without a note, and this reads nothing else. A bad entry is
/// left out with one note naming the file and the line, a missing optional key takes its default, and the parse
/// never throws. Format:
/// <code>
/// [[catchArms]]
/// part = "KSAStarbase_Prefab_TowerA"   # the tower part; its [[tower]] may be in any mod's file
/// port = "PORT"                        # the two hinge actuators
/// starboard = "STBD"
/// datumUpM = 0       railFaceM = 4.25
/// padAlongM = 21.5   padUpM = -4.0   padOffsetM = 4.67   padRadiusM = 0.5
/// armTopM = 0        armBottomM = -7.5   railRootAlongM = 9   railTipAlongM = 35   pairClearM = 1   # the pair rule
/// standoffM = 12     gapM = 0.05     blendM = 2.0   closeSlope = 0.25
/// inertia = 7.5e7    torque = 3.18e7 damping = 2e6   catchRate = 12   actuatorLagS = 0.05
/// clampN = 100000    clampMaxN = 300000   clampGain = 0.8   clampFilterS = 0.25
/// clampMaxDeltaM = 0.00025   clampMaxDeltaRate = 0.00005   contactHz = 30   clampRampS = 2
/// railCapPort = "RAILCAP-PORT"   railCapStbd = "RAILCAP-STBD"   # optional: the rail caps' translate actuators, for the eye
/// railCapStrokeM = 0.40   railCapSupport = 0.95   railCapDampingRatio = 1.0   # 0 stroke: no sprung rail
/// railCapRampM = 0.05     railCapFriction = 0.95  railCapFadeS = 1.0
/// snugGapM = 0.02   padSpringRangeM = 0.07   padSpringK = 300000   padSpringC = 150000   padSpringCapN = 15000   # 0 cap: no pad spring
///
/// [[catchPoint]]
/// part = "KSAStarship_Prefab_NoseA"    # the ship part that carries the pins
/// name = "Starship"
/// axisY = 0   axisZ = 0                # the ship axis, part frame (default 0, 0)
/// upX = 1     upY = 0    upZ = 0       # along the axis, up the ship (default +X)
/// pinLineX = 0  pinLineY = 1  pinLineZ = 0   # the pins stand out either side along this (default +Y)
/// pinUndersideX = 2.939   pinReachM = 4.936   pinSphereR = 0.15   pinCentreZ = 0.10
/// bodyRadiusM = 4.5   offsetBelowPinsM = 3.0
/// catchX = -0.061                      # optional; checked against pinUndersideX - offsetBelowPinsM
/// flapParts = "A;B"                    # optional, part ids of the flaps
/// hullBelowM = 33   hullAboveM = 18   # optional: the hull's run down and up the axis from the catch point
/// flapReachM = 3                       # optional: how far past bodyRadiusM the flaps (or fins) reach
/// </code>
/// (One key per line in the file; several are shown on a line here only to keep this short.)
/// </summary>
internal static class CatchDeclarationFile
{
    internal const string ArmsTable = "catchArms";
    internal const string PointTable = "catchPoint";

    /// <summary>The table headers this file reads, which <see cref="TowerDeclarationFile"/> skips without a note.</summary>
    internal static bool IsCatchHeader(string headerNoSpaces)
        => headerNoSpaces is "[[catchArms]]" or "[[catchPoint]]" or "[[catchpoint]]";

    private static readonly HashSet<string> ArmsKeys = new(StringComparer.Ordinal)
    {
        "part", "port", "starboard", "datumUpM", "railFaceM", "padAlongM", "padUpM", "padOffsetM", "padRadiusM",
        "armTopM", "armBottomM", "standoffM", "gapM", "blendM", "closeSlope", "inertia", "torque", "damping", "catchRate",
        "actuatorLagS", "clampN", "clampMaxN", "clampGain", "clampFilterS", "clampMaxDeltaM", "clampMaxDeltaRate",
        "contactHz", "clampRampS", "railCapPort", "railCapStbd", "railCapStrokeM", "railCapSupport", "railCapDampingRatio", "railCapRampM",
        "railCapFriction", "railCapFadeS", "snugGapM", "padSpringRangeM", "padSpringK", "padSpringC", "padSpringCapN",
        "pairClearM", "railRootAlongM", "railTipAlongM",
    };

    private static readonly HashSet<string> PointKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "axisY", "axisZ", "upX", "upY", "upZ", "pinLineX", "pinLineY", "pinLineZ", "pinUndersideX",
        "pinReachM", "pinSphereR", "pinCentreZ", "bodyRadiusM", "offsetBelowPinsM", "catchX", "flapParts", "hullBelowM",
        "hullAboveM", "flapReachM",
    };

    private sealed class Entry(string table, int line)
    {
        public readonly string Table = table;
        public readonly int Line = line;
        public readonly Dictionary<string, (string Value, bool Quoted)> Keys = new(StringComparer.Ordinal);
    }

    /// <summary>Reads the catch tables of the declaration files in these folders, in order; a part declared twice keeps the first.</summary>
    public static void ReadFolders(IEnumerable<(string ModId, string Folder)> folders, List<CatchArmsSpec> arms, List<CatchPointSpec> points, List<string> notes)
    {
        foreach ((string modId, string folder) in folders)
        {
            string path;
            try
            {
                if (string.IsNullOrEmpty(folder))
                    continue;
                path = Path.Combine(folder, TowerDeclarationFile.FileName);
                if (!File.Exists(path))
                    continue;
            }
            catch (Exception)
            {
                continue;
            }
            string source = $"{modId}/{TowerDeclarationFile.FileName}";
            try
            {
                Parse(File.ReadAllLines(path), source, arms, points, notes);
            }
            catch (Exception)
            {
                // The tower parse says that the file could not be read; this adds nothing more.
            }
        }
    }

    /// <summary>Adds the valid catch tables of <paramref name="lines"/>. A part already held is left out with a note.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CatchArmsSpec> arms, List<CatchPointSpec> points, List<string> notes)
    {
        var entries = new List<Entry>();
        Entry? entry = null;
        for (int i = 0; i < lines.Count; i++)
        {
            string line = TomlLines.StripComment(lines[i]).Trim();
            if (line.Length == 0)
                continue;
            if (line[0] == '[')
            {
                string header = line.Replace(" ", "").Replace("\t", "");
                entry = header switch
                {
                    "[[catchArms]]" => new Entry(ArmsTable, i + 1),
                    "[[catchPoint]]" or "[[catchpoint]]" => new Entry(PointTable, i + 1),
                    _ => null,
                };
                if (entry != null)
                    entries.Add(entry);
                continue;
            }
            if (entry == null || !TomlLines.TrySplit(line, out string key, out string value, out bool quoted))
                continue;
            if (entry.Keys.ContainsKey(key))
                notes.Add($"{source}:{i + 1}: '{key}' is given twice in one table, the last value counts.");
            entry.Keys[key] = (value, quoted);
        }
        foreach (Entry e in entries)
        {
            string where = $"{source}:{e.Line}";
            if (e.Table == ArmsTable)
            {
                if (ReadArms(e, where, source, notes) is not { } spec)
                    continue;
                if (arms.Find(a => a.PartId == spec.PartId) is { } earlier)
                    notes.Add($"{where}: the catch arms of '{spec.PartId}' are left out, because {earlier.Source} already declares them.");
                else
                    arms.Add(spec);
            }
            else
            {
                if (ReadPoint(e, where, source, notes) is not { } spec)
                    continue;
                if (points.Find(p => p.PartId == spec.PartId) is { } earlier)
                    notes.Add($"{where}: the catch point of '{spec.PartId}' is left out, because {earlier.Source} already declares it.");
                else
                    points.Add(spec);
            }
        }
    }

    private static CatchArmsSpec? ReadArms(Entry e, string where, string source, List<string> notes)
    {
        var problems = new List<string>();
        string part = Text(e, "part"), port = Text(e, "port"), stbd = Text(e, "starboard");
        if (part.Length == 0)
            problems.Add("no part");
        if (port.Length == 0)
            problems.Add("no port");
        if (stbd.Length == 0)
            problems.Add("no starboard");
        else if (stbd == port)
            problems.Add("the same actuator as port and starboard");
        double datumUp = Num(e, "datumUpM", 0.0, problems);
        double railFace = Num(e, "railFaceM", 4.25, problems, positive: true);
        double padAlong = Num(e, "padAlongM", 21.5, problems, positive: true);
        double padUp = Num(e, "padUpM", -4.0, problems);
        double padOffset = Num(e, "padOffsetM", 4.67, problems, positive: true);
        double padRadius = Num(e, "padRadiusM", 0.5, problems, positive: true);
        double top = Num(e, "armTopM", 0.0, problems);
        double bottom = Num(e, "armBottomM", -7.5, problems);
        if (double.IsFinite(top) && double.IsFinite(bottom) && bottom >= top)
            problems.Add("an armBottomM that is not below its armTopM");
        double standoff = Num(e, "standoffM", CatchArmsSpec.DefaultStandoffM, problems, positive: true);
        double gap = Num(e, "gapM", 0.05, problems, positive: true);
        double blend = Num(e, "blendM", 2.0, problems, positive: true);
        double slope = Num(e, "closeSlope", CatchArmsSpec.DefaultCloseSlope, problems, positive: true);
        ArmDriveSpec d = ArmDriveSpec.Default;
        var drive = new ArmDriveSpec(
            Num(e, "inertia", d.Inertia, problems, positive: true),
            Num(e, "torque", d.Torque, problems, positive: true),
            Num(e, "damping", d.Damping, problems, nonNegative: true),
            Num(e, "catchRate", d.CatchRateDeg, problems, positive: true),
            Num(e, "actuatorLagS", d.LagS, problems, positive: true));
        ClampSpec c = ClampSpec.Default;
        var clamp = new ClampSpec(
            Num(e, "clampN", c.DefaultN, problems, nonNegative: true),
            Num(e, "clampMaxN", c.MaxN, problems, positive: true),
            Num(e, "clampGain", c.GainPerS, problems, nonNegative: true),
            Num(e, "clampFilterS", c.FilterS, problems, positive: true),
            Num(e, "clampMaxDeltaM", c.MaxDeltaM, problems, positive: true),
            Num(e, "clampMaxDeltaRate", c.MaxDeltaRateMps, problems, positive: true),
            Num(e, "contactHz", c.ContactHz, problems, positive: true),
            Num(e, "clampRampS", c.RampS, problems, positive: true));
        if (double.IsFinite(clamp.DefaultN) && double.IsFinite(clamp.MaxN) && clamp.DefaultN > clamp.MaxN)
            problems.Add("a clampN above its clampMaxN");
        StripSpec sd = StripSpec.Default;
        var strips = new StripSpec(
            Num(e, "railCapStrokeM", sd.StrokeM, problems, nonNegative: true),
            Num(e, "railCapSupport", sd.Support, problems, positive: true),
            Num(e, "railCapDampingRatio", sd.DampingRatio, problems, nonNegative: true),
            Num(e, "railCapRampM", sd.RampM, problems, positive: true),
            Num(e, "railCapFriction", sd.Friction, problems, nonNegative: true),
            Num(e, "railCapFadeS", sd.FadeS, problems, positive: true));
        // Fully compressed, the spring may not carry more than the ship: the pins would never come down to the rails.
        if (double.IsFinite(strips.Support) && strips.Support > 1.0)
            problems.Add("a railCapSupport above 1");
        // The most AFC's drop rule allows: a ship stalled on the rail caps at rest falls under its 3 m/s safe drop.
        if (double.IsFinite(strips.StrokeM) && strips.StrokeM > MaxRailCapStrokeM)
            problems.Add($"a railCapStrokeM above {MaxRailCapStrokeM.ToString("0.##", CultureInfo.InvariantCulture)} m");
        string railCapPort = Text(e, "railCapPort"), railCapStbd = Text(e, "railCapStbd");
        if (railCapPort.Length > 0 && (railCapPort == railCapStbd || railCapPort == port || railCapPort == stbd))
            problems.Add("a railCapPort that is another actuator of the catch");
        if (railCapStbd.Length > 0 && (railCapStbd == port || railCapStbd == stbd))
            problems.Add("a railCapStbd that is another actuator of the catch");
        PadSpringSpec pd = PadSpringSpec.Default;
        var pads = new PadSpringSpec(
            Num(e, "padSpringRangeM", pd.RangeM, problems, positive: true),
            Num(e, "padSpringK", pd.Stiffness, problems, nonNegative: true),
            Num(e, "padSpringC", pd.Damping, problems, nonNegative: true),
            Num(e, "padSpringCapN", pd.CapN, problems, nonNegative: true),
            Num(e, "snugGapM", pd.SnugGapM, problems, nonNegative: true));
        // The snug only closes in from the floor's gap, never out past it.
        if (double.IsFinite(pads.SnugGapM) && double.IsFinite(gap) && pads.SnugGapM > gap)
            problems.Add("a snugGapM above its gapM");
        double pairClear = Num(e, "pairClearM", CatchArmsSpec.DefaultPairClearM, problems, nonNegative: true);
        double railRoot = Num(e, "railRootAlongM", 9.0, problems, nonNegative: true);
        double railTip = Num(e, "railTipAlongM", 35.0, problems, positive: true);
        if (double.IsFinite(railRoot) && double.IsFinite(railTip) && railTip <= railRoot)
            problems.Add("a railTipAlongM that is not past its railRootAlongM");
        string label = part.Length > 0 ? $"the catch arms of '{part}'" : "catch arms";
        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} are left out because they have {string.Join(", ", problems)}.");
            return null;
        }
        Unknown(e, where, label, ArmsKeys, notes);
        return new CatchArmsSpec(part, port, stbd, datumUp, railFace, padAlong, padUp, padOffset, padRadius, top, bottom,
            standoff, gap, blend, drive, clamp, source)
        {
            CloseSlope = slope,
            Strips = strips,
            RailCapPort = railCapPort,
            RailCapStarboard = railCapStbd,
            Pads = pads,
            PairClearM = pairClear,
            RailRootAlongM = railRoot,
            RailTipAlongM = railTip,
        };
    }

    /// <summary>The longest rail cap stroke, m: a ship stalled with her pins on the caps at rest drops onto the hard stop at √(2 g S), under AFC's 3 m/s safe drop up to about 0.46 m.</summary>
    internal const double MaxRailCapStrokeM = 0.45;

    private static CatchPointSpec? ReadPoint(Entry e, string where, string source, List<string> notes)
    {
        var problems = new List<string>();
        string part = Text(e, "part");
        if (part.Length == 0)
            problems.Add("no part");
        double axisY = Num(e, "axisY", 0.0, problems), axisZ = Num(e, "axisZ", 0.0, problems);
        TowerVec3 up = Unit(e, "up", new TowerVec3(1, 0, 0), problems);
        TowerVec3 pinLine = Unit(e, "pinLine", new TowerVec3(0, 1, 0), problems);
        if (problems.Count == 0 && Math.Abs(TowerVec3.Dot(up, pinLine)) > 1e-3)
            problems.Add("a pin line that is not square to up");
        double underside = Num(e, "pinUndersideX", double.NaN, problems);
        double reach = Num(e, "pinReachM", double.NaN, problems, positive: true);
        double sphere = Num(e, "pinSphereR", 0.15, problems, positive: true);
        double centreZ = Num(e, "pinCentreZ", 0.0, problems);
        double radius = Num(e, "bodyRadiusM", double.NaN, problems, positive: true);
        double offset = Num(e, "offsetBelowPinsM", 3.0, problems, nonNegative: true);
        double hullBelow = Num(e, "hullBelowM", CatchPointSpec.DefaultHullBelowM, problems, nonNegative: true);
        double hullAbove = Num(e, "hullAboveM", CatchPointSpec.DefaultHullAboveM, problems, nonNegative: true);
        double flapReach = Num(e, "flapReachM", CatchPointSpec.DefaultFlapReachM, problems, nonNegative: true);
        if (double.IsFinite(reach) && double.IsFinite(radius) && double.IsFinite(sphere) && reach - 2.0 * sphere <= radius)
            problems.Add("pins that do not stand out from the hull (pinReachM - 2 pinSphereR must be above bodyRadiusM)");
        string label = part.Length > 0 ? $"the catch point of '{part}'" : "a catch point";
        if (problems.Count > 0)
        {
            notes.Add($"{where}: {label} is left out because it has {string.Join(", ", problems)}.");
            return null;
        }
        if (e.Keys.ContainsKey("catchX"))
        {
            var ignored = new List<string>();
            double catchX = Num(e, "catchX", double.NaN, ignored);
            if (ignored.Count > 0 || Math.Abs(catchX - (underside - offset)) > 1e-3)
                notes.Add($"{where}: {label} gives catchX {Text(e, "catchX")}, which is not pinUndersideX - offsetBelowPinsM ({(underside - offset).ToString("0.###", CultureInfo.InvariantCulture)}); the latter is used.");
        }
        Unknown(e, where, label, PointKeys, notes);
        string[] flaps = Text(e, "flapParts").Split(';', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
        string name = Text(e, "name");
        return new CatchPointSpec(part, name.Length > 0 ? name : part, axisY, axisZ, up, pinLine, underside, reach, sphere,
            centreZ, radius, offset, flaps, source)
        {
            HullBelowM = hullBelow,
            HullAboveM = hullAbove,
            FlapReachM = flapReach,
        };
    }

    private static TowerVec3 Unit(Entry e, string stem, TowerVec3 fallback, List<string> problems)
    {
        string kx = stem + "X", ky = stem + "Y", kz = stem + "Z";
        if (!e.Keys.ContainsKey(kx) && !e.Keys.ContainsKey(ky) && !e.Keys.ContainsKey(kz))
            return fallback;
        var v = new TowerVec3(Num(e, kx, 0.0, problems), Num(e, ky, 0.0, problems), Num(e, kz, 0.0, problems));
        double length = v.Length();
        if (!(length > 1e-9) || !double.IsFinite(length))
        {
            problems.Add($"a {stem} of zero length");
            return fallback;
        }
        return v * (1.0 / length);
    }

    private static void Unknown(Entry e, string where, string label, HashSet<string> known, List<string> notes)
    {
        var unknown = e.Keys.Keys.Where(k => !known.Contains(k)).ToList();
        if (unknown.Count > 0)
            notes.Add($"{where}: {label} has keys that KSAStarbase does not read: {string.Join(", ", unknown)}.");
    }

    private static string Text(Entry e, string key) => e.Keys.TryGetValue(key, out var v) ? v.Value.Trim() : "";

    // A missing key takes its fallback; NaN as the fallback makes the key required.
    private static double Num(Entry e, string key, double fallback, List<string> problems, bool positive = false, bool nonNegative = false)
    {
        if (!e.Keys.TryGetValue(key, out var v))
        {
            if (double.IsNaN(fallback))
                problems.Add("no " + key);
            return fallback;
        }
        if (v.Quoted || !double.TryParse(v.Value.Trim().Replace("_", ""), NumberStyles.Float, CultureInfo.InvariantCulture, out double x)
            || !double.IsFinite(x) || Math.Abs(x) > TowerDeclarationFile.MaxMagnitude * 1e3)
        {
            problems.Add($"{key} '{v.Value}', which is not a number");
            return double.NaN;
        }
        if (positive && x <= 0.0)
            problems.Add($"a {key} that is not above zero");
        else if (nonNegative && x < 0.0)
            problems.Add($"a {key} below zero");
        return x;
    }
}

/// <summary>The catch arms and catch points of every enabled mod, read with the tower declarations. Lookups from any thread.</summary>
internal static class CatchRegistry
{
    private static CatchArmsSpec[] _arms = [];
    private static CatchPointSpec[] _points = [];

    internal static IReadOnlyList<CatchArmsSpec> Arms => Volatile.Read(ref _arms);

    internal static IReadOnlyList<CatchPointSpec> Points => Volatile.Read(ref _points);

    internal static CatchArmsSpec? ArmsOf(string? towerPartId)
    {
        if (string.IsNullOrEmpty(towerPartId))
            return null;
        foreach (CatchArmsSpec a in Volatile.Read(ref _arms))
            if (a.PartId == towerPartId)
                return a;
        return null;
    }

    internal static CatchPointSpec? PointOf(string? partId)
    {
        if (string.IsNullOrEmpty(partId))
            return null;
        foreach (CatchPointSpec p in Volatile.Read(ref _points))
            if (p.PartId == partId)
                return p;
        return null;
    }

    internal static bool AnyPoint => Volatile.Read(ref _points).Length > 0;

    /// <summary>Keeps the catch arms whose tower is declared and whose two actuators are hinges of it, with a note for each one left out.</summary>
    internal static void Set(List<CatchArmsSpec> arms, List<CatchPointSpec> points, IReadOnlyList<TowerSpec> towers, List<string> notes)
    {
        var kept = new List<CatchArmsSpec>();
        foreach (CatchArmsSpec a in arms)
        {
            TowerSpec? tower = towers.FirstOrDefault(t => t.PartId == a.PartId);
            string why = tower == null ? "no [[tower]] declares that part"
                : !IsHinge(tower, a.Port) ? $"'{a.Port}' is not a hinge actuator of it"
                : !IsHinge(tower, a.Starboard) ? $"'{a.Starboard}' is not a hinge actuator of it"
                : "";
            if (why.Length > 0)
            {
                notes.Add($"{a.Source}: the catch arms of '{a.PartId}' are left out, because {why}.");
                continue;
            }
            // A rail cap actuator the tower does not have (a prefab built before the rail caps) costs only the look: the
            // spring is a force on the ship, so the arms are kept and their caps' spring runs with nothing to show it.
            foreach ((string cap, string arm) in new[] { (a.RailCapPort, a.Port), (a.RailCapStarboard, a.Starboard) })
            {
                if (cap.Length == 0 || !a.Strips.Enabled)
                    continue;
                string capWhy = RailCapActuatorProblem(tower!, cap, arm);
                if (capWhy.Length > 0)
                    notes.Add($"{a.Source}: the rail cap '{cap}' of '{a.PartId}' is not shown, because {capWhy}; its spring still works.");
            }
            kept.Add(a);
        }
        Volatile.Write(ref _arms, kept.ToArray());
        Volatile.Write(ref _points, points.ToArray());
    }

    private static bool IsHinge(TowerSpec tower, string name)
        => tower.IndexOf(name) is int i and >= 0 && tower.Actuators[i].Kind == ActuatorKind.Hinge;

    /// <summary>Why <paramref name="cap"/> cannot show the rail cap of <paramref name="arm"/>: no such actuator, not a translate, or not riding that arm; empty when it can.</summary>
    internal static string RailCapActuatorProblem(TowerSpec tower, string cap, string arm)
    {
        int i = tower.IndexOf(cap);
        if (i < 0)
            return "the tower has no actuator of that name";
        ActuatorSpec s = tower.Actuators[i];
        if (s.Kind != ActuatorKind.Translate)
            return "it is not a translate actuator";
        if (s.Parent < 0 || tower.Actuators[s.Parent].Name != arm)
            return $"it does not ride '{arm}'";
        return "";
    }

    /// <summary>Whether <paramref name="actuator"/> is a rail cap of the tower <paramref name="towerPartId"/> (named by its [[catchArms]]).</summary>
    internal static bool IsRailCap(string? towerPartId, string actuator)
        => ArmsOf(towerPartId) is { } a && actuator.Length > 0 && (actuator == a.RailCapPort || actuator == a.RailCapStarboard);

    internal static void Reset()
    {
        Volatile.Write(ref _arms, []);
        Volatile.Write(ref _points, []);
    }
}
