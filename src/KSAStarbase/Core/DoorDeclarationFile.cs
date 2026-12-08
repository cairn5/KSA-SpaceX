using System.Globalization;

namespace KSAStarbase;

/// <summary>
/// One door from a mod's <see cref="DoorDeclarationFile"/>: subparts of a part that swing as one about a hinge line.
/// <see cref="Pivot"/> and <see cref="Axis"/> are in the part's frame (KSA's, +X up the ship), metres; the door opens by
/// turning positively (right hand) about the unit <see cref="Axis"/>, from 0 (closed, as the part is built) to
/// <see cref="OpenDeg"/>, at <see cref="RateDps"/>.
/// </summary>
internal sealed record DoorSpec(
    string PartId,
    string Name,
    string Group,
    string[] Subparts,
    TowerVec3 Pivot,
    TowerVec3 Axis,
    double OpenDeg,
    double RateDps,
    string Source)
{
    public string Key => PartId + "/" + Name;
}

/// <summary>
/// Reads <see cref="FileName"/> (tools/Bundle writes it from the .blend's hinge empties): a format line and a list of
/// [[door]] tables, the TOML subset that <see cref="TomlLines"/> reads. A bad entry is left out with one note that
/// names the file and the line, and the parse never throws.
/// </summary>
internal static class DoorDeclarationFile
{
    public const string FileName = "KSAStarshipDoors.toml";
    public const int Format = 1;
    public const double MaxRateDps = 90.0;
    public const double MaxOffset = 1000.0;

    private static readonly HashSet<string> DoorKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "group", "subparts", "pivotX", "pivotY", "pivotZ", "axisX", "axisY", "axisZ", "open", "rate",
    };

    private sealed class Entry(int line)
    {
        public readonly int Line = line;
        public readonly Dictionary<string, (string Value, bool Quoted)> Keys = new(StringComparer.Ordinal);
    }

    /// <summary>Parses one file's lines into <paramref name="into"/>; a door whose key is already there is left out with a note.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<DoorSpec> into, List<string> notes)
    {
        var entries = new List<Entry>();
        Entry? current = null;
        string? format = null;
        bool otherTable = false;
        for (int i = 0; i < lines.Count; i++)
        {
            int lineNumber = i + 1;
            string line = TomlLines.StripComment(lines[i]).Trim();
            if (line.Length == 0)
                continue;
            if (line.StartsWith('['))
            {
                if (line == "[[door]]")
                {
                    current = new Entry(lineNumber);
                    entries.Add(current);
                    otherTable = false;
                }
                else
                {
                    notes.Add($"{source} line {lineNumber}: table {line} is not [[door]], so it is skipped");
                    current = null;
                    otherTable = true;
                }
                continue;
            }
            if (otherTable)
                continue;
            if (!TomlLines.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"{source} line {lineNumber}: not key = value");
                continue;
            }
            if (current == null)
            {
                if (key == "format")
                    format = value;
                else
                    notes.Add($"{source} line {lineNumber}: key {key} outside a [[door]]");
                continue;
            }
            if (!DoorKeys.Contains(key))
            {
                notes.Add($"{source} line {lineNumber}: unknown key {key}");
                continue;
            }
            if (!current.Keys.TryAdd(key, (value, quoted)))
                notes.Add($"{source} line {lineNumber}: key {key} given twice, the first is kept");
        }

        if (format == null || !int.TryParse(format, NumberStyles.Integer, CultureInfo.InvariantCulture, out int f) || f != Format)
        {
            notes.Add($"{source}: format is {format ?? "missing"}, and this build reads {Format}; no door is read from it");
            return;
        }
        foreach (Entry e in entries)
        {
            string where = $"{source} line {e.Line}";
            if (Read(e, where, notes) is not { } spec)
                continue;
            if (into.Exists(d => d.Key == spec.Key))
            {
                notes.Add($"{where}: door {spec.Name} of {spec.PartId} is declared already, so this one is left out");
                continue;
            }
            into.Add(spec);
        }
    }

    private static DoorSpec? Read(Entry e, string where, List<string> notes)
    {
        string Str(string key) => e.Keys.TryGetValue(key, out var v) ? v.Value.Trim() : "";
        bool Num(string key, out double value)
        {
            value = double.NaN;
            return e.Keys.TryGetValue(key, out var v) && !v.Quoted
                && double.TryParse(v.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out value) && double.IsFinite(value);
        }

        string part = Str("part"), name = Str("name");
        if (part.Length == 0 || name.Length == 0)
        {
            notes.Add($"{where}: a door needs a part and a name");
            return null;
        }
        string[] subparts = Str("subparts").Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
        if (subparts.Length == 0 || subparts.Distinct(StringComparer.Ordinal).Count() != subparts.Length)
        {
            notes.Add($"{where}: door {name} needs one or more different subparts");
            return null;
        }
        if (!Num("pivotX", out double px) || !Num("pivotY", out double py) || !Num("pivotZ", out double pz)
            || !Num("axisX", out double ax) || !Num("axisY", out double ay) || !Num("axisZ", out double az))
        {
            notes.Add($"{where}: door {name} needs pivotX/Y/Z and axisX/Y/Z as numbers");
            return null;
        }
        var pivot = new TowerVec3(px, py, pz);
        var axis = new TowerVec3(ax, ay, az);
        double len = axis.Length();
        if (pivot.Length() > MaxOffset || !(len > 1e-6))
        {
            notes.Add($"{where}: door {name} has its pivot more than {MaxOffset} m out or no axis");
            return null;
        }
        if (!Num("open", out double open) || !(open > 0.0 && open <= 180.0))
        {
            notes.Add($"{where}: door {name} needs open in (0, 180] degrees");
            return null;
        }
        if (!Num("rate", out double rate) || !(rate > 0.0 && rate <= MaxRateDps))
        {
            notes.Add($"{where}: door {name} needs rate in (0, {MaxRateDps}] degrees per second");
            return null;
        }
        return new DoorSpec(part, name, Str("group"), subparts, pivot, axis * (1.0 / len), open, rate, where);
    }
}

/// <summary>A door's angle stepping toward its target at its rate, in sim seconds. Pure.</summary>
internal static class DoorMotion
{
    /// <summary>The angle after <paramref name="dt"/> s from <paramref name="current"/> toward <paramref name="target"/>, both clamped to [0, open].</summary>
    public static double Step(double current, double target, double rateDps, double openDeg, double dt)
    {
        current = Math.Clamp(double.IsFinite(current) ? current : 0.0, 0.0, openDeg);
        target = Math.Clamp(double.IsFinite(target) ? target : current, 0.0, openDeg);
        double reach = Math.Max(0.0, rateDps * (double.IsFinite(dt) ? dt : 0.0));
        double gap = target - current;
        return Math.Abs(gap) <= reach ? target : current + Math.Sign(gap) * reach;
    }

    /// <summary>
    /// Where a door subpart goes at <paramref name="angleDeg"/> open: its rest pose (as the part was built) turned about
    /// the door's hinge line, as a tower hinge turns its subpart (<see cref="TowerKinematics.Hinge"/>).
    /// </summary>
    public static (TowerVec3 Position, TowerQuat Rotation) Pose(DoorSpec door, double angleDeg, TowerVec3 restPosition, TowerQuat restRotation)
    {
        TowerRigid d = TowerKinematics.Hinge(door.Axis, door.Pivot, angleDeg * TowerKinematics.DegToRad);
        return (d.Apply(restPosition), TowerQuat.Then(restRotation, d.R));
    }

    /// <summary>Whether an angle change is worth a new pose: a hundredth of a degree, or the end of the travel.</summary>
    public static bool ShouldPose(double applied, double current, double target)
        => Math.Abs(current - applied) >= 0.01 || (current == target && current != applied);
}
