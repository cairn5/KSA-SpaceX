using System.Globalization;

namespace KSAStarbase;

/// <summary>
/// One floodlight of a static object, from a mod's <see cref="PadLightFile"/>: position and aim point in the object's
/// frame (+X up from grade, +Y east, +Z north), metres; half angles in degrees.
/// </summary>
internal sealed record PadLightSpec(
    string ObjectId,
    string Name,
    TowerVec3 Position,
    TowerVec3 Aim,
    double Range,
    double Intensity,
    double InnerDeg,
    double OuterDeg,
    TowerVec3 Color,
    double Glow)
{
    /// <summary>The unit direction the lamp shines along.</summary>
    public TowerVec3 Direction
    {
        get
        {
            TowerVec3 d = new(Aim.X - Position.X, Aim.Y - Position.Y, Aim.Z - Position.Z);
            double l = d.Length();
            return new TowerVec3(d.X / l, d.Y / l, d.Z / l);
        }
    }
}

/// <summary>
/// Reads <see cref="FileName"/>: a format line and a list of [[light]] tables, the TOML subset that
/// <see cref="TomlLines"/> reads. A bad entry is left out with one note that names the file and the line, and the
/// parse never throws. Also the rule for when the lights are on (<see cref="Factor"/>). Pure.
/// </summary>
internal static class PadLightFile
{
    public const string FileName = "KSAStarbaseLights.toml";
    public const int Format = 1;

    /// <summary>The sun's height above the pad's horizon where the lights start to come on, degrees; full at 0.</summary>
    public const double SunOnDeg = 8.0;

    /// <summary>The camera distance over which the lights fade out, metres.</summary>
    public const double FadeStartM = 8000.0, FadeEndM = 12000.0;

    private static readonly string[] TextKeys = ["object", "name"];

    // key, its least and most, and its value when left out (null: it must be given)
    private static readonly Dictionary<string, (double Min, double Max, double? Default)> NumberKeys = new(StringComparer.Ordinal)
    {
        ["posX"] = (-5000, 5000, null), ["posY"] = (-5000, 5000, null), ["posZ"] = (-5000, 5000, null),
        ["aimX"] = (-5000, 5000, null), ["aimY"] = (-5000, 5000, null), ["aimZ"] = (-5000, 5000, null),
        ["range"] = (1, 5000, 320), ["intensity"] = (0, 1e6, 9000),
        ["inner"] = (0, 89, 40), ["outer"] = (1, 89, 66),
        ["red"] = (0, 1, 1), ["green"] = (0, 1, 1), ["blue"] = (0, 1, 1),
        ["glow"] = (0, 1e4, 0),
    };

    private sealed class Entry(int line)
    {
        public readonly int Line = line;
        public readonly Dictionary<string, string> Text = new(StringComparer.Ordinal);
        public readonly Dictionary<string, double> Numbers = new(StringComparer.Ordinal);
        public bool Bad;
    }

    /// <summary>How bright the lights are, 0 to 1, for the sun's elevation at the pad (degrees) and the camera's distance to it (metres).</summary>
    public static double Factor(double sunElevationDeg, double distanceM) =>
        Math.Clamp((SunOnDeg - sunElevationDeg) / SunOnDeg, 0.0, 1.0)
        * Math.Clamp((FadeEndM - distanceM) / (FadeEndM - FadeStartM), 0.0, 1.0);

    /// <summary>Parses the lines of one file into <paramref name="into"/>, notes into <paramref name="notes"/>.</summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<PadLightSpec> into, List<string> notes)
    {
        var entries = new List<Entry>();
        Entry? current = null;
        for (int i = 0; i < lines.Count; i++)
        {
            string where = $"{source}:{i + 1}";
            string line = TomlLines.StripComment(lines[i]).Trim();
            if (line.Length == 0)
                continue;
            if (line.StartsWith('['))
            {
                current = new Entry(i + 1);
                if (line == "[[light]]")
                    entries.Add(current);
                else
                    notes.Add($"{where}: the table '{line}' is not one KSAStarbase reads ([[light]]), so it is ignored.");
                continue;
            }
            if (!TomlLines.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"{where}: '{line}' is not key = value, so it is ignored.");
                continue;
            }
            if (current == null)
            {
                if (key != "format")
                    notes.Add($"{where}: '{key}' is outside any [[light]] table, so it is ignored.");
                else if (quoted || !int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out int version) || version != Format)
                {
                    notes.Add($"{where}: the format '{value}' is not the one this KSAStarbase reads ({Format}), so the file is not read.");
                    return;
                }
                continue;
            }
            if (TextKeys.Contains(key))
            {
                current.Text[key] = value.Trim();
            }
            else if (!NumberKeys.TryGetValue(key, out var rule))
            {
                notes.Add($"{where}: [[light]] has no key '{key}', so it is ignored.");
            }
            else if (quoted || !double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out double x)
                || !(x >= rule.Min && x <= rule.Max))
            {
                notes.Add(FormattableString.Invariant($"{where}: {key} is not a number from {rule.Min} to {rule.Max}, so its light is left out."));
                current.Bad = true;
            }
            else
            {
                current.Numbers[key] = x;
            }
        }

        foreach (Entry e in entries)
        {
            if (e.Bad)
                continue;
            string where = $"{source}:{e.Line}";
            string? missing = TextKeys.FirstOrDefault(k => e.Text.GetValueOrDefault(k, "").Length == 0)
                ?? NumberKeys.Where(k => k.Value.Default == null && !e.Numbers.ContainsKey(k.Key)).Select(k => k.Key).FirstOrDefault();
            if (missing != null)
            {
                notes.Add($"{where}: a [[light]] with no {missing} is left out.");
                continue;
            }
            double N(string key) => e.Numbers.TryGetValue(key, out double x) ? x : NumberKeys[key].Default!.Value;
            var spec = new PadLightSpec(e.Text["object"], e.Text["name"],
                new TowerVec3(N("posX"), N("posY"), N("posZ")), new TowerVec3(N("aimX"), N("aimY"), N("aimZ")),
                N("range"), N("intensity"), N("inner"), N("outer"),
                new TowerVec3(N("red"), N("green"), N("blue")), N("glow"));
            string? wrong =
                !(spec.Direction.Length() > 0.5) ? "aims at its own position"
                : spec.InnerDeg >= spec.OuterDeg ? "has an inner angle that is not below its outer"
                : into.Any(l => l.ObjectId == spec.ObjectId && l.Name == spec.Name) ? "is declared already"
                : null;
            if (wrong != null)
                notes.Add($"{where}: the light '{spec.Name}' {wrong}, so it is left out.");
            else
                into.Add(spec);
        }
    }
}
