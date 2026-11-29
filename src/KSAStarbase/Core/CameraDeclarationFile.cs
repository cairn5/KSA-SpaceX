using System.Globalization;
namespace KSAStarbase;

/// <summary>
/// One GoPro-style camera mount from a mod's <see cref="CameraDeclarationFile"/>: a camera fixed to a part, or to one
/// of its subparts so it moves with it (a flap, the tower carriage). Position and axes are in the frame of the part or
/// subpart it rides, metres; for a subpart that is its mesh frame, with the subpart's own rotation. The camera looks
/// along <see cref="Forward"/>, or, with <see cref="Aim"/>, at that point on <see cref="AimSubpart"/> (or on the part
/// when that is empty), followed each frame. <see cref="Up"/> is the picture's up, kept square to the look direction.
/// </summary>
internal sealed record CameraMountSpec(
    string PartId,
    string Name,
    string Subpart,
    TowerVec3 Position,
    TowerVec3 Forward,
    TowerVec3 Up,
    string AimSubpart,
    TowerVec3? Aim,
    double FovDeg,
    int Width,
    int Height,
    string Source)
{
    /// <summary>The stable key of a mount: its part and its name.</summary>
    public string Key => PartId + "/" + Name;
}

/// <summary>
/// Reads <see cref="FileName"/>: a format line and a list of [[camera]] tables, the TOML subset that
/// <see cref="TomlLines"/> reads. A bad entry is left out with one note that names the file and the line, and the
/// parse never throws. Hand-written for now; tools/Bundle could write it from Blender empties later.
/// </summary>
internal static class CameraDeclarationFile
{
    public const string FileName = "KSAStarshipCameras.toml";
    public const int Format = 1;

    /// <summary>The game's own FOV key range, degrees (Camera.ChangeFieldOfView).</summary>
    public const double MinFovDeg = 15.0, MaxFovDeg = 120.0;

    public const double DefaultFovDeg = 70.0;
    public const int DefaultWidth = 640, DefaultHeight = 360;
    public const int MinSize = 64, MaxSize = 4096;

    /// <summary>A mount further than this from its part's origin is a typo (the tower is about 150 m tall).</summary>
    public const double MaxOffset = 1000.0;

    private const string CameraTable = "camera";

    private static readonly HashSet<string> CameraKeys = new(StringComparer.Ordinal)
    {
        "part", "name", "subpart", "posX", "posY", "posZ", "fwdX", "fwdY", "fwdZ", "upX", "upY", "upZ",
        "aimSubpart", "aimX", "aimY", "aimZ", "fov", "width", "height",
    };

    private sealed class Entry(int line)
    {
        public readonly int Line = line;
        public readonly Dictionary<string, (string Value, bool Quoted)> Keys = new(StringComparer.Ordinal);
    }

    /// <summary>
    /// Parses the lines of one file into <paramref name="into"/>, notes into <paramref name="notes"/>. A mount whose
    /// key (part and name) is already in <paramref name="into"/> is left out with a note.
    /// </summary>
    public static void Parse(IReadOnlyList<string> lines, string source, List<CameraMountSpec> into, List<string> notes)
    {
        var entries = new List<Entry>();
        Entry? current = null;
        string? format = null;
        bool formatQuoted = false;
        bool inOtherTable = false;
        for (int i = 0; i < lines.Count; i++)
        {
            int lineNumber = i + 1;
            string line = TomlLines.StripComment(lines[i]).Trim();
            if (line.Length == 0)
                continue;
            if (line.StartsWith('['))
            {
                if (line == "[[" + CameraTable + "]]")
                {
                    current = new Entry(lineNumber);
                    entries.Add(current);
                    inOtherTable = false;
                }
                else
                {
                    notes.Add($"{source}:{lineNumber}: the table '{line}' is not one KSAStarbase reads ([[camera]]), so its keys are ignored.");
                    current = null;
                    inOtherTable = true;
                }
                continue;
            }
            if (!TomlLines.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add($"{source}:{lineNumber}: '{line}' is not key = value, so it is ignored.");
                continue;
            }
            if (current == null)
            {
                if (inOtherTable)
                    continue;
                if (key == "format")
                {
                    format = value;
                    formatQuoted = quoted;
                }
                else
                {
                    notes.Add($"{source}:{lineNumber}: '{key}' is outside any [[camera]] table, so it is ignored.");
                }
                continue;
            }
            if (!CameraKeys.Contains(key))
            {
                notes.Add($"{source}:{lineNumber}: [[camera]] has no key '{key}', so it is ignored.");
                continue;
            }
            if (!current.Keys.TryAdd(key, (value, quoted)))
                notes.Add($"{source}:{lineNumber}: '{key}' is given twice in one [[camera]]; the first is kept.");
        }

        if (format == null)
        {
            if (entries.Count > 0)
                notes.Add($"{source}: no format line; read as format {Format}.");
        }
        else if (formatQuoted || !int.TryParse(format, NumberStyles.Integer, CultureInfo.InvariantCulture, out int version) || version < 1)
        {
            notes.Add($"{source}: the format '{format}' is not a whole number, so the file is not read.");
            return;
        }
        else if (version > Format)
        {
            notes.Add($"{source}: format {version} is newer than this KSAStarbase reads ({Format}), so the file is not read.");
            return;
        }

        foreach (Entry e in entries)
        {
            CameraMountSpec? spec = Build(e, source, notes);
            if (spec == null)
                continue;
            if (into.Any(m => m.Key == spec.Key))
            {
                notes.Add($"{source}:{e.Line}: the camera '{spec.Name}' on '{spec.PartId}' is declared already, so this one is left out.");
                continue;
            }
            into.Add(spec);
        }
    }

    private static CameraMountSpec? Build(Entry e, string source, List<string> notes)
    {
        string where = $"{source}:{e.Line}";
        string part = Text(e, "part");
        if (part.Length == 0)
        {
            notes.Add($"{where}: a [[camera]] with no part is left out.");
            return null;
        }
        string name = Text(e, "name");
        if (name.Length == 0)
        {
            notes.Add($"{where}: a [[camera]] with no name is left out.");
            return null;
        }
        string label = $"the camera '{name}'";

        if (!TryVector(e, "pos", TowerVec3.Zero, MaxOffset, where, label, notes, out TowerVec3 position))
            return null;
        if (!TryVector(e, "up", new TowerVec3(1.0, 0.0, 0.0), MaxOffset, where, label, notes, out TowerVec3 up))
            return null;

        bool hasAim = e.Keys.ContainsKey("aimX") || e.Keys.ContainsKey("aimY") || e.Keys.ContainsKey("aimZ");
        bool hasForward = e.Keys.ContainsKey("fwdX") || e.Keys.ContainsKey("fwdY") || e.Keys.ContainsKey("fwdZ");
        string aimSubpart = Text(e, "aimSubpart");
        TowerVec3? aim = null;
        TowerVec3 forward = new(0.0, 0.0, -1.0);
        if (hasAim)
        {
            if (hasForward)
                notes.Add($"{where}: {label} gives both an aim point and fwd; it aims, and fwd is ignored.");
            if (!TryVector(e, "aim", TowerVec3.Zero, MaxOffset, where, label, notes, out TowerVec3 aimPoint))
                return null;
            aim = aimPoint;
        }
        else
        {
            if (aimSubpart.Length > 0)
                notes.Add($"{where}: {label} names an aimSubpart but no aim point, so it looks along fwd.");
            aimSubpart = "";
            if (!hasForward)
            {
                notes.Add($"{where}: {label} has neither fwd nor an aim point, so it is left out.");
                return null;
            }
            if (!TryVector(e, "fwd", TowerVec3.Zero, MaxOffset, where, label, notes, out forward))
                return null;
            if (forward.Length() < 1e-6)
            {
                notes.Add($"{where}: {label} has a zero fwd, so it is left out.");
                return null;
            }
            if (!TryLookBasis(forward, up, out _, out _))
            {
                notes.Add($"{where}: {label} has up along fwd (or a zero up), so it is left out.");
                return null;
            }
        }
        if (up.Length() < 1e-6)
        {
            notes.Add($"{where}: {label} has a zero up, so it is left out.");
            return null;
        }

        double fov = DefaultFovDeg;
        if (e.Keys.ContainsKey("fov"))
        {
            if (!TryNumberKey(e, "fov", out fov))
            {
                notes.Add($"{where}: {label} has a fov that is not a number, so it is left out.");
                return null;
            }
            if (fov < MinFovDeg || fov > MaxFovDeg)
            {
                double clamped = Math.Clamp(fov, MinFovDeg, MaxFovDeg);
                notes.Add($"{where}: {label} asks for a fov of {fov.ToString(CultureInfo.InvariantCulture)} deg; it uses {clamped.ToString(CultureInfo.InvariantCulture)} ({MinFovDeg}-{MaxFovDeg}).");
                fov = clamped;
            }
        }

        if (!TrySize(e, "width", DefaultWidth, where, label, notes, out int width)
            || !TrySize(e, "height", DefaultHeight, where, label, notes, out int height))
            return null;

        return new CameraMountSpec(part, name, Text(e, "subpart"), position, forward, up, aimSubpart, aim, fov, width, height, source);
    }

    /// <summary>
    /// The camera's look and picture-up directions, unit length and square to each other, from a look direction and
    /// an up hint. False when either is zero or the hint is (nearly) along the look.
    /// </summary>
    public static bool TryLookBasis(TowerVec3 forward, TowerVec3 upHint, out TowerVec3 unitForward, out TowerVec3 unitUp)
    {
        unitForward = unitUp = TowerVec3.Zero;
        double f = forward.Length(), u = upHint.Length();
        if (!(f > 1e-9) || !(u > 1e-9) || !double.IsFinite(f) || !double.IsFinite(u))
            return false;
        TowerVec3 fw = new(forward.X / f, forward.Y / f, forward.Z / f);
        TowerVec3 uh = new(upHint.X / u, upHint.Y / u, upHint.Z / u);
        double along = TowerVec3.Dot(fw, uh);
        TowerVec3 square = new(uh.X - along * fw.X, uh.Y - along * fw.Y, uh.Z - along * fw.Z);
        double s = square.Length();
        if (s < 0.05)
            return false;
        unitForward = fw;
        unitUp = new TowerVec3(square.X / s, square.Y / s, square.Z / s);
        return true;
    }

    private static string Text(Entry e, string key) => e.Keys.TryGetValue(key, out var v) ? v.Value.Trim() : "";

    private static bool TryNumberKey(Entry e, string key, out double x)
    {
        x = 0.0;
        return e.Keys.TryGetValue(key, out var v) && !v.Quoted
            && double.TryParse(v.Value.Trim().Replace("_", ""), NumberStyles.Float, CultureInfo.InvariantCulture, out x)
            && double.IsFinite(x);
    }

    private static bool TryVector(Entry e, string stem, TowerVec3 fallback, double max, string where, string label, List<string> notes, out TowerVec3 v)
    {
        v = fallback;
        string[] keys = [stem + "X", stem + "Y", stem + "Z"];
        if (!keys.Any(e.Keys.ContainsKey))
            return true;
        var c = new double[3];
        for (int i = 0; i < 3; i++)
        {
            if (!e.Keys.ContainsKey(keys[i]))
                continue;
            if (!TryNumberKey(e, keys[i], out c[i]) || Math.Abs(c[i]) > max)
            {
                notes.Add($"{where}: {label} has a {keys[i]} that is not a number within {max.ToString(CultureInfo.InvariantCulture)}, so it is left out.");
                return false;
            }
        }
        v = new TowerVec3(c[0], c[1], c[2]);
        return true;
    }

    private static bool TrySize(Entry e, string key, int fallback, string where, string label, List<string> notes, out int size)
    {
        size = fallback;
        if (!e.Keys.ContainsKey(key))
            return true;
        if (!TryNumberKey(e, key, out double x) || x != Math.Floor(x) || x < MinSize || x > MaxSize)
        {
            notes.Add($"{where}: {label} has a {key} that is not a whole number of pixels from {MinSize} to {MaxSize}, so it is left out.");
            return false;
        }
        size = (int)x;
        return true;
    }
}
