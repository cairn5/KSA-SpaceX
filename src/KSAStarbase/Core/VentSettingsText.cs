using System.Globalization;
using System.Text;

namespace KSAStarbase;

/// <summary>
/// The vent plume's text forms: the settings file (ksastarship-vent.toml in the loaded mod folder), the one-line
/// "Copy values" string, the "Copy XML" emitter blocks (strands and core) for mod/KSAStarshipVents.xml and the
/// "Copy TOML" vent snippet.
/// Invariant culture throughout. Pure, and the readers never throw on bad input: each problem is one note.
/// </summary>
internal static class VentSettingsText
{
    /// <summary>
    /// The settings file's format number. A file with another number is not read, except format 1 (the first release's
    /// single emitter of puffs), whose placement and modes are read and whose look is left for the wispy default.
    /// </summary>
    public const int Format = 2;

    /// <summary>The first release's format: its look was tuned for one emitter of big puffs, so only its placement is read.</summary>
    public const int LegacyFormat = 1;

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    #region Settings file

    /// <summary>The settings file: every value but Enabled, one key = value per line.</summary>
    public static void Write(TextWriter w, VentSettings s)
    {
        w.WriteLine("# KSAStarship vent plume tuning, written by KSAStarbase.dll (Mods > KSAStarship > Vent plume).");
        w.WriteLine("# Enabled is not kept: the vent starts off every session. Delete this file to go back to the defaults.");
        w.WriteLine("format = " + Format.ToString(Inv));
        w.WriteLine("controlled_only = " + Bool(s.ControlledOnly));
        w.WriteLine("mirror_pair = " + Bool(s.MirrorPair));
        w.WriteLine("auto_lee = " + Bool(s.AutoLee));
        foreach (VentKnob k in VentSettings.Knobs)
            w.WriteLine(k.Key + " = " + k.Get(s).ToString("R", Inv));
    }

    public static string Write(VentSettings s)
    {
        var w = new StringWriter(Inv);
        Write(w, s);
        return w.ToString();
    }

    /// <summary>
    /// Reads a settings file into <paramref name="s"/>. An unknown key, an unreadable value or a line that is not
    /// key = value is skipped with a note; an out-of-range value is clamped with a note. A file of another format is
    /// not read at all (one note, <paramref name="s"/> unchanged, returns false). Enabled is never read.
    /// </summary>
    public static bool Read(IEnumerable<string> lines, VentSettings s, List<string> notes)
    {
        List<string> all = lines.ToList();
        bool legacy = IsLegacy(all);
        int skippedLook = 0;
        var read = new VentSettings();
        read.CopyFrom(s);
        int n = 0;
        foreach (string raw in all)
        {
            n++;
            string line = TomlLines.StripComment(raw).Trim();
            if (line.Length == 0)
                continue;
            if (!TomlLines.TrySplit(line, out string key, out string value, out bool quoted))
            {
                notes.Add(Fmt("line {0}: not key = value, skipped.", n));
                continue;
            }
            switch (key)
            {
                case "format":
                    if (quoted || !int.TryParse(value, NumberStyles.Integer, Inv, out int format) || (format != Format && format != LegacyFormat))
                    {
                        notes.Add(Fmt("line {0}: format {1} is not the format {2} this build reads, so the file is not read and the defaults stay.", n, value, Format));
                        return false;
                    }
                    continue;
                case "enabled":
                    notes.Add(Fmt("line {0}: enabled is not read: the vent starts off every session.", n));
                    continue;
                case "controlled_only":
                case "mirror_pair":
                case "auto_lee":
                    if (quoted || !TryBool(value, out bool b))
                    {
                        notes.Add(Fmt("line {0}: {1} = {2} is not true or false, skipped.", n, key, value));
                        continue;
                    }
                    if (key == "controlled_only")
                        read.ControlledOnly = b;
                    else if (key == "mirror_pair")
                        read.MirrorPair = b;
                    else
                        read.AutoLee = b;
                    continue;
            }
            if (VentSettings.Knob(key) is not { } knob)
            {
                notes.Add(Fmt("line {0}: unknown key {1}, skipped.", n, key));
                continue;
            }
            if (legacy && knob.IsLook)
            {
                skippedLook++;
                continue;
            }
            if (quoted || !float.TryParse(value, NumberStyles.Float, Inv, out float f) || !float.IsFinite(f))
            {
                notes.Add(Fmt("line {0}: {1} = {2} is not a number, skipped.", n, key, value));
                continue;
            }
            float c = Math.Clamp(f, knob.Min, knob.Max);
            if (c != f)
                notes.Add(Fmt("line {0}: {1} = {2} is outside {3}..{4}, so {5} is used.", n, key, Num(f), Num(knob.Min), Num(knob.Max), Num(c)));
            knob.Set(read, c);
        }
        if (legacy)
            notes.Add(Fmt("is format {0}, tuned for the single emitter of puffs: its placement and modes are read but not its look ({1} values), so the wispy boil-off look is used. The next change rewrites it as format {2}.",
                LegacyFormat, skippedLook, Format));
        read.Clamp();
        bool enabled = s.Enabled;
        s.CopyFrom(read);
        s.Enabled = enabled;
        return true;
    }

    // Whether the file's format line says format 1. A file with no format line is read as this build's format.
    private static bool IsLegacy(List<string> lines)
    {
        foreach (string raw in lines)
        {
            string line = TomlLines.StripComment(raw).Trim();
            if (line.Length > 0 && TomlLines.TrySplit(line, out string key, out string value, out bool quoted) && key == "format")
                return !quoted && int.TryParse(value, NumberStyles.Integer, Inv, out int f) && f == LegacyFormat;
        }
        return false;
    }

    public static bool Read(string text, VentSettings s, List<string> notes)
        => Read(text.Split('\n').Select(l => l.TrimEnd('\r')), s, notes);

    #endregion

    #region Copy values

    /// <summary>
    /// Every value on one line of space-separated key=value pairs, for pasting into a chat or a note. Pairs read
    /// min..max and envelopes start/peak@at/end. <see cref="TryReadCopyLine"/> reads it back.
    /// </summary>
    public static string CopyLine(VentSettings s)
    {
        var sb = new StringBuilder("vent");
        void Add(string key, string value) => sb.Append(' ').Append(key).Append('=').Append(value);
        Add("flow", Num(s.Flow));
        Add("speed", Num(s.ExitSpeed));
        Add("jitter", Num(s.SpeedJitter));
        Add("spread", Num(s.SpreadDeg));
        Add("radius", Num(s.VentRadius));
        Add("density", Num(s.GasDensity));
        Add("drag", Num(s.Drag));
        Add("life", Num(s.LifeMin) + ".." + Num(s.LifeMax));
        Add("size", Num(s.SizeMin) + ".." + Num(s.SizeMax));
        Add("grow", Num(s.GrowStart) + "/" + Num(s.GrowPeak) + "@" + Num(s.GrowPeakAt) + "/" + Num(s.GrowEnd));
        Add("alpha", Num(s.AlphaStart) + "/" + Num(s.AlphaPeak) + "@" + Num(s.AlphaPeakAt) + "/" + Num(s.AlphaEnd));
        Add("opacity", Num(s.Opacity));
        Add("bright", Num(s.Brightness));
        Add("x", Num(s.StationX));
        Add("az", Num(s.AzimuthDeg));
        Add("standoff", Num(s.StandoffM));
        Add("cant", Num(s.CantDeg));
        Add("mirror", s.MirrorPair ? "1" : "0");
        Add("autolee", s.AutoLee ? "1" : "0");
        Add("tau", Num(s.AutoLeeTau));
        Add("strands", Num(s.Strands));
        Add("offset", Num(s.StrandOffsetM));
        Add("turb", Num(s.TurbulenceDeg));
        Add("turbhz", Num(s.TurbulenceHz));
        Add("wobble", Num(s.SpeedWobble));
        Add("latjit", Num(s.LateralJitter));
        Add("skew", Num(s.SizeSkew));
        Add("lod", Num(s.LodDistanceM));
        Add("cflow", Num(s.CoreFlow));
        Add("cspeed", Num(s.CoreExitSpeed));
        Add("cjitter", Num(s.CoreSpeedJitter));
        Add("cspread", Num(s.CoreSpreadDeg));
        Add("cradius", Num(s.CoreVentRadius));
        Add("clife", Num(s.CoreLifeMin) + ".." + Num(s.CoreLifeMax));
        Add("csize", Num(s.CoreSizeMin) + ".." + Num(s.CoreSizeMax));
        Add("cgrow", Num(s.CoreGrowStart) + "/" + Num(s.CoreGrowPeak) + "@" + Num(s.CoreGrowPeakAt) + "/" + Num(s.CoreGrowEnd));
        Add("calpha", Num(s.CoreAlphaStart) + "/" + Num(s.CoreAlphaPeak) + "@" + Num(s.CoreAlphaPeakAt) + "/" + Num(s.CoreAlphaEnd));
        Add("copacity", Num(s.CoreOpacity));
        return sb.ToString();
    }

    /// <summary>Reads a <see cref="CopyLine"/> string into <paramref name="s"/>; a bad pair is one note. False if it is not a vent line.</summary>
    public static bool TryReadCopyLine(string line, VentSettings s, List<string> notes)
    {
        string[] parts = line.Trim().Split(' ', StringSplitOptions.RemoveEmptyEntries);
        if (parts.Length == 0 || parts[0] != "vent")
        {
            notes.Add("not a vent values line.");
            return false;
        }
        var read = new VentSettings();
        read.CopyFrom(s);
        for (int i = 1; i < parts.Length; i++)
        {
            int eq = parts[i].IndexOf('=');
            string key = eq > 0 ? parts[i].Substring(0, eq) : parts[i];
            string value = eq > 0 ? parts[i].Substring(eq + 1) : "";
            bool ok = key switch
            {
                "flow" => One(value, v => read.Flow = v),
                "speed" => One(value, v => read.ExitSpeed = v),
                "jitter" => One(value, v => read.SpeedJitter = v),
                "spread" => One(value, v => read.SpreadDeg = v),
                "radius" => One(value, v => read.VentRadius = v),
                "density" => One(value, v => read.GasDensity = v),
                "drag" => One(value, v => read.Drag = v),
                "life" => Range(value, (a, b) => { read.LifeMin = a; read.LifeMax = b; }),
                "size" => Range(value, (a, b) => { read.SizeMin = a; read.SizeMax = b; }),
                "grow" => Envelope(value, (a, b, c, d) => { read.GrowStart = a; read.GrowPeak = b; read.GrowPeakAt = c; read.GrowEnd = d; }),
                "alpha" => Envelope(value, (a, b, c, d) => { read.AlphaStart = a; read.AlphaPeak = b; read.AlphaPeakAt = c; read.AlphaEnd = d; }),
                "opacity" => One(value, v => read.Opacity = v),
                "bright" => One(value, v => read.Brightness = v),
                "x" => One(value, v => read.StationX = v),
                "az" => One(value, v => read.AzimuthDeg = v),
                "standoff" => One(value, v => read.StandoffM = v),
                "cant" => One(value, v => read.CantDeg = v),
                "mirror" => Flag(value, b => read.MirrorPair = b),
                "autolee" => Flag(value, b => read.AutoLee = b),
                "tau" => One(value, v => read.AutoLeeTau = v),
                "strands" => One(value, v => read.Strands = v),
                "offset" => One(value, v => read.StrandOffsetM = v),
                "turb" => One(value, v => read.TurbulenceDeg = v),
                "turbhz" => One(value, v => read.TurbulenceHz = v),
                "wobble" => One(value, v => read.SpeedWobble = v),
                "latjit" => One(value, v => read.LateralJitter = v),
                "skew" => One(value, v => read.SizeSkew = v),
                "lod" => One(value, v => read.LodDistanceM = v),
                "cflow" => One(value, v => read.CoreFlow = v),
                "cspeed" => One(value, v => read.CoreExitSpeed = v),
                "cjitter" => One(value, v => read.CoreSpeedJitter = v),
                "cspread" => One(value, v => read.CoreSpreadDeg = v),
                "cradius" => One(value, v => read.CoreVentRadius = v),
                "clife" => Range(value, (a, b) => { read.CoreLifeMin = a; read.CoreLifeMax = b; }),
                "csize" => Range(value, (a, b) => { read.CoreSizeMin = a; read.CoreSizeMax = b; }),
                "cgrow" => Envelope(value, (a, b, c, d) => { read.CoreGrowStart = a; read.CoreGrowPeak = b; read.CoreGrowPeakAt = c; read.CoreGrowEnd = d; }),
                "calpha" => Envelope(value, (a, b, c, d) => { read.CoreAlphaStart = a; read.CoreAlphaPeak = b; read.CoreAlphaPeakAt = c; read.CoreAlphaEnd = d; }),
                "copacity" => One(value, v => read.CoreOpacity = v),
                _ => false,
            };
            if (!ok)
                notes.Add("could not read " + parts[i] + ", skipped.");
        }
        read.Clamp();
        bool enabled = s.Enabled;
        s.CopyFrom(read);
        s.Enabled = enabled;
        return true;
    }

    private static bool One(string text, Action<float> set)
    {
        if (!TryNum(text, out float v))
            return false;
        set(v);
        return true;
    }

    private static bool Range(string text, Action<float, float> set)
    {
        int dots = text.IndexOf("..", StringComparison.Ordinal);
        if (dots <= 0 || !TryNum(text.Substring(0, dots), out float a) || !TryNum(text.Substring(dots + 2), out float b))
            return false;
        set(a, b);
        return true;
    }

    // start/peak@at/end
    private static bool Envelope(string text, Action<float, float, float, float> set)
    {
        string[] slash = text.Split('/');
        if (slash.Length != 3)
            return false;
        int at = slash[1].IndexOf('@');
        if (at <= 0 || !TryNum(slash[0], out float start) || !TryNum(slash[1].Substring(0, at), out float peak)
            || !TryNum(slash[1].Substring(at + 1), out float peakAt) || !TryNum(slash[2], out float end))
            return false;
        set(start, peak, peakAt, end);
        return true;
    }

    private static bool Flag(string text, Action<bool> set)
    {
        if (text is not ("0" or "1"))
            return false;
        set(text == "1");
        return true;
    }

    #endregion

    #region Copy XML and TOML

    /// <summary>
    /// The two &lt;ParticleEmitter&gt; blocks of mod/KSAStarshipVents.xml with these values, the strands' and then the
    /// core's, ready to paste over the old two. The fixed part is the templates' own; the placement and the motion go
    /// in as comments, since no template field holds them.
    /// </summary>
    public static string CopyXml(VentSettings s)
    {
        var sb = new StringBuilder();
        string placement = Fmt("Placement (set in the window, not here): station x {0} m, azimuth {1} deg, standoff {2} m, cant {3} deg, mirror pair {4}, auto lee {5}, LOD from {6} m.",
            Num(s.StationX), Num(s.AzimuthDeg), Num(s.StandoffM), Num(s.CantDeg), s.MirrorPair ? "on" : "off", s.AutoLee ? "on" : "off", Num(s.LodDistanceM));
        string motion = Fmt("Motion (set in the window, not here): {0} strands {1} m apart, turbulence {2} deg at {3} Hz, speed wobble {4}, lateral jitter {5}, size skew {6}. SpawnRate is the vent's total over the strands.",
            Num(s.Strands), Num(s.StrandOffsetM), Num(s.TurbulenceDeg), Num(s.TurbulenceHz), Num(s.SpeedWobble), Num(s.LateralJitter), Num(s.SizeSkew));
        Block(sb, VentSettings.TemplateId, s.StrandLook, s, "Copied from the vent window: the wisp strands. " + placement, motion);
        Block(sb, VentSettings.CoreTemplateId, s.CoreLook, s, "Copied from the vent window: the core jet, one per vent; SpawnRate 0 is no core. Drag, Density and the colour stops are the strands' (shared).", null);
        return sb.ToString();
    }

    /// <summary>One template block: the shared air and brightness of <paramref name="s"/> and the layer's own look.</summary>
    private static void Block(StringBuilder sb, string id, VentLayerLook look, VentSettings s, string comment, string? comment2)
    {
        float b = s.Brightness;
        (float R, float G, float B) c0 = VentSettings.ColourStart, c1 = VentSettings.ColourMid, c2 = VentSettings.ColourEnd;
        float spreadRad = look.SpreadDeg * MathF.PI / 180f;
        void L(string text) => sb.Append(text).Append('\n');
        L(Fmt("  <ParticleEmitter Id=\"{0}\" Drag=\"{1}\" Density=\"{2}\">", id, Num(s.Drag), Num(s.GasDensity)));
        L("    <!-- " + comment + " -->");
        if (comment2 != null)
            L("    <!-- " + comment2 + " -->");
        L("    <!--Fixed: the code cannot change these on a live emitter-->");
        L(Fmt("    <MaxParticles Value=\"{0}\"/>", VentSettings.TemplateMaxParticles));
        L("    <Mesh Ref=\"ParticleSphere\"/>");
        L("    <Renderer>Volumetric</Renderer>");
        L("    <ParticleUpdaters>");
        L("      <ParticleUpdater>SimpleMovement</ParticleUpdater>");
        L("      <ParticleUpdater>Age</ParticleUpdater>");
        L("      <ParticleUpdater>LifetimeEnvelope</ParticleUpdater>");
        L("      <ParticleUpdater>ModelMatrix</ParticleUpdater>");
        L("    </ParticleUpdaters>");
        L("    <SpawnMode>Endless</SpawnMode>");
        L("    <EmitterSpawnLogic>Sphere</EmitterSpawnLogic>");
        L("    <ParticleSpawnLogic>Fountain</ParticleSpawnLogic>");
        L("    <EmitterRelative Value=\"false\"/>");
        L("    <!--Live: the vent window overrides these every frame-->");
        L(Fmt("    <EmitterSize Value=\"{0}\"/>", Num(look.VentRadius)));
        L(Fmt("    <EmitterExtents X=\"{0}\" Y=\"0\" Z=\"0\"/>", Num4(spreadRad)));
        L(Fmt("    <SpawnRate Value=\"{0}\"/>", Num(look.Flow)));
        L("    <Force X=\"0\" Y=\"0\" Z=\"0\"/>");
        L("    <EmitterExtra X=\"0\" Y=\"0\" Z=\"0\" W=\"0\"/>");
        L(Fmt("    <Opacity Value=\"{0}\"/>", Num(look.Opacity)));
        L(Fmt("    <ParticleColor X=\"{0}\" Y=\"{1}\" Z=\"{2}\" W=\"1\"/>", Num(b * c0.R), Num(b * c0.G), Num(b * c0.B)));
        L(Fmt("    <ParticleLifespan X=\"{0}\" Y=\"{1}\"/>", Num(look.LifeMin), Num(look.LifeMax)));
        L(Fmt("    <ParticleSize X=\"{0}\" Y=\"{1}\"/>", Num(look.SizeMin), Num(look.SizeMax)));
        L(Fmt("    <ParticleVelocity X=\"{0}\" Y=\"{0}\" Z=\"{0}\"/>", Num(look.ExitSpeed)));
        L(Fmt("    <ParticleVelocityShift Value=\"{0}\"/>", Num(look.SpeedJitter)));
        L(Fmt("    <ScaleEnvelope Start=\"{0}\" Peak=\"{1}\" PeakAt=\"{2}\" End=\"{3}\"/>", Num(look.GrowStart), Num(look.GrowPeak), Num(look.GrowPeakAt), Num(look.GrowEnd)));
        L(Fmt("    <AlphaEnvelope Start=\"{0}\" Peak=\"{1}\" PeakAt=\"{2}\" End=\"{3}\"/>", Num(look.AlphaStart), Num(look.AlphaPeak), Num(look.AlphaPeakAt), Num(look.AlphaEnd)));
        L(Fmt("    <ColorStops MidAt=\"{0}\">", Num(VentSettings.ColourMidAt)));
        L(Fmt("      <Start R=\"{0}\" G=\"{1}\" B=\"{2}\"/>", Num(b * c0.R), Num(b * c0.G), Num(b * c0.B)));
        L(Fmt("      <Mid R=\"{0}\" G=\"{1}\" B=\"{2}\"/>", Num(b * c1.R), Num(b * c1.G), Num(b * c1.B)));
        L(Fmt("      <End R=\"{0}\" G=\"{1}\" B=\"{2}\"/>", Num(b * c2.R), Num(b * c2.G), Num(b * c2.B)));
        L("    </ColorStops>");
        L("  </ParticleEmitter>");
    }

    /// <summary>
    /// The knob key a template field (named by its strands' key, such as exit_speed) maps to in template
    /// <paramref name="templateId"/>: the strands' template gives the bare key, the core's the core_ key. The shared
    /// air and brightness (gas_density, drag, brightness) are read from the strands' template only, so the core's
    /// copies give null, as does an unknown template.
    /// </summary>
    public static string? TemplateKey(string templateId, string baseKey)
    {
        if (templateId == VentSettings.TemplateId)
            return baseKey;
        if (templateId == VentSettings.CoreTemplateId)
            return baseKey is "gas_density" or "drag" or "brightness" ? null : "core_" + baseKey;
        return null;
    }

    /// <summary>The vent's place as a [[vent]] table, in the key = value form of the tower declarations, for a later per-part vent file.</summary>
    public static string CopyToml(VentSettings s)
    {
        var sb = new StringBuilder();
        void L(string text) => sb.Append(text).Append('\n');
        L("# A vent on the Starship body, in the body part's frame (+X nose, -Z back, +Y starboard). Not read yet:");
        L("# kept for a later KSAStarshipVents.toml that declares vents per part.");
        L("[[vent]]");
        L("part = " + TomlLines.Quote(VentSettings.BodyPartId));
        L("station_x = " + Num(s.StationX));
        L("azimuth_deg = " + Num(s.AzimuthDeg));
        L("standoff = " + Num(s.StandoffM));
        L("cant_deg = " + Num(s.CantDeg));
        L("radius = " + Num(s.VentRadius));
        L("mirror = " + Bool(s.MirrorPair));
        return sb.ToString();
    }

    #endregion

    /// <summary>A number as the copy forms write it: up to three decimals, invariant.</summary>
    public static string Num(float v) => v.ToString("0.###", Inv);

    public static string Num(double v) => v.ToString("0.###", Inv);

    private static string Num4(float v) => v.ToString("0.####", Inv);

    private static string Bool(bool b) => b ? "true" : "false";

    private static bool TryBool(string text, out bool b)
    {
        b = text == "true";
        return text is "true" or "false";
    }

    private static bool TryNum(string text, out float v)
        => float.TryParse(text, NumberStyles.Float, Inv, out v) && float.IsFinite(v);

    private static string Fmt(string format, params object[] args) => string.Format(Inv, format, args);
}
