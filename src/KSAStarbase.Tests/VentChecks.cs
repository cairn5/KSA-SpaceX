using System.Xml.Linq;
using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The vent plume's pure core: the settings and their clamps, the settings file, the copy forms, the shipped
// templates against the defaults, the placement maths, the lifecycle rules (pose guard, stale frames, the
// every-Starship selection, the auto-lee smoothing) and the wispy layers (layer plan, emitter budget, LOD, meander,
// spawn stagger, read-outs).
internal static class VentChecks
{
    public static void Run()
    {
        Defaults();
        Clamps();
        FileRoundTrip();
        BadFile();
        CopyLine();
        CopyXml();
        ShippedTemplate();
        TemplateSeed();
        CopyToml();
        Presets();
        Placement();
        Lee();
        Smoothing();
        Budget();
        Air();
        Rules();
        WispyDefaults();
        LegacyFile();
        Layers();
        Lod();
        Turbulence();
        Readouts();
        Screen();
    }

    private static void Defaults()
    {
        var s = new VentSettings();
        Check("vent: the defaults are in range", !s.Clamp());
        Check("vent: starts off, controlled craft only, no mirror, no auto lee", !s.Enabled && s.ControlledOnly && !s.MirrorPair && !s.AutoLee);
        bool same = true;
        foreach (VentKnob k in VentSettings.Knobs)
            same &= k.Get(s) == k.Default && k.Min <= k.Default && k.Default <= k.Max;
        Check("vent: every knob's default is the field's default and inside its range", same);
        Check("vent: knob keys are unique", VentSettings.Knobs.Select(k => k.Key).Distinct().Count() == VentSettings.Knobs.Length);
        Check("vent: the wispy boil-off defaults", s.Flow == 60f && s.ExitSpeed == 4.5f && s.SpeedJitter == 3f && s.SpreadDeg == 22f
            && s.GasDensity == 1.6f && s.Drag == 1f && s.LifeMin == 2.5f && s.LifeMax == 4.5f && s.StationX == -13.5f && s.AzimuthDeg == 0f
            && s.CoreFlow == 150f && s.StrandCount == 2 && s.TurbulenceDeg == 13f);
    }

    private static void Clamps()
    {
        var s = new VentSettings { Flow = 5000f, ExitSpeed = -3f, Opacity = float.NaN, StationX = float.PositiveInfinity };
        Check("vent: Clamp reports a change", s.Clamp());
        Check("vent: a value over its range is clamped", s.Flow == 600f, s.Flow.ToString());
        Check("vent: a value under its range is clamped", s.ExitSpeed == 0f);
        Check("vent: NaN and infinity go back to the default", s.Opacity == 1f && s.StationX == -13.5f);
        Check("vent: at zero speed the jitter is zero", s.SpeedJitter == 0f);

        s = new VentSettings { LifeMin = 20f, LifeMax = 10f, SizeMin = 3f, SizeMax = 2f };
        s.Clamp();
        Check("vent: a lifetime minimum over the maximum lifts the maximum", s.LifeMin == 20f && s.LifeMax == 20f);
        Check("vent: a size minimum over the maximum lifts the maximum", s.SizeMin == 3f && s.SizeMax == 3f);

        s = new VentSettings { ExitSpeed = 20f, SpeedJitter = 50f };
        s.Clamp();
        Check("vent: the jitter is held to 0.9 of the exit speed", Near(s.SpeedJitter, 18.0, 1e-5), s.SpeedJitter.ToString());
        Check("vent: the jitter ceiling follows the speed", Near(new VentSettings { ExitSpeed = 100f }.JitterCeiling, 90.0, 1e-4));

        Check("vent: the ranges are wide enough for many small faint particles", VentSettings.Knob("flow")!.Max >= 600f && VentSettings.Knob("opacity")!.Max >= 6f
            && VentSettings.Knob("life_min")!.Min <= 0.2f && VentSettings.Knob("size_min")!.Min <= 0.05f && VentSettings.Knob("core_flow")!.Max >= 600f);
        s = new VentSettings { CoreLifeMin = 2f, CoreLifeMax = 1f, CoreSizeMin = 0.3f, CoreSizeMax = 0.2f, CoreExitSpeed = 10f, CoreSpeedJitter = 40f };
        s.Clamp();
        Check("vent: the core's pairs are put in order", s.CoreLifeMax == 2f && s.CoreSizeMax == 0.3f);
        Check("vent: the core's jitter is held to 0.9 of its speed", Near(s.CoreSpeedJitter, 9.0, 1e-5), s.CoreSpeedJitter.ToString());
        s = new VentSettings { Strands = 2.6f };
        Check("vent: the strands are rounded to a whole number", s.Clamp() && s.Strands == 3f && s.StrandCount == 3);
        s = new VentSettings { Strands = 9f };
        s.Clamp();
        Check("vent: at most four strands", s.Strands == VentSettings.MaxStrands && s.StrandCount == 4);
        Check("vent: a NaN strand count is none until the clamp brings back the default", new VentSettings { Strands = float.NaN }.StrandCount == 0);
        s = new VentSettings { CoreFlow = 0f };
        Check("vent: a core flow of 0 is no core", !s.HasCore && new VentSettings().HasCore);
        Check("vent: every knob has a kind; only the template kinds are in a template", VentSettings.Knobs.All(k => k.InTemplate == (k.Kind is VentKnobKind.StrandLook or VentKnobKind.CoreLook))
            && VentSettings.Knobs.Count(k => k.Kind == VentKnobKind.CoreLook) == 18 && VentSettings.Knob("lod_distance")!.Kind == VentKnobKind.Setup && VentSettings.Knob("strands")!.Kind == VentKnobKind.Motion);
    }

    private static VentSettings Tuned() => new()
    {
        Enabled = true,
        ControlledOnly = false,
        MirrorPair = true,
        AutoLee = true,
        Flow = 33.5f,
        ExitSpeed = 140f,
        SpeedJitter = 22.25f,
        SpreadDeg = 41f,
        VentRadius = 0.45f,
        GasDensity = 2.2f,
        Drag = 1.75f,
        LifeMin = 3.5f,
        LifeMax = 7.25f,
        SizeMin = 0.6f,
        SizeMax = 1.1f,
        GrowStart = 1.5f,
        GrowPeak = 6f,
        GrowPeakAt = 0.3f,
        GrowEnd = 15f,
        AlphaStart = 0.4f,
        AlphaPeak = 0.15f,
        AlphaPeakAt = 0.1f,
        AlphaEnd = 0.05f,
        Opacity = 1.4f,
        Brightness = 0.8f,
        StationX = -10.5f,
        AzimuthDeg = 35f,
        StandoffM = 0.25f,
        CantDeg = 10f,
        AutoLeeTau = 1.2f,
        CoreFlow = 310f,
        CoreExitSpeed = 14.5f,
        CoreSpeedJitter = 2.5f,
        CoreSpreadDeg = 8f,
        CoreVentRadius = 0.12f,
        CoreLifeMin = 0.5f,
        CoreLifeMax = 0.9f,
        CoreSizeMin = 0.08f,
        CoreSizeMax = 0.15f,
        CoreGrowStart = 1.2f,
        CoreGrowPeak = 3f,
        CoreGrowPeakAt = 0.45f,
        CoreGrowEnd = 5f,
        CoreAlphaStart = 0.25f,
        CoreAlphaPeak = 0.6f,
        CoreAlphaPeakAt = 0.1f,
        CoreAlphaEnd = 0.02f,
        CoreOpacity = 2.4f,
        Strands = 3f,
        StrandOffsetM = 0.3f,
        TurbulenceDeg = 9.5f,
        TurbulenceHz = 0.4f,
        SpeedWobble = 0.2f,
        LateralJitter = 0.1f,
        SizeSkew = 2f,
        LodDistanceM = 40f,
    };

    private static void FileRoundTrip()
    {
        VentSettings s = Tuned();
        string text = VentSettingsText.Write(s);
        var back = new VentSettings();
        var notes = new List<string>();
        bool ok = VentSettingsText.Read(text, back, notes);
        Check("vent file: reads back", ok && notes.Count == 0, string.Join(" | ", notes));
        Check("vent file: every saved value round-trips", back.SameSaved(s));
        Check("vent file: Enabled is not written", !text.Contains("enabled ", StringComparison.Ordinal) && !text.Contains("enabled=", StringComparison.Ordinal));
        Check("vent file: Enabled reads back off", !back.Enabled);
        Check("vent file: has its format line", text.Contains("format = 2", StringComparison.Ordinal));

        var on = new VentSettings { Enabled = true };
        VentSettingsText.Read(text, on, new List<string>());
        Check("vent file: reading keeps the caller's Enabled", on.Enabled);

        foreach (string line in text.Split('\n'))
        {
            string l = TomlLines.StripComment(line).Trim();
            if (l.Length > 0 && !TomlLines.TrySplit(l, out _, out _, out _))
            {
                Check("vent file: every line is TOML key = value", false, l);
                break;
            }
        }
    }

    private static void BadFile()
    {
        string[] lines =
        {
            "# a comment",
            "format = 2",
            "flow = 40",
            "colour = 3",
            "drag = fast",
            "this is not a pair",
            "enabled = true",
            "exit_speed = 900",
            "opacity = \"2\"",
            "mirror_pair = yes",
            "auto_lee = true",
            "[section]",
        };
        var s = new VentSettings();
        var notes = new List<string>();
        bool ok;
        try
        {
            ok = VentSettingsText.Read(lines, s, notes);
        }
        catch (Exception ex)
        {
            Check("vent file: a bad file does not throw", false, ex.Message);
            return;
        }
        Check("vent file: a bad file still reads", ok);
        Check("vent file: one note per bad line", notes.Count == 8, notes.Count + ": " + string.Join(" | ", notes));
        Check("vent file: the good keys are taken", s.Flow == 40f && s.AutoLee);
        Check("vent file: an out-of-range value is clamped", s.ExitSpeed == 300f);
        Check("vent file: the bad values keep the defaults", s.Drag == 1f && s.Opacity == new VentSettings().Opacity && !s.MirrorPair);
        Check("vent file: enabled in a file is not read", !s.Enabled);
        Check("vent file: the notes name the lines", notes.Any(n => n.StartsWith("line 4:", StringComparison.Ordinal)) && notes.Any(n => n.Contains("unknown key colour", StringComparison.Ordinal)));

        var t = new VentSettings();
        notes.Clear();
        ok = VentSettingsText.Read(new[] { "format = 3", "flow = 99" }, t, notes);
        Check("vent file: another format is not read at all", !ok && t.Flow == new VentSettings().Flow && notes.Count == 1, string.Join(" | ", notes));

        notes.Clear();
        ok = VentSettingsText.Read(Array.Empty<string>(), t, notes);
        Check("vent file: an empty file gives the defaults", ok && notes.Count == 0 && t.SameSaved(new VentSettings()));

        notes.Clear();
        var u = new VentSettings();
        VentSettingsText.Read(new[] { "life_min = 20", "life_max = 10" }, u, notes);
        Check("vent file: a lifetime pair read out of order is put in order", u.LifeMin == 20f && u.LifeMax == 20f);
    }

    private static void CopyLine()
    {
        string line = VentSettingsText.CopyLine(new VentSettings());
        const string expected = "vent flow=60 speed=4.5 jitter=3 spread=22 radius=0.1 density=1.6 drag=1 life=2.5..4.5 size=0.26..0.44 grow=1/1.8@0.4/2.1 alpha=0.15/0.5@0.2/0 opacity=1 bright=1 x=-13.5 az=0 standoff=0.1 cant=0 mirror=0 autolee=0 tau=0.5"
            + " strands=2 offset=0.15 turb=13 turbhz=0.27 wobble=0.3 latjit=0.15 skew=1.5 lod=25"
            + " cflow=150 cspeed=10 cjitter=3 cspread=5 cradius=0.05 clife=0.6..1 csize=0.12..0.22 cgrow=1/1.8@0.5/2.2 calpha=0.3/0.7@0.08/0 copacity=2";
        Check("vent copy line: the defaults", line == expected, line);
        Check("vent copy line: one line, no percent sign", !line.Contains('\n') && !line.Contains('%'));

        VentSettings s = Tuned();
        var back = new VentSettings();
        var notes = new List<string>();
        Check("vent copy line: reads back", VentSettingsText.TryReadCopyLine(VentSettingsText.CopyLine(s), back, notes) && notes.Count == 0, string.Join(" | ", notes));
        bool same = s.MirrorPair == back.MirrorPair && s.AutoLee == back.AutoLee;
        foreach (VentKnob k in VentSettings.Knobs)
            same &= Near(k.Get(s), k.Get(back), 5e-4);
        Check("vent copy line: every value round-trips to three decimals", same);
        Check("vent copy line: not a vent line is refused", !VentSettingsText.TryReadCopyLine("flow=3", new VentSettings(), new List<string>()));
        notes.Clear();
        var bad = new VentSettings();
        VentSettingsText.TryReadCopyLine("vent flow=x life=3 grow=1/2/3 mirror=2 colour=1 speed=50", bad, notes);
        Check("vent copy line: a bad pair is one note and the rest are read", notes.Count == 5 && bad.ExitSpeed == 50f && bad.Flow == new VentSettings().Flow, string.Join(" | ", notes));
    }

    // Copy XML is the two blocks side by side, so it is read inside an Assets root, as it is pasted.
    private static XElement? Emitter(string xml, string id = VentSettings.TemplateId)
    {
        try
        {
            XElement root = XElement.Parse("<Assets>" + xml + "</Assets>");
            return root.Elements("ParticleEmitter").FirstOrDefault(e => e.Attribute("Id")?.Value == id);
        }
        catch (Exception ex)
        {
            Check("vent xml: parses", false, ex.Message);
            return null;
        }
    }

    private static string? Val(XElement e, string child, string attribute = "Value") => e.Element(child)?.Attribute(attribute)?.Value;

    private static void CopyXml()
    {
        VentSettings s = Tuned();
        if (Emitter(VentSettingsText.CopyXml(s)) is not { } e)
            return;
        Check("vent xml: the template id", e.Attribute("Id")?.Value == VentSettings.TemplateId);
        Check("vent xml: Drag and Density are attributes", e.Attribute("Drag")?.Value == "1.75" && e.Attribute("Density")?.Value == "2.2");
        Check("vent xml: Endless, Fountain, Sphere, Volumetric", e.Element("SpawnMode")?.Value == "Endless" && e.Element("ParticleSpawnLogic")?.Value == "Fountain"
            && e.Element("EmitterSpawnLogic")?.Value == "Sphere" && e.Element("Renderer")?.Value == "Volumetric");
        Check("vent xml: the four updaters", string.Join(",", e.Element("ParticleUpdaters")?.Elements("ParticleUpdater").Select(u => u.Value) ?? Array.Empty<string>())
            == "SimpleMovement,Age,LifetimeEnvelope,ModelMatrix");
        Check("vent xml: MaxParticles 512 and not emitter-relative", Val(e, "MaxParticles") == "512" && Val(e, "EmitterRelative") == "false");
        Check("vent xml: the spread in radians", Near(double.Parse(Val(e, "EmitterExtents", "X") ?? "nan", System.Globalization.CultureInfo.InvariantCulture), 41.0 * Math.PI / 180.0, 1e-4));
        Check("vent xml: the exit speed on all three components", Val(e, "ParticleVelocity", "X") == "140" && Val(e, "ParticleVelocity", "Y") == "140" && Val(e, "ParticleVelocity", "Z") == "140");
        Check("vent xml: the envelopes", Val(e, "ScaleEnvelope", "End") == "15" && Val(e, "AlphaEnvelope", "Start") == "0.4" && Val(e, "AlphaEnvelope", "PeakAt") == "0.1");
        Check("vent xml: brightness scales the colour stops", e.Element("ColorStops")?.Element("Start")?.Attribute("R")?.Value == "0.96"
            && e.Element("ColorStops")?.Attribute("MidAt")?.Value == "0.5");
        Check("vent xml: emissive stays 0", Val(e, "EmitterExtra", "Y") == "0");
        Check("vent xml: the placement goes in as a comment", e.Nodes().OfType<XComment>().Any(c => c.Value.Contains("station x -10.5", StringComparison.Ordinal)));
        Check("vent xml: the motion goes in as a comment", e.Nodes().OfType<XComment>().Any(c => c.Value.Contains("3 strands 0.3 m apart, turbulence 9.5 deg at 0.4 Hz", StringComparison.Ordinal)));
        XElement root = XElement.Parse("<Assets>" + VentSettingsText.CopyXml(s) + "</Assets>");
        Check("vent xml: two blocks, the strands' then the core's", string.Join(",", root.Elements("ParticleEmitter").Select(x => x.Attribute("Id")?.Value))
            == VentSettings.TemplateId + "," + VentSettings.CoreTemplateId);
        if (Emitter(VentSettingsText.CopyXml(s), VentSettings.CoreTemplateId) is not { } c)
            return;
        Check("vent xml: the core block carries the core's look", Val(c, "SpawnRate") == "310" && Val(c, "ParticleVelocity", "X") == "14.5" && Val(c, "ParticleLifespan", "Y") == "0.9"
            && Val(c, "ParticleSize", "X") == "0.08" && Val(c, "ScaleEnvelope", "Peak") == "3" && Val(c, "AlphaEnvelope", "End") == "0.02" && Val(c, "Opacity") == "2.4" && Val(c, "EmitterSize") == "0.12");
        Check("vent xml: the core shares the air and brightness", c.Attribute("Drag")?.Value == "1.75" && c.Attribute("Density")?.Value == "2.2"
            && c.Element("ColorStops")?.Element("Start")?.Attribute("R")?.Value == "0.96");
        Check("vent xml: the core's fixed block is the strands'", Val(c, "MaxParticles") == "512" && c.Element("Renderer")?.Value == "Volumetric"
            && c.Element("SpawnMode")?.Value == "Endless" && c.Element("ParticleSpawnLogic")?.Value == "Fountain");
    }

    // The template the mod ships is the shipped look: the window starts from it with no settings file. It must be
    // exactly what "Copy XML" writes for the look read back from it, so the fixed block cannot drift and a pasted
    // Copy XML block always passes; and that look must be in range.
    private static void ShippedTemplate()
    {
        string path = Path.Combine(AppContext.BaseDirectory, "Live", "KSAStarshipVents.xml");
        if (!File.Exists(path))
        {
            Check("vent template: mod/KSAStarshipVents.xml is copied beside the checks", false, path);
            return;
        }
        XElement? shipped, shippedCore;
        XElement root;
        try
        {
            XDocument doc = XDocument.Load(path);
            root = doc.Root!;
            shipped = root.Name.LocalName == "Assets" ? root.Elements("ParticleEmitter").FirstOrDefault(e => e.Attribute("Id")?.Value == VentSettings.TemplateId) : null;
            shippedCore = root.Name.LocalName == "Assets" ? root.Elements("ParticleEmitter").FirstOrDefault(e => e.Attribute("Id")?.Value == VentSettings.CoreTemplateId) : null;
        }
        catch (Exception ex)
        {
            Check("vent template: the shipped file parses", false, ex.Message);
            return;
        }
        if (shipped == null || shippedCore == null)
        {
            Check("vent template: the shipped file has the strands' and the core's ParticleEmitter under Assets", false);
            return;
        }
        Check("vent template: the shipped file holds exactly the two templates", root.Elements().Count() == 2);
        List<KeyValuePair<string, float>> look = LookOf(shipped, VentSettings.TemplateId);
        look.AddRange(LookOf(shippedCore, VentSettings.CoreTemplateId));
        Check("vent template: every template value is read from the shipped templates", look.Count == VentSettings.Knobs.Count(k => k.InTemplate)
            && look.Select(kv => kv.Key).Distinct().Count() == look.Count, look.Count.ToString());
        var seeded = new VentSettings();
        seeded.SetLook(look);
        bool inRange = true;
        foreach (KeyValuePair<string, float> kv in look)
            inRange &= VentSettings.Knob(kv.Key) is { } k && Near(k.Get(seeded), kv.Value, 1e-6);
        Check("vent template: the shipped look is in range (the clamp changes nothing)", inRange);
        Check("vent template: the shipped look is the wispy default", seeded.SameSaved(new VentSettings()));
        string copiedXml = VentSettingsText.CopyXml(seeded);
        if (Emitter(copiedXml) is not { } copied || Emitter(copiedXml, VentSettings.CoreTemplateId) is not { } copiedCore)
            return;
        XElement a = WithoutComments(shipped), b = WithoutComments(copied);
        Check("vent template: the shipped strands' template equals Copy XML of the look read from it", XNode.DeepEquals(a, b), Diff(a, b));
        XElement ac = WithoutComments(shippedCore), bc = WithoutComments(copiedCore);
        Check("vent template: the shipped core template equals Copy XML of the look read from it", XNode.DeepEquals(ac, bc), Diff(ac, bc));
    }

    // The look as VentFeature.SeedFromTemplates reads it from a loaded ParticleEmitterReference, here from the XML.
    private static List<KeyValuePair<string, float>> LookOf(XElement e, string templateId = VentSettings.TemplateId)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        var look = new List<KeyValuePair<string, float>>();
        void Add(string baseKey, string? text, Func<double, float>? map = null)
        {
            if (text != null && double.TryParse(text, System.Globalization.NumberStyles.Float, inv, out double v) && VentSettingsText.TemplateKey(templateId, baseKey) is { } key)
                look.Add(new KeyValuePair<string, float>(key, map != null ? map(v) : (float)v));
        }
        Add("flow", Val(e, "SpawnRate"));
        Add("exit_speed", Val(e, "ParticleVelocity", "X"));
        Add("speed_jitter", Val(e, "ParticleVelocityShift"));
        Add("spread_deg", Val(e, "EmitterExtents", "X"), r => VentSettings.SpreadDegFromRadians(r));
        Add("vent_radius", Val(e, "EmitterSize"));
        Add("gas_density", e.Attribute("Density")?.Value);
        Add("drag", e.Attribute("Drag")?.Value);
        Add("life_min", Val(e, "ParticleLifespan", "X"));
        Add("life_max", Val(e, "ParticleLifespan", "Y"));
        Add("size_min", Val(e, "ParticleSize", "X"));
        Add("size_max", Val(e, "ParticleSize", "Y"));
        Add("grow_start", Val(e, "ScaleEnvelope", "Start"));
        Add("grow_peak", Val(e, "ScaleEnvelope", "Peak"));
        Add("grow_peak_at", Val(e, "ScaleEnvelope", "PeakAt"));
        Add("grow_end", Val(e, "ScaleEnvelope", "End"));
        Add("alpha_start", Val(e, "AlphaEnvelope", "Start"));
        Add("alpha_peak", Val(e, "AlphaEnvelope", "Peak"));
        Add("alpha_peak_at", Val(e, "AlphaEnvelope", "PeakAt"));
        Add("alpha_end", Val(e, "AlphaEnvelope", "End"));
        Add("opacity", Val(e, "Opacity"));
        Add("brightness", e.Element("ColorStops")?.Element("Start")?.Attribute("R")?.Value, r => VentSettings.BrightnessFromStartRed(r));
        return look;
    }

    // A tuned look pasted as Copy XML comes back as that look when the template is read at load; the placement,
    // which the template does not hold, is not touched.
    private static void TemplateSeed()
    {
        VentSettings tuned = Tuned();
        if (Emitter(VentSettingsText.CopyXml(tuned)) is not { } e)
            return;
        var seeded = new VentSettings();
        seeded.SetLook(LookOf(e));
        if (Emitter(VentSettingsText.CopyXml(tuned), VentSettings.CoreTemplateId) is { } core)
            seeded.SetLook(LookOf(core, VentSettings.CoreTemplateId));
        bool same = true;
        string diff = "";
        foreach (VentKnob k in VentSettings.Knobs.Where(k => k.InTemplate))
            if (!Near(k.Get(seeded), k.Get(tuned), 1e-3))
            {
                same = false;
                diff += $" {k.Key}: {k.Get(seeded)} vs {k.Get(tuned)}";
            }
        Check("vent seed: Copy XML of a tuned look reads back as that look", same, diff);
        var d = new VentSettings();
        Check("vent seed: the placement and modes are not taken from the template", seeded.StationX == d.StationX && seeded.AzimuthDeg == d.AzimuthDeg
            && seeded.StandoffM == d.StandoffM && seeded.CantDeg == d.CantDeg && seeded.AutoLeeTau == d.AutoLeeTau && seeded.ControlledOnly && !seeded.MirrorPair && !seeded.Enabled);
        Check("vent seed: the motion and the LOD are not taken from the template", seeded.Strands == d.Strands && seeded.TurbulenceDeg == d.TurbulenceDeg
            && seeded.SizeSkew == d.SizeSkew && seeded.LodDistanceM == d.LodDistanceM);
        Check("vent seed: the template keys", VentSettingsText.TemplateKey(VentSettings.TemplateId, "flow") == "flow" && VentSettingsText.TemplateKey(VentSettings.CoreTemplateId, "flow") == "core_flow"
            && VentSettingsText.TemplateKey(VentSettings.CoreTemplateId, "drag") == null && VentSettingsText.TemplateKey(VentSettings.CoreTemplateId, "brightness") == null
            && VentSettingsText.TemplateKey("Smoke", "flow") == null && VentSettings.Knob(VentSettingsText.TemplateKey(VentSettings.CoreTemplateId, "alpha_peak_at")!) != null);
        Check("vent seed: 12 deg written as 0.2094 rad reads back as 12", VentSettings.SpreadDegFromRadians(0.2094) == 12f);
        Check("vent seed: brightness from the first stop's red", VentSettings.BrightnessFromStartRed(0.96) == 0.8f && VentSettings.BrightnessFromStartRed(1.2) == 1f);

        var odd = new VentSettings();
        odd.SetLook(new[]
        {
            new KeyValuePair<string, float>("station_x", 3f),
            new KeyValuePair<string, float>("flow", float.NaN),
            new KeyValuePair<string, float>("no_such_key", 1f),
            new KeyValuePair<string, float>("drag", 99f),
        });
        Check("vent seed: placement keys, unknown keys and NaN are ignored; out of range is clamped", odd.StationX == d.StationX && odd.Flow == d.Flow && odd.Drag == 5f);
        var motion = new VentSettings();
        motion.SetLook(new[] { new KeyValuePair<string, float>("strands", 4f), new KeyValuePair<string, float>("lod_distance", 3f) });
        Check("vent seed: motion and LOD keys in a template are ignored", motion.Strands == d.Strands && motion.LodDistanceM == d.LodDistanceM);

        var shipped = new VentSettings { Flow = 50f, Brightness = 1.5f, GrowEnd = 10f };
        VentSettings s = Tuned();
        s.ApplyPreset(VentPreset.Defaults, shipped);
        Check("vent seed: Defaults goes back to the shipped look", s.Flow == 50f && s.Brightness == 1.5f && s.GrowEnd == 10f && s.ExitSpeed == shipped.ExitSpeed);
        Check("vent seed: Defaults keeps the placement", s.StationX == -10.5f && s.AzimuthDeg == 35f && s.MirrorPair && s.AutoLee);
        s.ApplyPreset(VentPreset.PadBoilOff, shipped);
        Check("vent seed: a named preset starts from the field defaults, not the shipped look", s.Flow == 60f && s.Brightness == new VentSettings().Brightness);
        Check("vent flow: 240 particles/s reads as 10 kg/s", Near(240.0 / VentSettings.PuffsPerKgPerS, 10.0, 1e-5));
    }

    private static XElement WithoutComments(XElement e)
    {
        var copy = new XElement(e);
        copy.DescendantNodes().OfType<XComment>().ToList().ForEach(c => c.Remove());
        return XElement.Parse(copy.ToString(SaveOptions.DisableFormatting));
    }

    private static string Diff(XElement a, XElement b)
    {
        foreach (XElement x in a.DescendantsAndSelf())
        {
            XElement? y = b.DescendantsAndSelf(x.Name).FirstOrDefault(c => c.Parent?.Name == x.Parent?.Name);
            if (y == null)
                return "missing in Copy XML: " + x.Name;
            foreach (XAttribute at in x.Attributes())
                if (y.Attribute(at.Name)?.Value != at.Value)
                    return $"{x.Name}.{at.Name}: shipped {at.Value}, copied {y.Attribute(at.Name)?.Value}";
        }
        return "elements differ in order or text";
    }

    private static void CopyToml()
    {
        string toml = VentSettingsText.CopyToml(Tuned());
        var pairs = new Dictionary<string, string>();
        foreach (string line in toml.Split('\n'))
        {
            string l = TomlLines.StripComment(line).Trim();
            if (l.Length == 0 || l == "[[vent]]")
                continue;
            if (TomlLines.TrySplit(l, out string k, out string v, out _))
                pairs[k] = v;
        }
        Check("vent toml: a [[vent]] table", toml.Contains("[[vent]]", StringComparison.Ordinal));
        Check("vent toml: the part and the placement", pairs.GetValueOrDefault("part") == VentSettings.BodyPartId && pairs.GetValueOrDefault("station_x") == "-10.5"
            && pairs.GetValueOrDefault("azimuth_deg") == "35" && pairs.GetValueOrDefault("cant_deg") == "10" && pairs.GetValueOrDefault("mirror") == "true");
    }

    private static void Presets()
    {
        VentSettings s = Tuned();
        s.ApplyPreset(VentPreset.Vacuum);
        Check("vent preset: vacuum's look", s.ExitSpeed == 150f && s.SpeedJitter == 40f && s.SpreadDeg == 50f && s.LifeMax == 6f && s.GrowEnd == 15f && s.Flow == 80f
            && !s.HasCore && s.StrandCount == 1);
        Check("vent preset: the placement, the LOD and the modes are kept", s.StationX == -10.5f && s.AzimuthDeg == 35f && s.MirrorPair && s.AutoLee && !s.ControlledOnly && s.Enabled
            && s.LodDistanceM == 40f);
        s.ApplyPreset(VentPreset.PadBoilOff);
        Check("vent preset: pad cloud", s.Flow == 60f && s.ExitSpeed == 3.5f && s.GasDensity == 2.5f && s.Drag == 1.5f && s.LifeMin == 4f && s.LifeMax == 7f && s.GrowEnd == 2.4f
            && s.StrandCount == 3 && s.CoreFlow == 110f);
        s.ApplyPreset(VentPreset.Defaults);
        var d = new VentSettings();
        Check("vent preset: defaults bring the look back", s.Flow == d.Flow && s.ExitSpeed == d.ExitSpeed && s.SpreadDeg == d.SpreadDeg && s.GasDensity == d.GasDensity
            && s.LifeMin == d.LifeMin && s.Brightness == d.Brightness && s.AlphaStart == d.AlphaStart);
        foreach (VentPreset p in Enum.GetValues<VentPreset>())
        {
            VentSettings t = Tuned();
            t.ApplyPreset(p);
            Check("vent preset: " + p + " is in range", !t.Clamp());
        }
    }

    private static bool NearVec(VentVec3 a, double x, double y, double z, double tol = 1e-9)
        => Near(a.X, x, tol) && Near(a.Y, y, tol) && Near(a.Z, z, tol);

    private static void Placement()
    {
        VentPose p = VentGeometry.At(new VentSettings(), 0.0);
        Check("vent pose: the default spawn centre sits a standoff and a radius off the skin", NearVec(p.Position, -13.5, 0.0, -4.7, 1e-6), p.Position.ToString());
        Check("vent pose: the default skin point is on the back centreline", NearVec(p.SkinPoint, -13.5, 0.0, -4.5, 1e-9));
        Check("vent pose: the default normal points back", NearVec(p.Normal, 0.0, 0.0, -1.0, 1e-9));
        Check("vent pose: the spawn ball clears the skin", (p.Position - p.SkinPoint).Length() >= new VentSettings().VentRadius);

        VentPose sb = VentGeometry.At(-13.5, 35.0, 0.0, 0.0, 0.0), port = VentGeometry.At(-13.5, -35.0, 0.0, 0.0, 0.0);
        Check("vent pose: 35 deg is to starboard, on the chill vent's point", NearVec(sb.SkinPoint, -13.5, 2.581, -3.686, 1e-3), sb.SkinPoint.ToString());
        Check("vent pose: the mirror flips Y only", NearVec(port.SkinPoint, sb.SkinPoint.X, -sb.SkinPoint.Y, sb.SkinPoint.Z, 1e-12)
            && NearVec(port.Normal, sb.Normal.X, -sb.Normal.Y, sb.Normal.Z, 1e-12));
        Check("vent pose: the starboard normal", NearVec(sb.Normal, 0.0, 0.574, -0.819, 1e-3));

        VentPose cant = VentGeometry.At(-13.5, 0.0, 0.1, 0.3, 10.0);
        Check("vent pose: a 10 deg aft cant", NearVec(cant.Normal, -0.174, 0.0, -0.985, 1e-3), cant.Normal.ToString());
        Check("vent pose: the normal is a unit vector", Near(VentGeometry.At(-2.0, 123.0, 0.5, 1.0, 33.0).Normal.Length(), 1.0, 1e-12));
        Check("vent pose: the tank vent station", NearVec(VentGeometry.At(-10.5, 0.0, 0.1, 0.0, 0.0).Position, -10.5, 0.0, -4.6, 1e-9));

        Check("vent side: the main vent at plus the azimuth, the mirror at minus", VentGeometry.SideAzimuth(0.0, 35.0, 0) == 35.0 && VentGeometry.SideAzimuth(0.0, 35.0, 1) == -35.0);
        Check("vent side: about a lee centre, wrapped", Near(VentGeometry.SideAzimuth(170.0, 20.0, 0), -170.0, 1e-9) && Near(VentGeometry.SideAzimuth(170.0, 20.0, 1), 150.0, 1e-9));
    }

    private static void Lee()
    {
        double? phi = VentGeometry.LeeAzimuthDeg(new VentVec3(-5.0, 0.0, 80.0), 50_000.0, out double cross);
        Check("vent lee: belly-first through the air puts the lee on the back centreline", phi is { } a && Near(a, 0.0, 1e-9) && Near(cross, 80.0, 1e-9));
        Check("vent lee: air along the axis only gives no lee", VentGeometry.LeeAzimuthDeg(new VentVec3(-90.0, 0.0, 0.0), 50_000.0, out _) == null);
        Check("vent lee: a cross-flow under 5 m/s gives no lee", VentGeometry.LeeAzimuthDeg(new VentVec3(-90.0, 3.0, 3.0), 50_000.0, out _) == null);
        Check("vent lee: under 100 Pa gives no lee", VentGeometry.LeeAzimuthDeg(new VentVec3(0.0, 0.0, 80.0), 50.0, out _) == null);
        Check("vent lee: a NaN velocity gives no lee", VentGeometry.LeeAzimuthDeg(new VentVec3(double.NaN, 0.0, 80.0), 50_000.0, out _) == null);
        double? starboard = VentGeometry.LeeAzimuthDeg(new VentVec3(0.0, -40.0, 0.0), 50_000.0, out _);
        Check("vent lee: moving to port puts the lee to starboard, +90", starboard is { } b && Near(b, 90.0, 1e-9));
        double? back = VentGeometry.LeeAzimuthDeg(new VentVec3(0.0, 0.0, -40.0), 50_000.0, out _);
        Check("vent lee: moving back-first puts the lee on the belly, 180", back is { } c && Near(Math.Abs(c), 180.0, 1e-9));
        VentPose leePose = VentGeometry.At(-13.5, starboard ?? 0.0, 0.0, 0.0, 0.0);
        Check("vent lee: the lee azimuth's point faces away from the flow", leePose.Normal.Y > 0.99);
    }

    private static void Smoothing()
    {
        double tau = 0.5, half = tau * Math.Log(2.0);
        Check("vent smooth: the short way across +180", Near(VentGeometry.SmoothAngleDeg(170.0, -170.0, half, tau), 180.0, 1e-9));
        Check("vent smooth: the short way across -180", Near(Math.Abs(VentGeometry.SmoothAngleDeg(-175.0, 175.0, half, tau)), 180.0, 1e-9));
        double x = 170.0;
        for (int i = 0; i < 200; i++)
        {
            x = VentGeometry.SmoothAngleDeg(x, -170.0, 0.02, tau);
            if (Math.Abs(x) < 160.0)
                break;
        }
        Check("vent smooth: never swings through 0 on the way", Math.Abs(x) >= 160.0 && Near(x, -170.0, 0.5), x.ToString());
        Check("vent smooth: a NaN start takes the target", VentGeometry.SmoothAngleDeg(double.NaN, 30.0, 0.01, tau) == 30.0);
        Check("vent smooth: a zero step holds", VentGeometry.SmoothAngleDeg(10.0, 30.0, 0.0, tau) == 10.0);
        Check("vent smooth: a NaN target holds", VentGeometry.SmoothAngleDeg(10.0, double.NaN, 0.1, tau) == 10.0);
        Check("vent wrap: into (-180, 180]", VentGeometry.WrapDeg(190.0) == -170.0 && VentGeometry.WrapDeg(-190.0) == 170.0
            && VentGeometry.WrapDeg(540.0) == 180.0 && VentGeometry.WrapDeg(-180.0) == 180.0 && VentGeometry.WrapDeg(45.0) == 45.0);
    }

    private static void Budget()
    {
        Check("vent budget: Low quality, 24/s for 12 s on 128 slots gives 10.67/s", Near(VentGeometry.Budget(24.0, 12.0, 128.0), 128.0 / 12.0, 1e-12));
        Check("vent budget: High quality keeps 24/s", VentGeometry.Budget(24.0, 12.0, 512.0) == 24.0);
        Check("vent budget: no flow is no flow", VentGeometry.Budget(0.0, 12.0, 512.0) == 0.0 && VentGeometry.Budget(double.NaN, 12.0, 512.0) == 0.0);
        Check("vent budget: the live estimate is rate times the mean life, under the cap", Near(VentGeometry.LiveEstimate(24.0, 6.0, 12.0, 512.0), 216.0, 1e-12)
            && VentGeometry.LiveEstimate(100.0, 6.0, 12.0, 512.0) == 512.0);
        Check("vent jitter: held under 0.9 of the speed", Near(VentGeometry.ClampJitter(30.0, 20.0), 18.0, 1e-5) && VentGeometry.ClampJitter(5.0, 20.0) == 5.0
            && VentGeometry.ClampJitter(-1.0, 20.0) == 0.0 && VentGeometry.ClampJitter(double.NaN, 20.0) == 0.0 && VentGeometry.ClampJitter(5.0, 0.0) == 0.0);
    }

    private static void Air()
    {
        VentAirResponse sl = VentGeometry.Air(1.225, 101_325.0, 1.6, 1.0, 9.81, 20.0);
        Check("vent air: sea level, density 1.6 sinks at 0.23 g", Near(sl.BuoyancyFactor, 1.0 - 1.225 / 1.6, 1e-12) && !sl.Vacuum);
        Check("vent air: drag 1/s at sea level", Near(sl.DragRate, 1.0, 1e-12));
        Check("vent air: sinks at about 2.3 m/s after a 20 m jet", Near(sl.SinkSpeed, 9.81 * (1.0 - 1.225 / 1.6), 1e-9) && Near(sl.JetLength, 20.0, 1e-9));
        VentAirResponse light = VentGeometry.Air(1.225, 101_325.0, 0.4, 1.0, 9.81, 20.0);
        Check("vent air: density 0.4 rises at the 1 g clamp", light.BuoyancyFactor == -1.0 && light.SinkSpeed < 0.0);
        VentAirResponse neutral = VentGeometry.Air(1.225, 101_325.0, 1.225, 1.0, 9.81, 20.0);
        Check("vent air: density 1.225 hangs", Near(neutral.BuoyancyFactor, 0.0, 1e-12) && Near(neutral.SinkSpeed, 0.0, 1e-12));
        VentAirResponse vac = VentGeometry.Air(0.001, 50.0, 1.6, 1.0, 9.81, 150.0);
        Check("vent air: under 100 Pa is vacuum: full gravity, no drag", vac.Vacuum && vac.BuoyancyFactor == 1.0 && vac.DragRate == 0.0
            && double.IsPositiveInfinity(vac.JetLength) && double.IsPositiveInfinity(vac.SinkSpeed));
        VentAirResponse noDragNeutral = VentGeometry.Air(1.225, 101_325.0, 1.225, 0.0, 9.81, 20.0);
        Check("vent air: no drag and neutral is a still cloud, not NaN", noDragNeutral.SinkSpeed == 0.0);
    }

    private static void Rules()
    {
        Check("vent pose guard: a unit direction is used", VentRules.PoseUsable(new VentVec3(-13.5, 0.0, -4.9), new VentVec3(0.0, 0.0, -1.0)));
        Check("vent pose guard: a zero direction is refused", !VentRules.PoseUsable(new VentVec3(-13.5, 0.0, -4.9), new VentVec3(0.0, 0.0, 0.0)));
        Check("vent pose guard: a NaN direction is refused", !VentRules.PoseUsable(new VentVec3(-13.5, 0.0, -4.9), new VentVec3(double.NaN, 0.0, -1.0)));
        Check("vent pose guard: a NaN or infinite position is refused", !VentRules.PoseUsable(new VentVec3(double.NaN, 0.0, 0.0), new VentVec3(0.0, 0.0, -1.0))
            && !VentRules.PoseUsable(new VentVec3(0.0, double.PositiveInfinity, 0.0), new VentVec3(0.0, 0.0, -1.0)));
        Check("vent pose guard: a short direction is refused", !VentRules.PoseUsable(new VentVec3(0.0, 0.0, 0.0), new VentVec3(0.0, 0.0, -0.4)));

        Check("vent stale: frames 0, 1 and 2 since seen are kept", !VentRules.IsStale(10, 10) && !VentRules.IsStale(11, 10) && !VentRules.IsStale(12, 10));
        Check("vent stale: frame 3 is stopped", VentRules.IsStale(13, 10) && VentRules.IsStale(1000, 10));
        Check("vent stale: a stamp ahead of the frame is kept", !VentRules.IsStale(5, 10));

        var candidates = new List<(double, int)>
        {
            (30_000.0, 1),   // 0: out of range
            (500.0, 2),      // 1
            (100.0, 2),      // 2: nearest
            (19_999.0, 2),   // 3: in range, but the cap is reached first
            (double.NaN, 1), // 4: unknown distance
            (50.0, 0),       // 5: no Starship body
            (1_000.0, 2),    // 6
            (2_000.0, 2),    // 7
        };
        int[] chosen = VentRules.SelectNearest(candidates, VentSettings.EveryStarshipRangeM, VentSettings.MaxVents);
        Check("vent select: within 20 km, nearest first, up to 8 vents", chosen.SequenceEqual(new[] { 2, 1, 6, 7 }), string.Join(",", chosen));
        chosen = VentRules.SelectNearest(candidates, VentSettings.EveryStarshipRangeM, 5);
        Check("vent select: stops at the first craft that would pass the cap", chosen.SequenceEqual(new[] { 2, 1 }), string.Join(",", chosen));
        chosen = VentRules.SelectNearest(new List<(double, int)> { (25_000.0, 1) }, VentSettings.EveryStarshipRangeM, 8);
        Check("vent select: nothing within range gives nothing", chosen.Length == 0);
        chosen = VentRules.SelectNearest(new List<(double, int)> { (10.0, 1), (10.0, 1) }, 20_000.0, 8);
        Check("vent select: equal distances keep their order", chosen.SequenceEqual(new[] { 0, 1 }));
    }

    // The wispy boil-off is the default look, and every named preset fits the per-emitter caps at High quality.
    private static void WispyDefaults()
    {
        var d = new VentSettings();
        VentSettings s = Tuned();
        s.ApplyPreset(VentPreset.WispyBoilOff);
        bool same = true;
        foreach (VentKnob k in VentSettings.Knobs.Where(k => k.IsLook))
            same &= k.Get(s) == k.Get(d);
        Check("vent wispy: the wispy preset is the field defaults' look", same);
        Check("vent wispy: and keeps the placement and LOD", s.StationX == -10.5f && s.MirrorPair && s.LodDistanceM == 40f);
        Check("vent wispy: a core and two strands, the core thin and fast, the strands faint and slow",
            d.HasCore && d.StrandCount == 2 && d.CoreSizeMax < d.SizeMin && d.CoreExitSpeed > d.ExitSpeed && d.CoreOpacity > d.Opacity && d.CoreLifeMax < d.LifeMin);

        s.ApplyPreset(VentPreset.ClassicPuffs);
        Check("vent classic: the first release's single emitter of puffs", !s.HasCore && s.StrandCount == 1 && s.Flow == 24f && s.ExitSpeed == 20f
            && s.SizeMin == 1f && s.SizeMax == 1.6f && s.LifeMax == 12f && s.TurbulenceDeg == 0f && s.LateralJitter == 0f && s.SizeSkew == 1f);
        s.ApplyPreset(VentPreset.BellyFlop);
        Check("vent belly-flop: short lives, high rates, strong drag", s.Drag == 3f && s.Flow == 330f && s.LifeMax == 3f && s.CoreFlow == 500f && s.CoreLifeMax == 0.7f
            && s.CoreOpacity == 2.5f && s.TurbulenceDeg == 8f && s.StrandCount == 2);

        foreach (VentPreset p in Enum.GetValues<VentPreset>().Where(p => p != VentPreset.Defaults))
        {
            VentSettings t = Tuned();
            t.ApplyPreset(p);
            int strands = Math.Max(1, t.StrandCount);
            bool strandFits = t.StrandCount == 0 || t.Flow / strands <= VentSettings.TemplateMaxParticles / t.LifeMax + 1e-3;
            bool coreFits = !t.HasCore || t.CoreFlow <= VentSettings.TemplateMaxParticles / t.CoreLifeMax + 1e-3;
            Check("vent preset: " + p + " spawns what it asks for at High quality (no cap clamp)", strandFits && coreFits,
                $"strand {t.Flow / strands:0.0}/s vs {VentSettings.TemplateMaxParticles / t.LifeMax:0.0}, core {t.CoreFlow:0}/s vs {VentSettings.TemplateMaxParticles / t.CoreLifeMax:0}");
            int perVent = (t.HasCore ? 1 : 0) + t.StrandCount;
            Check("vent preset: " + p + " has 1 to 5 emitters per vent", perVent >= 1 && perVent <= 1 + VentSettings.MaxStrands);
        }

        double live = VentGeometry.LiveEstimate(VentGeometry.EmitterRate(d.CoreFlow, 1, 1, 1.0, d.CoreLifeMax, 512.0), d.CoreLifeMin, d.CoreLifeMax, 512.0)
            + 2 * VentGeometry.LiveEstimate(VentGeometry.EmitterRate(d.Flow, 2, 1, 1.0, d.LifeMax, 512.0), d.LifeMin, d.LifeMax, 512.0);
        Check("vent wispy: about 330 particles alive per vent on 3 emitters", Near(live, 330.0, 2.0), live.ToString("0"));
    }

    // A first-release settings file keeps its placement and modes, but not its look of puffs.
    private static void LegacyFile()
    {
        string[] lines =
        {
            "format = 1",
            "mirror_pair = true",
            "flow = 24",
            "size_min = 0.1",
            "opacity = 1",
            "station_x = -10.5",
            "azimuth_deg = 35",
        };
        var s = new VentSettings();
        var notes = new List<string>();
        bool ok = VentSettingsText.Read(lines, s, notes);
        var d = new VentSettings();
        Check("vent legacy: a format 1 file is read", ok);
        Check("vent legacy: its placement and modes are kept", s.StationX == -10.5f && s.AzimuthDeg == 35f && s.MirrorPair);
        Check("vent legacy: its look is not, so the wispy default stays", s.Flow == d.Flow && s.SizeMin == d.SizeMin && s.Opacity == d.Opacity);
        Check("vent legacy: one note says so", notes.Count == 1 && notes[0].Contains("format 1", StringComparison.Ordinal) && notes[0].Contains("(3 values)", StringComparison.Ordinal),
            string.Join(" | ", notes));
        var t = new VentSettings();
        VentSettingsText.Read(new[] { "flow = 24", "format = 1" }, t, new List<string>());
        Check("vent legacy: a format line after the look still marks the file", t.Flow == d.Flow);
        var u = new VentSettings();
        VentSettingsText.Read(new[] { "flow = 24" }, u, new List<string>());
        Check("vent legacy: a file with no format line is read as the current format", u.Flow == 24f);
    }

    private static void Layers()
    {
        int[] buf = new int[1 + VentSettings.MaxStrands];
        int n = VentRules.LayerPlan(true, 2, false, buf);
        Check("vent layers: a core then two strands", n == 3 && buf[0] == VentRules.CoreLayer && buf[1] == 1 && buf[2] == 2);
        n = VentRules.LayerPlan(true, 2, true, buf);
        Check("vent layers: a far vent keeps the core and one strand", n == 2 && buf[0] == 0 && buf[1] == 1);
        n = VentRules.LayerPlan(false, 4, false, buf);
        Check("vent layers: no core, four strands", n == 4 && buf[0] == 1 && buf[3] == 4);
        Check("vent layers: nothing at all", VentRules.LayerPlan(false, 0, false, buf) == 0);
        Check("vent layers: at most four strands", VentRules.LayerPlan(true, 9, false, buf) == 5 && buf[4] == 4);
        Check("vent layers: a short buffer is not overrun", VentRules.LayerPlan(true, 4, false, new int[2]) == 2);

        Check("vent budget: emitters allowed under the cap", VentRules.EmittersAllowed(0, 3, 24) == 3 && VentRules.EmittersAllowed(22, 3, 24) == 2
            && VentRules.EmittersAllowed(24, 3, 24) == 0 && VentRules.EmittersAllowed(30, 3, 24) == 0 && VentRules.EmittersAllowed(0, 0, 24) == 0);
        int worst = 2 * (1 + VentSettings.MaxStrands) + (VentSettings.MaxVents - 2) * (1 + VentSettings.FarStrands);
        Check("vent budget: the worst case (controlled mirror pair at four strands, six far vents) fits the emitter cap", worst <= VentSettings.MaxEmitters, worst.ToString());
        Check("vent budget: the emitter cap leaves most of the game's 128 slots", VentSettings.MaxEmitters <= 32);

        Check("vent quality: the divisor from the cap", VentGeometry.QualityDivisor(512) == 1 && VentGeometry.QualityDivisor(256) == 2 && VentGeometry.QualityDivisor(128) == 4
            && VentGeometry.QualityDivisor(0) == 1 && VentGeometry.QualityDivisor(1000) == 1 && VentGeometry.QualityDivisor(64) == 4);
        Check("vent quality: size grows as the square root", VentGeometry.QualitySize(1) == 1.0 && VentGeometry.QualitySize(4) == 2.0 && VentGeometry.QualitySize(0) == 1.0);
        Check("vent rate: the strands share the flow", VentGeometry.EmitterRate(116, 2, 1, 1.0, 8.5, 512) == 58.0);
        Check("vent rate: Medium quality halves it", VentGeometry.EmitterRate(116, 2, 2, 1.0, 8.5, 256) == 29.0);
        Check("vent rate: Low quality quarters it", VentGeometry.EmitterRate(116, 2, 4, 1.0, 8.5, 128) == 14.5);
        Check("vent rate: the LOD scales it", VentGeometry.EmitterRate(240, 1, 1, 0.5, 1.1, 512) == 120.0);
        Check("vent rate: the cap still holds", Near(VentGeometry.EmitterRate(600, 1, 1, 1.0, 8.5, 512), 512.0 / 8.5, 1e-9));
        Check("vent rate: no flow is no flow", VentGeometry.EmitterRate(0, 2, 1, 1.0, 8.5, 512) == 0.0 && VentGeometry.EmitterRate(double.NaN, 2, 1, 1.0, 8.5, 512) == 0.0);

        var d = new VentSettings();
        (double ca, double ch, double cw) = VentGeometry.LayerMotion(d, VentRules.CoreLayer);
        (double sa, double sh, double sw) = VentGeometry.LayerMotion(d, 1);
        (_, double sh2, _) = VentGeometry.LayerMotion(d, 2);
        Check("vent motion: the core sways a quarter as far, twice as fast, a third the wobble", Near(ca, 3.25, 1e-6) && Near(ch, 0.54, 1e-6) && Near(cw, 0.1, 1e-6));
        Check("vent motion: each strand at its own frequency", Near(sa, 13.0, 1e-6) && Near(sh, 0.27 * 0.85, 1e-6) && Near(sh2, 0.27 * 1.15, 1e-6) && Near(sw, 0.3, 1e-6));
        Check("vent motion: a fifth strand index wraps the frequency table", Near(VentGeometry.LayerMotion(d, 5).Hz, 0.27 * VentGeometry.StrandHz[0], 1e-6));
    }

    private static void Lod()
    {
        Check("vent lod: nothing inside the reference distance", VentGeometry.DistanceLod(10, 25) == (1.0, 1.0) && VentGeometry.DistanceLod(25, 25) == (1.0, 1.0));
        (double r, double z) = VentGeometry.DistanceLod(50, 25);
        Check("vent lod: twice as far, half the rate, sqrt 2 the size", Near(r, 0.5, 1e-12) && Near(z, Math.Sqrt(2.0), 1e-12));
        (r, z) = VentGeometry.DistanceLod(100, 25);
        Check("vent lod: four times as far, a quarter of the rate, twice the size", Near(r, 0.25, 1e-12) && Near(z, 2.0, 1e-12));
        (r, z) = VentGeometry.DistanceLod(1000, 25);
        Check("vent lod: far away, both limits", r == VentGeometry.MinLodRate && z == VentGeometry.MaxLodSize);
        Check("vent lod: off at 0, and a NaN distance is no LOD", VentGeometry.DistanceLod(500, 0) == (1.0, 1.0) && VentGeometry.DistanceLod(double.NaN, 25) == (1.0, 1.0)
            && VentGeometry.DistanceLod(500, 0, 0.1, 1.0) == (1.0, 1.0));
        Check("vent lod: the strands start with the core (they are most of the particles)", VentGeometry.StrandLodFactor == 1.0);

        // The size floor: a sphere under one quarter-resolution pixel falls between the rays and sparkles, and the
        // pixel grows with the distance, so the square root alone leaves the core's small particles under it.
        (r, z) = VentGeometry.DistanceLod(100, 25, 0.13, 0.45);
        Check("vent lod: the floor lifts the size to one pixel, the rate by 1/size^2", Near(z, 0.45 / 0.13, 1e-9) && Near(r, Math.Max(VentGeometry.MinLodRate, 1.0 / (z * z)), 1e-12), $"{r:0.000} {z:0.000}");
        Check("vent lod: the floor works inside the reference distance too", VentGeometry.DistanceLod(20, 25, 0.1, 0.2).Size == 2.0);
        Check("vent lod: a readable particle is left alone by the floor", VentGeometry.DistanceLod(50, 25, 0.5, 0.17) == VentGeometry.DistanceLod(50, 25));
        var d = new VentSettings();
        double coreR = VentGeometry.TypicalRadius(d.CoreLook, d.SizeSkew), coverage0 = d.CoreFlow * coreR * coreR;
        bool readable = true, even = true;
        string worst = "";
        for (double dist = 25; dist <= 150; dist += 5)
        {
            double px = VentScreen.LowResPixelM(dist, VentScreen.DefaultFovRad, VentScreen.DefaultScreenHeight);
            (double rate, double size) = VentGeometry.LayerSpawn(d, VentRules.CoreLayer, 1, 1, 512, dist, px);
            readable &= coreR * size >= VentGeometry.ReadablePixels * px - 1e-9;
            even &= Near(rate * coreR * coreR * size * size, coverage0 * Math.Max(1.0, VentGeometry.MinLodRate * size * size), 1e-6 * coverage0);
            if (coreR * size < px)
                worst += $" {dist}: {coreR * size:0.000} < {px:0.000}";
        }
        Check("vent lod: the core's typical particle stays at least one low-res pixel out to 150 m (1080p, 50 deg)", readable, worst);
        Check("vent lod: the core's coverage (rate x R^2) stays even until the rate floor", even);
        Check("vent lod: the typical radius is the skewed mean", Near(VentGeometry.TypicalRadius(d.CoreLook, 1.5), 0.12 + 0.1 / 2.5, 1e-6)
            && Near(VentGeometry.TypicalRadius(d.CoreLook, 1.0), 0.17, 1e-6));
        double px25 = VentScreen.LowResPixelM(25, VentScreen.DefaultFovRad, 1080);
        Check("vent lod: a low-res pixel at 25 m on 1080p at 50 deg is about 8.6 cm, a tile about 0.69 m", Near(px25, 0.0863, 5e-4) && Near(1.0 / VentScreen.TilesPerMetre(25, VentScreen.DefaultFovRad, 1080), 0.691, 2e-3)
            && VentScreen.LowResPixelM(0, 1, 1080) == 0.0 && VentScreen.TilesPerMetre(double.NaN, 1, 1080) == 0.0);
    }

    private static void Turbulence()
    {
        var p = new VentPhases(0.3, 1.1, 2.0, 4.4, 5.2);
        double maxA = 0.0, maxB = 0.0, minS = 9.0, maxS = 0.0;
        bool finite = true;
        for (int i = 0; i <= 4000; i++)
        {
            (double a, double b, double sp) = VentGeometry.Meander(i * 0.025, 12.0, 0.25, 0.3, p);
            finite &= double.IsFinite(a) && double.IsFinite(b) && double.IsFinite(sp);
            maxA = Math.Max(maxA, Math.Abs(a));
            maxB = Math.Max(maxB, Math.Abs(b));
            minS = Math.Min(minS, sp);
            maxS = Math.Max(maxS, sp);
        }
        Check("vent meander: finite", finite);
        Check("vent meander: swings no further than 1.5 times the sway", maxA <= 18.0 + 1e-9 && maxB <= 18.0 + 1e-9, $"{maxA:0.00} {maxB:0.00}");
        Check("vent meander: but does swing past the sway", maxA > 12.0 && maxB > 12.0, $"{maxA:0.00} {maxB:0.00}");
        Check("vent meander: the speed wobbles inside 1 +- the share", minS >= 0.7 - 1e-9 && maxS <= 1.3 + 1e-9 && maxS - minS > 0.5, $"{minS:0.000}..{maxS:0.000}");
        Check("vent meander: no sway is a straight axis at full speed", VentGeometry.Meander(3.7, 0.0, 0.25, 0.0, p) == (0.0, 0.0, 1.0));
        Check("vent meander: a NaN time holds still", VentGeometry.Meander(double.NaN, 12.0, 0.25, 0.3, p) == (0.0, 0.0, 1.0));
        Check("vent meander: the speed never drops under 0.1", VentGeometry.Meander(0.0, 0.0, 0.25, 5.0, new VentPhases(0, 0, 0, 0, -Math.PI / 2)).Speed == 0.1);
        Check("vent meander: the phases come out in 0..2 pi", new[] { VentPhases.From(new Random(7)) }.All(q => q.A1 is >= 0 and < 2 * Math.PI && q.S is >= 0 and < 2 * Math.PI));

        var n = new VentVec3(0, 0, -1);
        var b1 = new VentVec3(1, 0, 0);
        var b2 = new VentVec3(0, 1, 0);
        Check("vent swing: no angle keeps the axis", VentGeometry.SwingAxis(n, b1, b2, 0, 0) == n);
        Check("vent swing: 45 deg towards the first cross axis", NearVec(VentGeometry.SwingAxis(n, b1, b2, 45, 0), Math.Sqrt(0.5), 0, -Math.Sqrt(0.5), 1e-12));
        Check("vent swing: always a unit vector, even past 80 deg", Near(VentGeometry.SwingAxis(n, b1, b2, 33, -21).Length(), 1.0, 1e-12)
            && Near(VentGeometry.SwingAxis(n, b1, b2, 89.9, 0).Length(), 1.0, 1e-12) && VentGeometry.SwingAxis(n, b1, b2, 89.9, 0).Z < -0.15);

        Check("vent strands: one strand sits on the centre", VentGeometry.StrandOffset(0, 1, 0.3) == (0.0, 0.0));
        (double u0, double v0) = VentGeometry.StrandOffset(0, 2, 0.15);
        (double u1, double v1) = VentGeometry.StrandOffset(1, 2, 0.15);
        Check("vent strands: two strands side by side, 2 x the spacing apart", Near(u0 + u1, 0, 1e-12) && Near(v0 + v1, 0, 1e-12) && Near(Math.Sqrt((u0 - u1) * (u0 - u1) + (v0 - v1) * (v0 - v1)), 0.3, 1e-12));
        bool onCircle = true;
        for (int i = 0; i < 3; i++)
        {
            (double u, double v) = VentGeometry.StrandOffset(i, 3, 0.2);
            onCircle &= Near(Math.Sqrt(u * u + v * v), 0.2, 1e-12);
        }
        Check("vent strands: three strands round the spacing circle", onCircle);
        Check("vent strands: no spacing, all on the centre", VentGeometry.StrandOffset(1, 3, 0.0) == (0.0, 0.0));

        Check("vent size: the skew's ends are min and max", VentGeometry.SkewedSize(0.1, 0.3, 0, 2) == 0.1 && Near(VentGeometry.SkewedSize(0.1, 0.3, 1, 2), 0.3, 1e-12));
        Check("vent size: skew 2 puts the median at a quarter of the range", Near(VentGeometry.SkewedSize(0.1, 0.3, 0.5, 2), 0.15, 1e-12)
            && Near(VentGeometry.SkewedSize(0.1, 0.3, 0.5, 1), 0.2, 1e-12));
        Check("vent size: an empty range is the minimum", VentGeometry.SkewedSize(0.3, 0.3, 0.7, 2) == 0.3 && VentGeometry.SkewedSize(0.3, 0.2, 0.7, 2) == 0.3);

        Check("vent stagger: a share of the frame step", Near(VentGeometry.StaggerLag(0.5, 1.0 / 60.0), 1.0 / 120.0, 1e-15) && Near(VentGeometry.StaggerLag(2.0, 0.02), 0.02, 1e-15));
        Check("vent stagger: paused or bad steps give none", VentGeometry.StaggerLag(0.5, 0.0) == 0.0 && VentGeometry.StaggerLag(0.5, double.NaN) == 0.0 && VentGeometry.StaggerLag(0.5, -1.0) == 0.0);
        // Four particles in a 60 fps frame of a 240/s core at 12 m/s: without the stagger they start in one place,
        // with it they string out over the 0.2 m the jet moves in the frame.
        double dt = 1.0 / 60.0, spread = 12.0 * (VentGeometry.StaggerLag(0.875, dt) - VentGeometry.StaggerLag(0.125, dt));
        Check("vent stagger: a frame's particles string out over the frame's travel", Near(spread, 12.0 * 0.75 * dt, 1e-12));

        bool kickOk = true;
        var rnd = new Random(3);
        for (int i = 0; i < 500; i++)
        {
            (double y, double z) = VentGeometry.LateralKick(10, 0.15, rnd.NextDouble(), rnd.NextDouble());
            kickOk &= Math.Sqrt(y * y + z * z) <= 1.5 + 1e-12;
        }
        Check("vent kick: never more than the share of the speed", kickOk);
        (double ky, double kz) = VentGeometry.LateralKick(10, 0.15, 1, 0);
        Check("vent kick: the full kick at the disc's edge", Near(ky, 1.5, 1e-12) && Near(kz, 0, 1e-12));
        Check("vent kick: no share or no speed is no kick", VentGeometry.LateralKick(10, 0, 1, 0) == (0.0, 0.0) && VentGeometry.LateralKick(0, 0.15, 1, 0) == (0.0, 0.0));
    }

    private static void Readouts()
    {
        Check("vent envelope: the shader's two smoothstep segments", VentGeometry.Envelope(1, 5, 0.35, 10, 0) == 1 && Near(VentGeometry.Envelope(1, 5, 0.35, 10, 0.35), 5, 1e-12)
            && Near(VentGeometry.Envelope(1, 5, 0.35, 10, 1), 10, 1e-12) && Near(VentGeometry.Envelope(1, 5, 0.35, 10, 0.175), 3, 1e-12));
        Check("vent visible life: gone at sqrt(0.375) of the life", Near(VentGeometry.VisibleLifeShare, Math.Sqrt(0.375), 1e-3));

        // The overlap is the visible discs over a point on the axis, seen side-on, with the particles spread through
        // the spawn ball: a point ball is the line's 2r, a wide ball 3 pi r^2 / (4 Rb).
        Check("vent cover: a point ball is a line of discs", Near(VentGeometry.AxisCover(0.1, 0.0), 0.2, 1e-12));
        Check("vent cover: a ball much wider than the discs", Near(VentGeometry.AxisCover(0.01, 1.0), 3 * Math.PI * 1e-4 / 4 * (1 - 1e-4 / 4), 1e-9));
        Check("vent cover: continuous where the ball meets the disc, and down as the ball widens",
            Near(VentGeometry.AxisCover(0.1, 0.1 - 1e-9), VentGeometry.AxisCover(0.1, 0.1 + 1e-9), 1e-7)
            && VentGeometry.AxisCover(0.1, 0.05) > VentGeometry.AxisCover(0.1, 0.1) && VentGeometry.AxisCover(0.1, 0.1) > VentGeometry.AxisCover(0.1, 0.3)
            && VentGeometry.AxisCover(0.1, 0.05) < 0.2 && VentGeometry.AxisCover(0, 0.1) == 0.0);
        bool cover = true;
        for (double rb = 0.01; rb < 1.0; rb += 0.01)
        {
            double sum = 0.0;
            const int n = 4000;
            for (int i = 0; i < n; i++)
            {
                double y = -rb + (i + 0.5) * 2 * rb / n;
                sum += 3.0 / (4.0 * rb) * (1 - y * y / (rb * rb)) * 2 * Math.Sqrt(Math.Max(0.0, 0.09 - y * y)) * 2 * rb / n;
            }
            cover &= Near(VentGeometry.AxisCover(0.3, rb), sum, 2e-4);
        }
        Check("vent cover: the closed form matches the integral", cover);

        var d = new VentSettings();
        VentLayerReadout core = VentGeometry.Readout(d.CoreLook, 150, 1, 512, d.SizeSkew);
        double rv = Math.Sqrt(0.375) * VentGeometry.TypicalRadius(d.CoreLook, d.SizeSkew);
        Check("vent readout: the core's particles start about 7 cm apart", Near(core.SpacingM, 10.0 / 150.0, 1e-9));
        Check("vent readout: the core overlaps about 2.9 at the vent", Near(core.Overlap, VentGeometry.AxisCover(rv, d.CoreVentRadius) * 15.0, 1e-9) && core.Overlap > 2.5, core.Overlap.ToString("0.00"));
        Check("vent readout: a core particle is about 5 % deep at birth", Near(core.TauBirth, 0.515 * VentGeometry.TypicalRadius(d.CoreLook, d.SizeSkew) * 2 * 0.3, 1e-6) && core.TauPeak >= core.TauBirth);
        Check("vent readout: about 120 core particles alive", Near(core.Live, 120, 1e-4));
        VentLayerReadout strand = VentGeometry.Readout(d.StrandLook, 30, 1, 512, d.SizeSkew);
        Check("vent readout: a strand overlaps over 2.5 and each particle is faint", strand.Overlap > 2.5 && strand.TauBirth < 0.04 && strand.TauPeak < 0.1,
            $"{strand.Overlap:0.00} {strand.TauBirth:0.000} {strand.TauPeak:0.000}");
        var classic = new VentSettings();
        classic.ApplyPreset(VentPreset.ClassicPuffs);
        VentLayerReadout puffs = VentGeometry.Readout(classic.StrandLook, 24, 1, 512, classic.SizeSkew);
        Check("vent readout: the classic puffs overlap under 2 at the vent: beads", puffs.Overlap < 2.0, puffs.Overlap.ToString("0.00"));
        // The first wispy build's core: 0.1-0.18 m particles in a 0.15 m ball. A line model read it as 3.4; spread
        // through the ball it is under 2, the classic puffs' beads.
        var firstCore = new VentLayerLook(240, 12, 3, 6, 0.15f, 0.7f, 1.1f, 0.1f, 0.18f, 1, 2.5f, 0.5f, 4, 0.3f, 0.7f, 0.08f, 0, 2);
        double firstOverlap = VentGeometry.Readout(firstCore, 240, 1, 512, 1.5).Overlap;
        Check("vent readout: a spawn ball wider than the particles thins the overlap (the first wispy core is under 2)", firstOverlap < 2.0, firstOverlap.ToString("0.00"));
        Check("vent readout: the default spawn balls are narrower than the particles' visible radius",
            d.CoreVentRadius < Math.Sqrt(0.375) * VentGeometry.TypicalRadius(d.CoreLook, d.SizeSkew) && d.VentRadius < Math.Sqrt(0.375) * VentGeometry.TypicalRadius(d.StrandLook, d.SizeSkew));
        VentLayerReadout none = VentGeometry.Readout(d.StrandLook, 0, 1, 512);
        Check("vent readout: no rate, no overlap", none.Overlap == 0.0 && double.IsPositiveInfinity(none.SpacingM) && none.Live == 0.0);
        VentLayerReadout big = VentGeometry.Readout(d.CoreLook, 75, 2, 128, d.SizeSkew);
        Check("vent readout: the quality size factor doubles the radius", Near(big.TauBirth, 2 * core.TauBirth, 1e-9) && Near(big.Live, 60, 1e-4));
    }

    // The volumetric renderer keeps 63 particles per 32-pixel screen tile and marches 16 spheres per ray: the
    // estimate of what a vent puts there, side-on.
    private static VentScreenLoad ScreenAt(VentSettings s, double distanceM, double density = 1.225, double wind = 0.0, int height = 1080)
    {
        double px = VentScreen.LowResPixelM(distanceM, VentScreen.DefaultFovRad, height);
        (double k, double sink) = VentScreen.AirOf(s, density, 101_325.0, 9.81);
        return VentScreen.Estimate(VentScreen.LayersOf(s, 1, distanceM, px), k, sink, VentScreen.TilesPerMetre(distanceM, VentScreen.DefaultFovRad, height), wind);
    }

    private static void Screen()
    {
        var d = new VentSettings();
        bool fits = true;
        string detail = "";
        foreach (double dist in new[] { 15.0, 25.0, 50.0, 100.0, 200.0 })
        {
            VentScreenLoad r = ScreenAt(d, dist);
            fits &= r.Valid && r.VisibleDropped < 0.03 && r.CoreDropped < VentScreen.WarnDropped && r.PeakDepth < 1.5 * VentScreen.MaxPerRay;
            detail += $" {dist}: {r.Peak:0}/{100 * r.VisibleDropped:0.0}%/{100 * r.CoreDropped:0.0}%/{r.PeakDepth:0.0}";
        }
        Check("vent screen: the defaults fit the renderer's tiles on the pad, 15-200 m, 1080p", fits, detail);

        // The first wispy build: about 970 particles a vent, strands growing tenfold. Its grown, faded spheres
        // outrank the core's, so the core lost its tiles: the review's finding.
        VentSettings first = new VentSettings();
        first.SetLook(new Dictionary<string, float>
        {
            ["flow"] = 116, ["exit_speed"] = 6.5f, ["vent_radius"] = 0.25f, ["life_min"] = 4.5f, ["life_max"] = 8.5f, ["size_min"] = 0.22f, ["size_max"] = 0.42f,
            ["grow_peak"] = 5, ["grow_peak_at"] = 0.35f, ["grow_end"] = 10, ["alpha_start"] = 0.12f, ["alpha_peak"] = 0.38f, ["opacity"] = 0.75f,
            ["core_flow"] = 240, ["core_exit_speed"] = 12, ["core_spread_deg"] = 6, ["core_vent_radius"] = 0.15f, ["core_life_min"] = 0.7f, ["core_life_max"] = 1.1f,
            ["core_size_min"] = 0.1f, ["core_size_max"] = 0.18f, ["core_grow_peak"] = 2.5f, ["core_grow_end"] = 4,
        });
        VentScreenLoad firstLoad = ScreenAt(first, 25);
        Check("vent screen: the first wispy build overflowed the tiles and lost the core", firstLoad.Peak > 2 * VentScreen.MaxPerTile && firstLoad.CoreDropped > 0.3 && firstLoad.VisibleDropped > 0.3,
            $"{firstLoad.Peak:0} {firstLoad.VisibleDropped:0.00} {firstLoad.CoreDropped:0.00}");

        // Growing on after the fade fills the tiles with spheres nobody sees.
        VentSettings tail = new VentSettings();
        tail.GrowEnd = 10f;
        VentScreenLoad tailLoad = ScreenAt(tail, 25), own = ScreenAt(d, 25);
        Check("vent screen: a grow end far past the peak drops more of what is seen", tailLoad.VisibleDropped > own.VisibleDropped + 0.05 && tailLoad.Peak > own.Peak,
            $"{tailLoad.VisibleDropped:0.00} vs {own.VisibleDropped:0.00}");
        // More flow past the cap makes it worse, not denser.
        VentSettings more = new VentSettings();
        more.Flow = 240f;
        more.CoreFlow = 500f;
        VentScreenLoad moreLoad = ScreenAt(more, 25);
        Check("vent screen: four times the flow overflows the tiles", moreLoad.VisibleDropped > 0.1 && moreLoad.CoreDropped > own.CoreDropped, $"{moreLoad.VisibleDropped:0.00}");

        VentSettings pad = new VentSettings();
        pad.ApplyPreset(VentPreset.PadBoilOff);
        VentScreenLoad padLoad = ScreenAt(pad, 25);
        Check("vent screen: the pad cloud fits on the pad", padLoad.VisibleDropped < 0.03 && padLoad.CoreDropped < VentScreen.WarnDropped, $"{padLoad.VisibleDropped:0.00} {padLoad.CoreDropped:0.00}");
        VentSettings flop = new VentSettings();
        flop.ApplyPreset(VentPreset.BellyFlop);
        VentScreenLoad flopLoad = ScreenAt(flop, 25, density: 0.4, wind: 80.0), flopStill = ScreenAt(flop, 25);
        Check("vent screen: the belly-flop fits in flight (0.4 kg/m3, 80 m/s past the lee vent) but not in still air",
            flopLoad.VisibleDropped < 0.03 && flopLoad.CoreDropped < VentScreen.WarnDropped && flopStill.CoreDropped > 0.5, $"{flopLoad.VisibleDropped:0.00} {flopLoad.CoreDropped:0.00} still {flopStill.CoreDropped:0.00}");
        VentScreenLoad hi = ScreenAt(d, 25, height: 2160);
        Check("vent screen: a taller screen has smaller tiles, so fewer particles in each", hi.Peak < own.Peak && hi.VisibleDropped <= own.VisibleDropped);

        Check("vent screen: no layers or no tiles is an empty load", VentScreen.Estimate(new List<VentScreenLayer>(), 1, 2, 1.4).Peak == 0.0
            && VentScreen.Estimate(VentScreen.LayersOf(d, 1, 25, 0.09), 1, 2, 0.0).Peak == 0.0);
        VentSettings none = new VentSettings();
        none.CoreFlow = 0f;
        none.Strands = 0f;
        Check("vent screen: a vent with nothing to spawn has no layers", VentScreen.LayersOf(none, 1, 25, 0.09).Count == 0);
        List<VentScreenLayer> layers = VentScreen.LayersOf(d, 1, 25, 0.09);
        Check("vent screen: the layers carry the core and the strands' total rate", layers.Count == 2 && layers[0].IsCore && Near(layers[0].Rate, 150, 1e-9) && !layers[1].IsCore && Near(layers[1].Rate, 60, 1e-9));
        Check("vent screen: the estimate counts the particles it laid out", Near(own.Particles, 330, 2), own.Particles.ToString("0"));
        VentScreenLoad again = ScreenAt(d, 25);
        Check("vent screen: the estimate is deterministic", again == own);
    }
}
