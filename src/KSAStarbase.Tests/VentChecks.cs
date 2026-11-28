using System.Xml.Linq;
using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// The vent plume's pure core: the settings and their clamps, the settings file, the copy forms, the shipped
// template against the defaults, the placement maths and the lifecycle rules (pose guard, stale frames, the
// every-Starship selection, the auto-lee smoothing).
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
        Check("vent: the belly-flop defaults", s.Flow == 24f && s.ExitSpeed == 20f && s.SpeedJitter == 5f && s.SpreadDeg == 12f
            && s.GasDensity == 1.6f && s.Drag == 1f && s.LifeMin == 6f && s.LifeMax == 12f && s.StationX == -13.5f && s.AzimuthDeg == 0f);
    }

    private static void Clamps()
    {
        var s = new VentSettings { Flow = 500f, ExitSpeed = -3f, Opacity = float.NaN, StationX = float.PositiveInfinity };
        Check("vent: Clamp reports a change", s.Clamp());
        Check("vent: a value over its range is clamped", s.Flow == 120f, s.Flow.ToString());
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
        Check("vent file: has its format line", text.Contains("format = 1", StringComparison.Ordinal));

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
            "format = 1",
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
        Check("vent file: the bad values keep the defaults", s.Drag == 1f && s.Opacity == 1f && !s.MirrorPair);
        Check("vent file: enabled in a file is not read", !s.Enabled);
        Check("vent file: the notes name the lines", notes.Any(n => n.StartsWith("line 4:", StringComparison.Ordinal)) && notes.Any(n => n.Contains("unknown key colour", StringComparison.Ordinal)));

        var t = new VentSettings();
        notes.Clear();
        ok = VentSettingsText.Read(new[] { "format = 2", "flow = 99" }, t, notes);
        Check("vent file: another format is not read at all", !ok && t.Flow == 24f && notes.Count == 1, string.Join(" | ", notes));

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
        const string expected = "vent flow=24 speed=20 jitter=5 spread=12 radius=0.3 density=1.6 drag=1 life=6..12 size=1..1.6 grow=1/4@0.5/8 alpha=0.6/0.35@0.15/0 opacity=1 bright=1 x=-13.5 az=0 standoff=0.1 cant=0 mirror=0 autolee=0 tau=0.5";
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
        Check("vent copy line: a bad pair is one note and the rest are read", notes.Count == 5 && bad.ExitSpeed == 50f && bad.Flow == 24f, string.Join(" | ", notes));
    }

    private static XElement? Emitter(string xml)
    {
        try
        {
            XElement e = XElement.Parse(xml);
            return e.Name.LocalName == "ParticleEmitter" ? e : e.Element("ParticleEmitter");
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
        XElement? shipped;
        try
        {
            XDocument doc = XDocument.Load(path);
            shipped = doc.Root?.Name.LocalName == "Assets" ? doc.Root.Element("ParticleEmitter") : null;
        }
        catch (Exception ex)
        {
            Check("vent template: the shipped file parses", false, ex.Message);
            return;
        }
        if (shipped == null)
        {
            Check("vent template: the shipped file has one ParticleEmitter under Assets", false);
            return;
        }
        Check("vent template: the shipped file holds exactly the one template", XDocument.Load(path).Root!.Elements().Count() == 1);
        List<KeyValuePair<string, float>> look = LookOf(shipped);
        Check("vent template: every look value is read from the shipped template", look.Count == VentSettings.Knobs.Count(k => k.IsLook), look.Count.ToString());
        var seeded = new VentSettings();
        seeded.SetLook(look);
        bool inRange = true;
        foreach (KeyValuePair<string, float> kv in look)
            inRange &= VentSettings.Knob(kv.Key) is { } k && Near(k.Get(seeded), kv.Value, 1e-6);
        Check("vent template: the shipped look is in range (the clamp changes nothing)", inRange);
        if (Emitter(VentSettingsText.CopyXml(seeded)) is not { } copied)
            return;
        XElement a = WithoutComments(shipped), b = WithoutComments(copied);
        Check("vent template: the shipped template equals Copy XML of the look read from it", XNode.DeepEquals(a, b), Diff(a, b));
    }

    // The look as VentFeature.SeedFromTemplate reads it from the loaded ParticleEmitterReference, here from the XML.
    private static List<KeyValuePair<string, float>> LookOf(XElement e)
    {
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        var look = new List<KeyValuePair<string, float>>();
        void Add(string key, string? text, Func<double, float>? map = null)
        {
            if (text != null && double.TryParse(text, System.Globalization.NumberStyles.Float, inv, out double v))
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
        bool same = true;
        string diff = "";
        foreach (VentKnob k in VentSettings.Knobs.Where(k => k.IsLook))
            if (!Near(k.Get(seeded), k.Get(tuned), 1e-3))
            {
                same = false;
                diff += $" {k.Key}: {k.Get(seeded)} vs {k.Get(tuned)}";
            }
        Check("vent seed: Copy XML of a tuned look reads back as that look", same, diff);
        var d = new VentSettings();
        Check("vent seed: the placement and modes are not taken from the template", seeded.StationX == d.StationX && seeded.AzimuthDeg == d.AzimuthDeg
            && seeded.StandoffM == d.StandoffM && seeded.CantDeg == d.CantDeg && seeded.AutoLeeTau == d.AutoLeeTau && seeded.ControlledOnly && !seeded.MirrorPair && !seeded.Enabled);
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

        var shipped = new VentSettings { Flow = 50f, Brightness = 1.5f, GrowEnd = 10f };
        VentSettings s = Tuned();
        s.ApplyPreset(VentPreset.Defaults, shipped);
        Check("vent seed: Defaults goes back to the shipped look", s.Flow == 50f && s.Brightness == 1.5f && s.GrowEnd == 10f && s.ExitSpeed == shipped.ExitSpeed);
        Check("vent seed: Defaults keeps the placement", s.StationX == -10.5f && s.AzimuthDeg == 35f && s.MirrorPair && s.AutoLee);
        s.ApplyPreset(VentPreset.PadBoilOff, shipped);
        Check("vent seed: a named preset starts from the field defaults, not the shipped look", s.Flow == 12f && s.Brightness == new VentSettings().Brightness);
        Check("vent flow: 24 puffs/s reads as 10 kg/s", Near(24.0 / VentSettings.PuffsPerKgPerS, 10.0, 1e-5));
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
        Check("vent preset: vacuum's look", s.ExitSpeed == 150f && s.SpeedJitter == 40f && s.SpreadDeg == 50f && s.LifeMax == 6f && s.GrowEnd == 15f && s.Flow == 40f);
        Check("vent preset: the placement and modes are kept", s.StationX == -10.5f && s.AzimuthDeg == 35f && s.MirrorPair && s.AutoLee && !s.ControlledOnly && s.Enabled);
        s.ApplyPreset(VentPreset.PadBoilOff);
        Check("vent preset: pad boil-off", s.Flow == 12f && s.ExitSpeed == 8f && s.GasDensity == 2.5f && s.Drag == 1.5f && s.LifeMin == 15f && s.LifeMax == 25f && s.GrowEnd == 12f);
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
        Check("vent pose: the default spawn centre sits a standoff and a radius off the skin", NearVec(p.Position, -13.5, 0.0, -4.9, 1e-6), p.Position.ToString());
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
}
