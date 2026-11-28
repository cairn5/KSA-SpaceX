namespace KSAStarbase;

/// <summary>
/// One tunable number of the vent plume: its settings-file key, its range and its default. The table in
/// <see cref="VentSettings.Knobs"/> drives the clamp, the settings file and its checks, so a new tunable is one line.
/// </summary>
internal sealed class VentKnob
{
    public VentKnob(string key, float min, float max, float defaultValue, Func<VentSettings, float> get, Action<VentSettings, float> set, bool isLook = true)
    {
        IsLook = isLook;
        Key = key;
        Min = min;
        Max = max;
        Default = defaultValue;
        Get = get;
        Set = set;
    }

    public string Key { get; }
    public float Min { get; }
    public float Max { get; }
    public float Default { get; }
    public Func<VentSettings, float> Get { get; }
    public Action<VentSettings, float> Set { get; }

    /// <summary>Part of the look (flow, air response, look), which the template and the presets set; false for the placement.</summary>
    public bool IsLook { get; }
}

/// <summary>The looks the vent window's preset buttons set.</summary>
internal enum VentPreset
{
    /// <summary>The loaded template's own look (the belly-flop vent as shipped).</summary>
    Defaults,
    BellyFlop,
    PadBoilOff,
    Vacuum,
}

/// <summary>
/// Every value the vent plume window varies, with its default and range: the flow, the air response, the look and
/// the placement on the Starship body. The fields are plain floats so that the window's sliders can take them by
/// reference; <see cref="Clamp"/> brings any value back into range afterwards. Pure: no game types.
///
/// <see cref="Enabled"/> starts off every session and is never saved, so a vent never starts by itself. The field
/// defaults are the belly-flop look and the code's fallback. At load the game side seeds the look from the template in
/// mod/KSAStarshipVents.xml (<see cref="SetLook"/>), so a pasted "Copy XML" block is the shipped look; the settings
/// file, while it exists, wins over both.
/// </summary>
internal sealed class VentSettings
{
    /// <summary>The emitter template in mod/KSAStarshipVents.xml.</summary>
    public const string TemplateId = "KSAStarship_VentPlume";

    /// <summary>The Starship body part the vent sits on.</summary>
    public const string BodyPartId = "KSAStarship_Prefab_BodyA";

    /// <summary>The body's hull radius, m: a 4.5 m cylinder, 33 m long, centred on its part origin.</summary>
    public const double HullRadiusM = 4.5;

    /// <summary>Half the body's length, m: the station range is +-this.</summary>
    public const double HalfLengthM = 16.5;

    /// <summary>The emitter's particle ceiling in the template, before Particle Quality divides it.</summary>
    public const int TemplateMaxParticles = 512;

    /// <summary>In the every-Starship mode, only craft this close to the camera get a vent, m.</summary>
    public const double EveryStarshipRangeM = 20_000.0;

    /// <summary>The most vents alive at once, out of the game's 128 shared emitter slots.</summary>
    public const int MaxVents = 8;

    /// <summary>The jitter is kept at or under this share of the exit speed, so no puff starts backwards into the hull.</summary>
    public const float MaxJitterShare = 0.9f;

    /// <summary>Puffs a second per kg/s of vented gas: only for the window's mass-flow read-out.</summary>
    public const float PuffsPerKgPerS = 2.4f;

    // The colour stops of the template at brightness 1: white with a touch of blue, HDR above 1 like the stock ice.
    public static readonly (float R, float G, float B) ColourStart = (1.2f, 1.25f, 1.3f);
    public static readonly (float R, float G, float B) ColourMid = (1.05f, 1.08f, 1.12f);
    public static readonly (float R, float G, float B) ColourEnd = (0.9f, 0.9f, 0.95f);
    public const float ColourMidAt = 0.5f;

    /// <summary>On or off. Starts off every session and is never written to the settings file.</summary>
    public bool Enabled;

    /// <summary>Only the controlled craft gets a vent; off, every Starship within <see cref="EveryStarshipRangeM"/>.</summary>
    public bool ControlledOnly = true;

    /// <summary>A second vent at minus the azimuth: the real ship's pair of engine-chill vents.</summary>
    public bool MirrorPair;

    /// <summary>The azimuth follows the lee side of the air flow, about the fixed azimuth as an offset.</summary>
    public bool AutoLee;

    // Flow
    public float Flow = 24f;
    public float ExitSpeed = 20f;
    public float SpeedJitter = 5f;
    public float SpreadDeg = 12f;
    public float VentRadius = 0.3f;

    // Air response
    public float GasDensity = 1.6f;
    public float Drag = 1f;

    // Look
    public float LifeMin = 6f;
    public float LifeMax = 12f;
    public float SizeMin = 1f;
    public float SizeMax = 1.6f;
    public float GrowStart = 1f;
    public float GrowPeak = 4f;
    public float GrowPeakAt = 0.5f;
    public float GrowEnd = 8f;
    public float AlphaStart = 0.6f;
    public float AlphaPeak = 0.35f;
    public float AlphaPeakAt = 0.15f;
    public float AlphaEnd = 0f;
    public float Opacity = 1f;
    public float Brightness = 1f;

    // Placement, in the body part's frame: +X nose, +Z belly, -Z back (the lee side in the belly-flop), +Y starboard.
    public float StationX = -13.5f;
    public float AzimuthDeg = 0f;
    public float StandoffM = 0.1f;
    public float CantDeg = 0f;
    public float AutoLeeTau = 0.5f;

    /// <summary>Every number, in the settings file's order.</summary>
    public static readonly VentKnob[] Knobs =
    {
        new("flow", 0f, 120f, 24f, s => s.Flow, (s, v) => s.Flow = v),
        new("exit_speed", 0f, 300f, 20f, s => s.ExitSpeed, (s, v) => s.ExitSpeed = v),
        new("speed_jitter", 0f, 50f, 5f, s => s.SpeedJitter, (s, v) => s.SpeedJitter = v),
        new("spread_deg", 0f, 90f, 12f, s => s.SpreadDeg, (s, v) => s.SpreadDeg = v),
        new("vent_radius", 0.05f, 2f, 0.3f, s => s.VentRadius, (s, v) => s.VentRadius = v),
        new("gas_density", 0.2f, 8f, 1.6f, s => s.GasDensity, (s, v) => s.GasDensity = v),
        new("drag", 0f, 5f, 1f, s => s.Drag, (s, v) => s.Drag = v),
        new("life_min", 0.5f, 30f, 6f, s => s.LifeMin, (s, v) => s.LifeMin = v),
        new("life_max", 0.5f, 30f, 12f, s => s.LifeMax, (s, v) => s.LifeMax = v),
        new("size_min", 0.1f, 5f, 1f, s => s.SizeMin, (s, v) => s.SizeMin = v),
        new("size_max", 0.1f, 5f, 1.6f, s => s.SizeMax, (s, v) => s.SizeMax = v),
        new("grow_start", 0f, 20f, 1f, s => s.GrowStart, (s, v) => s.GrowStart = v),
        new("grow_peak", 0f, 20f, 4f, s => s.GrowPeak, (s, v) => s.GrowPeak = v),
        new("grow_peak_at", 0f, 1f, 0.5f, s => s.GrowPeakAt, (s, v) => s.GrowPeakAt = v),
        new("grow_end", 0f, 20f, 8f, s => s.GrowEnd, (s, v) => s.GrowEnd = v),
        new("alpha_start", 0f, 1f, 0.6f, s => s.AlphaStart, (s, v) => s.AlphaStart = v),
        new("alpha_peak", 0f, 1f, 0.35f, s => s.AlphaPeak, (s, v) => s.AlphaPeak = v),
        new("alpha_peak_at", 0f, 1f, 0.15f, s => s.AlphaPeakAt, (s, v) => s.AlphaPeakAt = v),
        new("alpha_end", 0f, 1f, 0f, s => s.AlphaEnd, (s, v) => s.AlphaEnd = v),
        new("opacity", 0f, 3f, 1f, s => s.Opacity, (s, v) => s.Opacity = v),
        new("brightness", 0.2f, 3f, 1f, s => s.Brightness, (s, v) => s.Brightness = v),
        new("station_x", -16.5f, 16.5f, -13.5f, s => s.StationX, (s, v) => s.StationX = v, isLook: false),
        new("azimuth_deg", -180f, 180f, 0f, s => s.AzimuthDeg, (s, v) => s.AzimuthDeg = v, isLook: false),
        new("standoff", 0f, 2f, 0.1f, s => s.StandoffM, (s, v) => s.StandoffM = v, isLook: false),
        new("cant_deg", 0f, 45f, 0f, s => s.CantDeg, (s, v) => s.CantDeg = v, isLook: false),
        new("auto_lee_tau", 0.05f, 5f, 0.5f, s => s.AutoLeeTau, (s, v) => s.AutoLeeTau = v, isLook: false),
    };

    public static VentKnob? Knob(string key)
    {
        foreach (VentKnob k in Knobs)
            if (string.Equals(k.Key, key, StringComparison.Ordinal))
                return k;
        return null;
    }

    /// <summary>The jitter's ceiling at the current exit speed.</summary>
    public float JitterCeiling => MathF.Max(0f, MaxJitterShare * ExitSpeed);

    /// <summary>
    /// Brings every value into range: a NaN or infinity goes back to its default, the rest are clamped. Then the
    /// pairs are put in order (a minimum above its maximum lifts the maximum) and the jitter is kept under 0.9 of
    /// the exit speed. Returns whether anything changed.
    /// </summary>
    public bool Clamp()
    {
        bool changed = false;
        foreach (VentKnob k in Knobs)
        {
            float v = k.Get(this);
            float c = float.IsFinite(v) ? Math.Clamp(v, k.Min, k.Max) : k.Default;
            if (c != v)
            {
                k.Set(this, c);
                changed = true;
            }
        }
        if (LifeMax < LifeMin)
        {
            LifeMax = LifeMin;
            changed = true;
        }
        if (SizeMax < SizeMin)
        {
            SizeMax = SizeMin;
            changed = true;
        }
        if (SpeedJitter > JitterCeiling)
        {
            SpeedJitter = JitterCeiling;
            changed = true;
        }
        return changed;
    }

    /// <summary>Every value of <paramref name="other"/>, Enabled and the modes included.</summary>
    public void CopyFrom(VentSettings other)
    {
        Enabled = other.Enabled;
        ControlledOnly = other.ControlledOnly;
        MirrorPair = other.MirrorPair;
        AutoLee = other.AutoLee;
        foreach (VentKnob k in Knobs)
            k.Set(this, k.Get(other));
    }

    /// <summary>Whether every saved value matches (Enabled is not compared: it is never saved).</summary>
    public bool SameSaved(VentSettings other)
    {
        if (ControlledOnly != other.ControlledOnly || MirrorPair != other.MirrorPair || AutoLee != other.AutoLee)
            return false;
        foreach (VentKnob k in Knobs)
            if (k.Get(this) != k.Get(other))
                return false;
        return true;
    }

    /// <summary>
    /// Sets the look values found in <paramref name="values"/> (knob key to value, as read from a loaded template),
    /// then clamps. Placement keys, unknown keys and values that are not finite are left alone: the template has
    /// no placement, and a value it lacks keeps what was there.
    /// </summary>
    public void SetLook(IEnumerable<KeyValuePair<string, float>> values)
    {
        foreach (KeyValuePair<string, float> kv in values)
            if (Knob(kv.Key) is { IsLook: true } k && float.IsFinite(kv.Value))
                k.Set(this, kv.Value);
        Clamp();
    }

    /// <summary>
    /// The spread in degrees from a template's EmitterExtents.X in radians, to 0.01 deg: Copy XML writes the radians to
    /// four places, so 12 deg comes back as 12 and not 11.998.
    /// </summary>
    public static float SpreadDegFromRadians(double radians) => (float)Math.Round(radians * 180.0 / Math.PI, 2);

    /// <summary>The brightness from a template's first colour stop's red, to 0.001: Copy XML writes it as brightness times <see cref="ColourStart"/>.</summary>
    public static float BrightnessFromStartRed(double red) => (float)Math.Round(red / ColourStart.R, 3);

    /// <summary>
    /// Sets the flow, air response and look of a preset. The placement, the modes and Enabled are kept: a preset
    /// changes how the gas looks, not where the vent is. Defaults goes back to <paramref name="shipped"/>, the look the
    /// loaded template carries (these field defaults when it is null). The named presets start from the field defaults,
    /// so they look the same whatever has been pasted into the template.
    /// </summary>
    public void ApplyPreset(VentPreset preset, VentSettings? shipped = null)
    {
        VentSettings d = preset == VentPreset.Defaults ? shipped ?? new VentSettings() : new VentSettings();
        foreach (VentKnob k in Knobs)
            if (k.IsLook)
                k.Set(this, k.Get(d));
        switch (preset)
        {
            case VentPreset.PadBoilOff:
                // Slow, heavy boil-off that rolls down the hull and pools: pad clouds want long lives.
                Flow = 12f;
                ExitSpeed = 8f;
                SpeedJitter = 3f;
                GasDensity = 2.5f;
                Drag = 1.5f;
                LifeMin = 15f;
                LifeMax = 25f;
                GrowEnd = 12f;
                break;
            case VentPreset.Vacuum:
                // A fast, wide cone of ice that fades in seconds; Density and Drag do nothing under 100 Pa.
                Flow = 40f;
                ExitSpeed = 150f;
                SpeedJitter = 40f;
                SpreadDeg = 50f;
                LifeMin = 3f;
                LifeMax = 6f;
                SizeMin = 0.6f;
                SizeMax = 1f;
                GrowStart = 1f;
                GrowPeak = 6f;
                GrowPeakAt = 0.3f;
                GrowEnd = 15f;
                AlphaStart = 0.4f;
                AlphaPeak = 0.15f;
                AlphaPeakAt = 0.1f;
                AlphaEnd = 0f;
                break;
        }
        Clamp();
    }
}
