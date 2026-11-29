namespace KSAStarbase;

/// <summary>Where a knob belongs: which template carries it, or that presets leave it alone.</summary>
internal enum VentKnobKind
{
    /// <summary>The strands' look, carried by the KSAStarship_VentPlume template (plus the shared air and brightness).</summary>
    StrandLook,

    /// <summary>The core jet's look, carried by the KSAStarship_VentCore template.</summary>
    CoreLook,

    /// <summary>Part of the look that no template field can hold (strand count, turbulence): presets set it, Copy XML writes it as a comment.</summary>
    Motion,

    /// <summary>Not the look: the placement and the distance LOD. Presets keep it and no template holds it.</summary>
    Setup,
}

/// <summary>
/// One tunable number of the vent plume: its settings-file key, its range and its default. The table in
/// <see cref="VentSettings.Knobs"/> drives the clamp, the settings file and its checks, so a new tunable is one line.
/// </summary>
internal sealed class VentKnob
{
    public VentKnob(string key, float min, float max, float defaultValue, Func<VentSettings, float> get, Action<VentSettings, float> set, VentKnobKind kind = VentKnobKind.StrandLook)
    {
        Kind = kind;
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
    public VentKnobKind Kind { get; }

    /// <summary>Part of the look, which the presets set; false for the placement and the LOD.</summary>
    public bool IsLook => Kind != VentKnobKind.Setup;

    /// <summary>Read from a template at load (and written into one by Copy XML).</summary>
    public bool InTemplate => Kind is VentKnobKind.StrandLook or VentKnobKind.CoreLook;
}

/// <summary>The looks the vent window's preset buttons set.</summary>
internal enum VentPreset
{
    /// <summary>The loaded templates' own look (the wispy boil-off as shipped).</summary>
    Defaults,
    BellyFlop,
    PadBoilOff,
    Vacuum,

    /// <summary>The look the field defaults are: a thin core jet and two meandering strands of faint, growing wisps.</summary>
    WispyBoilOff,

    /// <summary>The first release's single emitter of big puffs, for comparison.</summary>
    ClassicPuffs,
}

/// <summary>
/// One layer's look as the emitter gets it: the core jet's or the strands' values, so that the game side, the copy
/// forms and the read-outs treat both alike.
/// </summary>
internal readonly record struct VentLayerLook(
    float Flow, float ExitSpeed, float SpeedJitter, float SpreadDeg, float VentRadius,
    float LifeMin, float LifeMax, float SizeMin, float SizeMax,
    float GrowStart, float GrowPeak, float GrowPeakAt, float GrowEnd,
    float AlphaStart, float AlphaPeak, float AlphaPeakAt, float AlphaEnd, float Opacity);

/// <summary>
/// Every value the vent plume window varies, with its default and range: the flow, the air response, the look, the
/// motion and the placement on the Starship body. The fields are plain floats so that the window's sliders can take
/// them by reference; <see cref="Clamp"/> brings any value back into range afterwards. Pure: no game types.
///
/// A vent is several emitters from the game's pool sharing one placement: a short-lived, dense core jet (the core_*
/// knobs) and <see cref="Strands"/> longer-lived strands of faint wisps (the unprefixed knobs), each strand meandering
/// on its own slow noise. A volumetric particle is a lumpy sphere whatever its size, so a continuous wisp only comes
/// from many faint particles overlapping; the layers, the turbulence and the spawn stagger are there for that. The
/// renderer caps how many: 63 particles per 32-pixel screen tile and 16 spheres per ray (<see cref="VentScreen"/>),
/// so the defaults are faint, mid-sized particles that barely grow, a few hundred per vent, not thousands of tiny ones.
///
/// <see cref="Enabled"/> starts off every session and is never saved, so a vent never starts by itself. The field
/// defaults are the wispy boil-off and the code's fallback. At load the game side seeds the look from the templates in
/// mod/KSAStarshipVents.xml (<see cref="SetLook"/>), so a pasted "Copy XML" block is the shipped look; the settings
/// file, while it exists, wins over both.
/// </summary>
internal sealed class VentSettings
{
    /// <summary>The strands' emitter template in mod/KSAStarshipVents.xml (the first release's single template).</summary>
    public const string TemplateId = "KSAStarship_VentPlume";

    /// <summary>The core jet's emitter template. The core spawns from <see cref="TemplateId"/> when it is missing.</summary>
    public const string CoreTemplateId = "KSAStarship_VentCore";

    /// <summary>The Starship body part the vent sits on.</summary>
    public const string BodyPartId = "KSAStarship_Prefab_BodyA";

    /// <summary>The body's hull radius, m: a 4.5 m cylinder, 33 m long, centred on its part origin.</summary>
    public const double HullRadiusM = 4.5;

    /// <summary>Half the body's length, m: the station range is +-this.</summary>
    public const double HalfLengthM = 16.5;

    /// <summary>An emitter's particle ceiling in the templates, before Particle Quality divides it: the game's own per-emitter cap.</summary>
    public const int TemplateMaxParticles = 512;

    /// <summary>In the every-Starship mode, only craft this close to the camera get a vent, m.</summary>
    public const double EveryStarshipRangeM = 20_000.0;

    /// <summary>The most vents alive at once.</summary>
    public const int MaxVents = 8;

    /// <summary>The most strands a vent can have.</summary>
    public const int MaxStrands = 4;

    /// <summary>The most vent emitters alive at once, out of the game's 128 shared emitter slots.</summary>
    public const int MaxEmitters = 24;

    /// <summary>Strands per vent on craft other than the controlled one, in the every-Starship mode.</summary>
    public const int FarStrands = 1;

    /// <summary>The jitter is kept at or under this share of the exit speed, so no puff starts backwards into the hull.</summary>
    public const float MaxJitterShare = 0.9f;

    /// <summary>Particles a second per kg/s of vented gas, over both layers: only for the window's mass-flow read-out.</summary>
    public const float PuffsPerKgPerS = 24f;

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

    // Strands' flow: the flow is the vent's total, shared out over the strands.
    public float Flow = 60f;
    public float ExitSpeed = 4.5f;
    public float SpeedJitter = 3f;
    public float SpreadDeg = 22f;
    public float VentRadius = 0.1f;

    // Air response, shared by both layers
    public float GasDensity = 1.6f;
    public float Drag = 1f;

    // Strands' look
    public float LifeMin = 2.5f;
    public float LifeMax = 4.5f;
    public float SizeMin = 0.26f;
    public float SizeMax = 0.44f;
    public float GrowStart = 1f;
    public float GrowPeak = 1.8f;
    public float GrowPeakAt = 0.4f;
    public float GrowEnd = 2.1f;
    public float AlphaStart = 0.15f;
    public float AlphaPeak = 0.5f;
    public float AlphaPeakAt = 0.2f;
    public float AlphaEnd = 0f;
    public float Opacity = 1f;

    /// <summary>Shared by both layers.</summary>
    public float Brightness = 1f;

    // Placement, in the body part's frame: +X nose, +Z belly, -Z back (the lee side in the belly-flop), +Y starboard.
    public float StationX = -13.5f;
    public float AzimuthDeg = 0f;
    public float StandoffM = 0.1f;
    public float CantDeg = 0f;
    public float AutoLeeTau = 0.5f;

    // Core jet: 0 flow is no core.
    public float CoreFlow = 150f;
    public float CoreExitSpeed = 10f;
    public float CoreSpeedJitter = 3f;
    public float CoreSpreadDeg = 5f;
    public float CoreVentRadius = 0.05f;
    public float CoreLifeMin = 0.6f;
    public float CoreLifeMax = 1f;
    public float CoreSizeMin = 0.12f;
    public float CoreSizeMax = 0.22f;
    public float CoreGrowStart = 1f;
    public float CoreGrowPeak = 1.8f;
    public float CoreGrowPeakAt = 0.5f;
    public float CoreGrowEnd = 2.2f;
    public float CoreAlphaStart = 0.3f;
    public float CoreAlphaPeak = 0.7f;
    public float CoreAlphaPeakAt = 0.08f;
    public float CoreAlphaEnd = 0f;
    public float CoreOpacity = 2f;

    // Motion: the strands and their turbulence. A whole number of strands (the clamp rounds it).
    public float Strands = 2f;
    public float StrandOffsetM = 0.15f;
    public float TurbulenceDeg = 13f;
    public float TurbulenceHz = 0.27f;
    public float SpeedWobble = 0.3f;
    public float LateralJitter = 0.15f;
    public float SizeSkew = 1.5f;

    /// <summary>Beyond this camera distance the layers trade rate for size (0: off), m; the strands from <see cref="VentGeometry.StrandLodFactor"/> times it. The pixel floor applies at any distance while it is on.</summary>
    public float LodDistanceM = 25f;

    private const VentKnobKind Core = VentKnobKind.CoreLook, Motion = VentKnobKind.Motion, Setup = VentKnobKind.Setup;

    /// <summary>Every number, in the settings file's order.</summary>
    public static readonly VentKnob[] Knobs =
    {
        new("flow", 0f, 600f, 60f, s => s.Flow, (s, v) => s.Flow = v),
        new("exit_speed", 0f, 300f, 4.5f, s => s.ExitSpeed, (s, v) => s.ExitSpeed = v),
        new("speed_jitter", 0f, 50f, 3f, s => s.SpeedJitter, (s, v) => s.SpeedJitter = v),
        new("spread_deg", 0f, 90f, 22f, s => s.SpreadDeg, (s, v) => s.SpreadDeg = v),
        new("vent_radius", 0.02f, 2f, 0.1f, s => s.VentRadius, (s, v) => s.VentRadius = v),
        new("gas_density", 0.2f, 8f, 1.6f, s => s.GasDensity, (s, v) => s.GasDensity = v),
        new("drag", 0f, 5f, 1f, s => s.Drag, (s, v) => s.Drag = v),
        new("life_min", 0.2f, 30f, 2.5f, s => s.LifeMin, (s, v) => s.LifeMin = v),
        new("life_max", 0.2f, 30f, 4.5f, s => s.LifeMax, (s, v) => s.LifeMax = v),
        new("size_min", 0.05f, 5f, 0.26f, s => s.SizeMin, (s, v) => s.SizeMin = v),
        new("size_max", 0.05f, 5f, 0.44f, s => s.SizeMax, (s, v) => s.SizeMax = v),
        new("grow_start", 0f, 20f, 1f, s => s.GrowStart, (s, v) => s.GrowStart = v),
        new("grow_peak", 0f, 20f, 1.8f, s => s.GrowPeak, (s, v) => s.GrowPeak = v),
        new("grow_peak_at", 0f, 1f, 0.4f, s => s.GrowPeakAt, (s, v) => s.GrowPeakAt = v),
        new("grow_end", 0f, 20f, 2.1f, s => s.GrowEnd, (s, v) => s.GrowEnd = v),
        new("alpha_start", 0f, 1f, 0.15f, s => s.AlphaStart, (s, v) => s.AlphaStart = v),
        new("alpha_peak", 0f, 1f, 0.5f, s => s.AlphaPeak, (s, v) => s.AlphaPeak = v),
        new("alpha_peak_at", 0f, 1f, 0.2f, s => s.AlphaPeakAt, (s, v) => s.AlphaPeakAt = v),
        new("alpha_end", 0f, 1f, 0f, s => s.AlphaEnd, (s, v) => s.AlphaEnd = v),
        new("opacity", 0f, 6f, 1f, s => s.Opacity, (s, v) => s.Opacity = v),
        new("brightness", 0.2f, 3f, 1f, s => s.Brightness, (s, v) => s.Brightness = v),
        new("station_x", -16.5f, 16.5f, -13.5f, s => s.StationX, (s, v) => s.StationX = v, Setup),
        new("azimuth_deg", -180f, 180f, 0f, s => s.AzimuthDeg, (s, v) => s.AzimuthDeg = v, Setup),
        new("standoff", 0f, 2f, 0.1f, s => s.StandoffM, (s, v) => s.StandoffM = v, Setup),
        new("cant_deg", 0f, 45f, 0f, s => s.CantDeg, (s, v) => s.CantDeg = v, Setup),
        new("auto_lee_tau", 0.05f, 5f, 0.5f, s => s.AutoLeeTau, (s, v) => s.AutoLeeTau = v, Setup),
        new("core_flow", 0f, 800f, 150f, s => s.CoreFlow, (s, v) => s.CoreFlow = v, Core),
        new("core_exit_speed", 0f, 300f, 10f, s => s.CoreExitSpeed, (s, v) => s.CoreExitSpeed = v, Core),
        new("core_speed_jitter", 0f, 50f, 3f, s => s.CoreSpeedJitter, (s, v) => s.CoreSpeedJitter = v, Core),
        new("core_spread_deg", 0f, 90f, 5f, s => s.CoreSpreadDeg, (s, v) => s.CoreSpreadDeg = v, Core),
        new("core_vent_radius", 0.02f, 2f, 0.05f, s => s.CoreVentRadius, (s, v) => s.CoreVentRadius = v, Core),
        new("core_life_min", 0.2f, 30f, 0.6f, s => s.CoreLifeMin, (s, v) => s.CoreLifeMin = v, Core),
        new("core_life_max", 0.2f, 30f, 1f, s => s.CoreLifeMax, (s, v) => s.CoreLifeMax = v, Core),
        new("core_size_min", 0.05f, 5f, 0.12f, s => s.CoreSizeMin, (s, v) => s.CoreSizeMin = v, Core),
        new("core_size_max", 0.05f, 5f, 0.22f, s => s.CoreSizeMax, (s, v) => s.CoreSizeMax = v, Core),
        new("core_grow_start", 0f, 20f, 1f, s => s.CoreGrowStart, (s, v) => s.CoreGrowStart = v, Core),
        new("core_grow_peak", 0f, 20f, 1.8f, s => s.CoreGrowPeak, (s, v) => s.CoreGrowPeak = v, Core),
        new("core_grow_peak_at", 0f, 1f, 0.5f, s => s.CoreGrowPeakAt, (s, v) => s.CoreGrowPeakAt = v, Core),
        new("core_grow_end", 0f, 20f, 2.2f, s => s.CoreGrowEnd, (s, v) => s.CoreGrowEnd = v, Core),
        new("core_alpha_start", 0f, 1f, 0.3f, s => s.CoreAlphaStart, (s, v) => s.CoreAlphaStart = v, Core),
        new("core_alpha_peak", 0f, 1f, 0.7f, s => s.CoreAlphaPeak, (s, v) => s.CoreAlphaPeak = v, Core),
        new("core_alpha_peak_at", 0f, 1f, 0.08f, s => s.CoreAlphaPeakAt, (s, v) => s.CoreAlphaPeakAt = v, Core),
        new("core_alpha_end", 0f, 1f, 0f, s => s.CoreAlphaEnd, (s, v) => s.CoreAlphaEnd = v, Core),
        new("core_opacity", 0f, 6f, 2f, s => s.CoreOpacity, (s, v) => s.CoreOpacity = v, Core),
        new("strands", 0f, MaxStrands, 2f, s => s.Strands, (s, v) => s.Strands = v, Motion),
        new("strand_offset", 0f, 2f, 0.15f, s => s.StrandOffsetM, (s, v) => s.StrandOffsetM = v, Motion),
        new("turbulence_deg", 0f, 45f, 13f, s => s.TurbulenceDeg, (s, v) => s.TurbulenceDeg = v, Motion),
        new("turbulence_hz", 0.02f, 3f, 0.27f, s => s.TurbulenceHz, (s, v) => s.TurbulenceHz = v, Motion),
        new("speed_wobble", 0f, 0.6f, 0.3f, s => s.SpeedWobble, (s, v) => s.SpeedWobble = v, Motion),
        new("lateral_jitter", 0f, 0.5f, 0.15f, s => s.LateralJitter, (s, v) => s.LateralJitter = v, Motion),
        new("size_skew", 0.25f, 4f, 1.5f, s => s.SizeSkew, (s, v) => s.SizeSkew = v, Motion),
        new("lod_distance", 0f, 500f, 25f, s => s.LodDistanceM, (s, v) => s.LodDistanceM = v, Setup),
    };

    public static VentKnob? Knob(string key)
    {
        foreach (VentKnob k in Knobs)
            if (string.Equals(k.Key, key, StringComparison.Ordinal))
                return k;
        return null;
    }

    /// <summary>The strands' look; the flow is the vent's total over every strand.</summary>
    public VentLayerLook StrandLook => new(Flow, ExitSpeed, SpeedJitter, SpreadDeg, VentRadius, LifeMin, LifeMax, SizeMin, SizeMax,
        GrowStart, GrowPeak, GrowPeakAt, GrowEnd, AlphaStart, AlphaPeak, AlphaPeakAt, AlphaEnd, Opacity);

    /// <summary>The core jet's look.</summary>
    public VentLayerLook CoreLook => new(CoreFlow, CoreExitSpeed, CoreSpeedJitter, CoreSpreadDeg, CoreVentRadius, CoreLifeMin, CoreLifeMax,
        CoreSizeMin, CoreSizeMax, CoreGrowStart, CoreGrowPeak, CoreGrowPeakAt, CoreGrowEnd, CoreAlphaStart, CoreAlphaPeak, CoreAlphaPeakAt, CoreAlphaEnd, CoreOpacity);

    /// <summary>The whole number of strands, 0 to <see cref="MaxStrands"/>.</summary>
    public int StrandCount => Math.Clamp((int)MathF.Round(float.IsFinite(Strands) ? Strands : 0f), 0, MaxStrands);

    /// <summary>Whether the vent has a core jet.</summary>
    public bool HasCore => CoreFlow > 0f;

    /// <summary>The jitter's ceiling at the current exit speed.</summary>
    public float JitterCeiling => MathF.Max(0f, MaxJitterShare * ExitSpeed);

    /// <summary>The core jitter's ceiling at the core's exit speed.</summary>
    public float CoreJitterCeiling => MathF.Max(0f, MaxJitterShare * CoreExitSpeed);

    /// <summary>
    /// Brings every value into range: a NaN or infinity goes back to its default, the rest are clamped. Then the
    /// pairs are put in order (a minimum above its maximum lifts the maximum), the jitters are kept under 0.9 of
    /// their exit speeds and the strands are a whole number. Returns whether anything changed.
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
        changed |= Order(ref LifeMin, ref LifeMax);
        changed |= Order(ref SizeMin, ref SizeMax);
        changed |= Order(ref CoreLifeMin, ref CoreLifeMax);
        changed |= Order(ref CoreSizeMin, ref CoreSizeMax);
        changed |= AtMost(ref SpeedJitter, JitterCeiling);
        changed |= AtMost(ref CoreSpeedJitter, CoreJitterCeiling);
        float whole = StrandCount;
        if (Strands != whole)
        {
            Strands = whole;
            changed = true;
        }
        return changed;
    }

    private static bool Order(ref float min, ref float max)
    {
        if (max >= min)
            return false;
        max = min;
        return true;
    }

    private static bool AtMost(ref float value, float ceiling)
    {
        if (value <= ceiling)
            return false;
        value = ceiling;
        return true;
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
    /// Sets the template values found in <paramref name="values"/> (knob key to value, as read from the loaded
    /// templates), then clamps. Keys no template holds (the placement, the motion, the LOD), unknown keys and values
    /// that are not finite are left alone: a value the templates lack keeps what was there.
    /// </summary>
    public void SetLook(IEnumerable<KeyValuePair<string, float>> values)
    {
        foreach (KeyValuePair<string, float> kv in values)
            if (Knob(kv.Key) is { InTemplate: true } k && float.IsFinite(kv.Value))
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
    /// Sets the look of a preset: both layers, the air response and the motion. The placement, the LOD, the modes and
    /// Enabled are kept: a preset changes how the gas looks, not where the vent is. Defaults goes back to
    /// <paramref name="shipped"/>, the look the loaded templates carry (these field defaults when it is null). The named
    /// presets start from the field defaults (the wispy boil-off), so they look the same whatever has been pasted into
    /// the templates.
    /// </summary>
    public void ApplyPreset(VentPreset preset, VentSettings? shipped = null)
    {
        VentSettings d = preset == VentPreset.Defaults ? shipped ?? new VentSettings() : new VentSettings();
        foreach (VentKnob k in Knobs)
            if (k.IsLook)
                k.Set(this, k.Get(d));
        switch (preset)
        {
            case VentPreset.BellyFlop:
                // 70-90 m/s through thinner air carries everything away: short lives, high rates and strong drag, so
                // the vapour peels off into the wake as a long thin trail rather than riding along. The wind strings
                // the particles out over tens of metres, so these rates fit the renderer's tiles in flight; the same
                // look on the pad, in still air, piles up and overflows them (VentScreen).
                Drag = 3f;
                Flow = 330f;
                ExitSpeed = 10f;
                SpeedJitter = 4f;
                SpreadDeg = 15f;
                LifeMin = 1.5f;
                LifeMax = 3f;
                SizeMin = 0.4f;
                SizeMax = 0.7f;
                GrowPeak = 4f;
                GrowPeakAt = 0.3f;
                GrowEnd = 8f;
                AlphaStart = 0.2f;
                AlphaPeak = 0.45f;
                AlphaPeakAt = 0.15f;
                Opacity = 0.6f;
                TurbulenceDeg = 8f;
                CoreFlow = 500f;
                CoreLifeMin = 0.4f;
                CoreLifeMax = 0.7f;
                CoreSizeMin = 0.12f;
                CoreSizeMax = 0.2f;
                CoreGrowPeak = 3f;
                CoreGrowPeakAt = 0.4f;
                CoreGrowEnd = 5f;
                CoreOpacity = 2.5f;
                break;
            case VentPreset.PadBoilOff:
                // A slow, heavy cloud that rolls down the hull and pools: three strands of longer-lived, sinking wisps.
                // A cloud that pools stacks up in the same screen tiles, so fewer particles live longer, and they
                // stop growing once the erosion has hidden them (VentScreen).
                GasDensity = 2.5f;
                Drag = 1.5f;
                Strands = 3f;
                Flow = 60f;
                ExitSpeed = 3.5f;
                SpeedJitter = 2f;
                SpreadDeg = 25f;
                LifeMin = 4f;
                LifeMax = 7f;
                SizeMin = 0.3f;
                SizeMax = 0.5f;
                GrowPeak = 2f;
                GrowPeakAt = 0.4f;
                GrowEnd = 2.4f;
                AlphaStart = 0.12f;
                AlphaPeak = 0.45f;
                AlphaPeakAt = 0.25f;
                Opacity = 0.9f;
                TurbulenceDeg = 10f;
                TurbulenceHz = 0.2f;
                CoreFlow = 110f;
                CoreExitSpeed = 8f;
                CoreSpeedJitter = 2f;
                break;
            case VentPreset.Vacuum:
                // A fast, wide cone of ice that fades in seconds; Density and Drag do nothing under 100 Pa. One strand
                // and no core: with no air there is nothing to shape a jet or wisps.
                CoreFlow = 0f;
                Strands = 1f;
                Flow = 80f;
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
                Opacity = 1f;
                TurbulenceDeg = 4f;
                break;
            case VentPreset.ClassicPuffs:
                // The first release's one emitter of big lumpy puffs: no core, one strand, no turbulence.
                CoreFlow = 0f;
                Strands = 1f;
                StrandOffsetM = 0f;
                TurbulenceDeg = 0f;
                SpeedWobble = 0f;
                LateralJitter = 0f;
                SizeSkew = 1f;
                Flow = 24f;
                ExitSpeed = 20f;
                SpeedJitter = 5f;
                SpreadDeg = 12f;
                VentRadius = 0.3f;
                LifeMin = 6f;
                LifeMax = 12f;
                SizeMin = 1f;
                SizeMax = 1.6f;
                GrowStart = 1f;
                GrowPeak = 4f;
                GrowPeakAt = 0.5f;
                GrowEnd = 8f;
                AlphaStart = 0.6f;
                AlphaPeak = 0.35f;
                AlphaPeakAt = 0.15f;
                AlphaEnd = 0f;
                Opacity = 1f;
                break;
        }
        Clamp();
    }
}
