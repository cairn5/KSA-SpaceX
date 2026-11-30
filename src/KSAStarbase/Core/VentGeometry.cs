namespace KSAStarbase;

/// <summary>A point or direction in the Starship body part's frame, m. The game side copies it into a double3.</summary>
internal readonly record struct VentVec3(double X, double Y, double Z)
{
    public double Length() => Math.Sqrt(X * X + Y * Y + Z * Z);

    public bool IsFinite => double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Z);

    public static VentVec3 operator +(VentVec3 a, VentVec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static VentVec3 operator -(VentVec3 a, VentVec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
    public static VentVec3 operator *(VentVec3 v, double s) => new(v.X * s, v.Y * s, v.Z * s);
    public static VentVec3 operator *(double s, VentVec3 v) => new(v.X * s, v.Y * s, v.Z * s);
}

/// <summary>
/// Where a vent spawns and which way it blows, in the body part's frame. <see cref="Position"/> is the centre of the
/// spawn ball, which sits a vent radius further out than the standoff so the whole ball is clear of the skin;
/// <see cref="SkinPoint"/> is the hull point under it.
/// </summary>
internal readonly record struct VentPose(VentVec3 Position, VentVec3 Normal, VentVec3 SkinPoint);

/// <summary>What the air does to the puffs, for the window's read-outs (the game's own rules, ParticleEmitter.UpdateUniforms).</summary>
internal readonly record struct VentAirResponse(double DensityUsed, double BuoyancyFactor, double DragRate, double SinkSpeed, double JetLength)
{
    /// <summary>Under 100 Pa the game takes the air as none: no drag, full gravity.</summary>
    public bool Vacuum => DensityUsed <= 0.0;
}

/// <summary>
/// The vent's placement maths, pure. The body is a 4.5 m cylinder along its part's X axis; azimuth phi is measured
/// round it from the back centreline (-Z, the bare-steel lee side in the belly-flop) towards starboard (+Y):
/// <code>
/// r(phi)  = (0, sin phi, -cos phi)
/// centre  = (StationX, 0, 0) + (4.5 + standoff + vent radius) * r(phi)
/// normal  = (-sin c, cos c * sin phi, -cos c * cos phi)       c = the aft cant
/// </code>
/// The mirror vent is at minus phi.
/// </summary>
internal static class VentGeometry
{
    /// <summary>The air density the game uses for particles: none below this pressure, Pa.</summary>
    public const double MinPressurePa = 100.0;

    /// <summary>The sea-level density the game scales particle drag by, kg/m3.</summary>
    public const double SeaLevelDensity = 1.225;

    /// <summary>Auto-lee keeps the fixed azimuth while the cross-flow is slower than this, m/s.</summary>
    public const double MinCrossFlow = 5.0;

    private const double Deg = Math.PI / 180.0;

    /// <summary>The pose at azimuth <paramref name="azimuthDeg"/>, with the station, standoff, radius and cant of <paramref name="s"/>.</summary>
    public static VentPose At(VentSettings s, double azimuthDeg)
        => At(s.StationX, azimuthDeg, s.StandoffM, s.VentRadius, s.CantDeg);

    public static VentPose At(double stationX, double azimuthDeg, double standoffM, double ventRadiusM, double cantDeg)
    {
        double phi = azimuthDeg * Deg, c = cantDeg * Deg;
        var r = new VentVec3(0.0, Math.Sin(phi), -Math.Cos(phi));
        var axis = new VentVec3(stationX, 0.0, 0.0);
        VentVec3 skin = axis + VentSettings.HullRadiusM * r;
        VentVec3 centre = axis + (VentSettings.HullRadiusM + Math.Max(0.0, standoffM) + Math.Max(0.0, ventRadiusM)) * r;
        var normal = new VentVec3(-Math.Sin(c), Math.Cos(c) * Math.Sin(phi), -Math.Cos(c) * Math.Cos(phi));
        return new VentPose(centre, normal, skin);
    }

    /// <summary>The azimuth of vent <paramref name="side"/> (0 the main vent, 1 its mirror) about a centre azimuth.</summary>
    public static double SideAzimuth(double centreDeg, double azimuthDeg, int side)
        => WrapDeg(side == 0 ? centreDeg + azimuthDeg : centreDeg - azimuthDeg);

    /// <summary>
    /// The lee side's azimuth for the craft's velocity through the air, in the body part's frame: the side facing
    /// away from the cross-flow. Null when there is no usable flow: under 100 Pa, a cross-flow under 5 m/s, or a
    /// velocity that is not finite. In the belly-flop the craft falls belly-first (+Z), so the lee is the back, 0.
    /// </summary>
    public static double? LeeAzimuthDeg(VentVec3 velocityThroughAirPart, double pressurePa, out double crossFlow)
    {
        crossFlow = Math.Sqrt(velocityThroughAirPart.Y * velocityThroughAirPart.Y + velocityThroughAirPart.Z * velocityThroughAirPart.Z);
        if (!velocityThroughAirPart.IsFinite || !double.IsFinite(pressurePa) || pressurePa < MinPressurePa || !(crossFlow >= MinCrossFlow))
            return null;
        // lee = -perp / |perp|; r(phi) = lee gives phi = atan2(lee.Y, -lee.Z).
        double leeY = -velocityThroughAirPart.Y / crossFlow, leeZ = -velocityThroughAirPart.Z / crossFlow;
        return Math.Atan2(leeY, -leeZ) / Deg;
    }

    /// <summary>
    /// First-order smoothing of an angle towards a target the short way round, so a lee side that crosses +-180
    /// does not spin the vent through 360. A NaN start takes the target at once; a zero step (paused) holds.
    /// </summary>
    public static double SmoothAngleDeg(double previousDeg, double targetDeg, double dt, double tau)
    {
        if (!double.IsFinite(targetDeg))
            return previousDeg;
        if (!double.IsFinite(previousDeg) || tau <= 0.0)
            return WrapDeg(targetDeg);
        if (!(dt > 0.0))
            return previousDeg;
        double diff = WrapDeg(targetDeg - previousDeg);
        double k = 1.0 - Math.Exp(-dt / tau);
        return WrapDeg(previousDeg + diff * k);
    }

    /// <summary>An angle in (-180, 180].</summary>
    public static double WrapDeg(double deg)
    {
        if (!double.IsFinite(deg))
            return deg;
        double w = deg % 360.0;
        if (w > 180.0)
            w -= 360.0;
        else if (w <= -180.0)
            w += 360.0;
        return w;
    }

    /// <summary>
    /// The spawn rate the emitter can keep up: past <paramref name="cap"/> / longest life the ring buffer stalls
    /// at the first live slot and spawns in bursts, so the rate is held to that instead.
    /// </summary>
    public static double Budget(double rate, double lifeMax, double cap)
    {
        if (!(rate > 0.0))
            return 0.0;
        if (!(lifeMax > 0.0) || !(cap > 0.0))
            return rate;
        return Math.Min(rate, cap / lifeMax);
    }

    /// <summary>The puffs alive in the steady state, about: rate times the mean life, at most the cap.</summary>
    public static double LiveEstimate(double rate, double lifeMin, double lifeMax, double cap)
        => Math.Min(cap, Math.Max(0.0, rate) * 0.5 * (lifeMin + lifeMax));

    /// <summary>The air density the particles see: none under 100 Pa.</summary>
    public static double DensityUsed(double densityKgM3, double pressurePa)
        => pressurePa < MinPressurePa || !double.IsFinite(densityKgM3) ? 0.0 : Math.Max(0.0, densityKgM3);

    /// <summary>
    /// The air response, as the game computes it: buoyancy factor clamp(1 - rho/D, -1, 1) of local gravity (plus
    /// sinks, minus rises), drag rate Drag * rho / 1.225 per second, the steady sink speed g * factor / rate and the
    /// jet's stopping length exit speed / rate. With no drag both are infinite.
    /// </summary>
    public static VentAirResponse Air(double densityKgM3, double pressurePa, double gasDensity, double drag, double gravity, double exitSpeed)
    {
        double rho = DensityUsed(densityKgM3, pressurePa);
        double factor = gasDensity <= 0.0 ? 1.0 : Math.Clamp(1.0 - rho / gasDensity, -1.0, 1.0);
        double rate = Math.Max(0.0, drag) * rho / SeaLevelDensity;
        double sink = rate > 0.0 ? gravity * factor / rate : factor == 0.0 ? 0.0 : double.PositiveInfinity * Math.Sign(factor);
        double jet = rate > 0.0 ? exitSpeed / rate : double.PositiveInfinity;
        return new VentAirResponse(rho, factor, rate, sink, jet);
    }

    /// <summary>The exit speed's jitter as the emitter gets it: never more than 0.9 of the speed, so no puff starts backwards.</summary>
    public static double ClampJitter(double jitter, double speed)
        => Math.Clamp(double.IsFinite(jitter) ? jitter : 0.0, 0.0, Math.Max(0.0, VentSettings.MaxJitterShare * speed));

    #region Layers, LOD and turbulence

    /// <summary>
    /// The strands' distance LOD starts at this multiple of the core's. They start together: the strands are most of
    /// the particles and the renderer's per-tile cap counts them all (<see cref="VentScreen"/>).
    /// </summary>
    public const double StrandLodFactor = 1.0;

    /// <summary>The distance LOD never cuts a layer's rate below this share.</summary>
    public const double MinLodRate = 0.1;

    /// <summary>The distance LOD never grows a layer's particles past this factor.</summary>
    public const double MaxLodSize = 6.0;

    /// <summary>
    /// The distance LOD keeps a layer's typical radius at least this many low-resolution pixels: a smaller sphere
    /// falls between the raymarch's rays and sparkles.
    /// </summary>
    public const double ReadablePixels = 1.0;

    /// <summary>The second harmonic of the meander, as a multiple of its first: the research's 0.23/0.71 Hz pair.</summary>
    public const double MeanderHarmonic = 3.1;

    /// <summary>The meander's second axis runs at this multiple of the first, so the path never closes into a loop.</summary>
    public const double MeanderCrossRatio = 0.87;

    /// <summary>The speed wobble runs at this multiple of the meander frequency.</summary>
    public const double WobbleRatio = 1.6;

    /// <summary>Each strand's share of the meander frequency, so that no two strands sway in step.</summary>
    public static readonly double[] StrandHz = { 0.85, 1.15, 1.0, 0.7 };

    /// <summary>The core's meander against the strands': a quarter of the amplitude, twice the frequency, a third of the wobble.</summary>
    public const double CoreMeanderShare = 0.25, CoreHzFactor = 2.0, CoreWobbleShare = 1.0 / 3.0;

    /// <summary>
    /// The Particle Quality divisor (1, 2 or 4) from the cap the emitter reports: its getter is the template's 512
    /// divided by the setting.
    /// </summary>
    public static int QualityDivisor(double cap)
        => !(cap > 0.0) ? 1 : Math.Clamp((int)Math.Round(VentSettings.TemplateMaxParticles / cap), 1, 4);

    /// <summary>
    /// The distance LOD at camera distance <paramref name="distanceM"/> for a layer whose LOD starts at
    /// <paramref name="refM"/> (0: off). Past it the size grows as the square root of d/ref. It grows further where
    /// that would leave the layer's typical radius <paramref name="typicalRadiusM"/> under <see cref="ReadablePixels"/>
    /// of the low-resolution pixel <paramref name="pixelM"/> (0: no floor), which grows in step with the distance, so
    /// far spheres do not fall between the raymarch's rays; at most <see cref="MaxLodSize"/> times. The rate falls as
    /// 1/size^2, never under <see cref="MinLodRate"/>, which keeps the coverage (rate x R^2) even and, once the plume
    /// is a few screen tiles, cuts the particles per tile with the distance. Without the floor it is the rate ref/d
    /// and the size sqrt(d/ref).
    /// </summary>
    public static (double Rate, double Size) DistanceLod(double distanceM, double refM, double typicalRadiusM = 0.0, double pixelM = 0.0)
    {
        if (!(refM > 0.0) || !double.IsFinite(distanceM) || !(distanceM > 0.0))
            return (1.0, 1.0);
        double size = distanceM > refM ? Math.Sqrt(distanceM / refM) : 1.0;
        if (typicalRadiusM > 0.0 && pixelM > 0.0 && double.IsFinite(pixelM))
            size = Math.Max(size, ReadablePixels * pixelM / typicalRadiusM);
        size = Math.Clamp(size, 1.0, MaxLodSize);
        if (size <= 1.0)
            return (1.0, 1.0);
        return (Math.Max(MinLodRate, 1.0 / (size * size)), size);
    }

    /// <summary>A layer's mean starting radius with its sizes skewed by <paramref name="skew"/>: min + (max - min) / (1 + skew).</summary>
    public static double TypicalRadius(VentLayerLook look, double skew)
    {
        double e = double.IsFinite(skew) && skew > 0.0 ? skew : 1.0;
        return look.SizeMax > look.SizeMin ? look.SizeMin + (look.SizeMax - look.SizeMin) / (1.0 + e) : Math.Max(0.0, look.SizeMin);
    }

    /// <summary>
    /// How many particles' visible discs of radius <paramref name="visibleRadiusM"/> cover a point on the jet's axis
    /// seen side-on, per particle per metre of jet, with the particles spread evenly through a spawn ball of radius
    /// <paramref name="ballRadiusM"/>: the projected ball's density across the axis, 3/(4 Rb) (1 - y^2/Rb^2), times the
    /// disc's chord 2 sqrt(r^2 - y^2), integrated. A point ball is the line's 2r; a ball much wider than the discs is
    /// 3 pi r^2 / (4 Rb).
    /// </summary>
    public static double AxisCover(double visibleRadiusM, double ballRadiusM)
    {
        double r = Math.Max(0.0, visibleRadiusM), rb = Math.Max(0.0, ballRadiusM);
        if (!(r > 0.0) || !double.IsFinite(r))
            return 0.0;
        if (!(rb > 1e-6 * r) || !double.IsFinite(rb))
            return 2.0 * r;
        double a = Math.Min(r, rb), root = Math.Sqrt(Math.Max(0.0, r * r - a * a)), asin = Math.Asin(Math.Clamp(a / r, 0.0, 1.0));
        double f1 = 0.5 * (a * root + r * r * asin);
        double f2 = r * r * r * r / 8.0 * asin - a * root * (r * r - 2.0 * a * a) / 8.0;
        return 3.0 / rb * (f1 - f2 / (rb * rb));
    }

    /// <summary>
    /// One emitter's spawn rate: its share of the layer's flow (the strands split theirs), divided by the Particle
    /// Quality divisor, scaled by the distance LOD, then held to what its cap can keep up (<see cref="Budget"/>).
    /// </summary>
    public static double EmitterRate(double flow, int shares, int quality, double lodRate, double lifeMax, double cap)
    {
        if (!(flow > 0.0))
            return 0.0;
        double r = flow / Math.Max(1, shares) / Math.Max(1, quality) * (double.IsFinite(lodRate) ? Math.Clamp(lodRate, 0.0, 1.0) : 1.0);
        return Budget(r, lifeMax, cap);
    }

    /// <summary>The size factor for Particle Quality divisor <paramref name="quality"/>: a lower rate with bigger particles keeps the overlap.</summary>
    public static double QualitySize(int quality) => Math.Sqrt(Math.Max(1, quality));

    /// <summary>
    /// What one emitter of <paramref name="layer"/> (0 the core, 1 on a strand) spawns: its rate, its share of
    /// <paramref name="shares"/> of the layer's flow at Particle Quality divisor <paramref name="quality"/> under
    /// <paramref name="cap"/>, and its size factor, both with the distance LOD at <paramref name="distanceM"/> for a
    /// low-resolution pixel of <paramref name="pixelM"/>.
    /// </summary>
    public static (double Rate, double Size) LayerSpawn(VentSettings s, int layer, int shares, int quality, double cap, double distanceM, double pixelM)
    {
        bool core = layer == VentRules.CoreLayer;
        VentLayerLook look = core ? s.CoreLook : s.StrandLook;
        double refM = core ? s.LodDistanceM : s.LodDistanceM * StrandLodFactor;
        double q = QualitySize(quality);
        (double lodRate, double lodSize) = DistanceLod(distanceM, refM, TypicalRadius(look, s.SizeSkew) * q, pixelM);
        return (EmitterRate(look.Flow, shares, quality, lodRate, look.LifeMax, cap), q * lodSize);
    }

    /// <summary>
    /// A layer's meander: amplitude, frequency and speed wobble. Layer 0 is the core (a gentler, faster sway of the
    /// strands' turbulence); layer 1 and on are the strands, each at its own share of the frequency.
    /// </summary>
    public static (double AmpDeg, double Hz, double Wobble) LayerMotion(VentSettings s, int layer)
    {
        if (layer <= 0)
            return (s.TurbulenceDeg * CoreMeanderShare, s.TurbulenceHz * CoreHzFactor, s.SpeedWobble * CoreWobbleShare);
        return (s.TurbulenceDeg, s.TurbulenceHz * StrandHz[(layer - 1) % StrandHz.Length], s.SpeedWobble);
    }

    /// <summary>
    /// The meander at time <paramref name="t"/>: two swing angles about the vent axis's two cross axes, deg, and a speed
    /// factor. Each angle is amp (sin(2 pi f t + p) + 0.5 sin(2 pi 3.1 f t + q)), the second axis at 0.87 f, so it peaks
    /// at 1.5 amp; the speed factor is 1 + wobble sin(2 pi 1.6 f t + r), never under 0.1.
    /// </summary>
    public static (double ADeg, double BDeg, double Speed) Meander(double t, double ampDeg, double hz, double wobble, VentPhases p)
    {
        if (!double.IsFinite(t) || !double.IsFinite(hz))
            return (0.0, 0.0, 1.0);
        double w = 2.0 * Math.PI * hz * t, wb = w * MeanderCrossRatio;
        double a = ampDeg * (Math.Sin(w + p.A1) + 0.5 * Math.Sin(MeanderHarmonic * w + p.A2));
        double b = ampDeg * (Math.Sin(wb + p.B1) + 0.5 * Math.Sin(MeanderHarmonic * wb + p.B2));
        double speed = Math.Max(0.1, 1.0 + wobble * Math.Sin(WobbleRatio * w + p.S));
        return (double.IsFinite(a) ? a : 0.0, double.IsFinite(b) ? b : 0.0, double.IsFinite(speed) ? speed : 1.0);
    }

    /// <summary>
    /// The vent axis <paramref name="n"/> swung by <paramref name="aDeg"/> towards <paramref name="b1"/> and
    /// <paramref name="bDeg"/> towards <paramref name="b2"/> (both unit and square to it), as a unit vector.
    /// </summary>
    public static VentVec3 SwingAxis(VentVec3 n, VentVec3 b1, VentVec3 b2, double aDeg, double bDeg)
    {
        double ta = Math.Tan(Math.Clamp(aDeg, -80.0, 80.0) * Deg), tb = Math.Tan(Math.Clamp(bDeg, -80.0, 80.0) * Deg);
        VentVec3 d = n + ta * b1 + tb * b2;
        double l = d.Length();
        return l > 1e-9 && double.IsFinite(l) ? d * (1.0 / l) : n;
    }

    /// <summary>
    /// Where strand <paramref name="index"/> (from 0) of <paramref name="count"/> spawns about the vent centre, in the
    /// two cross axes: evenly round a circle of <paramref name="offsetM"/>, so the strands leave side by side. One
    /// strand sits on the centre.
    /// </summary>
    public static (double U, double V) StrandOffset(int index, int count, double offsetM)
    {
        if (count <= 1 || !(offsetM > 0.0))
            return (0.0, 0.0);
        double phi = 2.0 * Math.PI * index / count + 0.5;
        return (offsetM * Math.Cos(phi), offsetM * Math.Sin(phi));
    }

    /// <summary>A particle's starting radius for a uniform draw <paramref name="u"/>: min + (max - min) u^skew, so a skew over 1 makes most of them small.</summary>
    public static double SkewedSize(double min, double max, double u, double skew)
    {
        if (!(max > min))
            return min;
        double e = double.IsFinite(skew) && skew > 0.0 ? skew : 1.0;
        return min + (max - min) * Math.Pow(Math.Clamp(u, 0.0, 1.0), e);
    }

    /// <summary>
    /// The stagger: a particle born <paramref name="u"/> of the way back through the frame step is that much older
    /// and that much further along its path, so a frame's particles string out instead of starting in one clump.
    /// </summary>
    public static double StaggerLag(double u, double dt)
        => !(dt > 0.0) || !double.IsFinite(dt) ? 0.0 : Math.Clamp(u, 0.0, 1.0) * dt;

    /// <summary>
    /// A random sideways kick for a particle of speed <paramref name="speed"/>, uniform over a disc of
    /// <paramref name="share"/> times the speed in the two cross axes, from uniform draws <paramref name="u1"/> and <paramref name="u2"/>.
    /// </summary>
    public static (double Y, double Z) LateralKick(double speed, double share, double u1, double u2)
    {
        if (!(speed > 0.0) || !(share > 0.0))
            return (0.0, 0.0);
        double r = speed * share * Math.Sqrt(Math.Clamp(u1, 0.0, 1.0)), phi = 2.0 * Math.PI * u2;
        return (r * Math.Cos(phi), r * Math.Sin(phi));
    }

    /// <summary>A lifetime envelope at life ratio <paramref name="life"/>, as the game's LifetimeEnvelope shader works it: two smoothstep segments through the peak.</summary>
    public static double Envelope(double start, double peak, double peakAt, double end, double life)
    {
        double l = Math.Clamp(life, 0.0, 1.0), at = Math.Clamp(peakAt, 0.0, 1.0);
        static double Smooth(double x)
        {
            x = Math.Clamp(x, 0.0, 1.0);
            return x * x * (3.0 - 2.0 * x);
        }
        if (l < at)
            return start + (peak - start) * Smooth(l / Math.Max(at, 1e-4));
        return peak + (end - peak) * Smooth((l - at) / Math.Max(1.0 - at, 1e-4));
    }

    /// <summary>
    /// The share of a particle's life it can be seen for: the shader erodes the sphere from outside in as
    /// sqrt(0.375 - life^2) of its radius at the mean noise, so it is gone at about 0.61 of its life.
    /// </summary>
    public const double VisibleLifeShare = 0.612;

    /// <summary>
    /// What one emitter of a layer gives, for the window: the spacing of new particles along the jet, how many overlap
    /// at the vent, a particle's optical depth at birth and at its densest, and the particles alive. The overlap is the
    /// visible discs covering a point on the axis seen side-on (<see cref="AxisCover"/>: the spawn ball spreads them
    /// across the axis, so a ball wider than the discs thins it), at the typical radius with the sizes skewed by
    /// <paramref name="skew"/>. The optical depth through a particle's centre is about 0.515 R Opacity alpha
    /// (1 - life)^2, with R the radius at that life; the visible core shrinks with age as above.
    /// </summary>
    public static VentLayerReadout Readout(VentLayerLook look, double rate, double sizeFactor, double cap, double skew = 1.0)
    {
        double r0 = TypicalRadius(look, skew) * Math.Max(0.0, sizeFactor);
        double spacing = rate > 0.0 && look.ExitSpeed > 0.0 ? look.ExitSpeed / rate : double.PositiveInfinity;
        double visibleRadius = Math.Sqrt(0.375) * r0 * look.GrowStart;
        double overlap = double.IsPositiveInfinity(spacing) ? (rate > 0.0 ? double.PositiveInfinity : 0.0) : AxisCover(visibleRadius, look.VentRadius) / spacing;
        double tauBirth = Tau(look, r0, 0.0);
        double tauPeak = 0.0;
        for (int i = 0; i <= 61; i++)
            tauPeak = Math.Max(tauPeak, Tau(look, r0, i / 100.0));
        return new VentLayerReadout(rate, spacing, overlap, tauBirth, tauPeak, LiveEstimate(rate, look.LifeMin, look.LifeMax, cap));
    }

    private static double Tau(VentLayerLook look, double r0, double life)
    {
        double shrink = Math.Max(0.0, 0.375 - life * life) / 0.375;
        double scale = Envelope(look.GrowStart, look.GrowPeak, look.GrowPeakAt, look.GrowEnd, life);
        double alpha = Envelope(look.AlphaStart, look.AlphaPeak, look.AlphaPeakAt, look.AlphaEnd, life);
        double fade = (1.0 - life) * (1.0 - life);
        return 0.515 * r0 * scale * Math.Max(0.0, look.Opacity) * Math.Max(0.0, alpha) * fade * shrink;
    }

    #endregion
}

/// <summary>A meander's five random phases, rad: two per cross axis and one for the speed wobble.</summary>
internal readonly record struct VentPhases(double A1, double A2, double B1, double B2, double S)
{
    /// <summary>Five phases drawn from <paramref name="random"/>.</summary>
    public static VentPhases From(Random random)
    {
        double P() => random.NextDouble() * 2.0 * Math.PI;
        return new VentPhases(P(), P(), P(), P(), P());
    }
}

/// <summary>One emitter's numbers for the window (see <see cref="VentGeometry.Readout"/>).</summary>
internal readonly record struct VentLayerReadout(double Rate, double SpacingM, double Overlap, double TauBirth, double TauPeak, double Live);

/// <summary>The vent lifecycle's pure rules: which pose to trust, when a vent is stale, and which craft get one.</summary>
internal static class VentRules
{
    /// <summary>A vent not seen for this many frames is stopped.</summary>
    public const ulong StaleFrames = 3;

    /// <summary>
    /// Whether a pose in the vehicle frame can go to the emitter: finite, and a direction long enough to normalise.
    /// A zero direction would give a degenerate basis and NaN puffs, which the volumetric raymarch then draws.
    /// </summary>
    public static bool PoseUsable(VentVec3 position, VentVec3 direction)
        => position.IsFinite && direction.IsFinite && direction.Length() > 0.5;

    /// <summary>The layer index of the core jet; the strands are 1 to <see cref="VentSettings.MaxStrands"/>.</summary>
    public const int CoreLayer = 0;

    /// <summary>
    /// The layers a vent gets, in the order they claim pool slots: the core first (it carries the look near the
    /// vent), then the strands. A far vent (a craft other than the controlled one, in the every-Starship mode) gets
    /// at most <see cref="VentSettings.FarStrands"/> strands. Writes the layer indices into <paramref name="layers"/>
    /// (at least 1 + MaxStrands long) and returns how many.
    /// </summary>
    public static int LayerPlan(bool core, int strands, bool far, Span<int> layers)
    {
        int n = 0;
        if (core && n < layers.Length)
            layers[n++] = CoreLayer;
        int count = Math.Clamp(strands, 0, far ? Math.Min(VentSettings.FarStrands, VentSettings.MaxStrands) : VentSettings.MaxStrands);
        for (int i = 1; i <= count && n < layers.Length; i++)
            layers[n++] = i;
        return n;
    }

    /// <summary>The emitters a vent may take with <paramref name="used"/> already taken this frame, out of <paramref name="max"/>.</summary>
    public static int EmittersAllowed(int used, int wanted, int max) => Math.Clamp(Math.Min(wanted, max - used), 0, Math.Max(0, wanted));

    /// <summary>Seen in frame <paramref name="lastSeen"/> and now frame <paramref name="now"/>: stale from 3 frames on.</summary>
    public static bool IsStale(ulong now, ulong lastSeen) => now > lastSeen && now - lastSeen >= StaleFrames;

    /// <summary>
    /// The craft that get vents in the every-Starship mode: those within <paramref name="rangeM"/> of the camera,
    /// nearest first, until the next would take the vents past <paramref name="maxVents"/>. Craft with no vents
    /// and unknown distances are left out. Returns their indices into <paramref name="candidates"/>.
    /// </summary>
    public static int[] SelectNearest(IReadOnlyList<(double DistanceM, int Vents)> candidates, double rangeM, int maxVents)
    {
        var order = new List<int>();
        for (int i = 0; i < candidates.Count; i++)
        {
            (double d, int vents) = candidates[i];
            if (vents > 0 && double.IsFinite(d) && d >= 0.0 && d <= rangeM)
                order.Add(i);
        }
        order.Sort((a, b) =>
        {
            int c = candidates[a].DistanceM.CompareTo(candidates[b].DistanceM);
            return c != 0 ? c : a.CompareTo(b);
        });
        var chosen = new List<int>();
        int total = 0;
        foreach (int i in order)
        {
            if (total + candidates[i].Vents > maxVents)
                break;
            total += candidates[i].Vents;
            chosen.Add(i);
        }
        return chosen.ToArray();
    }
}
