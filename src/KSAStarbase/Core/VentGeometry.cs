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
}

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
