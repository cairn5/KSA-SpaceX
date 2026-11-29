namespace KSAStarbase;

/// <summary>
/// One layer of a vent as the screen-load estimate sees it: its look, its rate over all its emitters, its size factor
/// (quality and distance LOD) and how it moves. <see cref="IsCore"/> marks the core jet for the estimate's core figure.
/// </summary>
internal readonly record struct VentScreenLayer(VentLayerLook Look, double Rate, double SizeFactor, double Skew, double LateralJitter, double SwayDeg, bool IsCore = false);

/// <summary>
/// What a vent puts in the volumetric renderer's screen tiles (see <see cref="VentScreen.Estimate"/>):
/// <list type="bullet">
/// <item>Peak: the busiest tile's particles (the renderer keeps 63);</item>
/// <item>VisibleDropped: the share of the visible particles' tile entries (younger than about 0.61 of their life)
/// that fall past the 63 of highest importance, so are not drawn there;</item>
/// <item>CoreDropped: the same for the core jet alone (0 with no core);</item>
/// <item>PeakDepth: the most spheres a ray crosses on average in any tile (the raymarch keeps 16);</item>
/// <item>Particles: the live count the estimate laid out.</item>
/// </list>
/// </summary>
internal readonly record struct VentScreenLoad(double Peak, double VisibleDropped, double CoreDropped, double PeakDepth, double Particles, double TilesPerMetre)
{
    public bool Valid => double.IsFinite(Peak) && TilesPerMetre > 0.0;
}

/// <summary>
/// The volumetric renderer's caps and an estimate of how close a vent comes to them. The renderer works on a
/// quarter-resolution target cut into 8x8-pixel tiles (32x32 screen pixels). Each tile keeps the 63 particles of
/// highest importance (alpha x density x R^3 / d^2) whose screen rectangle, widened down-light by the sun shadow's
/// reach of 3 radii, touches it; each ray marches at most 16 spheres (Shared.glsl:14,118, Cluster.comp:48-96,
/// Volumetric.comp:75,213-240, Gather.comp:118-153, ScreenspaceParticleRenderer.cs:54-58).
///
/// A particle keeps its place until the end of its life, though the erosion hides it from about 0.61 of it, and R^3
/// makes a big, faint, nearly gone sphere outrank a small fresh one: a layer that keeps growing after it fades fills
/// the tiles with spheres nobody sees and pushes out the ones that are seen, the small core particles first. The
/// tile's kept set changes as the plume moves, so an over-full plume shows 32-pixel blocks and flicker. Past the caps,
/// more flow or more strands makes the look worse, not denser.
///
/// The estimate is the plume seen side-on (the vent axis and gravity across the screen, the most spread-out view; a
/// view down the plume is worse), in the air at the given drag and sink (still, or streaming along the vent axis in
/// flight), with the sun's shadow reaching half its
/// 3 radii across the screen. It lays the steady-state population out with a low-discrepancy sample (lives, ages,
/// sizes, cone, sway, kick and spawn ball), bins the rectangles into tiles and keeps each tile's 63 by importance. It
/// is a guide to tune against, not the renderer.
/// </summary>
internal static class VentScreen
{
    /// <summary>The renderer's particles per screen tile.</summary>
    public const int MaxPerTile = 63;

    /// <summary>The raymarch's spheres per ray.</summary>
    public const int MaxPerRay = 16;

    /// <summary>The low-resolution target's downscale and its tile size, pixels.</summary>
    public const int Downscale = 4, TilePixels = 8;

    /// <summary>A particle's sun shadow reaches this many radii (VOLUMETRIC_PARTICLE_SHADOW_REACH).</summary>
    public const double ShadowReachRadii = 3.0;

    /// <summary>The game's default vertical field of view, rad (Camera._fovRadians, 50 deg).</summary>
    public const double DefaultFovRad = 0.87266463;

    /// <summary>The screen height the estimate assumes when the camera gives none, pixels.</summary>
    public const int DefaultScreenHeight = 1080;

    /// <summary>The camera distance the window's estimate uses while there is no controlled vent, m.</summary>
    public const double DefaultDistanceM = 25.0;

    /// <summary>The window warns past this share of the visible entries dropped.</summary>
    public const double WarnDropped = 0.05;

    /// <summary>The side of one low-resolution pixel at <paramref name="distanceM"/>, m (0 for no distance).</summary>
    public static double LowResPixelM(double distanceM, double fovRad, int screenHeightPx)
    {
        if (!(distanceM > 0.0) || !double.IsFinite(distanceM))
            return 0.0;
        double fov = fovRad > 0.01 && fovRad < 3.1 ? fovRad : DefaultFovRad;
        int h = screenHeightPx > 0 ? screenHeightPx : DefaultScreenHeight;
        return Downscale * 2.0 * distanceM * Math.Tan(0.5 * fov) / h;
    }

    /// <summary>Screen tiles per metre of plume at <paramref name="distanceM"/> (0 for no distance).</summary>
    public static double TilesPerMetre(double distanceM, double fovRad, int screenHeightPx)
    {
        double px = LowResPixelM(distanceM, fovRad, screenHeightPx);
        return px > 0.0 ? 1.0 / (TilePixels * px) : 0.0;
    }

    private const int Dims = 9;
    private static readonly double[] Alpha = MakeAlpha();

    // The R_d low-discrepancy sequence's steps: powers of the root of x^(d+1) = x + 1.
    private static double[] MakeAlpha()
    {
        double g = 2.0;
        for (int i = 0; i < 50; i++)
            g = Math.Pow(1.0 + g, 1.0 / (Dims + 1));
        var a = new double[Dims];
        for (int d = 0; d < Dims; d++)
            a[d] = Math.Pow(1.0 / g, d + 1) % 1.0;
        return a;
    }

    private static double U(int i, int d) => (0.5 + Alpha[d] * (i + 1)) % 1.0;

    private struct Sample
    {
        public double X0, X1, Y0, Y1, Weight, Importance, Disc;
        public bool Visible, Core;
    }

    /// <summary>
    /// The tile load of one vent's <paramref name="layers"/> at <paramref name="tilesPerMetre"/>, with the air's drag
    /// rate (1/s) and sink acceleration (m/s^2, down; 0 in vacuum), and the air streaming past the craft at
    /// <paramref name="windAlongMs"/> along the vent axis (the lee vent in flight), which the drag carries the particles
    /// up to: x(t) = w t + (v - w)(1 - exp(-k t)) / k.
    /// </summary>
    public static VentScreenLoad Estimate(IReadOnlyList<VentScreenLayer> layers, double dragRate, double sinkAccel, double tilesPerMetre,
        double windAlongMs = 0.0, double shadowShare = 0.5, int samplesPerLayer = 600)
    {
        if (!(tilesPerMetre > 0.0) || !double.IsFinite(tilesPerMetre) || layers.Count == 0)
            return new VentScreenLoad(0, 0, 0, 0, 0, 0);
        double k = double.IsFinite(dragRate) ? Math.Max(0.0, dragRate) : 0.0;
        double sink = double.IsFinite(sinkAccel) ? sinkAccel : 0.0;
        double wind = k > 1e-6 && double.IsFinite(windAlongMs) ? Math.Max(0.0, windAlongMs) : 0.0;
        double shadow = Math.Clamp(double.IsFinite(shadowShare) ? shadowShare : 0.5, 0.0, 1.0) * ShadowReachRadii;
        int m = Math.Clamp(samplesPerLayer, 16, 4000);

        var samples = new List<Sample>(m * layers.Count);
        double particles = 0.0;
        foreach (VentScreenLayer layer in layers)
        {
            VentLayerLook look = layer.Look;
            double a = Math.Max(0.0, look.LifeMin), b = Math.Max(a, look.LifeMax);
            if (!(layer.Rate > 0.0) || !(b > 0.0) || !double.IsFinite(layer.Rate))
                continue;
            double live = layer.Rate * 0.5 * (a + b);
            particles += live;
            double w = live / m;
            double v = Math.Max(0.0, look.ExitSpeed);
            double spread = Math.Clamp(look.SpreadDeg, 0.0, 89.0) * Math.PI / 180.0;
            double sway = Math.Clamp(layer.SwayDeg, 0.0, 80.0) * Math.PI / 180.0;
            double size = Math.Max(0.0, layer.SizeFactor);
            for (int i = 0; i < m; i++)
            {
                // A steady state of lives drawn evenly: a longer life is that much more often alive, at an even age.
                double life = b > a ? Math.Sqrt(a * a + U(i, 0) * (b * b - a * a)) : b;
                double l = U(i, 1), age = l * life;
                double alpha = VentGeometry.Envelope(look.AlphaStart, look.AlphaPeak, look.AlphaPeakAt, look.AlphaEnd, l);
                double density = alpha * Math.Max(0.0, look.Opacity) * (1.0 - l) * (1.0 - l);
                if (!(density > 0.0))
                    continue; // the gather culls it
                double along = k > 1e-6 ? wind * age + (v - wind) * (1.0 - Math.Exp(-k * age)) / k : v * age;
                double drop = k > 1e-6 ? sink / k * (age - (1.0 - Math.Exp(-k * age)) / k) : 0.5 * sink * age * age;
                double phi = 2.0 * Math.PI * U(i, 5);
                double across = Math.Tan(sway * Math.Sin(2.0 * Math.PI * U(i, 3)))
                    + Math.Tan(spread * Math.Sqrt(U(i, 4))) * Math.Cos(phi)
                    + Math.Max(0.0, layer.LateralJitter) * Math.Sqrt(U(i, 7)) * Math.Cos(2.0 * Math.PI * U(i, 8));
                double ball = Math.Max(0.0, look.VentRadius) * Math.Cbrt(U(i, 6)) * Math.Sin(phi);
                double r = 0.95 * size * VentGeometry.SkewedSize(look.SizeMin, look.SizeMax, U(i, 2), layer.Skew)
                    * VentGeometry.Envelope(look.GrowStart, look.GrowPeak, look.GrowPeakAt, look.GrowEnd, l);
                if (!(r > 0.0) || !double.IsFinite(r) || !double.IsFinite(along) || !double.IsFinite(across) || !double.IsFinite(drop))
                    continue;
                double x = along, y = across * along + ball - drop;
                samples.Add(new Sample
                {
                    X0 = x - r,
                    X1 = x + r,
                    Y0 = y - r - shadow * r,
                    Y1 = y + r,
                    Weight = w,
                    Importance = alpha * density * r * r * r,
                    // The ray cap counts the spheres the raymarch keeps (density scale at least 0.001).
                    Disc = alpha * density >= 0.001 ? w * Math.PI * r * r : 0.0,
                    Visible = l < VentGeometry.VisibleLifeShare,
                    Core = layer.IsCore,
                });
            }
        }
        if (samples.Count == 0)
            return new VentScreenLoad(0, 0, 0, 0, particles, tilesPerMetre);

        double tpm = tilesPerMetre;
        double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
        foreach (Sample s in samples)
        {
            minX = Math.Min(minX, s.X0);
            maxX = Math.Max(maxX, s.X1);
            minY = Math.Min(minY, s.Y0);
            maxY = Math.Max(maxY, s.Y1);
        }
        int ox = (int)Math.Floor(minX * tpm), oy = (int)Math.Floor(minY * tpm);
        long nxl = (long)Math.Floor(maxX * tpm) - ox + 1, nyl = (long)Math.Floor(maxY * tpm) - oy + 1;
        if (nxl <= 0 || nyl <= 0 || nxl * nyl > 1_000_000)
            return new VentScreenLoad(double.NaN, double.NaN, double.NaN, double.NaN, particles, tilesPerMetre);
        int nx = (int)nxl, ny = (int)nyl;

        // Each sample's tile range, then the tiles' entry lists (compressed rows).
        var count = new int[nx * ny + 1];
        var depth = new double[nx * ny];
        double tileArea = 1.0 / (tpm * tpm);
        var range = new (int X0, int X1, int Y0, int Y1)[samples.Count];
        for (int i = 0; i < samples.Count; i++)
        {
            Sample s = samples[i];
            int ix0 = (int)Math.Floor(s.X0 * tpm) - ox, ix1 = (int)Math.Floor(s.X1 * tpm) - ox;
            int iy0 = (int)Math.Floor(s.Y0 * tpm) - oy, iy1 = (int)Math.Floor(s.Y1 * tpm) - oy;
            range[i] = (ix0, ix1, iy0, iy1);
            // The sphere's own square, without the shadow, carries its disc, spread evenly: spheres per ray in the tile.
            double r = 0.5 * (s.X1 - s.X0);
            int iyDisc = Math.Max(iy0, (int)Math.Floor((s.Y0 + shadow * r) * tpm) - oy);
            double d = s.Disc / tileArea / ((ix1 - ix0 + 1) * (iy1 - iyDisc + 1));
            for (int iy = iy0; iy <= iy1; iy++)
                for (int ix = ix0; ix <= ix1; ix++)
                {
                    count[iy * nx + ix]++;
                    if (iy >= iyDisc)
                        depth[iy * nx + ix] += d;
                }
        }
        var start = new int[nx * ny + 1];
        for (int c = 0; c < nx * ny; c++)
            start[c + 1] = start[c] + count[c];
        var entries = new int[start[nx * ny]];
        var fill = new int[nx * ny];
        for (int i = 0; i < samples.Count; i++)
        {
            (int ix0, int ix1, int iy0, int iy1) = range[i];
            for (int iy = iy0; iy <= iy1; iy++)
                for (int ix = ix0; ix <= ix1; ix++)
                {
                    int c = iy * nx + ix;
                    entries[start[c] + fill[c]++] = i;
                }
        }

        double peak = 0.0, peakDepth = 0.0, visible = 0.0, visibleDropped = 0.0, core = 0.0, coreDropped = 0.0;
        var keys = new double[0];
        for (int c = 0; c < nx * ny; c++)
        {
            int n = count[c];
            if (n == 0)
                continue;
            peakDepth = Math.Max(peakDepth, depth[c]);
            Span<int> list = entries.AsSpan(start[c], n);
            double total = 0.0;
            foreach (int i in list)
                total += samples[i].Weight;
            peak = Math.Max(peak, total);
            if (total > MaxPerTile)
            {
                // Strongest first, as the cluster pass keeps them.
                if (keys.Length < n)
                    keys = new double[Math.Max(n, 2 * keys.Length)];
                Span<double> key = keys.AsSpan(0, n);
                for (int j = 0; j < n; j++)
                    key[j] = -samples[list[j]].Importance;
                key.Sort(list);
            }
            double kept = 0.0;
            foreach (int i in list)
            {
                Sample s = samples[i];
                double inside = Math.Clamp(MaxPerTile - kept, 0.0, s.Weight);
                kept += s.Weight;
                if (!s.Visible)
                    continue;
                double lost = s.Weight - inside;
                visible += s.Weight;
                visibleDropped += lost;
                if (s.Core)
                {
                    core += s.Weight;
                    coreDropped += lost;
                }
            }
        }
        return new VentScreenLoad(peak, visible > 0.0 ? visibleDropped / visible : 0.0, core > 0.0 ? coreDropped / core : 0.0, peakDepth, particles, tilesPerMetre);
    }

    /// <summary>
    /// The layers of a vent with settings <paramref name="s"/> at Particle Quality divisor <paramref name="quality"/>
    /// and camera distance <paramref name="distanceM"/> (its LOD, for a low-resolution pixel of <paramref name="pixelM"/>),
    /// each at its total rate over its emitters, for <see cref="Estimate"/>. The game side spawns with the same numbers.
    /// </summary>
    public static List<VentScreenLayer> LayersOf(VentSettings s, int quality, double distanceM, double pixelM)
    {
        var list = new List<VentScreenLayer>(2);
        int q = Math.Max(1, quality);
        double cap = VentSettings.TemplateMaxParticles / (double)q;
        if (s.HasCore)
        {
            VentLayerLook look = s.CoreLook;
            (double rate, double size) = VentGeometry.LayerSpawn(s, VentRules.CoreLayer, 1, q, cap, distanceM, pixelM);
            (double amp, _, _) = VentGeometry.LayerMotion(s, VentRules.CoreLayer);
            list.Add(new VentScreenLayer(look, rate, size, s.SizeSkew, s.LateralJitter, amp, IsCore: true));
        }
        int strands = s.StrandCount;
        if (strands > 0)
        {
            VentLayerLook look = s.StrandLook;
            (double rate, double size) = VentGeometry.LayerSpawn(s, 1, strands, q, cap, distanceM, pixelM);
            (double amp, _, _) = VentGeometry.LayerMotion(s, 1);
            list.Add(new VentScreenLayer(look, strands * rate, size, s.SizeSkew, s.LateralJitter, amp));
        }
        return list;
    }

    /// <summary>The air the estimate uses: drag rate and sink acceleration from the game's rules (<see cref="VentGeometry.Air"/>).</summary>
    public static (double DragRate, double Sink) AirOf(VentSettings s, double densityKgM3, double pressurePa, double gravity)
    {
        VentAirResponse air = VentGeometry.Air(densityKgM3, pressurePa, s.GasDensity, s.Drag, gravity, s.ExitSpeed);
        return (air.DragRate, air.Vacuum ? 0.0 : gravity * air.BuoyancyFactor);
    }
}
