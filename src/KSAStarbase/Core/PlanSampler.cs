namespace KSAStarbase;

/// <summary>The header of a trajectory AdvancedFlightComputer publishes (AdvancedFlightComputer.Api.PlannedTrajectories, schema 1).</summary>
internal readonly record struct PlanHeader(
    int Version,
    int HeaderLength,
    int Stride,
    int Count,
    long PlanId,
    int Source,
    int Flags,
    double AdoptedAt,
    double ValidFrom,
    double ValidUntil,
    double IgnitionTime,
    double BodyMeanRadius,
    double SiteLatDeg,
    double SiteLonDeg,
    double OriginHeight,
    TowerVec3 OriginCcf,
    TowerVec3 E,
    TowerVec3 N,
    TowerVec3 U,
    TowerVec3 AimEnu);

/// <summary>One sample of a published plan, in its ENU frame: the centre of mass, its surface-relative velocity and acceleration, the nose (KSA body +X) and mass.</summary>
internal readonly record struct PlanSample(double T, TowerVec3 R, TowerVec3 V, TowerVec3 A, TowerVec3 Nose, double Mass);

/// <summary>
/// An affine map from a plan's ENU frame to a tower part's frame: where the ENU origin and the three axes land. Both
/// ends are fixed to the ground, so one map holds for a whole plan.
/// </summary>
internal readonly record struct PlanFrame(TowerVec3 Origin, TowerVec3 East, TowerVec3 North, TowerVec3 Up)
{
    public TowerVec3 Rotate(TowerVec3 enu) => East * enu.X + North * enu.Y + Up * enu.Z;

    public TowerVec3 Apply(TowerVec3 enu) => Origin + Rotate(enu);
}

/// <summary>
/// Reads AFC's published plan buffer: a header of HeaderLength doubles, then Count samples of Stride doubles
/// [t, r(3), v(3), a(3), nose(3), bodyY(3), mass] (afc-hook.md section 2). Readers check only the minimums (header 32,
/// stride 17) and index by the lengths the buffer gives, so appended fields do not break them. r and v are cubic
/// Hermite between neighbouring samples, a and mass linear, the nose normalised linear; a is never blended across the
/// ignition time; before ValidFrom a query takes sample 0 and after ValidUntil there is no plan. Pure.
/// </summary>
internal static class PlanSampler
{
    public const int SchemaVersion = 1;
    public const int MinHeaderLength = 32;
    public const int MinStride = 17;

    public static bool TryReadHeader(ReadOnlySpan<double> b, out PlanHeader h, out string why)
    {
        h = default;
        if (b.Length < MinHeaderLength)
        {
            why = "shorter than a header";
            return false;
        }
        int version = (int)b[0], hl = (int)b[1], stride = (int)b[2], count = (int)b[3];
        if (b[0] != SchemaVersion)
        {
            why = $"schema {b[0]}, and this reads {SchemaVersion}";
            return false;
        }
        if (hl < MinHeaderLength || stride < MinStride || count < 2 || (long)hl + (long)stride * count > b.Length)
        {
            why = "a layout that does not fit its length";
            return false;
        }
        h = new PlanHeader(version, hl, stride, count, (long)b[4], (int)b[5], (int)b[6], b[7], b[8], b[9], b[10], b[11], b[12], b[13], b[14],
            new TowerVec3(b[15], b[16], b[17]), new TowerVec3(b[18], b[19], b[20]), new TowerVec3(b[21], b[22], b[23]),
            new TowerVec3(b[24], b[25], b[26]), new TowerVec3(b[27], b[28], b[29]));
        for (int k = 1; k < count; k++)
        {
            if (!(b[hl + stride * k] > b[hl + stride * (k - 1)]))
            {
                why = "sample times that do not increase";
                return false;
            }
        }
        why = "";
        return true;
    }

    private static TowerVec3 V3(ReadOnlySpan<double> b, int at) => new(b[at], b[at + 1], b[at + 2]);

    /// <summary>The plan at sim time <paramref name="t"/>; false after its end (or for a malformed buffer).</summary>
    public static bool Sample(ReadOnlySpan<double> b, in PlanHeader h, double t, out PlanSample s)
    {
        s = default;
        int n = h.Count, hl = h.HeaderLength, st = h.Stride;
        double t0 = b[hl], tEnd = b[hl + st * (n - 1)];
        if (!double.IsFinite(t) || t > tEnd + 1e-9)
            return false;
        if (t <= t0)
        {
            s = Node(b, hl, st, 0);
            return true;
        }
        int lo = 0, hi = n - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) / 2;
            if (b[hl + st * mid] <= t)
                lo = mid;
            else
                hi = mid;
        }
        PlanSample a = Node(b, hl, st, lo), c = Node(b, hl, st, hi);
        double dt = c.T - a.T;
        double u = (t - a.T) / dt;
        double u2 = u * u, u3 = u2 * u;
        double h00 = 2 * u3 - 3 * u2 + 1, h10 = u3 - 2 * u2 + u, h01 = -2 * u3 + 3 * u2, h11 = u3 - u2;
        double d00 = 6 * u2 - 6 * u, d10 = 3 * u2 - 4 * u + 1, d01 = -6 * u2 + 6 * u, d11 = 3 * u2 - 2 * u;
        TowerVec3 r = a.R * h00 + a.V * (h10 * dt) + c.R * h01 + c.V * (h11 * dt);
        TowerVec3 v = (a.R * d00 + a.V * (d10 * dt) + c.R * d01 + c.V * (d11 * dt)) * (1.0 / dt);
        TowerVec3 acc;
        double ign = h.IgnitionTime;
        if (double.IsFinite(ign) && ign > a.T && ign < c.T)
            acc = t < ign ? a.A : c.A;
        else
            acc = a.A * (1 - u) + c.A * u;
        TowerVec3 nose = a.Nose * (1 - u) + c.Nose * u;
        double len = nose.Length();
        nose = len > 1e-9 && double.IsFinite(len) ? nose * (1.0 / len) : new TowerVec3(double.NaN, double.NaN, double.NaN);
        s = new PlanSample(t, r, v, acc, nose, a.Mass * (1 - u) + c.Mass * u);
        return true;
    }

    private static PlanSample Node(ReadOnlySpan<double> b, int hl, int st, int k)
    {
        int at = hl + st * k;
        return new PlanSample(b[at], V3(b, at + 1), V3(b, at + 4), V3(b, at + 7), V3(b, at + 10), b[at + 16]);
    }

    /// <summary>The site's distance from a ground point across the local vertical (both in CCF, m): the plan is for this tower when it is small.</summary>
    public static double SiteMiss(in PlanHeader h, TowerVec3 pointCcf)
    {
        TowerVec3 d = pointCcf - h.OriginCcf;
        double ulen = h.U.Length();
        TowerVec3 up = ulen > 1e-9 ? h.U * (1.0 / ulen) : new TowerVec3(0, 0, 1);
        TowerVec3 across = d - up * TowerVec3.Dot(d, up);
        return across.Length();
    }
}

/// <summary>A ship's catch point along a plan, in the tower frame, for the catch's feed-forward.</summary>
internal interface ICatchPlan
{
    double ValidFrom { get; }
    double ValidUntil { get; }

    /// <summary>The catch point and its velocity at sim time <paramref name="t"/>; false past the plan's end.</summary>
    bool CatchPoint(double t, out TowerVec3 c, out TowerVec3 v);
}

/// <summary>
/// An AFC plan as a catch point path: C(t) = r(t) + nose(t) d, mapped to the tower, with d the distance from the
/// ship's centre of mass up its axis to the catch point (the live vehicle's, so the propellant's CoM shift is in it).
/// </summary>
internal sealed class AfcCatchPlan : ICatchPlan
{
    private readonly double[] _buffer;
    public readonly PlanHeader Header;
    public readonly PlanFrame Frame;
    public double ComToCatchM;

    public AfcCatchPlan(double[] buffer, PlanHeader header, PlanFrame frame, double comToCatchM)
    {
        _buffer = buffer;
        Header = header;
        Frame = frame;
        ComToCatchM = comToCatchM;
    }

    public double ValidFrom => Header.ValidFrom;
    public double ValidUntil => Header.ValidUntil;

    public bool CatchPoint(double t, out TowerVec3 c, out TowerVec3 v)
    {
        c = v = default;
        if (!PlanSampler.Sample(_buffer, Header, t, out PlanSample s))
            return false;
        TowerVec3 nose = double.IsFinite(s.Nose.X) ? s.Nose : new TowerVec3(0, 0, 1);
        c = Frame.Apply(s.R + nose * ComToCatchM);
        TowerVec3 noseRate = default;
        const double e = 0.02;
        if (PlanSampler.Sample(_buffer, Header, t + e, out PlanSample after) && double.IsFinite(after.Nose.X) && double.IsFinite(s.Nose.X))
            noseRate = (after.Nose - s.Nose) * (1.0 / e);
        v = Frame.Rotate(s.V + noseRate * ComToCatchM);
        return true;
    }
}
