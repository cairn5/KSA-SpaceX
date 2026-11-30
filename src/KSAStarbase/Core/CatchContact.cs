namespace KSAStarbase;

/// <summary>One solver contact between the tower and the ship, in the tower part frame: the point, the unit normal, the penetration impulse λ (N s) and the depth (m; negative for a speculative contact).</summary>
internal readonly record struct CatchContactPoint(TowerVec3 Point, TowerVec3 Normal, double Lambda, double Depth);

internal enum CatchContactKind
{
    Rail,
    Pad,
    Other,
}

/// <summary>Whether the tower can read the ship's contacts: no sensor, the two craft in different physics bubbles, or read.</summary>
internal enum CatchSensorStatus
{
    Off,
    NoPair,
    On,
}

/// <summary>
/// The tower-ship contact forces of one frame, N, by arm (0 port, 1 starboard): on the rail tops (the pins' weight)
/// and on the pads (the clamp), and on anything else. <see cref="RailContact"/> says a rail carried any load (λ > 0).
/// </summary>
internal struct CatchForces
{
    public CatchSensorStatus Status;
    public double RailPort, RailStbd, PadPort, PadStbd, Other;

    /// <summary>The contacts filed under other on each side (port +Z of the ship axis, as the rails and pads), N; <see cref="Other"/> is their sum.</summary>
    public double OtherPort, OtherStbd;
    public bool RailContactPort, RailContactStbd;
    public int Contacts;

    /// <summary>The length of the contact chunk the forces were read over, s; 0 when not known (every reading then counts as whole).</summary>
    public double ChunkDt;

    /// <summary>Set by <see cref="CatchForceGate"/>: this frame read a sliver chunk, and these are the last whole reading held over.</summary>
    public bool Held;

    /// <summary>Set by <see cref="CatchForceGate"/>: every frame has read a sliver for a while, and these forces are its running estimate (the flags are the sliver's).</summary>
    public bool Blended;

    /// <summary>With <see cref="Blended"/>, the sliver's share of a whole chunk (0 to 1): what the reading is worth to a loop that integrates it (<see cref="Share"/>).</summary>
    public double BlendShare;

    /// <summary>What this reading is worth to a loop that integrates it, against a whole one: 1, or a blended sliver's share of a whole chunk.</summary>
    public readonly double Share => Blended ? BlendShare : 1.0;

    public readonly double Rail => RailPort + RailStbd;

    public readonly double PadOf(int arm) => arm == 0 ? PadPort : PadStbd;

    public readonly double RailOf(int arm) => arm == 0 ? RailPort : RailStbd;

    public readonly double OtherOf(int arm) => arm == 0 ? OtherPort : OtherStbd;

    public static CatchForces None(CatchSensorStatus status) => new() { Status = status };
}

/// <summary>
/// Sorts contacts by geometry, since a compound pair's feature ids do not say which child touched:
/// a rail top if the normal is within about 37 deg of vertical and the point within 0.3 m of the datum; a pad if the
/// normal is mostly lateral and the point within 1 m of a pad centre; anything else is other. The side is the sign of
/// the point's Z relative to the ship axis (port +Z). Only λ > 0 counts: a speculative contact carries nothing. Pure.
/// </summary>
internal static class CatchContactClassifier
{
    public const double RailNormal = 0.8;
    public const double RailBandM = 0.3;
    public const double PadNormal = 0.7;
    public const double PadNearM = 1.0;

    public static CatchContactKind Classify(in CatchContactPoint c, double datumX, TowerVec3 padPort, TowerVec3 padStbd)
    {
        double nx = Math.Abs(c.Normal.X), nz = Math.Abs(c.Normal.Z);
        if (nx > RailNormal && Math.Abs(c.Point.X - datumX) <= RailBandM)
            return CatchContactKind.Rail;
        if (nz > PadNormal && ((c.Point - padPort).Length() <= PadNearM || (c.Point - padStbd).Length() <= PadNearM))
            return CatchContactKind.Pad;
        return CatchContactKind.Other;
    }

    /// <summary>Adds one contact's force λ/dt to <paramref name="into"/>, by kind and side.</summary>
    public static void Add(ref CatchForces into, in CatchContactPoint c, double dt, double datumX, TowerVec3 padPort, TowerVec3 padStbd, double axisZ)
    {
        if (!(c.Lambda > 0.0) || !(dt > 0.0))
            return;
        double f = c.Lambda / dt;
        bool port = c.Point.Z >= axisZ;
        into.Contacts++;
        switch (Classify(c, datumX, padPort, padStbd))
        {
            case CatchContactKind.Rail:
                if (port)
                {
                    into.RailPort += f;
                    into.RailContactPort = true;
                }
                else
                {
                    into.RailStbd += f;
                    into.RailContactStbd = true;
                }
                break;
            case CatchContactKind.Pad:
                if (port)
                    into.PadPort += f;
                else
                    into.PadStbd += f;
                break;
            default:
                into.Other += f;
                if (port)
                    into.OtherPort += f;
                else
                    into.OtherStbd += f;
                break;
        }
    }
}

/// <summary>
/// The sensor's readings made robust to the game's chunking. KSA steps the physics in chunks of at most 1/60 s, so
/// a frame just over 1/60 s ends with a sliver of a few 0.1 ms, and the sensor reads that last chunk only: λ/dt over a
/// sliver is the right order but noisy (the solver's velocity correction over a tiny dt, an error that grows as 1/dt).
/// A reading over a chunk shorter than <see cref="MinChunkS"/> is replaced by the last whole one (or, with none yet, by
/// no force), marked <see cref="CatchForces.Held"/>, for up to <see cref="HoldMaxS"/> after that whole reading (or
/// after the slivers began). Past that, every frame ends in a sliver (a steady 48-60 fps, or 27-30): each sliver then
/// moves a running estimate by its share of a whole chunk, w = dt / (1/60), so what a sliver adds is its impulse λ over
/// 1/60 s, an error no larger than a whole reading's. Such a reading is marked <see cref="CatchForces.Blended"/>; its
/// contact flags are the sliver's own, since λ > 0 still means touching. A blend has the same steady (low-frequency)
/// error as the slivers it averages, so a loop that integrates the reading (the clamp's trim) also advances it by only
/// that share (<see cref="CatchForces.Share"/>): it then sees no more noise per second than from whole readings. Pure.
/// </summary>
internal sealed class CatchForceGate
{
    public const double MinChunkS = 1.0 / 240.0;
    public const double HoldMaxS = 0.1;

    /// <summary>A whole chunk, s: a sliver moves the running estimate by its share of this.</summary>
    public const double WholeChunkS = 1.0 / 60.0;

    /// <summary>Hold sliver readings (on; off only for the checks that show why).</summary>
    public bool Enabled = true;

    /// <summary>Blend slivers that run on past the hold by their chunk's share (on; off only for the checks that show why: the raw sliver is then used).</summary>
    public bool Blend = true;

    /// <summary>Sliver readings replaced, for the window and the checks.</summary>
    public int HeldCount;

    /// <summary>Sliver readings blended into the running estimate, for the window and the checks.</summary>
    public int BlendedCount;

    private CatchForces _last, _est;
    private bool _blending;
    private double _lastAt = double.NaN, _sliversFrom = double.NaN;

    public static bool IsSliver(in CatchForces raw) => raw.Status == CatchSensorStatus.On && raw.ChunkDt > 0.0 && raw.ChunkDt < MinChunkS;

    public CatchForces Read(in CatchForces raw, double now)
    {
        if (raw.Status != CatchSensorStatus.On)
        {
            _lastAt = _sliversFrom = double.NaN;
            _blending = false;
            return raw;
        }
        if (!Enabled || !IsSliver(raw))
        {
            _last = raw;
            _last.Held = _last.Blended = false;
            _lastAt = now;
            _sliversFrom = double.NaN;
            _blending = false;
            return _last;
        }
        if (double.IsNaN(_sliversFrom))
            _sliversFrom = now;
        bool have = double.IsFinite(_lastAt);
        if (now - (have ? _lastAt : _sliversFrom) > HoldMaxS + 1e-9)
        {
            if (!Blend)
                return raw;
            if (!_blending)
            {
                _est = have ? _last : CatchForces.None(CatchSensorStatus.On);
                _blending = true;
            }
            double w = Math.Clamp(raw.ChunkDt / WholeChunkS, 0.0, 1.0);
            _est.RailPort += w * (raw.RailPort - _est.RailPort);
            _est.RailStbd += w * (raw.RailStbd - _est.RailStbd);
            _est.PadPort += w * (raw.PadPort - _est.PadPort);
            _est.PadStbd += w * (raw.PadStbd - _est.PadStbd);
            _est.Other += w * (raw.Other - _est.Other);
            _est.OtherPort += w * (raw.OtherPort - _est.OtherPort);
            _est.OtherStbd += w * (raw.OtherStbd - _est.OtherStbd);
            BlendedCount++;
            CatchForces blended = _est;
            blended.RailContactPort = raw.RailContactPort;
            blended.RailContactStbd = raw.RailContactStbd;
            blended.Contacts = raw.Contacts;
            blended.ChunkDt = raw.ChunkDt;
            blended.Held = false;
            blended.Blended = true;
            blended.BlendShare = w;
            return blended;
        }
        HeldCount++;
        CatchForces held = have ? _last : CatchForces.None(CatchSensorStatus.On);
        held.Held = true;
        held.ChunkDt = raw.ChunkDt;
        return held;
    }
}
