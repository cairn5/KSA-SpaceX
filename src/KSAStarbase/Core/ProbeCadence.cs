namespace KSAStarbase;

/// <summary>Limit captures by wall time but allow earlier updates after appreciable ground travel.</summary>
internal sealed class ProbeCadence
{
    private const double Interval = 1.0 / 12;
    private double _next;
    private double _x, _y, _z;

    public bool Due(double now, double x, double y, double z, double altitude, bool refresh)
    {
        // Six faces in half a second at rest. A face can update sooner after
        // ~0.3 degrees of ground travel, with a floor for small pad vibrations.
        double limit = Math.Max(1, altitude * 0.005);
        double dx = x - _x, dy = y - _y, dz = z - _z;
        bool moved = dx * dx + dy * dy + dz * dz >= limit * limit;
        if (!refresh && !moved && now < _next) return false;

        // Preserve fractional frame time at steady rates. Never build up debt
        // through a loading pause or a run of movement-driven captures.
        _next = !refresh && now >= _next && now - _next < Interval ? _next + Interval : now + Interval;
        (_x, _y, _z) = (x, y, z);
        return true;
    }
}
