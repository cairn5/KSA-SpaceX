namespace KSAStarbase;

/// <summary>
/// The pure sums of SEAT TOWER (TowerSeat), which teleports a site craft so a declared booster axis stands on its pad
/// landmark. A teleport, like a launch, puts the craft's centre of mass over the latitude and longitude it is given,
/// with its assembly frame +X up, +Y east and +Z north (Vehicle.GetInitialKinematicStateForLocation); so to put a
/// point that is <c>east</c> and <c>north</c> metres from the centre of mass on the pad, the craft goes to the pad's
/// latitude and longitude less that offset, on a sphere of the body's mean radius.
/// </summary>
internal static class SeatMath
{
    /// <summary>Latitudes within this of a pole have no usable east (the longitude shift grows without bound), deg.</summary>
    public const double PoleMarginDeg = 0.01;

    /// <summary>
    /// The latitude and longitude, in degrees, to teleport a craft to so that the point <paramref name="eastM"/> east
    /// and <paramref name="northM"/> north of its centre of mass lands on the pad at <paramref name="padLatDeg"/>,
    /// <paramref name="padLonDeg"/>, on a body of mean radius <paramref name="radiusM"/>. The longitude is wrapped into
    /// -180..180. False, with no answer, for an input that is not a finite number, a radius that is not above zero, or a
    /// pad at a pole.
    /// </summary>
    public static bool TryTeleportTarget(double padLatDeg, double padLonDeg, double eastM, double northM, double radiusM,
        out double latDeg, out double lonDeg)
    {
        latDeg = lonDeg = double.NaN;
        if (!double.IsFinite(padLatDeg) || !double.IsFinite(padLonDeg) || !double.IsFinite(eastM) || !double.IsFinite(northM)
            || !double.IsFinite(radiusM) || !(radiusM > 0.0) || Math.Abs(padLatDeg) > 90.0 - PoleMarginDeg)
            return false;
        const double Deg = 180.0 / Math.PI;
        double lat = padLatDeg - northM / radiusM * Deg;
        double lon = padLonDeg - eastM / (radiusM * Math.Cos(padLatDeg / Deg)) * Deg;
        if (!double.IsFinite(lat) || !double.IsFinite(lon) || Math.Abs(lat) > 90.0)
            return false;
        lon = Math.IEEERemainder(lon, 360.0);
        latDeg = lat;
        lonDeg = lon;
        return true;
    }

    /// <summary>
    /// Which of a craft's declared parts SEAT TOWER seats by: the first usable site part (the launch mount: its axis is
    /// the real one, and the tower stands on it as modelled), else the first usable tower; -1 when none is usable. Each
    /// candidate is (is a site part, has a booster axis and a pad).
    /// </summary>
    public static int PickAnchor(IReadOnlyList<(bool Site, bool Usable)> candidates)
    {
        int tower = -1;
        for (int i = 0; i < candidates.Count; i++)
        {
            if (!candidates[i].Usable)
                continue;
            if (candidates[i].Site)
                return i;
            if (tower < 0)
                tower = i;
        }
        return tower;
    }
}
