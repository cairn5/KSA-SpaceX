namespace KSAStarbase;

/// <summary>
/// The pure sums behind <c>SiteOceanPatch</c>: whether a site craft standing on land wrongly carries KSA's ocean
/// contact bit, and what its situation is without it.
///
/// KSA's own test (PhysicsStates.UpdateInOceanContact) sets the ocean bit when the craft's whole bounding sphere
/// reaches below the local ocean radius: |centre| - (motion radius + bounding sphere radius) &lt;= ocean radius. The
/// site craft (mount and a 151 m tower) has a sphere of about 120 m about a low centre of mass, so standing on the real
/// Pad A, about 2.9 m above the sea, its sphere reaches far below sea level and the bit comes and goes with the waves,
/// the site flickering between Landed and Bottomed (and Rolling and Dragging when awake). EarthStream clears the false
/// bit at its source; this patch stays as a second line of defence.
///
/// The bound here is the craft's collider box in its body frame (centre and half extents about the centre of mass),
/// turned into the bubble frame. Every point of the box is at least <see cref="LowestRadiusBound"/> from the body's
/// centre, since the radial component of a point never exceeds its distance (up · p &lt;= |p|) and a linear function
/// takes its least value on a box at a corner. The colliders lie inside the box, so when that bound, less a margin,
/// is above still sea level (<see cref="StillWaterRadiusM"/>), no collider can touch the water: the bit is false, and
/// clearing it is safe. When the bound is at or below the water the stock bit stands.
///
/// The situation bits are KSA's (Situation, SituationEx, SurfaceContactEx): bit 0 on rails, bit 1 terrain, bit 2
/// ocean. The test project checks these constants against the game's enum.
/// </summary>
internal static class SiteOceanContact
{
    public const byte OnRailsBit = 1;
    public const byte TerrainBit = 2;
    public const byte OceanBit = 4;

    /// <summary>KSA's Situation.Landed: terrain contact, on rails.</summary>
    public const byte Landed = TerrainBit | OnRailsBit;

    /// <summary>The fixed part of the clearance the box must keep above still sea level, m.</summary>
    public const double FixedMarginM = 1.0;

    /// <summary>The look-ahead on the surface speed, s, as KSA's kinematic action sphere looks at least 2 s ahead.</summary>
    public const double LeadSeconds = 2.0;

    /// <summary>
    /// The water the margin rule compares against: still sea level (the body's mean radius plus its ocean level), not
    /// the local wave height KSA's OceanRadius carries near the surface, so a passing crest cannot put a site 2.9 m
    /// above the sea back in it. The local radius only says whether there is an ocean here (0: none). NaN, which keeps
    /// the stock bit, when either is not a usable radius.
    /// </summary>
    public static double StillWaterRadiusM(double localOceanRadiusM, double stillSeaRadiusM)
        => double.IsFinite(localOceanRadiusM) && localOceanRadiusM > 0.0 && double.IsFinite(stillSeaRadiusM) && stillSeaRadiusM > 0.0
            ? stillSeaRadiusM
            : double.NaN;

    public static bool HasOcean(byte situation) => (situation & OceanBit) != 0;

    public static bool HasTerrain(byte situation) => (situation & TerrainBit) != 0;

    public static bool IsOnRails(byte situation) => (situation & OnRailsBit) != 0;

    /// <summary>
    /// Whether a craft is on the ground for the tower's purposes: terrain contact, awake or asleep, or asleep on any
    /// surface (KSA's IsAsleepOnSurface: any contact and on rails). So Landed, Rolling, Bottomed and Dragging count, and
    /// so does Floating; Maneuvering, Freefall and Sailing (awake, no terrain) do not.
    /// </summary>
    public static bool OnGround(byte situation) => HasTerrain(situation) || (IsOnRails(situation) && (situation & (TerrainBit | OceanBit)) != 0);

    /// <summary>
    /// The situation with the ocean bit cleared. A craft asleep with no contact left would be Freefall on rails, which
    /// KSA would fly as an orbit; KSA's own TryToPutOnRails makes a craft at rest with no contact Landed, so that is
    /// what it becomes (Floating goes to Landed). Every other bit stays, and a situation without the ocean bit is
    /// returned as it is.
    /// </summary>
    public static byte WithoutOcean(byte situation)
    {
        if (!HasOcean(situation))
            return situation;
        byte cleared = (byte)(situation & ~OceanBit);
        if (IsOnRails(cleared) && (cleared & (TerrainBit | OceanBit)) == 0)
            return Landed;
        return cleared;
    }

    /// <summary>The margin, m, for a craft moving over the surface at <paramref name="surfaceSpeedMps"/>.</summary>
    public static double MarginM(double surfaceSpeedMps)
        => FixedMarginM + LeadSeconds * (double.IsFinite(surfaceSpeedMps) ? Math.Abs(surfaceSpeedMps) : double.PositiveInfinity);

    /// <summary>
    /// A lower bound on the distance from the body's centre of every point of the craft's body-frame box: centre
    /// <paramref name="boxCentreBody"/> and half extents <paramref name="boxHalfBody"/> about the centre of mass,
    /// turned into the bubble frame by <paramref name="body2Phys"/>, with the centre of mass at
    /// <paramref name="comFromCentre"/> from the body's centre. NaN for an input that is not finite, a centre of mass
    /// at the body's centre, or a negative half extent.
    /// </summary>
    public static double LowestRadiusBound(TowerVec3 comFromCentre, TowerQuat body2Phys, TowerVec3 boxCentreBody, TowerVec3 boxHalfBody)
    {
        if (!Finite(comFromCentre) || !Finite(boxCentreBody) || !Finite(boxHalfBody)
            || !double.IsFinite(body2Phys.X) || !double.IsFinite(body2Phys.Y) || !double.IsFinite(body2Phys.Z) || !double.IsFinite(body2Phys.W))
            return double.NaN;
        if (boxHalfBody.X < 0.0 || boxHalfBody.Y < 0.0 || boxHalfBody.Z < 0.0)
            return double.NaN;
        double r = comFromCentre.Length();
        if (!(r > 0.0))
            return double.NaN;
        // A rotation that is not unit length still turns the axes, but scales them: normalise so the sums stay metres.
        double qn = Math.Sqrt(body2Phys.X * body2Phys.X + body2Phys.Y * body2Phys.Y + body2Phys.Z * body2Phys.Z + body2Phys.W * body2Phys.W);
        if (!(qn > 0.0))
            return double.NaN;
        var q = new TowerQuat(body2Phys.X / qn, body2Phys.Y / qn, body2Phys.Z / qn, body2Phys.W / qn);
        TowerVec3 up = comFromCentre * (1.0 / r);
        // The body axes' radial components.
        double ux = TowerVec3.Dot(up, q.Rotate(new TowerVec3(1.0, 0.0, 0.0)));
        double uy = TowerVec3.Dot(up, q.Rotate(new TowerVec3(0.0, 1.0, 0.0)));
        double uz = TowerVec3.Dot(up, q.Rotate(new TowerVec3(0.0, 0.0, 1.0)));
        double centre = ux * boxCentreBody.X + uy * boxCentreBody.Y + uz * boxCentreBody.Z;
        double spread = Math.Abs(ux) * boxHalfBody.X + Math.Abs(uy) * boxHalfBody.Y + Math.Abs(uz) * boxHalfBody.Z;
        return r + centre - spread;
    }

    /// <summary>
    /// Whether the ocean bit of a craft whose lowest box point is at least <paramref name="lowestRadiusBoundM"/> from
    /// the body's centre is false: the bit is set, the ocean radius is a positive finite number, and the bound less
    /// <paramref name="marginM"/> is above it. False whenever anything is not a finite number, so the stock bit stands.
    /// </summary>
    public static bool OceanBitIsFalse(byte situation, double lowestRadiusBoundM, double oceanRadiusM, double marginM)
    {
        if (!HasOcean(situation))
            return false;
        if (!double.IsFinite(lowestRadiusBoundM) || !double.IsFinite(oceanRadiusM) || !(oceanRadiusM > 0.0)
            || !double.IsFinite(marginM) || marginM < 0.0)
            return false;
        return lowestRadiusBoundM - marginM > oceanRadiusM;
    }

    private static bool Finite(TowerVec3 v) => double.IsFinite(v.X) && double.IsFinite(v.Y) && double.IsFinite(v.Z);
}
