namespace KSAStarbase;

/// <summary>
/// A ship's axis in a tower part's frame (+X up, Y along the arms away from the tower, Z lateral, port +Z):
/// <see cref="C"/> is the catch point on the axis, <see cref="A"/> the unit axis up the ship, <see cref="Pin"/> the unit
/// pin line, <see cref="V"/> the catch point's velocity relative to the tower, and <see cref="Omega"/> the ship's turn
/// rate relative to the tower, rad/s (zero when not measured).
/// </summary>
internal readonly record struct ShipAxis(TowerVec3 C, TowerVec3 A, TowerVec3 Pin, TowerVec3 V, TowerVec3 Omega = default)
{
    /// <summary>The axis point at tower height <paramref name="x"/>.</summary>
    public TowerVec3 At(double x) => A.X > 0.2 ? C + A * ((x - C.X) / A.X) : C;

    /// <summary>
    /// The same axis <paramref name="dt"/> seconds on: the catch point moving with <see cref="V"/>, the axis and the pin
    /// line turning with <see cref="Omega"/> (a hull swinging about a pin on its rail moves its lower part the other way
    /// from the catch point's own motion).
    /// </summary>
    public ShipAxis Advanced(double dt)
    {
        double w = Omega.Length();
        if (!(w * Math.Abs(dt) > 1e-12))
            return this with { C = C + V * dt };
        TowerVec3 k = Omega * (1.0 / w);
        double th = w * dt, c = Math.Cos(th), s = Math.Sin(th);
        TowerVec3 Turn(TowerVec3 v) => v * c + TowerVec3.Cross(k, v) * s + k * (TowerVec3.Dot(k, v) * (1.0 - c));
        return this with { C = C + V * dt, A = Turn(A), Pin = Turn(Pin) };
    }

    /// <summary>The axis' tilt from tower +X, rad.</summary>
    public double Tilt => Math.Acos(Math.Clamp(A.X, -1.0, 1.0));
}

/// <summary>Why an arm's target could not be met: beyond its closing limit, or at its opening limit.</summary>
[Flags]
internal enum ArmReach
{
    None = 0,
    OutOfReach = 1,
    AtOpen = 2,
}

/// <summary>
/// One catch arm's geometry in the tower part frame, from its hinge (which rides the carriage) and the
/// <see cref="CatchArmsSpec"/>. The arm's angle φ is its display angle in radians (0 along +Y, opening positive), its
/// value φ - displayBase in degrees. With Ly and Lz the axis point's offsets from the hinge (Lz toward the arm's
/// side), the distance from the axis to a surface offset a from the hinge line is
/// <c>Ly sin φ - Lz cos φ + a</c>, and the closed-form inverse is <c>φ = atan2(Lz, Ly) + asin((D - a)/ρ)</c>.
/// The pad, a sphere, uses its true centre distance, which grows with an along-arm miss. Pure.
/// </summary>
internal readonly struct ArmFrame
{
    public readonly int Sigma;
    public readonly double HingeY, HingeZ, DatumX;
    public readonly CatchArmsSpec Spec;
    public readonly double DisplayBase, ValueMin, ValueMax;

    public ArmFrame(int sigma, double hingeY, double hingeZ, double datumX, CatchArmsSpec spec, double displayBase, double valueMin, double valueMax)
    {
        Sigma = sigma;
        HingeY = hingeY;
        HingeZ = hingeZ;
        DatumX = datumX;
        Spec = spec;
        DisplayBase = displayBase;
        ValueMin = valueMin;
        ValueMax = valueMax;
    }

    public double PhiMin => (DisplayBase + ValueMin) * TowerKinematics.DegToRad;
    public double PhiMax => (DisplayBase + ValueMax) * TowerKinematics.DegToRad;

    public double PhiOfValue(double value) => (DisplayBase + value) * TowerKinematics.DegToRad;
    public double ValueOfPhi(double phi) => phi / TowerKinematics.DegToRad - DisplayBase;

    public double PadX => DatumX + Spec.PadUpM;
    public double TopX => DatumX + Spec.ArmTopM;
    public double BottomX => DatumX + Spec.ArmBottomM;

    private (double Ly, double Lz) L(TowerVec3 p) => (p.Y - HingeY, Sigma * (p.Z - HingeZ));

    /// <summary>The axis point's offset from the hinge line across the arm, toward the ship (+) at angle φ.</summary>
    public double Qn(double phi, TowerVec3 p)
    {
        (double ly, double lz) = L(p);
        return ly * Math.Sin(phi) - lz * Math.Cos(phi);
    }

    /// <summary>The axis point's distance out along the arm at angle φ.</summary>
    public double Qu(double phi, TowerVec3 p)
    {
        (double ly, double lz) = L(p);
        return ly * Math.Cos(phi) + lz * Math.Sin(phi);
    }

    /// <summary>Horizontal distance from the axis point to the rail's inner face.</summary>
    public double RailDistance(double phi, TowerVec3 p) => Qn(phi, p) + Spec.RailFaceM;

    /// <summary>Horizontal distance from the axis point to the pad sphere's surface.</summary>
    public double PadDistance(double phi, TowerVec3 p)
    {
        double e = Qu(phi, p) - Spec.PadAlongM, n = Qn(phi, p) + Spec.PadOffsetM;
        return Math.Sqrt(e * e + n * n) - Spec.PadRadiusM;
    }

    /// <summary>The pad sphere's centre in the tower frame at angle φ.</summary>
    public TowerVec3 PadCentre(double phi)
    {
        // u along the arm, n across it toward the ship; the pad sits PadOffsetM on the far side: centre = H + s u - a n.
        double c = Math.Cos(phi), s = Math.Sin(phi);
        double y = HingeY + Spec.PadAlongM * c - Spec.PadOffsetM * s;
        double z = HingeZ + Sigma * (Spec.PadAlongM * s + Spec.PadOffsetM * c);
        return new TowerVec3(PadX, y, z);
    }

    /// <summary>The pad sphere's centre's velocity in the tower frame with the arm at φ turning at <paramref name="omega"/> rad/s (the centre's derivative in φ times ω).</summary>
    public TowerVec3 PadVelocity(double phi, double omega)
    {
        double c = Math.Cos(phi), s = Math.Sin(phi);
        double dy = -Spec.PadAlongM * s - Spec.PadOffsetM * c;
        double dz = Sigma * (Spec.PadAlongM * c - Spec.PadOffsetM * s);
        return new TowerVec3(0.0, dy * omega, dz * omega);
    }

    /// <summary>The angle that puts a surface offset <paramref name="a"/> at distance <paramref name="d"/> from the axis point.</summary>
    public double SolveLine(double d, double a, TowerVec3 p, out bool saturated)
    {
        (double ly, double lz) = L(p);
        double rho = Math.Sqrt(ly * ly + lz * lz);
        double s = rho > 1e-9 ? (d - a) / rho : 2.0;
        saturated = Math.Abs(s) > 1.0;
        return Math.Atan2(lz, ly) + Math.Asin(Math.Clamp(s, -1.0, 1.0));
    }

    /// <summary>The angle that puts the pad sphere's surface at distance <paramref name="d"/> from the axis point.</summary>
    public double SolvePad(double d, TowerVec3 p, out bool saturated)
    {
        double phi = SolveLine(d, Spec.PadFaceM, p, out saturated);
        (double ly, double lz) = L(p);
        double rho = Math.Sqrt(ly * ly + lz * lz);
        double beta = Math.Atan2(lz, ly);
        double rr = d + Spec.PadRadiusM;
        for (int i = 0; i < 8; i++)
        {
            double e = Qu(phi, p) - Spec.PadAlongM;
            double across = Math.Sqrt(Math.Max(0.0, rr * rr - e * e)) - Spec.PadOffsetM;
            double s = rho > 1e-9 ? across / rho : 2.0;
            saturated = Math.Abs(s) > 1.0 || rr * rr < e * e;
            phi = beta + Math.Asin(Math.Clamp(s, -1.0, 1.0));
        }
        return phi;
    }

    /// <summary>
    /// The most closed angle at which no arm surface is nearer than <paramref name="d"/> to the hull's axis, for a
    /// hull straight along <paramref name="ship"/>: the most open of the pad (at its height) and the rail line (at the
    /// arm's top and bottom). The distance is divided by the cosine of the axis tilt, so a leaning hull keeps its
    /// clearance. The angle is not clamped to the arm's range: <paramref name="reach"/> says when it is outside.
    /// With <paramref name="padOnHull"/> the pad's surface is put at <paramref name="d"/> from the axis line itself (the
    /// distance <see cref="PadGap"/> measures, see <see cref="PadTarget"/>) rather than at the clearance: for a pad pressed
    /// on her, where a tilt across the pad (a hull rocking on her pin line) would otherwise lift it off her by d (1/cos - 1),
    /// 6 mm at 3 deg, against a pad interference of a tenth of a millimetre.
    /// </summary>
    public double Target(double d, in ShipAxis ship, out ArmReach reach, bool padOnHull = false)
    {
        double cosTilt = Math.Max(0.5, ship.A.X);
        double dh = d / cosTilt;
        bool s1;
        double pad = padOnHull ? PadTarget(d, ship, out s1) : SolvePad(dh, ship.At(PadX), out s1);
        double top = SolveLine(dh, Spec.RailFaceM, ship.At(TopX), out bool s2);
        double bottom = SolveLine(dh, Spec.RailFaceM, ship.At(BottomX), out bool s3);
        double phi = Math.Max(pad, Math.Max(top, bottom));
        reach = ArmReach.None;
        if (phi < PhiMin || s1 || s2 || s3)
            reach |= ArmReach.OutOfReach;
        if (phi > PhiMax)
            reach |= ArmReach.AtOpen;
        return phi;
    }

    /// <summary>
    /// Whether, closing to <paramref name="d"/> off a hull along <paramref name="ship"/> as <see cref="Target"/> does with
    /// its pad on the hull, the rail's face meets her before the pad: the pad is 0.08 m proud of the rail and round, so
    /// for a catch point more than about sqrt(0.08 (2 R + 0.92)) = 0.89 m along the arm from it (the 9 m ship) the rail is
    /// the arm's first surface on her, and the clamp bears through it (arms2, 2026-11-29: 0.88 m along with a 2 deg rock,
    /// the pads read nothing for 560 s and CLAMP never settled).
    /// </summary>
    public bool RailFirst(double d, in ShipAxis ship)
    {
        double dh = d / Math.Max(0.5, ship.A.X);
        double pad = PadTarget(d, ship, out _);
        double rail = Math.Max(SolveLine(dh, Spec.RailFaceM, ship.At(TopX), out _), SolveLine(dh, Spec.RailFaceM, ship.At(BottomX), out _));
        return rail > pad;
    }

    /// <summary>
    /// The arm's gap to a hull of radius <paramref name="r"/> along <paramref name="ship"/> at φ, in the measure
    /// <see cref="Target"/> poses by (its pad on the hull): the nearer of the pad's (<see cref="PadGap"/>) and the rail
    /// face's at the arm's top and bottom (times the cosine of her tilt, as Target divides by it). Where the rail meets
    /// her first (<see cref="RailFirst"/>) a touch is the rail's, and the pad's gap would put the hull that much too far.
    /// </summary>
    public double FaceGap(double phi, in ShipAxis ship, double r)
    {
        double cosTilt = Math.Max(0.5, ship.A.X);
        double rail = Math.Min(RailDistance(phi, ship.At(TopX)), RailDistance(phi, ship.At(BottomX))) * cosTilt - r;
        return Math.Min(PadGap(phi, ship, r), rail);
    }

    /// <summary>
    /// The angle that puts the pad sphere's surface at distance <paramref name="d"/> from the axis line itself, as
    /// <see cref="PadGap"/> measures it. The pad's centre and the axis point at its height are level, so the centre's
    /// horizontal offset h from the axis has a 3D distance from the line of |h| sqrt(1 - (A . ĥ)²): the tilt counts only
    /// as far as it leans toward the pad (all of it for a lean toward the pad, as the clearance takes it, none across it).
    /// ĥ turns with the arm, so a few rounds settle it.
    /// </summary>
    public double PadTarget(double d, in ShipAxis ship, out bool saturated)
    {
        TowerVec3 p = ship.At(PadX);
        double centre = d + Spec.PadRadiusM;
        double phi = SolvePad(d, p, out saturated);
        for (int k = 0; k < 3; k++)
        {
            TowerVec3 h = PadCentre(phi) - p;
            double hl = Math.Sqrt(h.Y * h.Y + h.Z * h.Z);
            double toward = hl > 1e-9 ? (ship.A.Y * h.Y + ship.A.Z * h.Z) / hl : 0.0;
            double across = Math.Sqrt(Math.Max(0.25, 1.0 - toward * toward));
            phi = SolvePad(centre / across - Spec.PadRadiusM, p, out saturated);
        }
        return phi;
    }

    /// <summary>The true gap between the pad and a hull of radius <paramref name="r"/> along <paramref name="ship"/>: the pad centre's 3D distance from the axis line.</summary>
    public double PadGap(double phi, in ShipAxis ship, double r)
    {
        TowerVec3 c = PadCentre(phi);
        TowerVec3 rel = c - ship.C;
        TowerVec3 perp = rel - ship.A * TowerVec3.Dot(rel, ship.A);
        return perp.Length() - Spec.PadRadiusM - r;
    }

    /// <summary>The rail's inner face distance from the axis at the datum, less the hull radius: the rail's gap.</summary>
    public double RailGap(double phi, in ShipAxis ship, double r) => RailDistance(phi, ship.At(DatumX)) - r;

    /// <summary>The point of the arm's inner face <paramref name="along"/> out from the hinge and <paramref name="offset"/> from the hinge line (on the far side from the ship), at angle φ, at the datum's height.</summary>
    public TowerVec3 FacePoint(double phi, double along, double offset)
    {
        double c = Math.Cos(phi), s = Math.Sin(phi);
        return new TowerVec3(DatumX, HingeY + along * c - offset * s, HingeZ + Sigma * (along * s + offset * c));
    }

    /// <summary>
    /// How far past this arm's rail face (toward the arm, away from the ship) the ship's pin centre on this side reaches
    /// with the arm at φ, m: positive while the pin is over the rail. The pin's reach out from the axis (at the datum)
    /// across the arm is its reach turned by the pin line's angle to the arm's normal in the horizontal; the rail face is
    /// <see cref="RailDistance"/> from the same point. It holds whatever the pair's swing and the ship's roll: the pin
    /// line's angle to the arm's normal is what takes a pin off its rail (the rail runs along the arm).
    /// </summary>
    public double PinPastFace(double phi, in ShipAxis ship, CatchPointSpec p)
    {
        TowerVec3 n = Inward(phi);
        double py = ship.Pin.Y, pz = ship.Pin.Z, lp = Math.Sqrt(py * py + pz * pz);
        double cos = lp > 1e-9 ? Math.Abs(n.Y * py + n.Z * pz) / lp : 0.0;
        return p.PinCentreOut * cos - RailDistance(phi, ship.At(DatumX));
    }

    /// <summary>The ship's pin line's angle in the horizontal to this arm's normal at φ, folded to [0, 90] deg: the roll that turns her pin's reach across this arm's rail (<see cref="PinPastFace"/>'s angle).</summary>
    public double RollToDeg(double phi, in ShipAxis ship)
    {
        TowerVec3 n = Inward(phi);
        double py = ship.Pin.Y, pz = ship.Pin.Z, lp = Math.Sqrt(py * py + pz * pz);
        double cos = lp > 1e-9 ? Math.Abs(n.Y * py + n.Z * pz) / lp : 1.0;
        return Math.Acos(Math.Clamp(cos, 0.0, 1.0)) / TowerKinematics.DegToRad;
    }

    /// <summary>
    /// The roll to this arm (<see cref="RollToDeg"/>) past which the ship's pin on this side leaves the rail with the arm
    /// at φ, deg: the angle whose cosine brings her pin's reach (<see cref="CatchPointSpec.PinCentreOut"/>) in to the rail's
    /// face where it stands from her axis at the datum (<see cref="RailDistance"/>) plus <paramref name="overlap"/>, the
    /// measure of <see cref="PinPastFace"/>. Whether the pad or the rail line sets the arm's floor, the face is where the
    /// arm is. NaN when the face is past her pin's reach even unrolled: no roll then puts the pin on the rail, and it is a
    /// matter of reach, not of roll.
    /// </summary>
    public double PinRollLimitDeg(double phi, in ShipAxis ship, CatchPointSpec p, double overlap)
    {
        double s = (RailDistance(phi, ship.At(DatumX)) + overlap) / p.PinCentreOut;
        return s > 1.0 ? double.NaN : Math.Acos(Math.Max(-1.0, s)) / TowerKinematics.DegToRad;
    }

    /// <summary>The unit across the arm toward the ship at angle φ, in the tower's horizontal (Y, Z).</summary>
    public TowerVec3 Inward(double phi) => new(0.0, Math.Sin(phi), -Sigma * Math.Cos(phi));
}

/// <summary>The arms' closing funnel and the catch's pin geometry. Pure.</summary>
internal static class CatchGeometry
{
    /// <summary>
    /// The target distance from the ship axis to each arm's pad face for the catch point <paramref name="dz"/> above the
    /// datum: R + s with s = g + k (dz - g) on the closing line of slope k (the user's first line was y = x, k = 1), the
    /// gap g at the floor, a tangent parabola b long between, capped at the standoff. The line's corner stays at dz = g
    /// whatever the slope, so the floor is reached at g - b/2 (<see cref="FloorDz"/>) and only the line's top moves.
    /// </summary>
    public static double Funnel(double dz, double r, double g, double b, double standoff, double slope = 1.0)
    {
        double s;
        if (dz >= g + b / 2.0)
            s = g + slope * (dz - g);
        else if (dz <= g - b / 2.0)
            s = g;
        else
        {
            double x = dz - (g - b / 2.0);
            s = g + slope * x * x / (2.0 * b);
        }
        return Math.Min(standoff, r + s);
    }

    /// <summary>The catch point height at which the funnel reaches the floor.</summary>
    public static double FloorDz(double g, double b) => g - b / 2.0;

    /// <summary>The two pin sphere centres: the catch point, up the axis by the offset and the sphere, out each side along the pin line, and off it along A x Pin.</summary>
    public static (TowerVec3 First, TowerVec3 Second) PinCentres(in ShipAxis ship, CatchPointSpec p)
    {
        TowerVec3 q = TowerVec3.Cross(ship.A, ship.Pin);
        TowerVec3 mid = ship.C + ship.A * (p.OffsetBelowPinsM + p.PinSphereR) + q * p.PinCentreZ;
        TowerVec3 out_ = ship.Pin * p.PinCentreOut;
        return (mid + out_, mid - out_);
    }

    /// <summary>
    /// The pose the ship settles to once seated: its axis vertical, the pins on the datum. The axis stays where the
    /// pins' midpoint puts it, so an arm that leaves room for this pose leaves room for the swing when one pin lands
    /// first.
    /// </summary>
    public static ShipAxis SeatedPose(in ShipAxis ship, CatchPointSpec p, double datumX)
    {
        (TowerVec3 a, TowerVec3 b) = PinCentres(ship, p);
        TowerVec3 mid = (a + b) * 0.5;
        TowerVec3 pinH = new TowerVec3(0.0, ship.Pin.Y, ship.Pin.Z);
        double len = pinH.Length();
        pinH = len > 1e-9 ? pinH * (1.0 / len) : new TowerVec3(0, 0, 1);
        var up = new TowerVec3(1, 0, 0);
        TowerVec3 q = TowerVec3.Cross(up, pinH);
        TowerVec3 axisAtMid = mid - q * p.PinCentreZ;
        double cx = datumX - p.OffsetBelowPinsM;
        return new ShipAxis(new TowerVec3(cx, axisAtMid.Y, axisAtMid.Z), up, pinH, ship.V, default);
    }

    /// <summary>The pin line's angle from the tower's Z in the horizontal, folded to [0, 90] deg.</summary>
    public static double RollDeg(in ShipAxis ship)
    {
        double a = Math.Atan2(Math.Abs(ship.Pin.Y), Math.Abs(ship.Pin.Z)) / TowerKinematics.DegToRad;
        return a;
    }

    /// <summary>
    /// The roll error: the pin line's angle in the horizontal from the arms' normal (the line across the two arms at
    /// <paramref name="phiPort"/> and <paramref name="phiStbd"/>, the mean of their inward normals), folded to [0, 90] deg.
    /// With the pair swung toward an off-axis ship the rails turn with it, so a ship whose pin line lies along the tower's
    /// Z is that much rolled to them; with the arms at rest it is <see cref="RollDeg(in ShipAxis)"/>.
    /// </summary>
    public static double RollDeg(in ShipAxis ship, in ArmFrame port, double phiPort, in ArmFrame stbd, double phiStbd)
    {
        // Across the pair from port to starboard: the port arm's inward normal and the reverse of the starboard's.
        TowerVec3 n = port.Inward(phiPort) - stbd.Inward(phiStbd);
        double ny = n.Y, nz = n.Z, len = Math.Sqrt(ny * ny + nz * nz);
        double py = ship.Pin.Y, pz = ship.Pin.Z, lp = Math.Sqrt(py * py + pz * pz);
        if (!(len > 1e-9) || !(lp > 1e-9))
            return RollDeg(ship);
        double cos = Math.Abs(ny * py + nz * pz) / (len * lp);
        return Math.Acos(Math.Clamp(cos, 0.0, 1.0)) / TowerKinematics.DegToRad;
    }

    /// <summary>
    /// The pair's gap (the pair rule, 2026-11-29: the arms rotate together, so each may close past rest for a swing, but
    /// the two never meet): the least distance of either arm's inner face (its rail face at the rail's root and tip, its
    /// pad's innermost point at the pad) in front of the other arm's rail face line, m; it goes negative once a face is
    /// past the other's. The faces are straight lines along the arms, so the root, the tip and the pad bound the whole
    /// rail. It grows as either arm opens.
    /// </summary>
    public static double PairGap(in ArmFrame port, double phiPort, in ArmFrame stbd, double phiStbd)
        => Math.Min(InFront(port, phiPort, stbd, phiStbd), InFront(stbd, phiStbd, port, phiPort));

    private static double InFront(in ArmFrame f, double phi, in ArmFrame o, double phiO)
    {
        CatchArmsSpec s = f.Spec;
        double g = o.RailDistance(phiO, f.FacePoint(phi, s.RailRootAlongM, s.RailFaceM));
        g = Math.Min(g, o.RailDistance(phiO, f.FacePoint(phi, s.RailTipAlongM, s.RailFaceM)));
        return Math.Min(g, o.RailDistance(phiO, f.FacePoint(phi, s.PadAlongM, s.PadFaceM)));
    }

    /// <summary>
    /// The most closed angle of arm <paramref name="f"/> (within its range) that keeps the pair's gap
    /// (<see cref="PairGap"/>) at <see cref="CatchArmsSpec.PairClearM"/> or more with the other arm <paramref name="o"/> at
    /// <paramref name="phiO"/>: its own closing limit while the other is open, more open as the other closes in. With the
    /// rule off (a clearance of 0 or less), the arm's own limit.
    /// </summary>
    public static double PairMin(ArmFrame f, ArmFrame o, double phiO, bool fIsPort)
    {
        double clear = f.Spec.PairClearM;
        double lo = f.PhiMin, hi = f.PhiMax;
        if (!(clear > 0.0) || !double.IsFinite(phiO))
            return lo;
        if (Gap(f, o, lo, phiO, fIsPort) >= clear)
            return lo;
        if (Gap(f, o, hi, phiO, fIsPort) < clear)
            return hi;
        for (int k = 0; k < 40; k++)
        {
            double m = 0.5 * (lo + hi);
            if (Gap(f, o, m, phiO, fIsPort) >= clear)
                hi = m;
            else
                lo = m;
        }
        return hi;
    }

    private static double Gap(in ArmFrame f, in ArmFrame o, double phi, double phiO, bool fIsPort)
        => fIsPort ? PairGap(f, phi, o, phiO) : PairGap(o, phiO, f, phi);

    /// <summary>The pin line's tilt from the horizontal, deg.</summary>
    public static double PinTiltDeg(in ShipAxis ship) => Math.Asin(Math.Min(1.0, Math.Abs(ship.Pin.X))) / TowerKinematics.DegToRad;

    /// <summary>The axis' tilt from tower +X, deg.</summary>
    public static double AxisTiltDeg(in ShipAxis ship) => ship.Tilt / TowerKinematics.DegToRad;

    /// <summary>The lowest point of the lower pin above the datum.</summary>
    public static double PinHeight(in ShipAxis ship, CatchPointSpec p, double datumX)
    {
        (TowerVec3 a, TowerVec3 b) = PinCentres(ship, p);
        return Math.Min(a.X, b.X) - p.PinSphereR - datumX;
    }

    /// <summary>Each pin's lowest point above the datum, the first pin then the second.</summary>
    public static (double First, double Second) PinHeights(in ShipAxis ship, CatchPointSpec p, double datumX)
    {
        (TowerVec3 a, TowerVec3 b) = PinCentres(ship, p);
        return (a.X - p.PinSphereR - datumX, b.X - p.PinSphereR - datumX);
    }
}

/// <summary>Velocities between two bodies measured in a frame that does not turn with the ground. Pure.</summary>
internal static class CatchKinematics
{
    /// <summary>
    /// The velocity of a point of the ship relative to the tower, as the tower's own (turning) frame sees it, in the
    /// measuring frame's axes: the point's velocity, <paramref name="shipComVelocity"/> plus
    /// <paramref name="shipOmega"/> × <paramref name="pointFromShipCom"/>, less the velocity of the tower-fixed point
    /// where it is, <paramref name="towerComVelocity"/> plus <paramref name="towerOmega"/> ×
    /// <paramref name="pointFromTowerCom"/>. KSA's CCE frame does not turn with the body, so a tower on the ground turns
    /// at the body's rate: leaving the last term out reads a ship at rest on the rails as moving by the body's turn times
    /// its height over the tower's centre of mass (about 6.6e-5 /s per m at 26 deg latitude).
    /// </summary>
    public static TowerVec3 RelativeVelocity(TowerVec3 shipComVelocity, TowerVec3 shipOmega, TowerVec3 pointFromShipCom,
        TowerVec3 towerComVelocity, TowerVec3 towerOmega, TowerVec3 pointFromTowerCom)
        => shipComVelocity + TowerVec3.Cross(shipOmega, pointFromShipCom) - towerComVelocity - TowerVec3.Cross(towerOmega, pointFromTowerCom);
}
