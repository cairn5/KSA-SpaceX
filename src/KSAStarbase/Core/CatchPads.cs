namespace KSAStarbase;

/// <summary>One arm's pad against the hull in a frame: the gap, the push, where and which way it acts.</summary>
internal struct PadSide
{
    /// <summary>The pad sphere's surface to the hull, m (<see cref="ArmFrame.PadGap"/>); negative would be the collider in the hull.</summary>
    public double GapM;

    /// <summary>The pad and the hull closing, m/s (+ toward each other).</summary>
    public double U;

    /// <summary>The push on the ship, N, never below zero.</summary>
    public double Fn;

    /// <summary>The push's direction on the ship, tower frame: straight across the arms (tower Z), away from the pad's arm.</summary>
    public TowerVec3 Dir;

    /// <summary>Where it acts: the hull's surface at the pad's height on the pad's side, straight across the arms from her axis, tower frame.</summary>
    public TowerVec3 At;

    /// <summary>The whole force on the ship, tower frame.</summary>
    public readonly TowerVec3 Force => Dir * Fn;
}

/// <summary>
/// The pads' spring, pure (<see cref="PadSpringSpec"/>): the touch of the snug as a force on the ship, as the strips' is.
/// Each pad pushes the hull straight across the arms (tower Z, through her axis), k (range - gap) plus c times the closing speed (the damper ramped in over
/// <see cref="RampM"/>, so the first touch is no force step), never pulling, capped, times the catch's
/// <see cref="Share"/> (0 outside the snug, fading out after SEATED). Worked out once a tower tick from the ship as measured
/// and the arms where they are posed, and held over the next frame by the game side with the strips' push
/// (<see cref="StripForcePatch"/>). No vertical part: the pads never carry weight or slow the pins onto the strips. Nothing
/// along the arms: the arms close at an angle to each other, so pads pushing along their own normals (or a sphere's)
/// would add up to a steady push along the arms on a centred ship (1.6 kN at the snug gap, 0.3 m of drift in 7 s of a
/// hover). Through her axis and with no friction, so nothing turns the ship about her axis (the roll the pins need).
/// </summary>
internal sealed class CatchPads
{
    /// <summary>The damper comes in over the first this much of the spring's travel, m.</summary>
    public const double RampM = 0.03;

    public readonly PadSpringSpec Spec;
    public readonly PadSide[] Sides = new PadSide[2];

    /// <summary>The spring's share now, 0 to 1 (the catch sets it).</summary>
    public double Share;

    public CatchPads(PadSpringSpec spec)
    {
        Spec = spec;
    }

    /// <summary>One pad's push for a gap of <paramref name="gap"/> (m) closing at <paramref name="u"/> (m/s), at <paramref name="share"/>: zero beyond the range or with the spring off.</summary>
    public static double Normal(PadSpringSpec s, double gap, double u, double share)
    {
        if (!s.Enabled || !(share > 0.0))
            return 0.0;
        double x = s.RangeM - gap;
        if (!(x > 0.0))
            return 0.0;
        double r = Math.Min(1.0, x / RampM);
        return Math.Clamp(s.Stiffness * x + r * s.Damping * u, 0.0, s.CapN) * Math.Min(1.0, share);
    }

    /// <summary>Either pad pushes.</summary>
    public bool Bearing => Sides[0].Fn > 0.0 || Sides[1].Fn > 0.0;

    /// <summary>Both pads push.</summary>
    public bool BothBearing => Sides[0].Fn > 0.0 && Sides[1].Fn > 0.0;

    /// <summary>The total push on the ship, tower frame, N.</summary>
    public TowerVec3 Total => Sides[0].Force + Sides[1].Force;

    /// <summary>No ship, or the spring not in play: no push (the gaps are kept for the readouts).</summary>
    public void Off()
    {
        Share = 0.0;
        for (int i = 0; i < 2; i++)
        {
            Sides[i].Fn = 0.0;
            Sides[i].U = 0.0;
        }
    }

    /// <summary>
    /// The pads for the measured ship <paramref name="ax"/> (a hull of <paramref name="p"/>'s radius), the arms posed at
    /// <paramref name="phiPort"/> and <paramref name="phiStbd"/> turning at <paramref name="omegaPort"/> and
    /// <paramref name="omegaStbd"/> rad/s, at <paramref name="share"/> of the spring.
    /// </summary>
    public void Step(in ShipAxis ax, CatchPointSpec p, in ArmFrame port, double phiPort, double omegaPort, in ArmFrame stbd, double phiStbd,
        double omegaStbd, double share)
    {
        Share = Math.Clamp(share, 0.0, 1.0);
        double r = p.BodyRadiusM;
        for (int i = 0; i < 2; i++)
        {
            ref PadSide s = ref Sides[i];
            ArmFrame f = i == 0 ? port : stbd;
            double phi = i == 0 ? phiPort : phiStbd, omega = i == 0 ? omegaPort : omegaStbd;
            TowerVec3 c = f.PadCentre(phi);
            TowerVec3 rel = c - ax.C;
            double along = TowerVec3.Dot(rel, ax.A);
            TowerVec3 foot = ax.C + ax.A * along;
            TowerVec3 perp = c - foot;
            double len = perp.Length();
            s.GapM = len - f.Spec.PadRadiusM - r;
            s.Fn = 0.0;
            s.U = 0.0;
            // Port (sigma +1) is the +Z side: its pad pushes her toward -Z, starboard's toward +Z.
            s.Dir = new TowerVec3(0.0, 0.0, -f.Sigma);
            s.At = foot - s.Dir * r;
            // Only where the hull is (a pad past its base or its tip touches nothing), and a pad on its own side of her.
            if (along < -p.HullBelowM || along > p.HullAboveM || f.Sigma * (c.Z - foot.Z) <= 0.0)
                continue;
            TowerVec3 vHull = ax.V + TowerVec3.Cross(ax.Omega, s.At - ax.C);
            s.U = -TowerVec3.Dot(vHull - f.PadVelocity(phi, omega), s.Dir);
            s.Fn = Normal(Spec, s.GapM, s.U, Share);
        }
    }
}
