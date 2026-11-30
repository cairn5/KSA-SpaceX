namespace KSAStarbase;

/// <summary>
/// The catch arm's controller: a reference governor that moves a reference (θr, ωr, αr) toward the funnel target
/// within the arm's real speed and acceleration, braking onto a hard floor it never passes, and a PID with
/// feed-forward that makes the <see cref="ArmPlant"/> follow that reference:
/// <code>
/// ωd = clamp(ω* + sign(e) min(4 |e|, sqrt(2 αp |e|)), ±0.85 ωmax),  e = θ* - θr,  αp = 0.95 αb
/// ωd >= ωfloor - sqrt(2 αp (θr - θfloor))
/// |ωr'| &lt;= αb braking (12 deg/s²), &lt;= αmot(ωr) = 0.5 (τmax f(|ωr|) - b |ωr|) / J motoring
/// τc = J αr + b ωr + Kp (θr - θ) + Kd (ωr - ω) + I,   I' = Ki (θr - θ)
/// Kp = J ωn², Kd = 2 ζ J ωn - b, Ki = Kp ωn / 8   (ωn 4, ζ 0.8); |I| &lt;= 0.3 τmax, frozen while saturated
/// </code>
/// The target and the floor are approached on a braking curve at 95 % of the braking (final.md has the gain alone,
/// which overshoots a target closer than its braking distance, and plans the floor at the full braking, which the
/// 0.05 s torque lag then overshoots by about 8 mm). The floor guard is the last resort: full opening torque if the
/// arm could not stop more than 1 cm past the floor at 0.8 τmax / J once the lag has built that torque. The PID feeds
/// back the plant's own exact θ. Pure.
/// </summary>
internal sealed class ArmController
{
    public const double NaturalFrequency = 4.0;
    public const double DampingRatio = 0.8;
    public const double GovernorGain = 4.0;
    public const double SpeedShare = 0.85;
    public const double BrakeAccelDeg = 12.0;

    /// <summary>The share of the braking the governor plans its stops with.</summary>
    public const double PlanShare = 0.95;
    public const double IntegralShare = 0.3;
    public const double GuardShare = 0.8;
    public const double GuardMarginM = 0.01;

    public readonly ArmDriveSpec Drive;
    public readonly double Kp, Kd, Ki;
    private readonly double _guardMarginRad;

    public double ThetaR, OmegaR, AlphaR, Integral;

    /// <summary>Substeps the floor guard has taken over since the last reset of the count, and whether it held the last substep.</summary>
    public int GuardHits;
    public bool GuardActive;

    /// <summary>Whether the last torque command was beyond what the motor gives.</summary>
    public bool Saturated;

    public double LastCommand;

    public ArmController(ArmDriveSpec drive, double leverM, double naturalFrequency = NaturalFrequency, double dampingRatio = DampingRatio)
    {
        Drive = drive;
        Kp = drive.Inertia * naturalFrequency * naturalFrequency;
        Kd = 2.0 * dampingRatio * drive.Inertia * naturalFrequency - drive.Damping;
        Ki = Kp * naturalFrequency / 8.0;
        _guardMarginRad = GuardMarginM / Math.Max(1.0, leverM);
    }

    public static double BrakeAccel => BrakeAccelDeg * TowerKinematics.DegToRad;

    public double SpeedLimit => SpeedShare * Drive.CatchRateRad;

    /// <summary>The governor's motoring acceleration at reference speed ω: half what the tapered motor gives less the loss, so the reference stays feasible.</summary>
    public double MotorAccel(double omega)
        => Math.Max(0.02 * BrakeAccel, 0.5 * (Drive.Torque * ArmPlant.Taper(omega, Drive.CatchRateRad) - Drive.Damping * Math.Abs(omega)) / Drive.Inertia);

    public void Reset(double theta, double omega)
    {
        ThetaR = theta;
        OmegaR = omega;
        AlphaR = 0.0;
        Integral = 0.0;
        GuardActive = false;
        Saturated = false;
    }

    /// <summary>One governor substep of <paramref name="h"/> seconds toward θ* (moving at ω*), above the floor θfloor (moving at ωfloor), inside [θmin, θmax].</summary>
    public void Govern(double h, double thetaStar, double omegaStar, double thetaFloor, double omegaFloor, double thetaMin, double thetaMax)
    {
        double floor = Math.Clamp(thetaFloor, thetaMin, thetaMax);
        thetaStar = Math.Clamp(thetaStar, floor, thetaMax);
        double limit = SpeedLimit;
        double ab = BrakeAccel;
        // The approach to the target, the floor and the open stop is planned at PlanShare of the braking, so the arm
        // has headroom to follow; a target closer than its braking distance is approached on the braking curve, not
        // the gain (which would overshoot from speed).
        double ap = PlanShare * ab;
        double e = thetaStar - ThetaR;
        double toward = Math.Min(GovernorGain * Math.Abs(e), Math.Sqrt(2.0 * ap * Math.Abs(e)));
        double wd = Math.Clamp(omegaStar + Math.Sign(e) * toward, -limit, limit);
        wd = Math.Max(wd, omegaFloor - Math.Sqrt(2.0 * ap * Math.Max(0.0, ThetaR - floor)));
        wd = Math.Min(wd, Math.Sqrt(2.0 * ap * Math.Max(0.0, thetaMax - ThetaR)));
        double delta = wd - OmegaR;
        bool braking = OmegaR != 0.0 && Math.Sign(delta) != Math.Sign(OmegaR);
        double a = braking ? ab : MotorAccel(OmegaR);
        double next = OmegaR + Math.Clamp(delta, -a * h, a * h);
        AlphaR = (next - OmegaR) / h;
        OmegaR = next;
        ThetaR += OmegaR * h;
        if (ThetaR < floor)
        {
            ThetaR = floor;
            if (OmegaR < omegaFloor)
                OmegaR = Math.Min(omegaFloor, limit);
        }
        if (ThetaR > thetaMax)
        {
            ThetaR = thetaMax;
            if (OmegaR > 0.0)
                OmegaR = 0.0;
        }
        if (ThetaR < thetaMin)
        {
            ThetaR = thetaMin;
            if (OmegaR < 0.0)
                OmegaR = 0.0;
        }
    }

    /// <summary>The torque command for the plant's state now, with the floor guard against θfloor moving at ωfloor.</summary>
    public double Command(ArmPlant plant, double h, double thetaFloor, double omegaFloor)
    {
        double e = ThetaR - plant.Theta;
        double tau = Drive.Inertia * AlphaR + Drive.Damping * OmegaR + Kp * e + Kd * (OmegaR - plant.Omega) + Integral;
        Saturated = Math.Abs(plant.Limit(tau, plant.Omega) - tau) > 1e-6 * Drive.Torque;
        if (!(Saturated && Math.Sign(tau) == Math.Sign(e)))
        {
            double cap = IntegralShare * Drive.Torque;
            Integral = Math.Clamp(Integral + Ki * e * h, -cap, cap);
        }

        GuardActive = false;
        double d = plant.Theta - thetaFloor;
        double v = plant.Omega - omegaFloor;
        if (v < 0.0)
        {
            // The opening torque takes the plant's lag to build from where the torque is now: the arm runs on at about
            // its speed for LagS times the torque still to gain (in τmax), then brakes at 0.8 τmax / J.
            double toGain = Math.Clamp(1.0 - plant.Torque / Drive.Torque, 0.0, 2.0);
            double stop = -v * Drive.LagS * toGain + v * v / (2.0 * GuardShare * Drive.Torque / Drive.Inertia);
            if (stop > d + _guardMarginRad)
            {
                tau = Drive.Torque;
                GuardActive = true;
                GuardHits++;
            }
        }
        LastCommand = tau;
        return tau;
    }

    /// <summary>How long the governor takes from (θ, ω) to within <paramref name="nearRad"/> of a still floor θfloor, s (at most <paramref name="horizonS"/>).</summary>
    public double TimeToFloor(double theta, double omega, double thetaFloor, double thetaMin, double thetaMax, double nearRad, double horizonS = 10.0)
    {
        var g = new ArmController(Drive, 1.0) { ThetaR = theta, OmegaR = omega };
        const double h = 0.01;
        double floor = Math.Clamp(thetaFloor, thetaMin, thetaMax);
        for (double t = 0.0; t < horizonS; t += h)
        {
            if (Math.Abs(g.ThetaR - floor) <= nearRad)
                return t;
            g.Govern(h, floor, 0.0, floor, 0.0, thetaMin, thetaMax);
        }
        return horizonS;
    }

    /// <summary>
    /// How long the governor takes from rest at θ to within <paramref name="nearRad"/> of θ*, either way, s (at most
    /// <paramref name="horizonS"/>): <see cref="TimeToFloor"/> governs with the target as its floor, which lifts an arm
    /// below it there at once, so an opening needs the floor at the closed stop instead.
    /// </summary>
    public double TimeToPose(double theta, double thetaStar, double thetaMin, double thetaMax, double nearRad, double horizonS = 10.0)
    {
        var g = new ArmController(Drive, 1.0) { ThetaR = theta };
        const double h = 0.01;
        double star = Math.Clamp(thetaStar, thetaMin, thetaMax);
        for (double t = 0.0; t < horizonS; t += h)
        {
            if (Math.Abs(g.ThetaR - star) <= nearRad)
                return t;
            g.Govern(h, star, 0.0, thetaMin, 0.0, thetaMin, thetaMax);
        }
        return horizonS;
    }
}
