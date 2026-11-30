namespace KSAStarbase;

/// <summary>
/// One catch arm as a torque-driven body about its hinge, in SI with θ the arm's angle (rad):
/// <code>
/// J ω' = τa - b ω     θ' = ω     τa' = (τlim(τc, ω) - τa) / Ta
/// </code>
/// τlim brakes with the full ±τmax (τc ω &lt;= 0) and motors with τmax f(|ω|), f = 1 below half the catch speed and
/// falling linearly to 0 at it. The hard stops at the arm's range are inelastic. <see cref="Step"/> integrates one
/// substep (semi-implicit Euler, the lag exactly). Pure.
/// </summary>
internal sealed class ArmPlant
{
    public readonly ArmDriveSpec Drive;
    public double Theta, Omega, Torque;
    public double ThetaMin, ThetaMax;

    /// <summary>Whether the last step ended on a hard stop.</summary>
    public bool OnStop;

    public ArmPlant(ArmDriveSpec drive, double thetaMin, double thetaMax)
    {
        Drive = drive;
        ThetaMin = thetaMin;
        ThetaMax = thetaMax;
    }

    public double OmegaMax => Drive.CatchRateRad;

    /// <summary>The share of the torque limit the motor may give in the direction of motion at speed |ω|.</summary>
    public static double Taper(double omega, double omegaMax)
    {
        double w = Math.Abs(omega);
        if (w <= omegaMax * 0.5)
            return 1.0;
        return Math.Max(0.0, (omegaMax - w) / (omegaMax * 0.5));
    }

    /// <summary>The torque the motor gives for command <paramref name="commanded"/> at speed <paramref name="omega"/>.</summary>
    public double Limit(double commanded, double omega)
    {
        double max = Drive.Torque;
        if (commanded * omega <= 0.0)
            return Math.Clamp(commanded, -max, max);
        double m = max * Taper(omega, OmegaMax);
        return Math.Clamp(commanded, -m, m);
    }

    public void Reset(double theta, double omega, double torque = 0.0)
    {
        Theta = theta;
        Omega = omega;
        Torque = torque;
        OnStop = false;
    }

    public void Step(double commanded, double h)
    {
        double target = Limit(commanded, Omega);
        Torque += (1.0 - Math.Exp(-h / Drive.LagS)) * (target - Torque);
        Omega += h * (Torque - Drive.Damping * Omega) / Drive.Inertia;
        Theta += h * Omega;
        OnStop = false;
        if (Theta < ThetaMin)
        {
            Theta = ThetaMin;
            if (Omega < 0.0)
                Omega = 0.0;
            OnStop = true;
        }
        else if (Theta > ThetaMax)
        {
            Theta = ThetaMax;
            if (Omega > 0.0)
                Omega = 0.0;
            OnStop = true;
        }
    }
}
