namespace KSAStarbase;

/// <summary>
/// One arm's clamp once the ship is seated: the user's torque command, held constant by trimming it slowly from the
/// measured clamp force.
/// <code>
/// F_cmd ramps 0 -> setpoint over RampS
/// τ_cmd = L (F_cmd + I_F),   I_F' = K_F (F_cmd - F̄_meas),   F̄ filtered at τ_f
/// posed interference δ = τ_cmd / (L k̂) in [0, MaxDeltaM], |δ'| &lt;= MaxDeltaRateMps
/// </code>
/// The arm is posed stalled on the hull at that interference, so the game's contact spring (k ≈ k̂) gives the force.
/// Without a sensor I_F stays 0 (open loop). A reading worth less than a whole one (a blended sliver, share s) moves
/// the filter and the trim by s dt rather than dt, so its larger noise is averaged over as long. Pure.
/// </summary>
internal sealed class ClampLoop
{
    public readonly ClampSpec Spec;
    public double Command, Integral, Delta, Filtered;
    public bool HasMeasurement;

    /// <summary>
    /// The last step's trim was held at an end in the direction it would go: +1 wanting more interference than its caps
    /// allow (the hull farther than the pose's reference), -1 wanting to back off past none (the hull nearer), else 0.
    /// </summary>
    public int Pinned;

    // The largest command since the reset: a ramp up or down runs at the setpoint's (or this) size over RampS.
    private double _peak;

    public ClampLoop(ClampSpec spec) => Spec = spec;

    public void Reset()
    {
        Command = 0.0;
        Integral = 0.0;
        Pinned = 0;
        Delta = 0.0;
        Filtered = 0.0;
        HasMeasurement = false;
        _peak = 0.0;
    }

    /// <summary>The stiffness estimate of one contact for a ship of effective mass <paramref name="effectiveMassKg"/> at the pad, N/m.</summary>
    public double Stiffness(double effectiveMassKg)
    {
        double w = 2.0 * Math.PI * Spec.ContactHz;
        return Math.Max(1.0, effectiveMassKg) * w * w;
    }

    /// <summary>
    /// The solver's effective mass at a contact <paramref name="leverM"/> from the ship's centre of mass, against a
    /// tower that does not move: 1 / (1/m + r²/I) with I the ship's inertia across its axis.
    /// </summary>
    public static double EffectiveMass(double massKg, double inertiaAcross, double leverM)
    {
        if (!(massKg > 0.0))
            return 1.0;
        double inv = 1.0 / massKg + (inertiaAcross > 0.0 ? leverM * leverM / inertiaAcross : 0.0);
        return 1.0 / inv;
    }

    /// <summary>
    /// One frame: <paramref name="setpoint"/> is the clamp the window asks for, N; <paramref name="measured"/> the pad
    /// force the sensor read on this arm, or NaN without a sensor; <paramref name="kHat"/> the stiffness estimate;
    /// <paramref name="share"/> what the reading is worth against a whole one (<see cref="CatchForces.Share"/>).
    /// </summary>
    public void Step(double dt, double setpoint, double measured, double kHat, double share = 1.0)
    {
        if (!(dt > 0.0))
            return;
        setpoint = Math.Clamp(setpoint, 0.0, Spec.MaxN);
        _peak = Math.Max(_peak, setpoint);
        double rate = Math.Max(_peak, 1.0) / Spec.RampS;
        Command += Math.Clamp(setpoint - Command, -rate * dt, rate * dt);

        HasMeasurement = double.IsFinite(measured);
        Pinned = 0;
        if (HasMeasurement)
        {
            double dtm = dt * Math.Clamp(share, 0.0, 1.0);
            Filtered += (1.0 - Math.Exp(-dtm / Spec.FilterS)) * (measured - Filtered);
            double next = Integral + Spec.GainPerS * (Command - Filtered) * dtm;
            // Frozen while the interference is held at a cap in the direction it would push.
            double wanted = (Command + next) / kHat;
            if (wanted > Spec.MaxDeltaM && next > Integral)
                Pinned = 1;
            else if (wanted < 0.0 && next < Integral)
                Pinned = -1;
            else
                Integral = next;
            // The trim never more than doubles the command, and goes to zero with it.
            if (Integral > Command && Command > 0.0)
                Pinned = 1;
            Integral = Math.Clamp(Integral, -Command, Command);
        }
        else
        {
            Integral = 0.0;
            Filtered = Command;
        }
        double target = Math.Clamp((Command + Integral) / kHat, 0.0, Spec.MaxDeltaM);
        double step = Spec.MaxDeltaRateMps * dt;
        Delta = Math.Clamp(Delta + Math.Clamp(target - Delta, -step, step), 0.0, Spec.MaxDeltaM);
    }

    /// <summary>The motor torque the arm holds, N m, at lever <paramref name="leverM"/>; closing is negative.</summary>
    public double Torque(double leverM) => -leverM * (Command + Integral);
}
