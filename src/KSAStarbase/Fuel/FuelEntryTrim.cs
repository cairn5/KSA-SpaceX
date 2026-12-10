using KSA;

namespace KSAStarbase.Fuel;

/// <summary>
/// SET TRIM FOR ENTRY: the one transfer between two of the craft's tanks that puts the centre of mass where the bare
/// body trims at the entry angle of attack (<see cref="FuelTrim.EntryCpX"/>, flaps at rest), so the flaps start the
/// entry at rest with all their reach left both ways: folding the forward pair pitches the nose down, the aft pair up.
///
/// Every pair the page could transfer between (<see cref="FuelFlows.CannotTransfer"/>) is tried. For each, the most it
/// can move (the source's mix, the destination's room) is worked out as a transfer step works it out
/// (<see cref="FuelMath.MixStep"/>), and the amount that lands the CoM on the target is searched for
/// (<see cref="FuelMath.SolveTrimMove"/>) on the vehicle builder's CoM sums of the propellant as it would be, so the
/// tanks' own shapes are in it. The pair that reaches the target with the least moved wins; where none reaches it, the
/// pair that comes closest. Nothing is moved here: the window starts the transfer the plan names.
///
/// Moving only, no dumps: a dump also changes the mass, and with it the entry's range. Main thread, on a click.
/// </summary>
internal static class FuelEntryTrim
{
    /// <summary>A planned trim transfer: from, to, how much, where the CoM lands, its miss from the target, and whether it reaches it.</summary>
    internal sealed record Plan(Tank From, Tank To, double AmountKg, double ComX, double MissM, bool Reached, double TargetX, double ComNowX);

    /// <summary>The CoM within this of the target counts as trimmed, m: about a tenth of a degree of trim on a Starship (5-6 cm per degree).</summary>
    internal const double ToleranceM = 0.005;

    /// <summary>The best single transfer for the target, or null with the reason.</summary>
    internal static Plan? Solve(PartTree parts, Tank[] tanks, ReadOnlySpan<MoleState> states, double targetX, out string why)
    {
        why = "";
        if (!double.IsFinite(targetX))
        {
            why = "No entry centre of pressure yet.";
            return null;
        }
        OffsetMassProperties inert = parts.ComputeInertMassPropertiesAsmb();
        MoleState[] baseStates = states.ToArray();
        double comNow = (inert + PartTree.ComputePropellantMassPropertiesAsmb(parts.SubstanceStores, baseStates)).Offset.X;
        if (Math.Abs(comNow - targetX) <= ToleranceM)
        {
            why = "Already trimmed for entry.";
            return null;
        }

        Plan? best = null;
        var scratch = new MoleState[baseStates.Length];
        foreach (Tank from in tanks)
        {
            foreach (Tank to in tanks)
            {
                if (FuelFlows.CannotTransfer(from, to) != null)
                    continue;
                if (!Pair(from, to, baseStates, out Mole[] src, out Mole[] dst, out double[] fractions, out double[] source, out double[] room))
                    continue;
                double maxKg = FuelMath.MixStep(fractions, source, room, double.PositiveInfinity).Total;
                if (!(maxKg > 1.0))
                    continue;

                double ComAfter(double kg)
                {
                    Array.Copy(baseStates, scratch, baseStates.Length);
                    if (kg > 0.0)
                    {
                        FuelStep step = FuelMath.MixStep(fractions, source, room, kg);
                        for (int i = 0; i < src.Length; i++)
                        {
                            if (step.Moved[i] <= 0.0)
                                continue;
                            scratch[src[i].StatesIdx].Mass = (float)Math.Max(0.0, source[i] - step.Moved[i]);
                            scratch[dst[i].StatesIdx].Mass = (float)(baseStates[dst[i].StatesIdx].Mass + step.Moved[i]);
                        }
                    }
                    return (inert + PartTree.ComputePropellantMassPropertiesAsmb(parts.SubstanceStores, scratch)).Offset.X;
                }

                TrimMoveSolve s = FuelMath.SolveTrimMove(ComAfter, maxKg, targetX, ToleranceM);
                if (!(s.AmountKg > 0.0))
                    continue;
                var plan = new Plan(from, to, s.AmountKg, s.ComX, s.MissM, s.Reached, targetX, comNow);
                if (best == null || Better(plan, best))
                    best = plan;
            }
        }
        if (best == null)
            why = "No transfer between these tanks moves the CoM towards the entry trim.";
        return best;
    }

    // Reaching the target beats not; among those that reach it, the least moved; among those that do not, the closest.
    private static bool Better(Plan a, Plan b)
    {
        if (a.Reached != b.Reached)
            return a.Reached;
        return a.Reached ? a.AmountKg < b.AmountKg : a.MissM < b.MissM;
    }

    // The source's flowing substances and the destination's moles for them, as a transfer step pairs them (FuelFlows.StepTransfer).
    private static bool Pair(Tank from, Tank to, MoleState[] states, out Mole[] src, out Mole[] dst, out double[] fractions, out double[] source, out double[] room)
    {
        var a = new List<Mole>();
        var b = new List<Mole>();
        foreach (Mole mole in from.Moles)
        {
            if (mole.IsSolid || !to.TryGetMole(mole.SubstancePhase.Hash, out Mole dest))
                continue;
            a.Add(mole);
            b.Add(dest);
        }
        src = a.ToArray();
        dst = b.ToArray();
        int n = src.Length;
        fractions = new double[n];
        source = new double[n];
        room = new double[n];
        for (int i = 0; i < n; i++)
        {
            fractions[i] = src[i].MassFraction;
            source[i] = states[src[i].StatesIdx].Mass;
            room[i] = dst[i].GetStoredMass(dst[i].ContainerVolume) - states[dst[i].StatesIdx].Mass;
        }
        return n > 0;
    }
}
