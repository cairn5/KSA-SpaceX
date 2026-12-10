namespace KSAStarbase;

/// <summary>What held a transfer step back: nothing, the source running out of a substance, or the destination full of one.</summary>
internal enum FuelLimit
{
    None,
    SourceEmpty,
    DestinationFull,
}

/// <summary>The amount a trim move takes, where the CoM lands, how far that is from the target, and whether it is within the tolerance.</summary>
internal readonly record struct TrimMoveSolve(double AmountKg, double ComX, double MissM, bool Reached);

/// <summary>One transfer step: the mass moved per substance, its total, and what held it back (with the substance's index).</summary>
internal readonly record struct FuelStep(double[] Moved, double Total, FuelLimit Limit, int LimitIndex);

/// <summary>
/// The pure sums of the fuel page (Fuel/, game side). Masses in kg, one entry per substance (a tank's moles in order).
///
/// A transfer moves a tank's substances together in its mix ratio: a methalox transfer moves CH4 and LOX in the
/// proportion of the tank's mass fractions. When one substance runs short (the source has too little, or the
/// destination too little room for it), the whole step is scaled down with it, so the ratio holds and nothing is
/// moved alone.
///
/// A dump takes from every substance of a tank in proportion to what it holds, so the tank keeps the ratio it has,
/// and it stops at the reserve: the tank's total never goes under it.
/// </summary>
internal static class FuelMath
{
    /// <summary>
    /// One step of a transfer of <paramref name="want"/> kg in total. <paramref name="fractions"/> is the mix ratio
    /// (mass fractions, any scale; a substance at 0 or below is not moved), <paramref name="source"/> what the source
    /// holds of each, <paramref name="room"/> the room the destination has for each.
    /// </summary>
    public static FuelStep MixStep(ReadOnlySpan<double> fractions, ReadOnlySpan<double> source, ReadOnlySpan<double> room, double want)
    {
        int n = fractions.Length;
        if (source.Length != n || room.Length != n)
            throw new ArgumentException("fractions, source and room must be the same length");
        var moved = new double[n];
        double sum = 0.0;
        for (int i = 0; i < n; i++)
        {
            if (fractions[i] > 0.0 && double.IsFinite(fractions[i]))
                sum += fractions[i];
        }
        if (!(sum > 0.0) || !(want > 0.0))
            return new FuelStep(moved, 0.0, FuelLimit.None, -1);

        double total = want;
        FuelLimit limit = FuelLimit.None;
        int limitIndex = -1;
        for (int i = 0; i < n; i++)
        {
            double share = Share(fractions[i], sum);
            if (share <= 0.0)
                continue;
            double have = Math.Max(0.0, source[i]), space = Math.Max(0.0, room[i]);
            double cap = Math.Min(have, space) / share;
            if (cap < total)
            {
                total = cap;
                limit = have <= space ? FuelLimit.SourceEmpty : FuelLimit.DestinationFull;
                limitIndex = i;
            }
        }
        if (!(total > 0.0))
            return new FuelStep(moved, 0.0, limit, limitIndex);
        double sumMoved = 0.0;
        for (int i = 0; i < n; i++)
        {
            double share = Share(fractions[i], sum);
            if (share <= 0.0)
                continue;
            // The cap above makes this within both bounds; the Min only guards the last bit of rounding.
            moved[i] = Math.Min(total * share, Math.Min(Math.Max(0.0, source[i]), Math.Max(0.0, room[i])));
            sumMoved += moved[i];
        }
        return new FuelStep(moved, sumMoved, limit, limitIndex);
    }

    /// <summary>
    /// One step of a dump of up to <paramref name="want"/> kg from a tank holding <paramref name="held"/>: the mass
    /// taken from each substance, in proportion to what it holds, never past <paramref name="reserveKg"/> in total.
    /// </summary>
    public static double[] DumpStep(ReadOnlySpan<double> held, double reserveKg, double want)
    {
        var removed = new double[held.Length];
        double total = Total(held);
        double take = Math.Min(want, total - Math.Max(0.0, reserveKg));
        if (!(take > 0.0) || !(total > 0.0))
            return removed;
        double k = take / total;
        for (int i = 0; i < held.Length; i++)
            removed[i] = Math.Max(0.0, held[i]) * k;
        return removed;
    }

    /// <summary>What a tank holding <paramref name="held"/> holds once dumped down to <paramref name="reserveKg"/> (unchanged when it holds less).</summary>
    public static double[] AfterDump(ReadOnlySpan<double> held, double reserveKg)
    {
        double[] removed = DumpStep(held, reserveKg, double.PositiveInfinity);
        var after = new double[held.Length];
        for (int i = 0; i < held.Length; i++)
            after[i] = Math.Max(0.0, held[i]) - removed[i];
        return after;
    }

    /// <summary>The sum of the positive entries.</summary>
    public static double Total(ReadOnlySpan<double> masses)
    {
        double total = 0.0;
        foreach (double m in masses)
        {
            if (m > 0.0)
                total += m;
        }
        return total;
    }

    /// <summary>How far the centre of mass has to move for the craft to trim at a centre of pressure: CP − CoM along the long axis, + towards the nose.</summary>
    public static double TrimMove(double cpX, double comX) => cpX - comX;

    /// <summary>
    /// The amount to move for the centre of mass to land on <paramref name="targetX"/>: <paramref name="comXAfter"/>
    /// gives the CoM's X after moving that many kg (0 is now), <paramref name="maxKg"/> the most that can move. The
    /// range is sampled first and the first crossing of the target is closed in on by bisection, so a CoM that does not
    /// move evenly with the amount (tanks of changing shape) is still found at the least amount that reaches it. Where
    /// none reaches it, the sampled amount that comes closest (nothing, if moving only makes it worse).
    /// </summary>
    public static TrimMoveSolve SolveTrimMove(Func<double, double> comXAfter, double maxKg, double targetX, double toleranceM = 0.005)
    {
        double now = comXAfter(0.0);
        if (!(maxKg > 0.0) || !double.IsFinite(now) || !double.IsFinite(targetX))
            return new TrimMoveSolve(0.0, now, Math.Abs(now - targetX), Math.Abs(now - targetX) <= toleranceM);
        if (Math.Abs(now - targetX) <= toleranceM)
            return new TrimMoveSolve(0.0, now, Math.Abs(now - targetX), true);
        const int samples = 24;
        double bestKg = 0.0, bestX = now, bestMiss = Math.Abs(now - targetX);
        double prevKg = 0.0, prevErr = now - targetX;
        for (int i = 1; i <= samples; i++)
        {
            double kg = maxKg * i / samples;
            double x = comXAfter(kg);
            if (!double.IsFinite(x))
                continue;
            double err = x - targetX;
            if (Math.Abs(err) < bestMiss)
            {
                bestKg = kg;
                bestX = x;
                bestMiss = Math.Abs(err);
            }
            if (Math.Sign(err) != Math.Sign(prevErr) || Math.Abs(err) <= toleranceM)
            {
                // Bisect the first crossing for the least amount that reaches the target.
                double lo = prevKg, hi = kg, loErr = prevErr;
                for (int k = 0; k < 60 && hi - lo > 1e-3; k++)
                {
                    double mid = 0.5 * (lo + hi);
                    double e = comXAfter(mid) - targetX;
                    if (Math.Sign(e) == Math.Sign(loErr) && Math.Abs(e) > toleranceM)
                    {
                        lo = mid;
                        loErr = e;
                    }
                    else
                        hi = mid;
                }
                double xs = comXAfter(hi);
                return new TrimMoveSolve(hi, xs, Math.Abs(xs - targetX), Math.Abs(xs - targetX) <= toleranceM);
            }
            prevKg = kg;
            prevErr = err;
        }
        return new TrimMoveSolve(bestKg, bestX, bestMiss, false);
    }

    private static double Share(double fraction, double sum)
        => fraction > 0.0 && double.IsFinite(fraction) ? fraction / sum : 0.0;
}
