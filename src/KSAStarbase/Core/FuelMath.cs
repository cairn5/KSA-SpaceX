namespace KSAStarbase;

/// <summary>What held a transfer step back: nothing, the source running out of a substance, or the destination full of one.</summary>
internal enum FuelLimit
{
    None,
    SourceEmpty,
    DestinationFull,
}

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

    private static double Share(double fraction, double sum)
        => fraction > 0.0 && double.IsFinite(fraction) ? fraction / sum : 0.0;
}
