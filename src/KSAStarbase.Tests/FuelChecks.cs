using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

/// <summary>
/// The fuel page's sums (FuelMath): a transfer moves a bipropellant together in its mix ratio and stops whole when
/// one substance runs short; a dump keeps the tank's ratio and never goes under the reserve.
/// </summary>
internal static class FuelChecks
{
    // Methalox at 3.6:1 by mass, LOX first.
    private static readonly double[] Mix = [3.6 / 4.6, 1.0 / 4.6];

    public static void Run()
    {
        Transfer();
        Dump();
        TrimMove();
    }

    private static void Transfer()
    {
        FuelStep s = FuelMath.MixStep(Mix, [100_000, 30_000], [1e9, 1e9], 4600);
        Check("transfer moves the asked total", Near(s.Total, 4600, 1e-6), $"{s.Total}");
        Check("transfer keeps the mix ratio", Near(s.Moved[0] / s.Moved[1], 3.6, 1e-9), $"{s.Moved[0]} / {s.Moved[1]}");
        Check("transfer unlimited says so", s.Limit == FuelLimit.None);

        // 1000 kg of CH4 left: at 3.6:1 that carries 3600 kg of LOX, 4600 in all, and no more.
        s = FuelMath.MixStep(Mix, [100_000, 1000], [1e9, 1e9], 10_000);
        Check("short source scales the whole step", Near(s.Total, 4600, 1e-6) && Near(s.Moved[1], 1000, 1e-6), $"{s.Total}, CH4 {s.Moved[1]}");
        Check("short source names the substance", s.Limit == FuelLimit.SourceEmpty && s.LimitIndex == 1, $"{s.Limit} {s.LimitIndex}");

        // Room for 360 kg of LOX only.
        s = FuelMath.MixStep(Mix, [100_000, 30_000], [360, 1e9], 10_000);
        Check("full destination scales the whole step", Near(s.Moved[0], 360, 1e-6) && Near(s.Moved[1], 100, 1e-6), $"{s.Moved[0]}, {s.Moved[1]}");
        Check("full destination names the substance", s.Limit == FuelLimit.DestinationFull && s.LimitIndex == 0, $"{s.Limit} {s.LimitIndex}");

        s = FuelMath.MixStep(Mix, [0, 30_000], [1e9, 1e9], 1000);
        Check("an empty substance stops the transfer", s.Total == 0 && s.Limit == FuelLimit.SourceEmpty);

        s = FuelMath.MixStep([1.0, 0.0], [500, 500], [1e9, 1e9], 1000);
        Check("a substance outside the mix does not move", Near(s.Moved[0], 500, 1e-9) && s.Moved[1] == 0);

        s = FuelMath.MixStep(Mix, [100, 100], [100, 100], 0);
        Check("nothing asked, nothing moved", s.Total == 0 && s.Limit == FuelLimit.None);
    }

    private static void Dump()
    {
        double[] held = [36_000, 10_000];
        double[] r = FuelMath.DumpStep(held, 20_000, 4600);
        Check("dump takes the rate", Near(r[0] + r[1], 4600, 1e-6));
        Check("dump keeps the tank's ratio", Near(r[0] / r[1], 3.6, 1e-9));

        r = FuelMath.DumpStep(held, 20_000, 1e9);
        Check("dump stops at the reserve", Near(held[0] + held[1] - r[0] - r[1], 20_000, 1e-6));

        r = FuelMath.DumpStep(held, 50_000, 1000);
        Check("a tank under its reserve is not dumped", r[0] == 0 && r[1] == 0);

        double[] after = FuelMath.AfterDump(held, 9200);
        Check("after a dump: the reserve, in the same ratio", Near(after[0], 7200, 1e-6) && Near(after[1], 2000, 1e-6), $"{after[0]}, {after[1]}");
        after = FuelMath.AfterDump(held, 0);
        Check("a dump to 0 empties the tank", after[0] == 0 && after[1] == 0);

        Check("trim move is CP minus CoM, + to the nose", FuelMath.TrimMove(5, 3) == 2 && FuelMath.TrimMove(3, 5) == -2);
    }

    // SET TRIM FOR ENTRY's search: the least amount that puts the CoM on the target, or the nearest it can get.
    private static void TrimMove()
    {
        // 140 t craft, 1 t moved 20 m forward shifts the CoM 0.143 m: 0.5 m takes 3.5 t.
        Func<double, double> line = kg => 40.0 + kg * 20.0 / 140_000.0;
        TrimMoveSolve s = FuelMath.SolveTrimMove(line, 20_000, 40.5);
        Check("trim move finds the amount", s.Reached && Near(s.AmountKg, 3500, 40) && s.MissM <= 0.005, $"{s.AmountKg} kg, miss {s.MissM}");

        s = FuelMath.SolveTrimMove(line, 2000, 40.5);
        Check("trim move short of the target takes all it can", !s.Reached && Near(s.AmountKg, 2000, 1e-6) && Near(s.MissM, 0.5 - 2000 * 20.0 / 140_000.0, 1e-9), $"{s.AmountKg} kg, miss {s.MissM}");

        s = FuelMath.SolveTrimMove(line, 20_000, 39.5);
        Check("trim move the wrong way moves nothing", !s.Reached && s.AmountKg == 0 && Near(s.MissM, 0.5, 1e-9), $"{s.AmountKg} kg");

        s = FuelMath.SolveTrimMove(line, 20_000, 40.002);
        Check("already trimmed moves nothing", s.Reached && s.AmountKg == 0);

        // A CoM that goes past the target and comes back: the first, least amount is the one taken.
        Func<double, double> hump = kg => 40.0 + Math.Sin(kg / 10_000.0 * Math.PI);
        s = FuelMath.SolveTrimMove(hump, 10_000, 40.5);
        Check("trim move takes the first crossing", s.Reached && Near(s.AmountKg, 10_000.0 / 6.0, 20), $"{s.AmountKg} kg");
    }
}
