using System.Runtime.CompilerServices;
using KSA;
using static KSAStarbase.Tests.Checks;

namespace KSAStarbase.Tests;

// SiteOceanContact: the site craft's lowest-point bound against the water, the situation without the ocean bit, and
// the "on the ground" test that SEAT TOWER and the tower window use.
internal static class OceanChecks
{
    // A body about the size of KSA's Earth, so the sums meet the same magnitudes as in the game.
    private const double R = 6_371_000.0;

    public static void Run()
    {
        Bits();
        Bound();
        Conservative();
        Decision();
        if (Environment.GetEnvironmentVariable("KSASTARBASE_NO_GAME") == "1")
            Console.WriteLine("skip: situation conventions (KSASTARBASE_NO_GAME=1, built against reference assemblies)");
        else
            GameSituations();
    }

    private static void Bits()
    {
        // Enum constants compile to literals: these hold without loading the game.
        Check("situation bits: Landed", SiteOceanContact.Landed == (byte)Situation.Landed);
        Check("situation bits: on rails", SiteOceanContact.OnRailsBit == (byte)Situation.Freefall);
        Check("situation bits: terrain", SiteOceanContact.TerrainBit == (byte)Situation.Rolling);
        Check("situation bits: ocean", SiteOceanContact.OceanBit == (byte)Situation.Sailing);

        Check("Bottomed without ocean is Landed", SiteOceanContact.WithoutOcean((byte)Situation.Bottomed) == (byte)Situation.Landed);
        Check("Dragging without ocean is Rolling", SiteOceanContact.WithoutOcean((byte)Situation.Dragging) == (byte)Situation.Rolling);
        Check("Floating without ocean is Landed, not Freefall", SiteOceanContact.WithoutOcean((byte)Situation.Floating) == (byte)Situation.Landed);
        Check("Sailing without ocean is Maneuvering", SiteOceanContact.WithoutOcean((byte)Situation.Sailing) == (byte)Situation.Maneuvering);
        // Bytes and names only from here: a value of the game's enum type would load KSA.dll, which the
        // KSASTARBASE_NO_GAME=1 build cannot run.
        foreach ((string name, byte s) in new[] { ("Maneuvering", (byte)Situation.Maneuvering), ("Freefall", (byte)Situation.Freefall),
                     ("Rolling", (byte)Situation.Rolling), ("Landed", (byte)Situation.Landed) })
            Check($"{name} without ocean is itself", SiteOceanContact.WithoutOcean(s) == s);

        foreach ((string name, byte s) in new[] { ("Rolling", (byte)Situation.Rolling), ("Landed", (byte)Situation.Landed),
                     ("Floating", (byte)Situation.Floating), ("Dragging", (byte)Situation.Dragging), ("Bottomed", (byte)Situation.Bottomed) })
            Check($"{name} is on the ground", SiteOceanContact.OnGround(s));
        foreach ((string name, byte s) in new[] { ("Maneuvering", (byte)Situation.Maneuvering), ("Freefall", (byte)Situation.Freefall),
                     ("Sailing", (byte)Situation.Sailing) })
            Check($"{name} is not on the ground", !SiteOceanContact.OnGround(s));
    }

    // The Starbase site as built: assembly +X up, standing on the levelled Pad A 2.9 m above the sea, the box 151 m tall with the centre of
    // mass 40 m above its base.
    private static readonly TowerVec3 SiteCentre = new(35.5, 16.0, 0.0);
    private static readonly TowerVec3 SiteHalf = new(75.5, 30.0, 15.0);
    private const double PadAboveSeaM = 2.9;
    private const double ComAboveBaseM = 40.0;

    private static void Bound()
    {
        double r = R + PadAboveSeaM + ComAboveBaseM;
        TowerVec3 com = new(r, 0.0, 0.0);
        double lowest = SiteOceanContact.LowestRadiusBound(com, TowerQuat.Identity, SiteCentre, SiteHalf);
        Check("upright site: the bound is the box's base", Math.Abs(lowest - (R + PadAboveSeaM)) < 1e-6, (lowest - R).ToString("R"));

        // KSA's sphere test for the same craft: |centre| - (bounding sphere radius, body) <= ocean radius.
        double sphere = SiteHalf.Length() + SiteCentre.Length();
        Check("the stock sphere test puts this site in the sea (the bug)", r - sphere <= R, $"{r - sphere - R:0.0} m");
        Check("the bound clears it", SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, lowest, R, SiteOceanContact.MarginM(0.0)));

        // The same craft anywhere on the body: only the direction of up changes.
        TowerVec3 dir = Unit(new TowerVec3(0.3, -0.5, 0.81));
        TowerQuat toDir = Between(new TowerVec3(1, 0, 0), dir);
        double moved = SiteOceanContact.LowestRadiusBound(dir * r, toDir, SiteCentre, SiteHalf);
        Check("the bound does not depend on where on the body", Math.Abs(moved - lowest) < 1e-6, (moved - lowest).ToString("R"));

        // Lying on its side (body +Y up): the bound is the side of the box.
        TowerQuat side = TowerQuat.AxisAngle(new TowerVec3(0, 0, 1), -Math.PI / 2); // body +Y to phys +X
        double sideways = SiteOceanContact.LowestRadiusBound(com, side, SiteCentre, SiteHalf);
        Check("a site on its side: the bound is its side", Math.Abs(sideways - (r + SiteCentre.Y - SiteHalf.Y)) < 1e-6, (sideways - r).ToString("R"));

        // Upside down: the tower's top is lowest.
        TowerQuat flipped = TowerQuat.AxisAngle(new TowerVec3(0, 0, 1), Math.PI);
        double down = SiteOceanContact.LowestRadiusBound(com, flipped, SiteCentre, SiteHalf);
        Check("a site upside down: the bound is its top", Math.Abs(down - (r - SiteCentre.X - SiteHalf.X)) < 1e-6, (down - r).ToString("R"));

        // A rotation that is not unit length gives the same bound.
        TowerQuat scaled = new(toDir.X * 3, toDir.Y * 3, toDir.Z * 3, toDir.W * 3);
        Check("a quaternion that is not unit length is normalised",
            Math.Abs(SiteOceanContact.LowestRadiusBound(dir * r, scaled, SiteCentre, SiteHalf) - lowest) < 1e-6);

        Check("NaN position: no bound", double.IsNaN(SiteOceanContact.LowestRadiusBound(new TowerVec3(double.NaN, 0, 0), TowerQuat.Identity, SiteCentre, SiteHalf)));
        Check("position at the centre: no bound", double.IsNaN(SiteOceanContact.LowestRadiusBound(TowerVec3.Zero, TowerQuat.Identity, SiteCentre, SiteHalf)));
        Check("zero quaternion: no bound", double.IsNaN(SiteOceanContact.LowestRadiusBound(com, new TowerQuat(0, 0, 0, 0), SiteCentre, SiteHalf)));
        Check("infinite box: no bound", double.IsNaN(SiteOceanContact.LowestRadiusBound(com, TowerQuat.Identity, SiteCentre, new TowerVec3(double.PositiveInfinity, 1, 1))));
        Check("negative half extent: no bound", double.IsNaN(SiteOceanContact.LowestRadiusBound(com, TowerQuat.Identity, SiteCentre, new TowerVec3(-1, 1, 1))));
    }

    // The bound never exceeds the true least distance of any point of the box, for any pose: sampled on the box's
    // faces, edges and corners.
    private static void Conservative()
    {
        var rng = new Random(20261128);
        double worstSlack = double.PositiveInfinity;
        int violations = 0;
        for (int trial = 0; trial < 400; trial++)
        {
            TowerVec3 dir = Unit(new TowerVec3(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1));
            double r = R + rng.NextDouble() * 400.0 - 100.0;
            TowerQuat q = TowerQuat.AxisAngle(Unit(new TowerVec3(rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1, rng.NextDouble() * 2 - 1)), rng.NextDouble() * 2 * Math.PI);
            TowerVec3 centre = new(rng.NextDouble() * 80 - 40, rng.NextDouble() * 80 - 40, rng.NextDouble() * 80 - 40);
            TowerVec3 half = new(rng.NextDouble() * 80, rng.NextDouble() * 80, rng.NextDouble() * 80);
            TowerVec3 com = dir * r;
            double bound = SiteOceanContact.LowestRadiusBound(com, q, centre, half);
            double least = double.PositiveInfinity;
            const int N = 12;
            for (int i = 0; i <= N; i++)
                for (int j = 0; j <= N; j++)
                    for (int k = 0; k <= N; k++)
                    {
                        if (i != 0 && i != N && j != 0 && j != N && k != 0 && k != N)
                            continue; // the surface is enough: the nearest point of a box to an outside point is on it
                        TowerVec3 p = centre + new TowerVec3(half.X * (2.0 * i / N - 1), half.Y * (2.0 * j / N - 1), half.Z * (2.0 * k / N - 1));
                        least = Math.Min(least, (com + q.Rotate(p)).Length());
                    }
            if (!(bound <= least + 1e-6))
                violations++;
            worstSlack = Math.Min(worstSlack, least - bound);
        }
        Check("the bound is never above the box's least distance (400 random poses)", violations == 0, $"{violations} above, worst slack {worstSlack:0.000} m");
        Check("the bound is tight to well under a metre at this scale", worstSlack < 0.5 && worstSlack > -1e-6, $"least slack {worstSlack:0.000} m");
    }

    private static void Decision()
    {
        double r = R + PadAboveSeaM + ComAboveBaseM;
        double onLand = SiteOceanContact.LowestRadiusBound(new TowerVec3(r, 0, 0), TowerQuat.Identity, SiteCentre, SiteHalf);
        double inSea = SiteOceanContact.LowestRadiusBound(new TowerVec3(R + 20.0, 0, 0), TowerQuat.Identity, SiteCentre, SiteHalf);
        double m0 = SiteOceanContact.MarginM(0.0);

        Check("a site in the sea keeps its ocean contact", !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, inSea, R, m0));
        Check("a site with its base 0.5 m above the water keeps it (inside the margin)",
            !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, R + 0.5, R, m0));
        Check("a site with its base 1.5 m above the water loses it", SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, R + 1.5, R, m0));
        Check("moving at 10 m/s, 15 m above the water keeps it (2 s look-ahead)",
            !SiteOceanContact.OceanBitIsFalse((byte)Situation.Dragging, R + 15.0, R, SiteOceanContact.MarginM(10.0)));
        Check("moving at 10 m/s, 25 m above the water loses it",
            SiteOceanContact.OceanBitIsFalse((byte)Situation.Dragging, R + 25.0, R, SiteOceanContact.MarginM(10.0)));
        Check("a NaN speed keeps it", !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, onLand, R, SiteOceanContact.MarginM(double.NaN)));
        Check("no ocean bit: nothing to clear", !SiteOceanContact.OceanBitIsFalse((byte)Situation.Landed, onLand, R, m0));
        Check("a NaN bound keeps it", !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, double.NaN, R, m0));
        Check("no ocean (radius 0) keeps it", !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, onLand, 0.0, m0));
        Check("a NaN ocean radius keeps it", !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, onLand, double.NaN, m0));

        // Thin margins on the real pad: 2.9 m above still sea, 1 m fixed margin.
        Check("on Pad A at rest it loses it (1.9 m to spare)",
            SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, R + PadAboveSeaM, R, m0));
        Check("on Pad A moving at 1 m/s it keeps it (margin 3 m)",
            !SiteOceanContact.OceanBitIsFalse((byte)Situation.Dragging, R + PadAboveSeaM, R, SiteOceanContact.MarginM(1.0)));
        Check("on Pad A a 2 m wave crest would keep it, if compared against",
            !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, R + PadAboveSeaM, R + 2.0, m0));
        double still = SiteOceanContact.StillWaterRadiusM(R + 2.0, R);
        Check("the rule compares against still sea level, not the crest", still == R
            && SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, R + PadAboveSeaM, still, m0));
        Check("no ocean here (local radius 0): no still water, it keeps it", double.IsNaN(SiteOceanContact.StillWaterRadiusM(0.0, R))
            && !SiteOceanContact.OceanBitIsFalse((byte)Situation.Bottomed, onLand, SiteOceanContact.StillWaterRadiusM(0.0, R), m0));
        Check("a NaN still sea level keeps it", double.IsNaN(SiteOceanContact.StillWaterRadiusM(R, double.NaN)));
    }

    // The bit sums against KSA's own SituationEx, for all eight situations.
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static void GameSituations()
    {
        int wrongGround = 0, wrongClear = 0, wrongOcean = 0;
        for (int b = 0; b < 8; b++)
        {
            var s = (Situation)b;
            if (SiteOceanContact.OnGround((byte)b) != (s.HasTerrainContact() || s.IsAsleepOnSurface()))
                wrongGround++;
            if (SiteOceanContact.HasOcean((byte)b) != s.HasOceanContact() || SiteOceanContact.HasTerrain((byte)b) != s.HasTerrainContact()
                || SiteOceanContact.IsOnRails((byte)b) != s.IsOnRails())
                wrongOcean++;
            if (!s.HasOceanContact())
                continue;
            Situation stock = s.WithOceanContact(false);
            Situation expected = stock.IsOnRails() && !stock.HasAnyContact() ? Situation.Landed : stock;
            if (SiteOceanContact.WithoutOcean((byte)b) != (byte)expected)
                wrongClear++;
        }
        Check("OnGround is KSA's HasTerrainContact || IsAsleepOnSurface", wrongGround == 0, $"{wrongGround} of 8");
        Check("the bit tests are KSA's HasOceanContact, HasTerrainContact, IsOnRails", wrongOcean == 0, $"{wrongOcean} of 8");
        Check("WithoutOcean is KSA's WithOceanContact(false), asleep with no contact made Landed", wrongClear == 0, $"{wrongClear} of 4");
    }

    private static TowerVec3 Unit(TowerVec3 v) => v * (1.0 / v.Length());

    // The shortest rotation taking unit a to unit b.
    private static TowerQuat Between(TowerVec3 a, TowerVec3 b)
    {
        TowerVec3 axis = TowerVec3.Cross(a, b);
        double s = axis.Length();
        double angle = Math.Atan2(s, TowerVec3.Dot(a, b));
        return s < 1e-15 ? TowerQuat.Identity : TowerQuat.AxisAngle(axis * (1.0 / s), angle);
    }
}
