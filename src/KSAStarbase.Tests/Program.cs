// Offline checks of KSAStarbase's pure core. Each failure prints one line, and any failure ends with exit code 1.
// Run: dotnet run --project src/KSAStarbase.Tests
using System.Globalization;
using KSAStarbase.Tests;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
// The catch checks test the tower's aborts, which the game starts with off for now (CatchMachine.Aborts).
KSAStarbase.CatchMachine.Aborts = true;

// KSASTARBASE_CHECKS=<group>[,<group>...] (part of a check class name, e.g. Schedule,Replay) runs only those groups, for a
// quick pass while iterating; unset runs them all.
string[] only = (Environment.GetEnvironmentVariable("KSASTARBASE_CHECKS") ?? "").Split(',', StringSplitOptions.RemoveEmptyEntries | StringSplitOptions.TrimEntries);
void Group(string name, Action run)
{
    if (only.Length == 0 || only.Any(o => name.Contains(o, StringComparison.OrdinalIgnoreCase)))
        run();
}

Group("TomlLineChecks", TomlLineChecks.Run);
Group("DeclarationChecks", DeclarationChecks.Run);
Group("KinematicsChecks", KinematicsChecks.Run);
Group("LimiterChecks", LimiterChecks.Run);
Group("SaveTextChecks", SaveTextChecks.Run);
Group("RegistryChecks", RegistryChecks.Run);
Group("SiteChecks", SiteChecks.Run);
Group("VentChecks", VentChecks.Run);
Group("CameraChecks", CameraChecks.Run);
Group("OceanChecks", OceanChecks.Run);
Group("SleepHoldChecks", SleepHoldChecks.Run);
Group("CatchChecks", CatchChecks.Run);
Group("CatchSimChecks", CatchSimChecks.Run);
Group("StripSpringChecks", StripSpringChecks.Run);
Group("PadSnugChecks", PadSnugChecks.Run);
Group("ScheduleChecks", ScheduleChecks.Run);
Group("ReplayChecks", ReplayChecks.Run);
Group("PairChecks", PairChecks.Run);
Group("FuelChecks", FuelChecks.Run);
Group("DoorChecks", DoorChecks.Run);
Group("PadLightChecks", PadLightChecks.Run);
Group("SteelChecks", SteelChecks.Run);

Console.WriteLine(Checks.Failures == 0
    ? $"PASS {Checks.Count} checks"
    : $"FAIL {Checks.Failures} of {Checks.Count} checks");
return Checks.Failures == 0 ? 0 : 1;
