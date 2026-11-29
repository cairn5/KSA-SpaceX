// Offline checks of KSAStarbase's pure core. Each failure prints one line, and any failure ends with exit code 1.
// Run: dotnet run --project src/KSAStarbase.Tests
using System.Globalization;
using KSAStarbase.Tests;

CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;
// The catch checks test the tower's aborts, which the game starts with off for now (CatchMachine.Aborts).
KSAStarbase.CatchMachine.Aborts = true;

TomlLineChecks.Run();
DeclarationChecks.Run();
KinematicsChecks.Run();
LimiterChecks.Run();
SaveTextChecks.Run();
RegistryChecks.Run();
SiteChecks.Run();
VentChecks.Run();
CameraChecks.Run();
OceanChecks.Run();
SleepHoldChecks.Run();
CatchChecks.Run();
CatchSimChecks.Run();

Console.WriteLine(Checks.Failures == 0
    ? $"PASS {Checks.Count} checks"
    : $"FAIL {Checks.Failures} of {Checks.Count} checks");
return Checks.Failures == 0 ? 0 : 1;
