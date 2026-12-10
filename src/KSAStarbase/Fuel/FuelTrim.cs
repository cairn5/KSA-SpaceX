using BepuUtilities.Memory;
using KSA;
using KSA.Aero;
using SysVector3 = System.Numerics.Vector3;

namespace KSAStarbase.Fuel;

/// <summary>
/// The belly-flop centre of pressure of the controlled craft, for the fuel page's CG trim: the same sums as AFC's
/// BELLY-FLOP BALANCE window in the vehicle editor (AdvancedFlightComputer EditorBalanceWindow), on the craft's own
/// aero mesh in flight. The loads are the game's: the stock local-inclination law (KSA.Aero.LocalInclinationLaw, the
/// one the flight physics applies) at each angle of attack from nose-first with the belly (the craft's +Z) into the
/// air, sea-level air of Earth (or the first body with an atmosphere) at the chosen Mach.
///
/// The centre of pressure does not depend on the mass, so it is worked out once per aero mesh and Mach and kept as a
/// position along the craft's long axis (+X, towards the nose); every CoM is then trimmed against it with
/// <see cref="FuelMath.TrimMove"/>. A private surface flow on a short-lived buffer pool is used, so the craft's live
/// flow state is never touched. It runs on the main thread when the CG section is open and the mesh or Mach changed.
/// </summary>
internal static class FuelTrim
{
    internal static readonly double[] AnglesDeg = [40, 60, 80, 90];
    internal static readonly double[] MachRows = [5.0, 1.5];

    private static Aerodynamics? _for;
    private static AeroMesh? _mesh;
    private static int _mach = -1;
    private static double[] _cpX = [];
    private static double _entryFor = double.NaN;

    internal static int MachRow;

    /// <summary>The Mach of SET TRIM FOR ENTRY's centre of pressure: hypersonic, where an entry spends its range. Above about Mach 5 the stock law's centre of pressure barely moves with Mach.</summary>
    internal const double EntryMach = 20.0;

    /// <summary>The angle of attack SET TRIM FOR ENTRY trims at, deg from nose-first: AFC's ENTRY AoA, which this mod cannot read, so it is set here.</summary>
    internal static double EntryAoaDeg = 55.0;

    /// <summary>The centre of pressure's X at <see cref="EntryAoaDeg"/> and <see cref="EntryMach"/>, flaps at rest, NaN until worked out.</summary>
    internal static double EntryCpX { get; private set; } = double.NaN;

    /// <summary>The nose's X in the craft frame (the aero mesh's front), NaN until worked out.</summary>
    internal static double NoseX { get; private set; } = double.NaN;

    /// <summary>Why there is no trim, or "" when <see cref="CpX"/> holds it.</summary>
    internal static string Note { get; private set; } = "";

    /// <summary>The centre of pressure's X in the craft frame at each of <see cref="AnglesDeg"/>, NaN where the moment has no arm.</summary>
    internal static ReadOnlySpan<double> CpX => _cpX;

    internal static void Reset()
    {
        _for = null;
        _mesh = null;
        _mach = -1;
        _cpX = [];
        NoseX = double.NaN;
        Note = "";
        MachRow = 0;
        EntryAoaDeg = 55.0;
        EntryCpX = double.NaN;
        _entryFor = double.NaN;
    }

    /// <summary>Works the centre of pressure out again if the craft's aero mesh or the Mach changed. <paramref name="comAsmb"/> is any reference point (the CoM).</summary>
    internal static void Refresh(Vehicle vehicle, SysVector3 comAsmb)
    {
        PartTree parts = vehicle.Parts;
        Aerodynamics? aero = parts.Aerodynamics;
        if (aero == null || parts.IsRebuildingAerodynamics)
        {
            Clear("Waiting for the craft's aero mesh.");
            return;
        }
        AeroMesh? mesh = aero.Mesh;
        if (mesh == null || mesh.Surface.FaceCount == 0)
        {
            Clear("The craft's aero mesh has no surface flow.");
            return;
        }
        if (ReferenceEquals(aero, _for) && ReferenceEquals(mesh, _mesh) && MachRow == _mach && EntryAoaDeg.Equals(_entryFor) && Note.Length == 0)
            return;
        _for = aero;
        _mesh = mesh;
        _mach = MachRow;
        _entryFor = EntryAoaDeg;

        (SysVector3 min, SysVector3 max) = aero.WidthBounds;
        NoseX = max.X;
        if (!(max.X - min.X > 0f))
        {
            Clear("The craft's aero mesh has no size yet.");
            return;
        }
        PhysicalAtmosphere? atmosphere = AirBody()?.GetPhysicalAtmosphere();
        if (atmosphere == null)
        {
            Clear("No body with an atmosphere to take the air from.");
            return;
        }
        double temperature = atmosphere.ComputeTemperatureAtAltitude(0.0);
        AtmosphericConditions sea = atmosphere.ComputeConditionsAtAltitude(0.0);
        double mach = MachRows[Math.Clamp(MachRow, 0, MachRows.Length - 1)];

        var cp = new double[AnglesDeg.Length];
        var pool = new BufferPool();
        try
        {
            var flow = new AeroSurfaceFlow(mesh.Surface, pool);
            for (int i = 0; i < AnglesDeg.Length; i++)
                cp[i] = CpAt(flow, atmosphere, temperature, sea, mach, AnglesDeg[i], comAsmb);
            EntryCpX = CpAt(flow, atmosphere, temperature, sea, EntryMach, EntryAoaDeg, comAsmb);
        }
        finally
        {
            pool.Clear();
        }
        _cpX = cp;
        Note = "";
    }

    /// <summary>The centre of pressure's X at one angle of attack from nose-first and one Mach, belly (+Z) into the air, sea-level air: where the pitch moment about <paramref name="comAsmb"/> has no arm left.</summary>
    private static double CpAt(AeroSurfaceFlow flow, PhysicalAtmosphere atmosphere, double temperature, AtmosphericConditions sea, double mach, double aoaDeg, SysVector3 comAsmb)
    {
        double speed = mach * atmosphere.Mixture.ComputeSpeedOfSound(temperature);
        var law = new LocalInclinationLaw((float)mach, (float)atmosphere.Mixture.ComputeGamma(temperature));
        var friction = new SkinFrictionLaw(atmosphere.Mixture, temperature, sea.Density, speed, null);
        SysVector3 belly = SysVector3.UnitZ, x = SysVector3.UnitX;
        SysVector3 pitch = SysVector3.Cross(belly, x);
        double alpha = aoaDeg * Math.PI / 180.0;
        // The craft moves along u = cos(a) x + sin(a) belly, so the air flows along -u.
        SysVector3 u = (float)Math.Cos(alpha) * x + (float)Math.Sin(alpha) * belly;
        SysVector3 flowDir = -u;
        flow.Update(flowDir);
        SurfaceLoads loads = law.ComputeLoads(flow, in friction, flowDir, SysVector3.Zero, comAsmb);
        double mPitch = SysVector3.Dot(loads.MomentPerDynamicPressure, pitch);
        double arm = SysVector3.Dot(SysVector3.Cross(x, loads.ForcePerDynamicPressure), pitch);
        return Math.Abs(arm) > 1e-9 ? comAsmb.X + mPitch / arm : double.NaN;
    }

    private static void Clear(string note)
    {
        _for = null;
        _mesh = null;
        _cpX = [];
        EntryCpX = double.NaN;
        Note = note;
    }

    // The body to take the air's gas from, as AFC's editor window does: Earth if the system has it, else the first body with an atmosphere.
    private static IParentBody? AirBody()
    {
        if (Universe.CurrentSystem?.All is not { } all)
            return null;
        IParentBody? any = null;
        foreach (Celestial c in all.OfType<Celestial>())
        {
            if (c is not IParentBody body || body.GetPhysicalAtmosphere() == null)
                continue;
            if (c.Id == "Earth")
                return body;
            any ??= body;
        }
        return any;
    }
}
