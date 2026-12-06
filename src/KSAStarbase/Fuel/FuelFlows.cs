using System.Runtime.CompilerServices;
using KSA;

namespace KSAStarbase.Fuel;

/// <summary>
/// The fuel page's running transfer and dumps, on the controlled craft, and the step that moves their propellant.
///
/// Where the moles change: <see cref="ApplyPostfix"/>, a postfix on InputEvents.ApplyInputEvents. That is where the
/// game applies its own refill and empty of a craft's consumables (InputEvents.VehicleResourcesChangeData): on the
/// main thread, after the frame has waited for the vehicle solver and before it queues the next one, so no physics
/// step is reading or writing the mole states then. The masses are set as the game's refill sets them
/// (StateList.GetModuleAndAllMutableStatesForInitialization), then the same follow-up as its refill: the fill
/// fraction, the moles' "values updated" flag (so the engines look at their propellant again), and the craft's mass
/// properties. While a flow runs, only the mass properties are recomputed each frame, as a burn does
/// (VehicleProperties.ConsumePropellantFromActiveNozzles); the full Vehicle.RecomputeMassAfterSupplyChange, which also
/// rebuilds the flight computer's configuration, runs once when a flow ends.
///
/// The time step is the simulation's own (Universe elapsed time), so flows pause with the game and run faster in warp.
/// Everything here runs on the main thread (the window and the postfix), so it needs no lock.
/// </summary>
internal static class FuelFlows
{
    internal sealed class Transfer
    {
        internal required Tank From;
        internal required Tank To;
        internal required double AmountKg;
        internal required double RateKgS;
        internal double MovedKg;
    }

    private static Vehicle? _vehicle;
    private static Transfer? _transfer;
    private static readonly Dictionary<Tank, double> Dumps = new(ReferenceEqualityComparer.Instance);
    private static readonly Dictionary<Tank, double> Reserves = new(ReferenceEqualityComparer.Instance);
    private static double _lastSeconds = double.NaN;
    private static bool _endedPending;

    /// <summary>The dump rate shared by every dumping tank, kg/s.</summary>
    internal static double DumpRateKgS = 1000.0;

    /// <summary>Why the last transfer ended, or null while one runs or none has.</summary>
    internal static string? TransferEnded { get; private set; }

    /// <summary>Why the last dump of each tank ended (reserve reached, tank gone).</summary>
    internal static readonly Dictionary<Tank, string> DumpEnded = new(ReferenceEqualityComparer.Instance);

    internal static Transfer? Running => _transfer;

    internal static bool AnyRunning => _transfer != null || Dumps.Count > 0;

    internal static int DumpCount => Dumps.Count;

    internal static bool IsDumping(Tank tank) => Dumps.ContainsKey(tank);

    /// <summary>The dump reserve the user set for a tank, kg (0 if none).</summary>
    internal static double ReserveOf(Tank tank) => Reserves.TryGetValue(tank, out double r) ? r : 0.0;

    internal static void SetReserve(Tank tank, double kg) => Reserves[tank] = Math.Max(0.0, kg);

    /// <summary>
    /// The craft the flows belong to: the controlled one. A change of control stops every flow and forgets the
    /// reserves, which belong to the old craft's tanks. Called from the step only, since it can recompute the old
    /// craft's mass, which must not overlap the vehicle solver.
    /// </summary>
    private static void Track(Vehicle? vehicle)
    {
        if (ReferenceEquals(vehicle, _vehicle))
            return;
        bool wasRunning = AnyRunning;
        if (wasRunning && _vehicle is { IsDisposed: false } old)
            FinishMass(old);
        _transfer = null;
        Dumps.Clear();
        Reserves.Clear();
        DumpEnded.Clear();
        TransferEnded = wasRunning ? "Stopped: control moved to another craft." : null;
        _endedPending = false;
        _vehicle = vehicle;
    }

    internal static void StartTransfer(Tank from, Tank to, double amountKg, double rateKgS)
    {
        TransferEnded = null;
        _transfer = new Transfer { From = from, To = to, AmountKg = Math.Max(0.0, amountKg), RateKgS = Math.Max(0.0, rateKgS) };
        StartClock();
    }

    internal static void StopTransfer(string why)
    {
        if (_transfer == null)
            return;
        _transfer = null;
        TransferEnded = why;
        _endedPending = true;
    }

    internal static void StartDump(Tank tank)
    {
        DumpEnded.Remove(tank);
        Dumps[tank] = 0.0;
        StartClock();
    }

    internal static void StopDump(Tank tank, string why)
    {
        if (!Dumps.Remove(tank))
            return;
        DumpEnded[tank] = why;
        _endedPending = true;
    }

    internal static void StopAll()
    {
        StopTransfer("Stopped.");
        foreach (Tank tank in Dumps.Keys.ToArray())
            StopDump(tank, "Stopped.");
    }

    internal static void Reset()
    {
        _vehicle = null;
        _transfer = null;
        Dumps.Clear();
        Reserves.Clear();
        DumpEnded.Clear();
        TransferEnded = null;
        _lastSeconds = double.NaN;
        _endedPending = false;
        DumpRateKgS = 1000.0;
    }

    private static void StartClock()
    {
        if (!double.IsFinite(_lastSeconds))
            _lastSeconds = Universe.GetElapsedSeconds();
    }

    /// <summary>
    /// Why <paramref name="from"/> cannot transfer to <paramref name="to"/>, or null when it can: the destination has
    /// to hold every substance the source holds (a bipropellant moves together), and solids do not move.
    /// </summary>
    internal static string? CannotTransfer(Tank from, Tank to)
    {
        if (ReferenceEquals(from, to))
            return "Pick two different tanks.";
        int moved = 0;
        foreach (Mole mole in from.Moles)
        {
            if (mole.IsSolid)
                continue;
            if (!to.TryGetMole(mole.SubstancePhase.Hash, out Mole _))
                return $"The destination holds no {mole.SubstancePhase.Name}, so the mix cannot move together.";
            moved++;
        }
        return moved == 0 ? "The source holds nothing that can flow." : null;
    }

    /// <summary>Harmony postfix on InputEvents.ApplyInputEvents(): the main thread, between vehicle solver runs.</summary>
    internal static void ApplyPostfix()
    {
        try
        {
            Step();
        }
        catch (Exception ex)
        {
            Log.WarnOnce("fuel-step:" + ex.GetType().Name, $"Fuel: the transfer/dump step failed, so every flow stops (logged once): {ex}");
            _transfer = null;
            Dumps.Clear();
            TransferEnded = "Stopped after an error (the game log has it).";
        }
    }

    private static void Step()
    {
        Track(Program.ControlledVehicle);
        double now = Universe.GetElapsedSeconds();
        double dt = double.IsFinite(_lastSeconds) ? now - _lastSeconds : 0.0;
        _lastSeconds = AnyRunning ? now : double.NaN;
        Vehicle? vehicle = _vehicle;
        if (vehicle == null || vehicle.IsDisposed)
        {
            if (AnyRunning)
            {
                _transfer = null;
                Dumps.Clear();
                TransferEnded = "The craft is gone.";
            }
            return;
        }
        if (!AnyRunning && !_endedPending)
            return;

        PartTree parts = vehicle.Parts;
        Span<Tank> tanks = parts.Modules.Get<Tank>();
        var moles = parts.Moles;
        bool changed = false;

        if (_transfer is { } t)
        {
            if (!Holds(tanks, t.From) || !Holds(tanks, t.To))
                StopTransfer("A tank left the craft.");
            else if (CannotTransfer(t.From, t.To) is { } why)
                StopTransfer(why);
            else if (dt > 0.0)
                changed |= StepTransfer(t, moles, dt);
        }
        foreach (Tank tank in Dumps.Keys.ToArray())
        {
            if (!Holds(tanks, tank))
                StopDump(tank, "The tank left the craft.");
            else if (dt > 0.0)
                changed |= StepDump(tank, moles, dt);
        }

        if (changed)
        {
            parts.RecomputeTotalFillFraction();
            moles.GetMutableGlobalStateForInitialization().ValuesUpdated = true;
            // As a burn does each step: the mass properties only. Vehicle.Props is a ref readonly view of the craft's own field.
            Unsafe.AsRef(in vehicle.Props).RecomputeMassProperties(parts.SubstanceStores, moles.States);
        }
        if (_endedPending)
        {
            _endedPending = false;
            FinishMass(vehicle);
        }
    }

    private static bool StepTransfer(Transfer t, ModuleStateful<Mole, MoleState, MoleGlobalState, EmptyStruct>.StateList moles, double dt)
    {
        ReadOnlySpan<MoleState> states = moles.States;
        var from = new List<Mole>();
        var to = new List<Mole>();
        foreach (Mole mole in t.From.Moles)
        {
            if (mole.IsSolid || !t.To.TryGetMole(mole.SubstancePhase.Hash, out Mole dest))
                continue;
            from.Add(mole);
            to.Add(dest);
        }
        int n = from.Count;
        var fractions = new double[n];
        var source = new double[n];
        var room = new double[n];
        for (int i = 0; i < n; i++)
        {
            fractions[i] = from[i].MassFraction;
            source[i] = states[from[i].StatesIdx].Mass;
            room[i] = to[i].GetStoredMass(to[i].ContainerVolume) - states[to[i].StatesIdx].Mass;
        }
        double want = Math.Min(t.RateKgS * dt, t.AmountKg - t.MovedKg);
        FuelStep step = FuelMath.MixStep(fractions, source, room, want);
        if (step.Total > 0.0)
        {
            for (int i = 0; i < n; i++)
            {
                if (step.Moved[i] <= 0.0)
                    continue;
                SetMass(moles, from[i], source[i] - step.Moved[i]);
                SetMass(moles, to[i], states[to[i].StatesIdx].Mass + step.Moved[i]);
            }
            t.MovedKg += step.Total;
        }
        if (t.MovedKg >= t.AmountKg - 1e-3)
            StopTransfer($"Done: {t.MovedKg / 1000.0:0.###} t moved.");
        else if (step.Total < want - 1e-6 && step.Limit != FuelLimit.None)
        {
            string name = from[step.LimitIndex].SubstancePhase.Name;
            StopTransfer(step.Limit == FuelLimit.SourceEmpty
                ? $"The source ran out of {name} at the mix ratio, after {t.MovedKg / 1000.0:0.###} t."
                : $"The destination is full of {name}, after {t.MovedKg / 1000.0:0.###} t.");
        }
        return step.Total > 0.0;
    }

    private static bool StepDump(Tank tank, ModuleStateful<Mole, MoleState, MoleGlobalState, EmptyStruct>.StateList moles, double dt)
    {
        ReadOnlySpan<MoleState> states = moles.States;
        List<Mole> list = tank.Moles;
        var held = new double[list.Count];
        for (int i = 0; i < held.Length; i++)
            held[i] = list[i].IsSolid ? 0.0 : states[list[i].StatesIdx].Mass;
        double reserve = ReserveOf(tank);
        double[] removed = FuelMath.DumpStep(held, reserve, DumpRateKgS * dt);
        double total = 0.0;
        for (int i = 0; i < held.Length; i++)
        {
            if (removed[i] <= 0.0)
                continue;
            SetMass(moles, list[i], held[i] - removed[i]);
            total += removed[i];
        }
        if (FuelMath.Total(held) - total <= reserve + 1e-3)
            StopDump(tank, $"At the reserve, {reserve / 1000.0:0.###} t.");
        return total > 0.0;
    }

    private static void SetMass(ModuleStateful<Mole, MoleState, MoleGlobalState, EmptyStruct>.StateList moles, Mole mole, double kg)
    {
        var entry = moles.GetModuleAndAllMutableStatesForInitialization(mole);
        entry.State.Mass = (float)Math.Max(0.0, kg);
    }

    private static bool Holds(Span<Tank> tanks, Tank tank)
    {
        foreach (Tank t in tanks)
        {
            if (ReferenceEquals(t, tank))
                return true;
        }
        return false;
    }

    // As the game's own refill ends: the mass properties and the flight computer's configuration, and the staging figures.
    private static void FinishMass(Vehicle vehicle)
    {
        vehicle.RecomputeMassAfterSupplyChange();
        vehicle.Parts.PerformanceSequences.SetDirty();
    }
}
