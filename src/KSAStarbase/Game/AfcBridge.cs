using System.Reflection;
using KSA;

namespace KSAStarbase;

/// <summary>
/// The catch's two optional links to AdvancedFlightComputer, bound by reflection so that neither mod references the
/// other and AFC never names or reflects on the tower:
/// <list type="bullet">
/// <item>out of AFC: <c>AdvancedFlightComputer.Api.PlannedTrajectories.Get(Vehicle) : ReadOnlyMemory&lt;double&gt;</c>,
/// the plan AFC flies (schema 1, <see cref="PlanSampler"/>);</item>
/// <item>into AFC: <c>AdvancedFlightComputer.Api.ExternalContact.Report(Vehicle, int kind, double validForS)</c>, with
/// <c>ExternalContact.SchemaVersion == 1</c>, kind <see cref="CatchReport.Held"/> (1: held by something else; cut the
/// engines, stop steering, end the landing) or <see cref="CatchReport.WaveOff"/> (2: the capture was abandoned), and
/// <see cref="CatchReport.Cradled"/> (3: a pad touched and the catch re-centred on the hull: hold position across, keep
/// descending, do not cut) only to an AFC whose <c>ExternalContact.KindsKnown</c> is 3 or more (an AFC without that
/// constant knows 1 and 2, and its contact book drops kind 3 anyway). Called every frame while it applies; it lapses
/// after validForS.</item>
/// </list>
/// Mod load order is not guaranteed, so a missing binding is looked for again every 5 s of real time. Main thread.
/// </summary>
internal static class AfcBridge
{
    public const string TrajectoriesType = "AdvancedFlightComputer.Api.PlannedTrajectories";
    public const string ContactType = "AdvancedFlightComputer.Api.ExternalContact";
    public const int ContactSchema = 1;

    /// <summary>The kinds an AFC without <c>ExternalContact.KindsKnown</c> knows: Held and WaveOff.</summary>
    public const int KindsKnownWithout = AfcContactKinds.Without;
    public const double ReportValidS = 0.5;
    private const double RetryS = 5.0;

    private static Func<Vehicle, ReadOnlyMemory<double>>? _get;
    private static Action<Vehicle, int, double>? _report;
    private static int _kindsKnown = KindsKnownWithout;
    private static DateTime _nextTry = DateTime.MinValue;

    public static bool HasPlans => _get != null;
    public static bool HasContact => _report != null;

    /// <summary>The bound AFC reads Cradled (<c>ExternalContact.KindsKnown</c> 3 or more).</summary>
    public static bool HasCradled => _report != null && AfcContactKinds.Sends(CatchReport.Cradled, _kindsKnown);

    private static void TryBind()
    {
        if ((_get != null && _report != null) || DateTime.UtcNow < _nextTry)
            return;
        _nextTry = DateTime.UtcNow.AddSeconds(RetryS);
        foreach (Assembly asm in AppDomain.CurrentDomain.GetAssemblies())
        {
            try
            {
                if (_get == null && asm.GetType(TrajectoriesType, false) is { } plans
                    && plans.GetMethod("Get", BindingFlags.Public | BindingFlags.Static, null, [typeof(Vehicle)], null) is { } get
                    && get.ReturnType == typeof(ReadOnlyMemory<double>))
                {
                    _get = (Func<Vehicle, ReadOnlyMemory<double>>)Delegate.CreateDelegate(typeof(Func<Vehicle, ReadOnlyMemory<double>>), get);
                    Log.Info("Bound AFC's published trajectories: the catch feeds forward from the plan.");
                }
                if (_report == null && asm.GetType(ContactType, false) is { } contact
                    && contact.GetMethod("Report", BindingFlags.Public | BindingFlags.Static, null, [typeof(Vehicle), typeof(int), typeof(double)], null) is { } report
                    && report.ReturnType == typeof(void))
                {
                    object? schema = contact.GetField("SchemaVersion", BindingFlags.Public | BindingFlags.Static)?.GetRawConstantValue();
                    if (schema is int v && v == ContactSchema)
                    {
                        _report = (Action<Vehicle, int, double>)Delegate.CreateDelegate(typeof(Action<Vehicle, int, double>), report);
                        _kindsKnown = AfcContactKinds.Of(contact);
                        Log.Info(_kindsKnown >= (int)CatchReport.Cradled
                            ? "Bound AFC's external contact report: a caught ship's flight computer is told when it is held, and when a pad cradles it."
                            : "Bound AFC's external contact report: a caught ship's flight computer is told when it is held (this AFC does not read Cradled).");
                    }
                    else
                        Log.WarnOnce("afc-contact-schema", $"AFC's {ContactType} has schema {schema ?? "none"}, and this reads {ContactSchema}: the catch does not report to AFC.");
                }
            }
            catch (Exception ex)
            {
                Log.WarnOnce("afc-bind:" + ex.GetType().Name, $"Looking for AFC's catch API failed in one assembly (logged once): {ex.Message}");
            }
        }
    }

    /// <summary>The plan AFC flies for <paramref name="vehicle"/>, or empty.</summary>
    public static ReadOnlyMemory<double> Plan(Vehicle vehicle)
    {
        TryBind();
        if (_get == null)
            return default;
        try
        {
            return _get(vehicle);
        }
        catch (Exception ex)
        {
            Log.WarnOnce("afc-get:" + ex.GetType().Name, $"AFC's PlannedTrajectories.Get threw, so the catch runs without the plan (logged once): {ex.Message}");
            return default;
        }
    }

    /// <summary>Tells AFC how <paramref name="vehicle"/> stands; false when AFC's report is not there (or, for Cradled, when this AFC does not read it).</summary>
    public static bool Report(Vehicle vehicle, CatchReport kind)
    {
        if (kind == CatchReport.None)
            return HasContact;
        TryBind();
        if (_report == null || !AfcContactKinds.Sends(kind, _kindsKnown))
            return false;
        try
        {
            _report(vehicle, (int)kind, ReportValidS);
            return true;
        }
        catch (Exception ex)
        {
            Log.WarnOnce("afc-report:" + ex.GetType().Name, $"AFC's ExternalContact.Report threw (logged once): {ex.Message}");
            return false;
        }
    }

    internal static void Reset()
    {
        _get = null;
        _report = null;
        _kindsKnown = KindsKnownWithout;
        _nextTry = DateTime.MinValue;
    }
}
