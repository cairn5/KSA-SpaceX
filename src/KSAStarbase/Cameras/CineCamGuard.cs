using System.Reflection;

namespace KSAStarbase.Cameras;

/// <summary>
/// Whether Maximilian Neßlauer's CineCam mod is using the main view, found by reflection so this mod needs no
/// reference to it. CineCam poses the main view from its own prefix on FixedController.OnFrame while a take, a quick
/// camera or a replay runs (CineCam's CineCamPatches.CameraPrefix); a main-view part camera then stands aside, writes
/// nothing, and takes over again once CineCam is done (CineCam puts the fixed mode back as it found it).
/// The public API (CineCam.Api.CineCamEvents) has the take and the replay; the quick cameras are only on the
/// internal QuickCamera.IsActive, read the same way. Each getter that is missing counts as "not busy".
/// </summary>
internal static class CineCamGuard
{
    private static readonly List<Func<bool>> Busy = new();
    private static bool _looked;

    internal static bool Present { get; private set; }

    /// <summary>True while CineCam drives the main view.</summary>
    internal static bool IsBusy
    {
        get
        {
            if (!_looked)
                Look();
            foreach (Func<bool> busy in Busy)
            {
                try
                {
                    if (busy())
                        return true;
                }
                catch (Exception)
                {
                    // A CineCam that changed under us: a getter that throws says nothing.
                }
            }
            return false;
        }
    }

    internal static void Reset()
    {
        Busy.Clear();
        _looked = false;
        Present = false;
    }

    private static void Look()
    {
        _looked = true;
        Busy.Clear();
        Add("CineCam.Api.CineCamEvents", "IsTakeRunning");
        Add("CineCam.Api.CineCamEvents", "IsReplayOpen");
        Add("CineCam.Features.Takes.TakeRunner", "IsRunning");
        Add("CineCam.Features.Quick.QuickCamera", "IsActive");
        Add("CineCam.Features.Replay.ReplaySession", "IsPlayingBack");
        Present = Busy.Count > 0;
        if (Present)
            Log.Info($"Cameras: CineCam found ({Busy.Count} busy flag(s)); a main-view camera stands aside while it runs.");
    }

    private static void Add(string typeName, string property)
    {
        foreach (Assembly assembly in AppDomain.CurrentDomain.GetAssemblies())
        {
            Type? type;
            try
            {
                type = assembly.GetType(typeName, throwOnError: false);
            }
            catch (Exception)
            {
                continue;
            }
            PropertyInfo? info = type?.GetProperty(property, BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static);
            if (info?.GetMethod == null || info.PropertyType != typeof(bool))
                continue;
            MethodInfo getter = info.GetMethod;
            Busy.Add(() => (bool)getter.Invoke(null, null)!);
            return;
        }
    }
}
