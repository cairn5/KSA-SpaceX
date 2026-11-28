using System.Collections.Concurrent;
using Brutal.Logging;

namespace KSAStarbase;

/// <summary>
/// The mod's log lines, each with the [KSAStarbase] tag. <see cref="WarnOnce"/> and <see cref="InfoOnce"/> say a
/// line once per key for the life of the mod, so a problem met every frame, or on a worker thread, fills one line.
/// Safe from any thread.
/// </summary>
internal static class Log
{
    private const string Tag = "[KSAStarbase] ";
    private static readonly ConcurrentDictionary<string, byte> Said = new(StringComparer.Ordinal);

    internal static void Info(string message) => DefaultCategory.Log.Info(Tag + message);

    internal static void Warning(string message) => DefaultCategory.Log.Warning(Tag + message);

    internal static void WarnOnce(string key, string message)
    {
        if (Said.TryAdd(key, 0))
            Warning(message);
    }

    internal static void InfoOnce(string key, string message)
    {
        if (Said.TryAdd(key, 0))
            Info(message);
    }

    /// <summary>The unload: the once-only lines may be said again by the next load.</summary>
    internal static void Reset() => Said.Clear();
}
