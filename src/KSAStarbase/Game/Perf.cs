using System.Diagnostics;
using System.Globalization;
using System.Text;
using Brutal.Logging;

namespace KSAStarbase;

/// <summary>
/// The DLL's own per-frame cost, AFC-style: each hook of the mod times itself into a fixed <see cref="Counter"/>, and
/// every <see cref="ReportIntervalSeconds"/> the main thread logs one DEBUG line per counter that ran, like
/// <c>[KSAStarbase] Perf (30.0s): Tick avg=0.042ms min=0.010ms max=0.310ms total=75ms (1800 calls)</c>, then a line
/// of context (how many part cameras are open, towers live and kept awake, the frame gap) and the process's GC work.
/// A single call over <see cref="SpikeMs"/> is logged as it happens.
///
/// A call site is <c>using var _ = Perf.Tick.Time();</c>. The counters take Interlocked updates, so the worker-thread
/// hooks (the wake and Gather postfixes) time themselves safely; a hook that does not run costs nothing, and one that
/// runs costs two timestamp reads. A window with no calls logs nothing. KSASTARBASE_PERF=0 turns the timing off;
/// KSASTARBASE_PERF_S sets the window.
///
/// Headless, the game's file log is not wired up: <see cref="LastReport"/> keeps the last window's lines for a test.
/// </summary>
internal static class Perf
{
    /// <summary>The report window, s: 30, or KSASTARBASE_PERF_S (a test sets it long and flushes each phase itself).</summary>
    internal static readonly double ReportIntervalSeconds =
        double.TryParse(Environment.GetEnvironmentVariable("KSASTARBASE_PERF_S"), NumberStyles.Float, CultureInfo.InvariantCulture, out double s) && s > 0.0 ? s : 30.0;

    /// <summary>A call this long is logged on its own, ms: over a frame at 60 fps.</summary>
    internal const double SpikeMs = 20.0;

    private const int SpikesPerWindow = 20;

    /// <summary>Off when KSASTARBASE_PERF is "0".</summary>
    internal static readonly bool Enabled = Environment.GetEnvironmentVariable("KSASTARBASE_PERF") != "0";

    // Main thread.
    internal static readonly Counter FrameGap = new("FrameGap", "wall time between GUI frames");
    internal static readonly Counter Tick = new("Tick", "tower tick (ApplyVehicleSolvers postfix): towers, catches, seats");
    internal static readonly Counter Catch = new("Catch", "catch controllers and contact sensor, inside Tick");
    internal static readonly Counter Ocean = new("Ocean", "site ocean-contact postfix (PhysicsBubble.EndStepFrame)");
    internal static readonly Counter Vent = new("Vent", "vent plume (Vehicle.SpawnParticles postfix, per craft)");
    internal static readonly Counter VentGui = new("VentGui", "vent GUI callback");
    internal static readonly Counter CameraPose = new("CameraPose", "part camera pose (FixedController.OnFrame prefix)");
    internal static readonly Counter CameraGui = new("CameraGui", "part camera GUI callback");
    internal static readonly Counter TowerGui = new("TowerGui", "tower and catch windows");
    // Vehicle workers.
    internal static readonly Counter Wake = new("Wake", "wake postfix (AnyAnimating), workers");
    internal static readonly Counter Gather = new("Gather", "tower aero source postfix (AeroMeshSource.Gather), workers");

    private static readonly Counter[] All = [FrameGap, Tick, Catch, Ocean, Vent, VentGui, CameraPose, CameraGui, TowerGui, Wake, Gather];

    private static long _windowStart = Stopwatch.GetTimestamp();
    private static long _lastGui;
    private static int _spikes;
    private static int _gc0 = GC.CollectionCount(0), _gc1 = GC.CollectionCount(1), _gc2 = GC.CollectionCount(2);
    private static TimeSpan _gcPause = GC.GetTotalPauseDuration();
    private static long _allocated = GC.GetTotalAllocatedBytes(false);

    /// <summary>The lines of the last window reported, for a headless test (the game's file log is off there).</summary>
    internal static string[] LastReport { get; private set; } = [];

    /// <summary>How many windows have been reported since the load.</summary>
    internal static int Reports { get; private set; }

    /// <summary>A context line's extra facts, set by the features that know them (main thread).</summary>
    internal static Func<string>? Context;

    internal sealed class Counter
    {
        internal readonly string Name;
        internal readonly string What;
        private long _count;
        private long _total;
        private long _min = long.MaxValue;
        private long _max;

        internal Counter(string name, string what)
        {
            Name = name;
            What = what;
        }

        /// <summary>Times the scope to its Dispose. Free of allocation; a no-op when <see cref="Enabled"/> is off.</summary>
        internal Scope Time() => new(Enabled ? this : null);

        internal void Record(long ticks)
        {
            Interlocked.Increment(ref _count);
            Interlocked.Add(ref _total, ticks);
            long seen = Volatile.Read(ref _min);
            while (ticks < seen)
            {
                long was = Interlocked.CompareExchange(ref _min, ticks, seen);
                if (was == seen)
                    break;
                seen = was;
            }
            seen = Volatile.Read(ref _max);
            while (ticks > seen)
            {
                long was = Interlocked.CompareExchange(ref _max, ticks, seen);
                if (was == seen)
                    break;
                seen = was;
            }
            if (ticks * 1000.0 / Stopwatch.Frequency >= SpikeMs)
                Spike(this, ticks);
        }

        /// <summary>The window's figures, and a fresh window. A call recorded meanwhile may land in either.</summary>
        internal (long Count, long Total, long Min, long Max) Take()
            => (Interlocked.Exchange(ref _count, 0), Interlocked.Exchange(ref _total, 0),
                Interlocked.Exchange(ref _min, long.MaxValue), Interlocked.Exchange(ref _max, 0));
    }

    internal readonly ref struct Scope
    {
        private readonly Counter? _counter;
        private readonly long _start;

        internal Scope(Counter? counter)
        {
            _counter = counter;
            _start = counter == null ? 0 : Stopwatch.GetTimestamp();
        }

        public void Dispose() => _counter?.Record(Stopwatch.GetTimestamp() - _start);
    }

    /// <summary>Main thread, once per GUI frame: the frame gap, and the report when the window is up.</summary>
    internal static void GuiFrame()
    {
        if (!Enabled)
            return;
        long now = Stopwatch.GetTimestamp();
        if (_lastGui != 0)
            FrameGap.Record(now - _lastGui);
        _lastGui = now;
        Poll();
    }

    /// <summary>Main thread: reports when the window is up. Cheap otherwise.</summary>
    internal static void Poll()
    {
        if (Enabled && Stopwatch.GetTimestamp() - _windowStart >= (long)(ReportIntervalSeconds * Stopwatch.Frequency))
            Report();
    }

    /// <summary>Main thread: the window so far, now (the unload, or a test).</summary>
    internal static void Flush()
    {
        if (Enabled)
            Report();
    }

    /// <summary>The unload: a fresh window, so a reload starts clean.</summary>
    internal static void Reset()
    {
        foreach (Counter c in All)
            c.Take();
        _windowStart = Stopwatch.GetTimestamp();
        _lastGui = 0;
        _spikes = 0;
        Context = null;
    }

    private static void Spike(Counter c, long ticks)
    {
        if (Interlocked.Increment(ref _spikes) > SpikesPerWindow)
            return;
        DefaultCategory.Log.Debug(string.Format(CultureInfo.InvariantCulture, "[KSAStarbase] Perf spike: {0} {1:F1}ms ({2})",
            c.Name, Ms(ticks), c.What));
    }

    private static void Report()
    {
        double elapsed = (Stopwatch.GetTimestamp() - _windowStart) / (double)Stopwatch.Frequency;
        _windowStart = Stopwatch.GetTimestamp();
        var lines = new List<string>();
        double ours = 0.0;
        foreach (Counter c in All)
        {
            (long count, long total, long min, long max) = c.Take();
            if (count == 0)
                continue;
            if (!ReferenceEquals(c, FrameGap) && !ReferenceEquals(c, Catch))
                ours += Ms(total);
            lines.Add(string.Format(CultureInfo.InvariantCulture,
                "[KSAStarbase] Perf ({0:F1}s): {1} avg={2:F3}ms min={3:F3}ms max={4:F3}ms total={5:F0}ms ({6} calls)",
                elapsed, c.Name, Ms(total) / count, Ms(min), Ms(max), Ms(total), count));
        }
        int spikes = Interlocked.Exchange(ref _spikes, 0);
        if (lines.Count > 0)
        {
            var sb = new StringBuilder();
            sb.Append(CultureInfo.InvariantCulture, $"[KSAStarbase] Perf ({elapsed:F1}s): ours {ours:F0}ms ({(elapsed > 0 ? 100.0 * ours / 1000.0 / elapsed : 0):F2} % of wall time, workers included)");
            try
            {
                if (Context?.Invoke() is { Length: > 0 } extra)
                    sb.Append(", ").Append(extra);
            }
            catch (Exception)
            {
            }
            lines.Add(sb.ToString());
            int gc0 = GC.CollectionCount(0), gc1 = GC.CollectionCount(1), gc2 = GC.CollectionCount(2);
            TimeSpan pause = GC.GetTotalPauseDuration();
            long allocated = GC.GetTotalAllocatedBytes(false);
            lines.Add(string.Format(CultureInfo.InvariantCulture,
                "[KSAStarbase] Perf ({0:F1}s): GC gen0/1/2 +{1}/+{2}/+{3}, paused {4:F0}ms, allocated {5:F0} MB (whole process), {6} spikes",
                elapsed, gc0 - _gc0, gc1 - _gc1, gc2 - _gc2, (pause - _gcPause).TotalMilliseconds, (allocated - _allocated) / 1048576.0, spikes));
            _gc0 = gc0; _gc1 = gc1; _gc2 = gc2; _gcPause = pause; _allocated = allocated;
            foreach (string line in lines)
                DefaultCategory.Log.Debug(line);
            LastReport = lines.ToArray();
            Reports++;
        }
    }

    private static double Ms(long ticks) => ticks * 1000.0 / Stopwatch.Frequency;
}
