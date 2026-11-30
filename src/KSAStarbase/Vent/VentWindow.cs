using System.Globalization;
using Brutal.ImGuiApi;
using Brutal.Numerics;
using KSA;

namespace KSAStarbase.Vent;

/// <summary>
/// The "Starship vent plume" window and the KSAStarship menu. The menu is a postfix on the game's menu hook, so it
/// sits in the menu bar beside the stock menus and AFC's; it holds "Vent plume", and "Starbase tower" while a tower
/// is declared (the same toggle as the tower window's Alt+T). While open it marks the menu bar in use, as the stock
/// menus do. The window sets <see cref="VentFeature.Settings"/> only; <see cref="VentEmitters"/> does the rest each
/// frame. Every edit is clamped and marks the file to be written.
///
/// Like the tower window: Begin's End always runs, a failure is logged once, and nothing draws in the editor.
/// No text goes to ImGui with a raw '%'.
/// </summary>
internal static class VentWindow
{
    internal const string Title = "Starship vent plume###KsaStarshipVent";
    internal const string MenuLabel = "KSAStarship###KsaStarshipMenu";

    private static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
    private static readonly float4 WarnInk = new(1f, 0.72f, 0.25f, 1f);
    private static readonly float4 BadInk = new(1f, 0.35f, 0.3f, 1f);

    private static bool _open;
    private static bool _openerClosed;
    private static bool _menuFailureLogged;
    private static bool _windowFailureLogged;

    /// <summary>Whether the menu hook has run this session: until then, after a grace period, the opener shows.</summary>
    internal static bool MenuSeen { get; private set; }

    #region Menu

    /// <summary>Harmony postfix on Program.DrawProgramMenusHook(), inside the menu bar.</summary>
    internal static void MenuPostfix()
    {
        MenuSeen = true;
        try
        {
            if (!ImGui.BeginMenu(MenuLabel))
                return;
            try
            {
                // As every stock menu does while open: with the menu bar on auto-hide, the bar (and this dropdown)
                // would otherwise hide as soon as the mouse left the bar's line, and a click on the dropdown could
                // fall through to the 3D view.
                if (Program.MainViewport is IGameViewportLifecycle viewport)
                    viewport.SetMenuBarInUse(true);
                ImGui.MenuItem("Vent plume", "", ref _open, VentFeature.Loaded);
                if (TowerRegistry.Any)
                {
                    bool towerItem = false;
                    if (ImGui.MenuItem("Starbase tower", TowerWindow.HotkeyText, ref towerItem, true))
                        TowerWindow.RequestToggle();
                }
            }
            finally
            {
                ImGui.EndMenu();
            }
        }
        catch (Exception ex)
        {
            if (!_menuFailureLogged)
                Log.Warning($"Vent: the KSAStarship menu failed (logged once): {ex}");
            _menuFailureLogged = true;
        }
    }

    #endregion

    internal static void Reset()
    {
        _open = false;
        _openerClosed = false;
        _menuFailureLogged = false;
        _windowFailureLogged = false;
        MenuSeen = false;
    }

    internal static void Draw()
    {
        try
        {
            if (Program.Editor != null)
                return;
            DrawOpener();
            if (_open)
                DrawWindow();
        }
        catch (Exception ex)
        {
            if (!_windowFailureLogged)
                Log.Warning($"Vent: the vent window failed (logged once): {ex}");
            _windowFailureLogged = true;
        }
    }

    // With no menu hook seen after the grace period, a one-line window opens the vent window instead. Not while the
    // menu bar hides itself: then the hook runs only while the mouse is at the top, and the menu works from there.
    private static void DrawOpener()
    {
        if (MenuSeen || _openerClosed || _open || VentFeature.GuiFrames < VentFeature.MenuGraceFrames || GameSettings.DoAutoHideMenuBar())
            return;
        bool keep = true;
        bool drawn = ImGui.Begin("KSAStarship vent###KsaStarshipVentOpener", ref keep, ImGuiWindowFlags.AlwaysAutoResize);
        try
        {
            if (drawn)
            {
                ImGui.TextDisabled("The KSAStarship menu did not appear.");
                if (ImGui.Button("Open the vent window##KsaVentOpen", (float2?)null))
                    _open = true;
            }
        }
        finally
        {
            ImGui.End();
        }
        if (!keep)
            _openerClosed = true;
    }

    private static void DrawWindow()
    {
        ImGui.SetNextWindowSize(new float2(480f, 0f), ImGuiCond.FirstUseEver);
        bool keep = true;
        bool drawn = ImGui.Begin(Title, ref keep, ImGuiWindowFlags.None);
        try
        {
            if (drawn)
                Body();
        }
        finally
        {
            ImGui.End();
        }
        if (!keep)
            _open = false;
    }

    #region Body

    private static void Body()
    {
        VentSettings s = VentFeature.Settings;
        bool changed = false;

        ImGui.Checkbox("Enabled##KsaVentEnabled", ref s.Enabled);
        ImGui.SameLine();
        if (ImGui.Button("Stop##KsaVentStop", (float2?)null))
            s.Enabled = false; // the sweep lets every plume trail out
        ImGui.SameLine();
        if (ImGui.Button("Kill##KsaVentKill", (float2?)null))
        {
            s.Enabled = false;
            VentEmitters.KillAll();
        }
        bool every = !s.ControlledOnly;
        if (ImGui.Checkbox(Fmt("Every Starship within {0:0} km (max {1} vents)##KsaVentEvery", VentSettings.EveryStarshipRangeM / 1000.0, VentSettings.MaxVents), ref every))
        {
            s.ControlledOnly = !every;
            changed = true;
        }

        ImGui.Text("Presets:");
        ImGui.SameLine();
        changed |= PresetButton("Wispy boil-off##KsaVentP0", s, VentPreset.WispyBoilOff);
        ImGui.SameLine();
        changed |= PresetButton("Belly-flop##KsaVentP1", s, VentPreset.BellyFlop);
        ImGui.SameLine();
        changed |= PresetButton("Pad cloud##KsaVentP2", s, VentPreset.PadBoilOff);
        changed |= PresetButton("Vacuum##KsaVentP3", s, VentPreset.Vacuum);
        ImGui.SameLine();
        changed |= PresetButton("Classic puffs##KsaVentP5", s, VentPreset.ClassicPuffs);
        ImGui.SameLine();
        changed |= PresetButton("Defaults##KsaVentP4", s, VentPreset.Defaults);
        Hint("Presets set the look, the core and the turbulence; the placement and the distance LOD stay.");

        ImGui.Separator();
        VentEmitters.VentStatus st = VentEmitters.Status();
        StatusLines(s, st);
        int quality = Math.Max(1, (int)GameSettings.Current.Graphics.ParticleQuality);
        ScreenLoadLines(s, quality);
        ImGui.Separator();

        if (ImGui.CollapsingHeader("Wisp strands##KsaVentStrandH", ImGuiTreeNodeFlags.DefaultOpen))
        {
            changed |= Slider("Strands per vent##KsaVentStrands", ref s.Strands, "strands", "%.0f");
            changed |= Slider("Flow, particles/s (vent total)##KsaVentFlow", ref s.Flow, "flow", "%.0f");
            Hint(Fmt("~{0:0.0} kg/s over the core and strands ({1} particles per kg/s, display only).", (s.Flow + (s.HasCore ? s.CoreFlow : 0f)) / VentSettings.PuffsPerKgPerS, VentSettings.PuffsPerKgPerS));
            changed |= Slider("Exit speed, m/s##KsaVentSpeed", ref s.ExitSpeed, "exit_speed", "%.1f");
            changed |= ImGui.SliderFloat("Speed jitter, m/s##KsaVentJitter", ref s.SpeedJitter, 0f, JitterSliderMax("speed_jitter", s.JitterCeiling), "%.1f");
            changed |= Slider("Spread, deg##KsaVentSpread", ref s.SpreadDeg, "spread_deg", "%.1f");
            changed |= Slider("Vent radius, m##KsaVentRadius", ref s.VentRadius, "vent_radius", "%.2f");
            if (s.StrandCount > 0)
                LayerReadout("Each strand", s, 1, s.StrandCount, quality, st.StrandRate, st.StrandSize);
            else
                Hint("No strands: only the core jet, if it has flow.");
        }
        if (ImGui.CollapsingHeader("Strand look##KsaVentLookH"))
        {
            changed |= Pair("Lifetime min/max, s", "KsaVentLife", ref s.LifeMin, ref s.LifeMax, "life_min", "%.1f");
            changed |= Pair("Size min/max, m", "KsaVentSize", ref s.SizeMin, ref s.SizeMax, "size_min", "%.2f");
            changed |= Envelope("Grow start/peak/at/end", "KsaVentGrow", ref s.GrowStart, ref s.GrowPeak, ref s.GrowPeakAt, ref s.GrowEnd, 20f);
            changed |= Envelope("Alpha start/peak/at/end", "KsaVentAlpha", ref s.AlphaStart, ref s.AlphaPeak, ref s.AlphaPeakAt, ref s.AlphaEnd, 1f);
            changed |= Slider("Opacity (per-particle density)##KsaVentOpacity", ref s.Opacity, "opacity", "%.2f");
            Hint("Size is the radius at birth. A particle fades out by about 0.6 of its life, so give it half again the life you want to see. It keeps its renderer slot to the end of its life, and the renderer favours big spheres, so a grow end far past the peak fills the screen tiles with spheres nobody sees. Envelopes and opacity restyle the particles already out; the rest apply to new ones.");
        }
        if (ImGui.CollapsingHeader("Core jet##KsaVentCoreH", ImGuiTreeNodeFlags.DefaultOpen))
        {
            changed |= Slider("Core flow, particles/s (0: no core)##KsaVentCFlow", ref s.CoreFlow, "core_flow", "%.0f");
            if (s.HasCore)
            {
                changed |= Slider("Core exit speed, m/s##KsaVentCSpeed", ref s.CoreExitSpeed, "core_exit_speed", "%.1f");
                changed |= ImGui.SliderFloat("Core speed jitter, m/s##KsaVentCJitter", ref s.CoreSpeedJitter, 0f, JitterSliderMax("core_speed_jitter", s.CoreJitterCeiling), "%.1f");
                changed |= Slider("Core spread, deg##KsaVentCSpread", ref s.CoreSpreadDeg, "core_spread_deg", "%.1f");
                changed |= Slider("Core vent radius, m##KsaVentCRadius", ref s.CoreVentRadius, "core_vent_radius", "%.2f");
                changed |= Pair("Core lifetime min/max, s", "KsaVentCLife", ref s.CoreLifeMin, ref s.CoreLifeMax, "core_life_min", "%.2f");
                changed |= Pair("Core size min/max, m", "KsaVentCSize", ref s.CoreSizeMin, ref s.CoreSizeMax, "core_size_min", "%.2f");
                changed |= Envelope("Core grow start/peak/at/end", "KsaVentCGrow", ref s.CoreGrowStart, ref s.CoreGrowPeak, ref s.CoreGrowPeakAt, ref s.CoreGrowEnd, 20f);
                changed |= Envelope("Core alpha start/peak/at/end", "KsaVentCAlpha", ref s.CoreAlphaStart, ref s.CoreAlphaPeak, ref s.CoreAlphaPeakAt, ref s.CoreAlphaEnd, 1f);
                changed |= Slider("Core opacity##KsaVentCOpacity", ref s.CoreOpacity, "core_opacity", "%.2f");
                LayerReadout("The core", s, VentRules.CoreLayer, 1, quality, st.CoreRate, st.CoreSize);
            }
        }
        if (ImGui.CollapsingHeader("Turbulence##KsaVentTurbH", ImGuiTreeNodeFlags.DefaultOpen))
        {
            changed |= Slider("Sway, deg##KsaVentTurb", ref s.TurbulenceDeg, "turbulence_deg", "%.1f");
            changed |= Slider("Sway rate, Hz##KsaVentTurbHz", ref s.TurbulenceHz, "turbulence_hz", "%.2f");
            changed |= Slider("Speed wobble (share)##KsaVentWobble", ref s.SpeedWobble, "speed_wobble", "%.2f");
            changed |= Slider("Sideways jitter (share of speed)##KsaVentLatJit", ref s.LateralJitter, "lateral_jitter", "%.2f");
            changed |= Slider("Size skew (1: even, more: mostly small)##KsaVentSkew", ref s.SizeSkew, "size_skew", "%.2f");
            changed |= Slider("Strand spacing, m##KsaVentOffset", ref s.StrandOffsetM, "strand_offset", "%.2f");
            Hint("Each strand's axis and speed sway on their own slow noise (peaks at 1.5 times the sway), so the strands bend into ribbons and part; the core sways a quarter as far, twice as fast. Every particle is also spread through the frame step, so a frame's particles never start in one clump.");
        }
        if (ImGui.CollapsingHeader("Air and light##KsaVentAirH"))
        {
            changed |= Slider("Density, kg/m3##KsaVentDensity", ref s.GasDensity, "gas_density", "%.2f");
            changed |= Slider("Drag, 1/s at sea level##KsaVentDrag", ref s.Drag, "drag", "%.2f");
            changed |= Slider("Brightness##KsaVentBright", ref s.Brightness, "brightness", "%.2f");
            Hint("Shared by the core and the strands. 0.4 rises, 1.225 hangs, above 1.225 sinks. Neither does anything under 100 Pa.");
        }
        if (ImGui.CollapsingHeader("Distance LOD##KsaVentLodH"))
        {
            changed |= Slider("LOD from, m (0: off)##KsaVentLod", ref s.LodDistanceM, "lod_distance", "%.0f");
            Hint(Fmt("Past it both layers spawn fewer, bigger particles: size x sqrt(d/ref), and more where a typical particle would be under {0:0} of the renderer's quarter-resolution pixels (it would sparkle between the rays), at most x{1:0}; rate / size^2, at least x{2:0.00}. Particle Quality does the same: rate / q, size x sqrt(q).",
                VentGeometry.ReadablePixels, VentGeometry.MaxLodSize, VentGeometry.MinLodRate));
            double d = VentEmitters.LastControlledDistance;
            if (d > 0.0)
            {
                double pixelM = VentEmitters.LastPixelPerMetre * d;
                (double cr, double cs) = VentGeometry.LayerSpawn(s, VentRules.CoreLayer, 1, 1, VentSettings.TemplateMaxParticles, d, pixelM);
                (double sr, double ss) = VentGeometry.LayerSpawn(s, 1, Math.Max(1, s.StrandCount), 1, VentSettings.TemplateMaxParticles, d, pixelM);
                double cAsk = s.CoreFlow, sAsk = s.Flow / Math.Max(1, s.StrandCount);
                Hint(Fmt("Camera {0:0} m from the craft (a low-res pixel is {1:0.000} m): core rate x{2:0.00}, size x{3:0.00}; strands rate x{4:0.00}, size x{5:0.00} (at High quality).",
                    d, pixelM, cAsk > 0 ? cr / cAsk : 0.0, cs, sAsk > 0 ? sr / sAsk : 0.0, ss));
            }
        }
        if (ImGui.CollapsingHeader("Placement##KsaVentPlaceH"))
            changed |= Placement(s);
        if (ImGui.CollapsingHeader("Copy##KsaVentCopyH"))
            CopyButtons(s);

        if (changed)
        {
            s.Clamp();
            VentFeature.MarkDirty();
        }
    }

    private static bool PresetButton(string label, VentSettings s, VentPreset preset)
    {
        if (!ImGui.Button(label, (float2?)null))
            return false;
        s.ApplyPreset(preset, VentFeature.Shipped);
        return true;
    }

    // A jitter's slider ends at the lower of the knob's range and 0.9 of its exit speed, so no part of it snaps back.
    private static float JitterSliderMax(string key, float ceiling)
    {
        float knobMax = VentSettings.Knob(key)?.Max ?? float.MaxValue;
        return MathF.Max(MathF.Min(knobMax, ceiling), 0.01f);
    }

    // One emitter's numbers: what it spawns, how close its particles start, how many overlap and how opaque each is.
    // Live values when the controlled craft's vent is up (they carry the distance LOD), else worked out at this quality.
    private static void LayerReadout(string what, VentSettings s, int layer, int shares, int quality, double liveRate, double liveSize)
    {
        VentLayerLook look = layer == VentRules.CoreLayer ? s.CoreLook : s.StrandLook;
        int cap = VentSettings.TemplateMaxParticles / quality;
        double asked = look.Flow / Math.Max(1, shares) / quality;
        double rate, size;
        if (liveRate > 0.0)
        {
            rate = liveRate;
            size = liveSize;
        }
        else
        {
            double d = VentEmitters.LastControlledDistance;
            (rate, size) = VentGeometry.LayerSpawn(s, layer, shares, quality, cap, d, VentEmitters.LastPixelPerMetre * d);
        }
        VentLayerReadout r = VentGeometry.Readout(look, rate, size, cap, s.SizeSkew);
        string spacing = double.IsFinite(r.SpacingM) ? Fmt("one every {0:0.00} m", r.SpacingM) : "no spacing";
        Hint(Fmt("{0}: {1:0}/s, {2} at the vent, overlap ~{3:0.0}; each {4:0.0} % opaque at birth, {5:0.0} % at most; ~{6:0} alive of {7}.",
            what, r.Rate, spacing, r.Overlap, 100.0 * (1.0 - Math.Exp(-r.TauBirth)), 100.0 * (1.0 - Math.Exp(-r.TauPeak)), r.Live, cap));
        if (VentGeometry.Budget(asked, look.LifeMax, cap) < asked - 1e-3)
            Colored(WarnInk, Fmt("{0}: held to {1:0}/s by its {2}-particle cap over a {3:0.0} s life. Shorter lives or a higher Particle Quality (more strands also lift it, but watch the renderer line).", what, cap / look.LifeMax, cap, look.LifeMax));
        if (r.Rate > 0.0 && r.Overlap < 2.0)
            Colored(WarnInk, Fmt("{0}: under 2 particles overlap at the vent, so it reads as beads. Bigger sizes, a smaller vent radius, a slower exit or more flow (watch the renderer line).", what));
    }

    private static void StatusLines(VentSettings s, VentEmitters.VentStatus st)
    {
        if (VentEmitters.Failed)
            Colored(BadInk, "Stopped after an error (the game log has it): " + (VentEmitters.LastError ?? "unknown"));
        if (!VentFeature.TemplateLoaded)
            Colored(BadInk, "Template " + VentSettings.TemplateId + " not loaded: is KSAStarshipVents.xml in mod.toml? Nothing spawns.");
        else if (!VentFeature.CoreTemplateLoaded)
            Colored(WarnInk, "Template " + VentSettings.CoreTemplateId + " not loaded (an old KSAStarshipVents.xml?): the core spawns from the strands' template.");
        if (!GameSettings.Current.Graphics.Particles)
            Colored(WarnInk, "Particles are off in Settings > Graphics: nothing spawns.");

        string mode = VentFeature.HookFallback ? "GUI fallback (hook not firing)" : VentEmitters.PostfixSeen ? "per-frame hook" : "hook not seen yet";
        int trailing = VentEmitters.TrailingCount;
        Line(Fmt("{0} vent(s), {1} emitter(s) ({2} core, {3} strand) of the {4} the vent may take from the game's 128{5}. ~{6:0} particles alive (estimate); ring slots used {7}/{8} (a high-water mark, not the live count). Pool misses {9}. {10}.",
            st.Vents, st.Emitters, st.Cores, st.Strands, VentSettings.MaxEmitters, trailing > 0 ? Fmt(", and {0} trailing out", trailing) : "",
            st.LiveEstimate, st.SlotsUsed, st.Cap, VentEmitters.PoolMisses, mode));
        int perVent = (s.HasCore ? 1 : 0) + s.StrandCount;
        Hint(Fmt("{0} emitter(s) per vent ({1}core + {2} strand(s)){3}.", perVent, s.HasCore ? "1 " : "no ", s.StrandCount,
            s.MirrorPair ? Fmt(", {0} for the mirror pair", 2 * perVent) : ""));
        if (VentEmitters.BudgetSkipped > 0)
            Colored(WarnInk, Fmt("{0} layer(s) left out: the vent emitters are at their cap of {1}. Fewer strands, or the controlled craft only.", VentEmitters.BudgetSkipped, VentSettings.MaxEmitters));
        if (VentFeature.HookFallback)
            Colored(WarnInk, "The per-frame hook is not firing: the vent runs from the GUI callback, a frame late.");

        Vehicle? v = Program.ControlledVehicle;
        if (v == null || v.IsDisposed)
        {
            Hint("No controlled craft.");
            return;
        }
        Part? body = VentEmitters.FirstBody(v);
        if (body == null)
            Hint("No Starship body on this craft" + (s.ControlledOnly ? "." : "; other Starships within range still vent."));

        ref readonly PhysicsEnvironment env = ref v.PhysicsEnvironment;
        double g = env.GravitationBub.Length();
        if (!double.IsFinite(g) || g <= 0.0)
            g = 9.81;
        VentAirResponse air = VentGeometry.Air(env.AtmosphericDensity, env.AtmosphericPressure, s.GasDensity, s.Drag, g, s.ExitSpeed);
        if (air.Vacuum)
        {
            Line(Fmt("Air {0:0} Pa: vacuum (under 100 Pa). No drag, full gravity: the particles co-orbit with the craft.", env.AtmosphericPressure));
        }
        else
        {
            string buoy = air.BuoyancyFactor >= 0.0 ? Fmt("buoyancy {0:0.00} g down", air.BuoyancyFactor) : Fmt("buoyancy {0:0.00} g up", -air.BuoyancyFactor);
            string sink = double.IsFinite(air.SinkSpeed) ? Fmt("{0} ~{1:0.0} m/s", air.SinkSpeed >= 0.0 ? "sink" : "rise", Math.Abs(air.SinkSpeed)) : "no drag";
            string jet = double.IsFinite(air.JetLength) ? Fmt("strands stall in ~{0:0} m", air.JetLength) : "jet unbounded";
            Line(Fmt("Air {0:0.000} kg/m3 at {1:0.0} kPa: {2}, {3}, {4}.", air.DensityUsed, env.AtmosphericPressure / 1000.0, buoy, sink, jet));
        }

        float dt = VentEmitters.LastDt;
        if (dt > 0f && (s.LifeMax <= dt || (s.HasCore && s.CoreLifeMax <= dt)))
            Colored(WarnInk, "Warp: a layer's lifetime is not longer than the step, so it spawns nothing.");
    }

    // The renderer estimate, worked out at most four times a second: it lays out a few hundred particles per layer.
    private static long _screenNextMs;
    private static VentScreenLoad _screen;
    private static double _screenDistance, _screenWind;
    private static int _screenHeight;

    private static void ScreenLoadLines(VentSettings s, int quality)
    {
        if (!s.HasCore && s.StrandCount == 0)
            return;
        long now = Environment.TickCount64;
        if (now >= _screenNextMs)
        {
            _screenNextMs = now + 250;
            Camera? camera = Program.GetCamera();
            double fov = camera?.GetFieldOfView() ?? VentScreen.DefaultFovRad;
            _screenHeight = camera is { } c && c.FramebufferSize.Y > 0 ? c.FramebufferSize.Y : VentScreen.DefaultScreenHeight;
            double d = VentEmitters.LastControlledDistance;
            _screenDistance = d > 0.0 ? d : VentScreen.DefaultDistanceM;
            double rho = VentGeometry.SeaLevelDensity, pressure = 101_325.0, g = 9.81;
            _screenWind = 0.0;
            Vehicle? v = Program.ControlledVehicle;
            if (v != null && !v.IsDisposed)
            {
                ref readonly PhysicsEnvironment env = ref v.PhysicsEnvironment;
                rho = env.AtmosphericDensity;
                pressure = env.AtmosphericPressure;
                double gv = env.GravitationBub.Length();
                if (double.IsFinite(gv) && gv > 0.0)
                    g = gv;
                if (VentEmitters.FirstBody(v) is { } body && VentEmitters.LeeAzimuth(v, body, out double cross) is { } lee)
                {
                    // The air streams along the vent's axis by the cosine of the vent's angle from the lee side.
                    double off = s.AutoLee ? s.AzimuthDeg : s.AzimuthDeg - lee;
                    _screenWind = cross * Math.Max(0.0, Math.Cos(off * Math.PI / 180.0));
                }
            }
            (double k, double sink) = VentScreen.AirOf(s, rho, pressure, g);
            double pixelM = VentScreen.LowResPixelM(_screenDistance, fov, _screenHeight);
            _screen = VentScreen.Estimate(VentScreen.LayersOf(s, quality, _screenDistance, pixelM), k, sink,
                VentScreen.TilesPerMetre(_screenDistance, fov, _screenHeight), _screenWind);
        }
        VentScreenLoad r = _screen;
        if (!r.Valid)
            return;
        string where = Fmt("{0:0} m{1}, {2} px high, side-on{3}", _screenDistance, VentEmitters.LastControlledDistance > 0.0 ? "" : " (no vent up: assumed)", _screenHeight,
            _screenWind > 1.0 ? Fmt(", {0:0} m/s of air along the vent", _screenWind) : ", still air");
        Hint(Fmt("Renderer (estimate at {0}): busiest screen tile ~{1:0} particles, ~{2:0} % of the visible ones past its {3} kept (core {4:0} %); ~{5:0} spheres per ray at the densest ({6} marched).",
            where, r.Peak, 100.0 * r.VisibleDropped, VentScreen.MaxPerTile, 100.0 * r.CoreDropped, r.PeakDepth, VentScreen.MaxPerRay));
        if (r.VisibleDropped > VentScreen.WarnDropped || r.CoreDropped > VentScreen.WarnDropped)
            Colored(WarnInk, "Renderer: over its per-tile cap, so particles drop out in 32-pixel blocks and flicker, the small core ones first. Fewer or shorter-lived particles, a lower grow end or peak, or a nearer LOD. More flow makes it worse.");
        else if (r.PeakDepth > 1.5 * VentScreen.MaxPerRay)
            Colored(WarnInk, Fmt("Renderer: ~{0:0} spheres per ray where it is densest, past the {1} the raymarch keeps: the faintest are left out there. Fewer or smaller particles.", r.PeakDepth, VentScreen.MaxPerRay));
    }

    private static bool Placement(VentSettings s)
    {
        bool changed = false;
        Hint("Body part frame: +X nose, -Z back (lee in the belly-flop), +Y starboard.");
        changed |= ImGui.SliderFloat("Station X, m##KsaVentX", ref s.StationX, (float)-VentSettings.HalfLengthM, (float)VentSettings.HalfLengthM, "%.2f");
        if (ImGui.Button("Skirt -13.5##KsaVentSkirt", (float2?)null))
        {
            s.StationX = -13.5f;
            changed = true;
        }
        ImGui.SameLine();
        if (ImGui.Button("Tank vent -10.5##KsaVentTank", (float2?)null))
        {
            s.StationX = -10.5f;
            changed = true;
        }
        changed |= ImGui.SliderFloat("Azimuth, deg##KsaVentAz", ref s.AzimuthDeg, -180f, 180f, "%.1f");
        changed |= ImGui.SliderFloat("Standoff, m##KsaVentStandoff", ref s.StandoffM, 0f, 2f, "%.2f");
        changed |= ImGui.SliderFloat("Aft cant, deg##KsaVentCant", ref s.CantDeg, 0f, 45f, "%.1f");
        changed |= ImGui.Checkbox("Mirror pair (plus and minus azimuth)##KsaVentMirror", ref s.MirrorPair);
        ImGui.SameLine();
        if (ImGui.Button("Chill vents: 35 deg pair##KsaVentChill", (float2?)null))
        {
            s.AzimuthDeg = 35f;
            s.MirrorPair = true;
            changed = true;
        }
        changed |= ImGui.Checkbox("Auto lee side##KsaVentAutoLee", ref s.AutoLee);
        ImGui.SameLine();
        ImGui.SetNextItemWidth(ImGui.GetFontSize() * 8f);
        changed |= ImGui.SliderFloat("tau, s##KsaVentTau", ref s.AutoLeeTau, 0.05f, 5f, "%.2f");

        Vehicle? v = Program.ControlledVehicle;
        Part? body = VentEmitters.FirstBody(v);
        if (s.AutoLee)
        {
            if (v != null && body != null)
            {
                double? lee = VentEmitters.LeeAzimuth(v, body, out double cross);
                Hint(lee is { } l
                    ? Fmt("Now: lee at {0:0} deg, cross-flow {1:0} m/s. The azimuth is an offset from it.", l, cross)
                    : Fmt("Now: cross-flow {0:0} m/s, under 5 m/s or under 100 Pa: the fixed azimuth.", cross));
            }
            else
            {
                Hint("Auto lee: no Starship body on the controlled craft.");
            }
        }

        VentPose pose = VentGeometry.At(s, s.AzimuthDeg);
        Hint(Fmt("Spawn centre ({0:0.00}, {1:0.00}, {2:0.00}), over the skin at ({3:0.00}, {4:0.00}, {5:0.00}), normal ({6:0.000}, {7:0.000}, {8:0.000}){9}.",
            pose.Position.X, pose.Position.Y, pose.Position.Z, pose.SkinPoint.X, pose.SkinPoint.Y, pose.SkinPoint.Z,
            pose.Normal.X, pose.Normal.Y, pose.Normal.Z, s.AutoLee ? ", before the lee offset" : ""));
        return changed;
    }

    private static void CopyButtons(VentSettings s)
    {
        if (ImGui.Button("Copy values##KsaVentCopyLine", (float2?)null))
            ImGui.SetClipboardText(VentSettingsText.CopyLine(s));
        ImGui.SameLine();
        Hint("One line of key=value pairs.");
        if (ImGui.Button("Copy XML##KsaVentCopyXml", (float2?)null))
            ImGui.SetClipboardText(VentSettingsText.CopyXml(s));
        ImGui.SameLine();
        Hint("Both emitter blocks (strands, core) for mod/KSAStarshipVents.xml.");
        if (ImGui.Button("Copy TOML##KsaVentCopyToml", (float2?)null))
            ImGui.SetClipboardText(VentSettingsText.CopyToml(s));
        ImGui.SameLine();
        Hint("The placement as a [[vent]] table.");
        if (VentFeature.SettingsPath is { } path)
            Hint("Saved to " + path + ", which wins over the templates while it exists. To ship a look, paste the whole Copy XML over both blocks in mod/KSAStarshipVents.xml: it is where the window starts with no settings file, and what Defaults goes back to.");
        else
            Hint("No settings file: the tuning is kept in memory only.");
    }

    #endregion

    #region Widgets

    // A slider over its knob's own range, so the window and the clamp never disagree.
    private static bool Slider(string label, ref float value, string key, string format)
    {
        VentKnob? k = VentSettings.Knob(key);
        return ImGui.SliderFloat(label, ref value, k?.Min ?? 0f, k?.Max ?? 1f, format);
    }

    // A min/max pair over the range of the min's knob (both of a pair share one).
    private static bool Pair(string label, string id, ref float min, ref float max, string minKey, string format)
    {
        VentKnob? k = VentSettings.Knob(minKey);
        float lo = k?.Min ?? 0f, hi = k?.Max ?? 1f;
        float w = ImGui.GetFontSize() * 7f;
        ImGui.SetNextItemWidth(w);
        bool changed = ImGui.SliderFloat("##" + id + "Min", ref min, lo, hi, format);
        ImGui.SameLine();
        ImGui.SetNextItemWidth(w);
        changed |= ImGui.SliderFloat(label + "##" + id + "Max", ref max, lo, hi, format);
        return changed;
    }

    private static bool Envelope(string label, string id, ref float start, ref float peak, ref float at, ref float end, float hi)
    {
        float w = ImGui.GetFontSize() * 3.6f;
        ImGui.SetNextItemWidth(w);
        bool changed = ImGui.SliderFloat("##" + id + "Start", ref start, 0f, hi, "%.2f");
        ImGui.SameLine();
        ImGui.SetNextItemWidth(w);
        changed |= ImGui.SliderFloat("##" + id + "Peak", ref peak, 0f, hi, "%.2f");
        ImGui.SameLine();
        ImGui.SetNextItemWidth(w);
        changed |= ImGui.SliderFloat("##" + id + "At", ref at, 0f, 1f, "%.2f");
        ImGui.SameLine();
        ImGui.SetNextItemWidth(w);
        changed |= ImGui.SliderFloat(label + "##" + id + "End", ref end, 0f, hi, "%.2f");
        return changed;
    }

    private static void Line(string text) => ImGui.TextWrapped(Escape(text));

    private static void Hint(string text)
    {
        ImGui.PushTextWrapPos(0f);
        ImGui.TextDisabled(Escape(text));
        ImGui.PopTextWrapPos();
    }

    private static void Colored(float4 ink, string text)
    {
        ImGui.PushTextWrapPos(0f);
        ImGui.TextColored(in ink, Escape(text));
        ImGui.PopTextWrapPos();
    }

    private static string Escape(string text) => text.Replace("%", "%%");

    private static string Fmt(string format, params object[] args) => string.Format(Inv, format, args);

    #endregion
}
