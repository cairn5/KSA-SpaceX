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
        ImGui.SetNextWindowSize(new float2(440f, 0f), ImGuiCond.FirstUseEver);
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
        changed |= PresetButton("Belly-flop##KsaVentP1", s, VentPreset.BellyFlop);
        ImGui.SameLine();
        changed |= PresetButton("Pad boil-off##KsaVentP2", s, VentPreset.PadBoilOff);
        ImGui.SameLine();
        changed |= PresetButton("Vacuum##KsaVentP3", s, VentPreset.Vacuum);
        ImGui.SameLine();
        changed |= PresetButton("Defaults##KsaVentP4", s, VentPreset.Defaults);

        ImGui.Separator();
        StatusLines(s);
        ImGui.Separator();

        if (ImGui.CollapsingHeader("Flow##KsaVentFlowH", ImGuiTreeNodeFlags.DefaultOpen))
        {
            changed |= ImGui.SliderFloat("Flow, puffs/s##KsaVentFlow", ref s.Flow, 0f, 120f, "%.1f");
            Hint(Fmt("~{0:0.0} kg/s ({1} puffs per kg/s, display only)", s.Flow / VentSettings.PuffsPerKgPerS, VentSettings.PuffsPerKgPerS));
            changed |= ImGui.SliderFloat("Exit speed, m/s##KsaVentSpeed", ref s.ExitSpeed, 0f, 300f, "%.1f");
            changed |= ImGui.SliderFloat("Speed jitter, m/s##KsaVentJitter", ref s.SpeedJitter, 0f, JitterSliderMax(s), "%.1f");
            changed |= ImGui.SliderFloat("Spread, deg##KsaVentSpread", ref s.SpreadDeg, 0f, 90f, "%.1f");
            changed |= ImGui.SliderFloat("Vent radius, m##KsaVentRadius", ref s.VentRadius, 0.05f, 2f, "%.2f");
            Hint("Jitter is kept under 0.9 of the exit speed. Spread is the Fountain cone's half-angle.");
        }
        if (ImGui.CollapsingHeader("Air response##KsaVentAirH", ImGuiTreeNodeFlags.DefaultOpen))
        {
            changed |= ImGui.SliderFloat("Density, kg/m3##KsaVentDensity", ref s.GasDensity, 0.2f, 8f, "%.2f");
            changed |= ImGui.SliderFloat("Drag, 1/s at sea level##KsaVentDrag", ref s.Drag, 0f, 5f, "%.2f");
            Hint("0.4 rises, 1.225 hangs, above 1.225 sinks. Neither does anything under 100 Pa.");
        }
        if (ImGui.CollapsingHeader("Look##KsaVentLookH"))
        {
            changed |= Pair("Lifetime min/max, s", "KsaVentLife", ref s.LifeMin, ref s.LifeMax, 0.5f, 30f, "%.1f");
            changed |= Pair("Size min/max, m", "KsaVentSize", ref s.SizeMin, ref s.SizeMax, 0.1f, 5f, "%.2f");
            changed |= Envelope("Grow start/peak/at/end", "KsaVentGrow", ref s.GrowStart, ref s.GrowPeak, ref s.GrowPeakAt, ref s.GrowEnd, 20f);
            changed |= Envelope("Alpha start/peak/at/end", "KsaVentAlpha", ref s.AlphaStart, ref s.AlphaPeak, ref s.AlphaPeakAt, ref s.AlphaEnd, 1f);
            changed |= ImGui.SliderFloat("Opacity##KsaVentOpacity", ref s.Opacity, 0f, 3f, "%.2f");
            changed |= ImGui.SliderFloat("Brightness##KsaVentBright", ref s.Brightness, 0.2f, 3f, "%.2f");
            Hint("Size is the radius at birth. Envelopes and opacity restyle the puffs already out; the rest apply to new puffs.");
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

    // The jitter's slider ends at the lower of the knob's range and 0.9 of the exit speed, so no part of it snaps back.
    private static float JitterSliderMax(VentSettings s)
    {
        float knobMax = VentSettings.Knob("speed_jitter")?.Max ?? float.MaxValue;
        return MathF.Max(MathF.Min(knobMax, s.JitterCeiling), 0.01f);
    }

    private static void StatusLines(VentSettings s)
    {
        VentEmitters.VentStatus st = VentEmitters.Status();
        if (VentEmitters.Failed)
            Colored(BadInk, "Stopped after an error (the game log has it): " + (VentEmitters.LastError ?? "unknown"));
        if (!VentFeature.TemplateLoaded)
            Colored(BadInk, "Template " + VentSettings.TemplateId + " not loaded: is KSAStarshipVents.xml in mod.toml? Nothing spawns.");
        if (!GameSettings.Current.Graphics.Particles)
            Colored(WarnInk, "Particles are off in Settings > Graphics: nothing spawns.");

        string mode = VentFeature.HookFallback ? "GUI fallback (hook not firing)" : VentEmitters.PostfixSeen ? "per-frame hook" : "hook not seen yet";
        Line(Fmt("{0} vent(s) live, slots used {1}/{2} (high-water), ~{3:0} live. Pool misses {4}. {5}.",
            st.Live, st.HighWater, st.Cap, st.LiveEstimate, VentEmitters.PoolMisses, mode));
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
            Line(Fmt("Air {0:0} Pa: vacuum (under 100 Pa). No drag, full gravity: the puffs co-orbit with the craft.", env.AtmosphericPressure));
        }
        else
        {
            string buoy = air.BuoyancyFactor >= 0.0 ? Fmt("buoyancy {0:0.00} g down", air.BuoyancyFactor) : Fmt("buoyancy {0:0.00} g up", -air.BuoyancyFactor);
            string sink = double.IsFinite(air.SinkSpeed) ? Fmt("{0} ~{1:0.0} m/s", air.SinkSpeed >= 0.0 ? "sink" : "rise", Math.Abs(air.SinkSpeed)) : "no drag";
            string jet = double.IsFinite(air.JetLength) ? Fmt("jet ~{0:0} m", air.JetLength) : "jet unbounded";
            Line(Fmt("Air {0:0.000} kg/m3 at {1:0.0} kPa: {2}, {3}, {4}.", air.DensityUsed, env.AtmosphericPressure / 1000.0, buoy, sink, jet));
        }

        float dt = VentEmitters.LastDt;
        if (dt > 0f && s.LifeMax <= dt)
            Colored(WarnInk, "Warp: the lifetime is not longer than the step, so no puffs.");
        int cap = st.Live > 0 ? st.Cap / st.Live : VentSettings.TemplateMaxParticles / Math.Max(1, (int)GameSettings.Current.Graphics.ParticleQuality);
        double rate = VentGeometry.Budget(s.Flow, s.LifeMax, cap);
        if (rate < s.Flow - 1e-3)
            Colored(WarnInk, Fmt("Flow clamped to {0:0.0}/s by the particle cap ({1} per vent at this Particle Quality).", rate, cap));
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
        Hint("The emitter block for mod/KSAStarshipVents.xml.");
        if (ImGui.Button("Copy TOML##KsaVentCopyToml", (float2?)null))
            ImGui.SetClipboardText(VentSettingsText.CopyToml(s));
        ImGui.SameLine();
        Hint("The placement as a [[vent]] table.");
        if (VentFeature.SettingsPath is { } path)
            Hint("Saved to " + path + ", which wins over the template while it exists. To ship a look, paste Copy XML over the block in mod/KSAStarshipVents.xml: it is where the window starts with no settings file, and what Defaults goes back to.");
        else
            Hint("No settings file: the tuning is kept in memory only.");
    }

    #endregion

    #region Widgets

    private static bool Pair(string label, string id, ref float min, ref float max, float lo, float hi, string format)
    {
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
