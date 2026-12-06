using Brutal.ImGuiApi;
using KSA;

namespace KSAStarbase;

/// <summary>
/// The KSAStarship menu, under the menu bar's "Mods" menu as other mods put theirs (ModernUI's Mods > ModernUI). The
/// stock game has no Mods menu: each mod opens <see cref="ModsLabel"/> from a postfix on Program.DrawProgramMenusHook,
/// and ImGui appends a menu submitted again with the same id in the same frame to the first one, so every mod that
/// uses the plain label "Mods" fills one menu, and the first to draw makes it. The same append lets each feature here
/// (vent, cameras, fuel) add its own entries from its own postfix: they all open <see cref="Label"/>.
///
/// While the menu is open it marks the menu bar in use, as every stock menu does: with the menu bar on auto-hide, the
/// bar and the dropdown would otherwise hide as soon as the mouse left the bar's line, and a click on the dropdown
/// could fall through to the 3D view.
/// </summary>
internal static class StarshipMenu
{
    /// <summary>The shared menu's label and id. It must stay exactly "Mods", with no ### suffix, to merge with the other mods'.</summary>
    internal const string ModsLabel = "Mods";

    internal const string Label = "KSAStarship###KsaStarshipMenu";

    /// <summary>Draws <paramref name="items"/> inside Mods > KSAStarship when that submenu is open. Every BeginMenu is paired with its EndMenu.</summary>
    internal static void Draw(Action items)
    {
        if (!ImGui.BeginMenu(ModsLabel))
            return;
        try
        {
            if (Program.MainViewport is IGameViewportLifecycle viewport)
                viewport.SetMenuBarInUse(true);
            if (!ImGui.BeginMenu(Label))
                return;
            try
            {
                items();
            }
            finally
            {
                ImGui.EndMenu();
            }
        }
        finally
        {
            ImGui.EndMenu();
        }
    }
}
