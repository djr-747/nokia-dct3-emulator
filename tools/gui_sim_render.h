/* Draw from SDL-owned labels captured before the worker resumes. */
#ifndef DCT3_GUI_SIM_RENDER_H
#define DCT3_GUI_SIM_RENDER_H

static void gui_sim_label(int y, const char *label)
{
    char line[29];
    snprintf(line, sizeof line, "%.28s", label);
    SDL_SetRenderDrawColor(g_ren, 185, 202, 218, 255);
    draw_text(g_ren, g_panel_x0 + 3, y, line, 1);
}

static void gui_draw_sim(bool vehicle)
{
    char line[64];
    SDL_SetRenderDrawColor(g_ren, 235, 242, 251, 255);
    if (vehicle) {
        gui_control_box(gui_sim_box(30, 0, 2), "Radio SIM", !g_tray.handset);
        gui_control_box(gui_sim_box(30, 1, 2), "Handset SIM", g_tray.handset);
    } else {
        draw_text(g_ren, g_panel_x0, 35, "SIM cards", 2);
    }
    if (g_tray.physical) {
        gui_sim_label(64, "Physical SIM reader active");
        gui_sim_label(82, "Virtual cards unavailable");
        return;
    }
    snprintf(line, sizeof line, "%s  %s%s", g_tray.profile,
             g_tray.pending ? "Inserting" : g_tray.inserted ? "Inserted" : "Removed",
             g_tray.dirty ? " *" : "");
    gui_sim_label(56, g_tray.empty ? "Empty reader" : line);
    gui_sim_label(68, g_tray.empty ? "Choose a card below" : g_tray.name);
    if (g_tray.typing) {
        snprintf(line, sizeof line, "%s_", g_tray.entry);
        gui_control_box(gui_sim_box(82, 0, 1), line, true);
        gui_control_box(gui_sim_box(113, 0, 2), "Save copy", true);
        gui_control_box(gui_sim_box(113, 1, 2), "Cancel", false);
        gui_sim_label(153, "Enter to save, Esc to cancel");
        gui_sim_label(172, g_tray.message);
        return;
    }
    if (!g_tray.empty) {
        gui_control_box(gui_sim_box(82, 0, 2),
                        g_tray.pending || g_tray.inserted ? "Remove SIM" : "Insert SIM", false);
        gui_control_box(gui_sim_box(82, 1, 2), "Save", g_tray.dirty);
        gui_control_box(gui_sim_box(113, 0, 2), "Save As", false);
    }
    gui_control_box(gui_sim_box(113, 1, 2), "Refresh", false);
    gui_sim_label(146, "New SIM");
    gui_control_box(gui_sim_box(162, 0, 3), "Default", false);
    gui_control_box(gui_sim_box(162, 1, 3), "Telstra", false);
    gui_control_box(gui_sim_box(162, 2, 3), "Optus", false);
    snprintf(line, sizeof line, "%.18s   %u/%u", g_tray.directory,
             g_tray.files.count ? g_tray.first / TRAY_ROWS + 1 : 0,
             (g_tray.files.count + TRAY_ROWS - 1) / TRAY_ROWS);
    gui_sim_label(199, line);
    for (unsigned i = 0; i < TRAY_ROWS && i + g_tray.first < g_tray.files.count; ++i) {
        const char *leaf = g_tray.files.name[i + g_tray.first];
        snprintf(line, sizeof line, "%.26s", leaf);
        gui_control_box(gui_sim_box(219 + 28 * (int)i, 0, 1), line, !strcmp(leaf, g_tray.name));
    }
    if (!g_tray.files.count) gui_sim_label(235, "Save As to add a card here");
    gui_control_box(gui_sim_box(TRAY_PAGES_Y, 0, 2), "< Previous", false);
    gui_control_box(gui_sim_box(TRAY_PAGES_Y, 1, 2), "Next >", false);
    gui_sim_label(TRAY_PAGES_Y + 33, g_tray.message);
    if (g_win_h >= 374) gui_sim_label(362, "* Unsaved changes");
    if (g_win_h >= 390) gui_sim_label(378, "Shift+F9 or Esc to close");
}
#endif
