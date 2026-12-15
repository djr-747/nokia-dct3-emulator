/* SDL owner only. Access the mounted tray while gui_frame has the MCU
 * parked. No card, machine or File I/O is used by the drawing callback. */
#ifndef DCT3_GUI_SIM_H
#define DCT3_GUI_SIM_H

#include "sim_host.h"
#include <errno.h>

enum { TRAY_ROWS = 3, TRAY_NAME = 24, TRAY_PAGES_Y = 219 + 28 * TRAY_ROWS };
static struct {
    SimHost *host;
    SimFileList files;
    unsigned first;
    bool open, typing, inserted, pending, dirty, physical;
    char entry[TRAY_NAME + 1], name[SIM_NAME_SIZE], message[96];
    char profile[16], directory[SIM_PATH_SIZE];
} g_tray;

void gui_sim_bind(SimHost *host)
{
    memset(&g_tray, 0, sizeof g_tray);
    g_tray.host = host;
}

static SDL_Rect gui_sim_button(void)
{
    return (SDL_Rect){g_panel_x0 + PANEL_W - 124, MARGIN, 50, 16};
}

static SDL_Rect gui_sim_box(int row, int col, int num)
{
    int wide = (PANEL_W + 4) / num;
    return (SDL_Rect){g_panel_x0 + col * wide, row, wide - 4, 24};
}

static bool gui_sim_hit(SDL_Point p, int row, int col, int num)
{
    SDL_Rect rect = gui_sim_box(row, col, num);
    return SDL_PointInRect(&p, &rect);
}

static void gui_sim_notice(const char *text)
{
    snprintf(g_tray.message, sizeof g_tray.message, "%s", text);
}

static void gui_sim_list(void)
{
    snprintf(g_tray.directory, sizeof g_tray.directory, "%s", sim_store_root());
    if (!sim_store_list(&g_tray.files))
        gui_sim_notice(sim_store_error());
    else if (g_tray.files.truncated)
        gui_sim_notice("List truncated. Check folder");
    if (g_tray.first >= g_tray.files.count) g_tray.first = 0;
}

static void gui_sim_capture(const Mad2 *m)
{
    if (!g_tray.open || !g_tray.host) return;
    const SimStore *store = &g_tray.host->store;
    const SimState *st = &m->sim;
    g_tray.physical = st->reader != 0;
    g_tray.inserted = !!st->present;
    g_tray.pending = !!st->insert_cyc;
    g_tray.dirty = sim_store_dirty(store, &st->card);
    const char *app = st->card.media.application == SIM_PROFILE_OPTUS ? "Optus" :
                      st->card.media.application == SIM_PROFILE_TELSTRA ? "Telstra" : "Default";
    snprintf(g_tray.profile, sizeof g_tray.profile, "%s", app);
    const char *base = strrchr(store->path, '/');
    const char *name = store->imported ? "Imported (use Save As)" :
                       !store->path[0] ? "Unsaved card" : base ? base + 1 : store->path;
    snprintf(g_tray.name, sizeof g_tray.name, "%.*s", SIM_NAME_SIZE - 1, name);
}

static void gui_sim_typing(bool on)
{
    if (g_tray.typing == on) return;
    g_tray.typing = on;
    g_tray.entry[0] = '\0';
    if (on) SDL_StartTextInput();
    else SDL_StopTextInput();
}

static void gui_sim_save_as(const Mad2 *m)
{
    if (!g_tray.entry[0]) {
        gui_sim_notice("Enter a card name");
        return;
    }
    char path[SIM_PATH_SIZE], leaf[SIM_NAME_SIZE];
    snprintf(leaf, sizeof leaf, "%s.d3sim", g_tray.entry);
    if (!sim_store_path(path, leaf, 1) ||
        !sim_store_write(&g_tray.host->store, &m->sim.card, path)) {
        gui_sim_notice(sim_store_error());
        return;
    }
    gui_sim_typing(false);
    gui_sim_notice("Saved a separate copy");
    gui_sim_list();
}

static bool gui_sim_text(Mad2 *m, const SDL_Event *e)
{
    if (e->type == SDL_TEXTINPUT) {
        size_t n = strlen(g_tray.entry);
        for (const char *p = e->text.text; *p && n < TRAY_NAME; ++p) {
            if ((*p >= '0' && *p <= '9') || (*p >= 'a' && *p <= 'z') ||
                (*p >= 'A' && *p <= 'Z') || *p == '-' || *p == '_' || (*p == ' ' && n))
                g_tray.entry[n++] = *p;
        }
        g_tray.entry[n] = '\0';
        return true;
    }
    if (e->type == SDL_KEYDOWN) {
        SDL_Keycode k = e->key.keysym.sym;
        if (k == SDLK_ESCAPE) gui_sim_typing(false);
        if (k == SDLK_RETURN || k == SDLK_KP_ENTER) gui_sim_save_as(m);
        if (k == SDLK_BACKSPACE && *g_tray.entry)
            g_tray.entry[strlen(g_tray.entry) - 1] = '\0';
        return true;
    }
    return e->type == SDL_KEYUP || e->type == SDL_TEXTEDITING;
}

static bool gui_sim_event(Dct3Machine *mach, const SDL_Event *e)
{
    if (!g_tray.host) return false;
    Mad2 *m = &mach->mad2;
    if (g_tray.typing && gui_sim_text(m, e)) return true;
    bool click = e->type == SDL_MOUSEBUTTONDOWN && e->button.button == SDL_BUTTON_LEFT;
    SDL_Point p = click ? (SDL_Point){e->button.x, e->button.y} : (SDL_Point){-1, -1};
    SDL_Rect tab = gui_sim_button(), setup = gui_settings_button();
    SDL_Keycode k = e->type == SDL_KEYDOWN ? e->key.keysym.sym : SDLK_UNKNOWN;
    bool shift = k != SDLK_UNKNOWN && (e->key.keysym.mod & KMOD_SHIFT);
    if (SDL_PointInRect(&p, &tab) || (shift && k == SDLK_F9) ||
        (g_tray.open && k == SDLK_ESCAPE)) {
        if (!click && e->key.repeat) return true;
        g_controls.open = false;
        g_controls.drag = SLIDER_NONE;
        gui_sim_typing(false);
        g_tray.open = !g_tray.open;
        if (g_tray.open) {
            gui_sim_notice("Select a file to load it");
            gui_sim_list();
        }
        return true;
    }
    if (!g_tray.open) return false;
    if (SDL_PointInRect(&p, &setup) || (shift && k == SDLK_F8)) {
        gui_sim_typing(false);
        g_tray.open = false;
        return false;
    }
    if (!click || p.x < g_panel_x0 || p.x >= g_panel_x0 + PANEL_W || p.y < 30) return false;
    if (m->sim.reader) {
        gui_sim_notice("Physical reader in use");
        return true;
    }
    if (g_tray.typing) {
        if (gui_sim_hit(p, 113, 0, 2)) gui_sim_save_as(m);
        if (gui_sim_hit(p, 113, 1, 2)) gui_sim_typing(false);
        return true;
    }
    if (gui_sim_hit(p, 82, 0, 2)) {
        mad2_sim_set_present(m, !(m->sim.present || m->sim.insert_cyc));
        gui_sim_notice(m->sim.present ? "Card inserted" : "Removed. Can still save");
    } else if (gui_sim_hit(p, 82, 1, 2)) {
        if (!g_tray.host->store.path[0]) gui_sim_typing(true);
        else gui_sim_notice(sim_store_write(&g_tray.host->store, &m->sim.card, NULL)
                            ? "Card saved" : sim_store_error());
    } else if (gui_sim_hit(p, 113, 0, 2)) {
        gui_sim_typing(true);
        gui_sim_notice("Name without extension");
    } else if (gui_sim_hit(p, 113, 1, 2)) {
        gui_sim_notice("List updated");
        gui_sim_list();
    } else if (gui_sim_hit(p, TRAY_PAGES_Y, 0, 2)) {
        if (g_tray.first >= TRAY_ROWS) g_tray.first -= TRAY_ROWS;
    } else if (gui_sim_hit(p, TRAY_PAGES_Y, 1, 2)) {
        if (g_tray.first + TRAY_ROWS < g_tray.files.count) g_tray.first += TRAY_ROWS;
    } else {
        static const char *const names[] = {"Default", "Telstra", "Optus"};
        for (unsigned i = 0; i < 3; ++i) {
            if (gui_sim_hit(p, 162, (int)i, 3))
                gui_sim_notice(sim_host_change(g_tray.host, mach, 0, names[i])
                               ? "New SIM in tray" : sim_host_error());
        }
        for (unsigned i = 0; i < TRAY_ROWS && i + g_tray.first < g_tray.files.count; ++i) {
            if (!gui_sim_hit(p, 219 + 28 * (int)i, 0, 1)) continue;
            char path[SIM_PATH_SIZE];
            const char *name = g_tray.files.name[g_tray.first + i];
            gui_sim_notice(sim_store_path(path, name, 0) &&
                sim_host_change(g_tray.host, mach, 1, path) ? "Card loaded" : sim_host_error());
        }
    }
    return true;
}
#endif
