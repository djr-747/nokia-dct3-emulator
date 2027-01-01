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
    bool open, typing, inserted, pending, dirty, physical, handset, empty;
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

static void gui_sim_capture(const Dct3Machine *mach)
{
    if (!g_tray.open || !g_tray.host) return;
    SimHostSlot slot = sim_host_slot(g_tray.host, mach, g_tray.handset);
    if (!slot.store) {
        g_tray.handset = false;
        slot = sim_host_slot(g_tray.host, mach, false);
    }
    const SimStore *store = slot.store;
    g_tray.physical = slot.physical;
    g_tray.inserted = slot.present;
    g_tray.pending = !!slot.insert_cyc;
    g_tray.empty = !sim_image_size(slot.card);
    g_tray.dirty = sim_store_dirty(store, slot.card);
    const char *app = slot.card->media.application == SIM_PROFILE_OPTUS ? "Optus" :
                      slot.card->media.application == SIM_PROFILE_TELSTRA ? "Telstra" : "Default";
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

static void gui_sim_save_as(const Dct3Machine *mach)
{
    if (!g_tray.entry[0]) {
        gui_sim_notice("Enter a card name");
        return;
    }
    char path[SIM_PATH_SIZE], leaf[SIM_NAME_SIZE];
    snprintf(leaf, sizeof leaf, "%s.d3sim", g_tray.entry);
    if (!sim_store_path(path, leaf, 1) ||
        !sim_host_write(g_tray.host, mach, g_tray.handset, path)) {
        gui_sim_notice(sim_host_error());
        return;
    }
    gui_sim_typing(false);
    gui_sim_notice("Saved a separate copy");
    gui_sim_list();
}

static bool gui_sim_text(Dct3Machine *mach, const SDL_Event *e)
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
        if (k == SDLK_RETURN || k == SDLK_KP_ENTER) gui_sim_save_as(mach);
        if (k == SDLK_BACKSPACE && *g_tray.entry)
            g_tray.entry[strlen(g_tray.entry) - 1] = '\0';
        return true;
    }
    return e->type == SDL_KEYUP || e->type == SDL_TEXTEDITING;
}

static void gui_sim_changed(Dct3Machine *mach, bool ok, const char *notice)
{
#ifdef DCT3_NME3
    if (ok) machine_settle_parked_trays(mach);
#else
    (void)mach;
#endif
    gui_sim_notice(ok ? notice : sim_host_error());
}

static bool gui_sim_event(Dct3Machine *mach, const SDL_Event *e)
{
    if (!g_tray.host) return false;
    if (g_tray.typing && gui_sim_text(mach, e)) return true;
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
    if (mach->mad2.model && mach->mad2.model->sim_reader_order &&
        (gui_sim_hit(p, 30, 0, 2) || gui_sim_hit(p, 30, 1, 2))) {
        gui_sim_typing(false);
        g_tray.handset = gui_sim_hit(p, 30, 1, 2);
        gui_sim_notice("Select a file to load it");
        return true;
    }
    const SimHostSlot slot = sim_host_slot(g_tray.host, mach, g_tray.handset);
    if (!slot.store) return true;
    if (slot.physical) {
        gui_sim_notice("Physical reader in use");
        return true;
    }
    if (g_tray.typing) {
        if (gui_sim_hit(p, 113, 0, 2)) gui_sim_save_as(mach);
        if (gui_sim_hit(p, 113, 1, 2)) gui_sim_typing(false);
        return true;
    }
    if (!sim_image_size(slot.card) && (gui_sim_hit(p, 82, 0, 1) || gui_sim_hit(p, 113, 0, 2))) {
        gui_sim_notice("Create or load a card first");
        return true;
    }
    if (gui_sim_hit(p, 82, 0, 2)) {
        const bool insert = !(slot.present || slot.insert_cyc);
        gui_sim_changed(mach, sim_host_present(mach, g_tray.handset, insert),
                        insert ? "Card inserted" : "Removed. Can still save");
    } else if (gui_sim_hit(p, 82, 1, 2)) {
        if (!slot.store->path[0]) gui_sim_typing(true);
        else gui_sim_notice(sim_host_write(g_tray.host, mach, g_tray.handset, NULL)
                            ? "Card saved" : sim_host_error());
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
                gui_sim_changed(mach, sim_host_change_reader(g_tray.host, mach, g_tray.handset,
                                                             0, names[i]), "New SIM in tray");
        }
        for (unsigned i = 0; i < TRAY_ROWS && i + g_tray.first < g_tray.files.count; ++i) {
            if (!gui_sim_hit(p, 219 + 28 * (int)i, 0, 1)) continue;
            char path[SIM_PATH_SIZE];
            const char *name = g_tray.files.name[g_tray.first + i];
            gui_sim_changed(mach, sim_store_path(path, name, 0) &&
                sim_host_change_reader(g_tray.host, mach, g_tray.handset, 1, path), "Card loaded");
        }
    }
    return true;
}
#endif
