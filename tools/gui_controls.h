/* Physical controls for the native GUI. Called at the parked GUI boundary. */
#ifndef DCT3_GUI_CONTROLS_H
#define DCT3_GUI_CONTROLS_H

#include "gui_host_monitor.h"
#include "hw/cobba/cobba.h"

enum GuiSlider { SLIDER_NONE, SLIDER_LIGHT, SLIDER_LEVEL, SLIDER_SIGNAL };
enum { SIGNAL_MIN_DBM = -120, SIGNAL_MAX_DBM = -40 };

typedef struct {
    unsigned level, mv, current_ma;
    int dbm;
} GuiDeviceReadings;

static struct {
    bool open;
    enum GuiSlider drag;
    unsigned brightness;
    GuiHostMonitor monitor;
    GuiHostInputs sample;
} g_controls = {.brightness = 100, .sample = {-1, -1, 0}};

static int gui_cell_index(const CobbaRfState *rf)
{
    if (rf->radio.ncells <= 0 || rf->radio.ncells > RF_MAX_CELLS)
        return -1;
    if (!rf->bts_on)
        return 0;
    for (int i = 0; i < rf->radio.ncells; ++i)
        if (rf->radio.cell_arfcn[i] == rf->bts.cfg.arfcn)
            return i;
    return -1;
}

static GuiDeviceReadings gui_device_readings(const Dct3Machine *mach)
{
    const int index = gui_cell_index(&mach->cobba_rf);
    const CcontState *cc = &mach->mad2.ccont;
    const BatterySpec *spec = &mach->mad2.model->battery;
    unsigned ma = (cc->adc[7] * 1893u + 500u) / 1000u;
    if (spec->charger_circuit == DCT3_CHARGER_PSCC_NSE8)
        ma = cc->adc[3] > cc->adc[2] ? ((cc->adc[3] - cc->adc[2]) * 214u + 5u) / 10u : 0u;
    return (GuiDeviceReadings){
        .level = model_battery_percent(spec, cc->adc[2]),
        .mv = model_battery_voltage_mv(spec, cc->adc[2]), .current_ma = ma,
        .dbm = index < 0 ? 0 : mach->cobba_rf.radio.cell_dbm[index],
    };
}

static void gui_change_supply(Dct3Machine *mach, bool connected)
{
    if (connected != !!mach->mad2.ccont.charger_present)
        machine_set_charger_connected(mach, connected);
}

static void gui_change_level(Dct3Machine *mach, unsigned percent)
{
    Mad2 *m = &mach->mad2;
    const BatterySpec *spec = &m->model->battery;
    if (model_battery_percent(spec, m->ccont.adc[2]) != percent)
        mad2_set_battery_adc(m, model_battery_level_adc(spec, percent));
}

static void gui_change_signal(Dct3Machine *mach, int dbm)
{
    // Change the amplitude at the receiver. Leave the station and its clock alone.
    CobbaRfState *rf = &mach->cobba_rf;
    const int index = gui_cell_index(rf);
    if (index < 0)
        return;
    if (dbm < SIGNAL_MIN_DBM) dbm = SIGNAL_MIN_DBM;
    if (dbm > SIGNAL_MAX_DBM) dbm = SIGNAL_MAX_DBM;
    CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
    cobba_rf_cell_dbm_set(&owner, rf->radio.cell_arfcn[index], dbm);
}

static void gui_controls_poll(Dct3Machine *mach)
{
    GuiHostInputs *sample = &g_controls.sample;
    if (!gui_host_monitor_take(&g_controls.monitor, sample))
        return;
    if (!gui_vehicle(mach) && sample->percent >= 0)
        gui_change_level(mach, (unsigned)sample->percent);
    if (!gui_vehicle(mach) && sample->external >= 0)
        gui_change_supply(mach, sample->external != 0);
    if (sample->wifi_dbm)
        gui_change_signal(mach, sample->wifi_dbm);
}

static void gui_controls_manual(unsigned flag)
{
    gui_host_monitor_set(&g_controls.monitor, g_controls.monitor.enabled & ~flag);
}

static void gui_toggle_supply(Dct3Machine *mach, bool acp9)
{
    if (gui_vehicle(mach)) {
        gui_accessory_key(mach, SDLK_F11, true, KMOD_CTRL, NULL);
        return;
    }
    gui_controls_manual(GUI_HOST_POWER);
    if (acp9 && !mach->mad2.ccont.charger_present)
        machine_connect_acp9(mach);
    else
        gui_change_supply(mach, !mach->mad2.ccont.charger_present);
}

static SDL_Rect gui_settings_button(void)
{
    return (SDL_Rect){g_panel_x0 + PANEL_W - 70, MARGIN, 70, 16};
}

#include "gui_sim.h"

static SDL_Rect gui_slider_rect(enum GuiSlider slider)
{
    return (SDL_Rect){g_panel_x0 + 8, 93 + ((int)slider - 1) * 42, PANEL_W - 16, 20};
}

static SDL_Rect gui_mirror_button(int i)
{
    return (SDL_Rect){g_panel_x0, 255 + i * 31, PANEL_W, 27};
}

static SDL_Rect gui_supply_button(void)
{
    return (SDL_Rect){g_panel_x0, 204, PANEL_W, 27};
}

static void gui_drag_slider(Dct3Machine *mach, int x)
{
    const enum GuiSlider which = g_controls.drag;
    const SDL_Rect bar = gui_slider_rect(which);
    int span = bar.w - 1;
    int offset = x < bar.x ? 0 : x >= bar.x + bar.w ? span : x - bar.x;
    unsigned value = (unsigned)(offset * 100 + span / 2) / (unsigned)span;
    if (which == SLIDER_LIGHT) {
#ifdef DCT3_NME3
        if (machine_set_dimmer(mach, value)) return;
#endif
        g_controls.brightness = value;
    } else if (which == SLIDER_LEVEL) {
        gui_controls_manual(GUI_HOST_LEVEL);
        gui_change_level(mach, value);
    } else if (which == SLIDER_SIGNAL) {
        gui_controls_manual(GUI_HOST_WIFI);
        gui_change_signal(mach, SIGNAL_MIN_DBM +
            (offset * (SIGNAL_MAX_DBM - SIGNAL_MIN_DBM) + span / 2) / span);
    }
}

static bool gui_controls_event(Dct3Machine *mach, const SDL_Event *event)
{
    if (gui_sim_event(mach, event)) return true;
    if (event->type == SDL_KEYDOWN &&
        ((event->key.keysym.sym == SDLK_F8 && (event->key.keysym.mod & KMOD_SHIFT)) ||
         (g_controls.open && event->key.keysym.sym == SDLK_ESCAPE))) {
        if (!event->key.repeat)
            g_controls.open = !g_controls.open;
        g_controls.drag = SLIDER_NONE;
        return true;
    }
    if (event->type == SDL_WINDOWEVENT && (event->window.event == SDL_WINDOWEVENT_FOCUS_LOST ||
        event->window.event == SDL_WINDOWEVENT_LEAVE || event->window.event == SDL_WINDOWEVENT_HIDDEN))
        g_controls.drag = SLIDER_NONE;
    if (event->type == SDL_MOUSEMOTION && g_controls.drag) {
        if (event->motion.state & SDL_BUTTON_LMASK)
            gui_drag_slider(mach, event->motion.x);
        else
            g_controls.drag = SLIDER_NONE;
        return true;
    }
    if (event->type == SDL_MOUSEBUTTONUP && event->button.button == SDL_BUTTON_LEFT && g_controls.drag) {
        g_controls.drag = SLIDER_NONE;
        return true;
    }
    if (event->type != SDL_MOUSEBUTTONDOWN || event->button.button != SDL_BUTTON_LEFT)
        return false;
    SDL_Point p = {event->button.x, event->button.y};
    if (gui_vehicle_click(mach, p)) return true;
    SDL_Rect rect = gui_settings_button();
    if (SDL_PointInRect(&p, &rect)) {
        g_controls.open = !g_controls.open;
        return true;
    }
    if (!g_controls.open || p.x < g_panel_x0 || p.x >= g_panel_x0 + PANEL_W)
        return false;
    for (int i = SLIDER_LIGHT; i <= SLIDER_SIGNAL; ++i) {
        rect = gui_slider_rect((enum GuiSlider)i);
        if (SDL_PointInRect(&p, &rect)) {
            if (i == SLIDER_LEVEL && gui_vehicle(mach))
                return gui_accessory_key(mach, SDLK_F11, true, 0, NULL);
            g_controls.drag = (enum GuiSlider)i;
            gui_drag_slider(mach, p.x);
            return true;
        }
    }
    rect = gui_supply_button();
    if (SDL_PointInRect(&p, &rect))
        gui_toggle_supply(mach, false);
    for (int i = 0; i < 3; ++i) {
        if (gui_vehicle(mach) && (1u << i) != GUI_HOST_WIFI) continue;
        rect = gui_mirror_button(gui_vehicle(mach) ? 0 : i);
        if (SDL_PointInRect(&p, &rect)) {
            gui_host_monitor_set(&g_controls.monitor, g_controls.monitor.enabled ^ (1u << i));
            g_controls.sample = (GuiHostInputs){-1, -1, 0};
            break;
        }
    }
    return true;
}

#endif
