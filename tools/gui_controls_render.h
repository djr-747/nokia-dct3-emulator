/* Private SDL rendering. Read only the captured frame and the GUI's own state. */
#ifndef DCT3_GUI_CONTROLS_RENDER_H
#define DCT3_GUI_CONTROLS_RENDER_H

static uint32_t gui_light_colour(uint32_t unlit, uint32_t lit, unsigned percent)
{
    uint32_t result = 0;
    for (unsigned shift = 0; shift < 24; shift += 8) {
        unsigned a = (unlit >> shift) & 255u, b = (lit >> shift) & 255u;
        result |= ((a * (100u - percent) + b * percent + 50u) / 100u) << shift;
    }
    return result;
}

static void gui_control_box(SDL_Rect rect, const char *label, bool active)
{
    if (active)
        SDL_SetRenderDrawColor(g_ren, 32, 73, 65, 255);
    else
        SDL_SetRenderDrawColor(g_ren, 38, 44, 53, 255);
    SDL_RenderFillRect(g_ren, &rect);
    if (active)
        SDL_SetRenderDrawColor(g_ren, 88, 191, 159, 255);
    else
        SDL_SetRenderDrawColor(g_ren, 77, 89, 103, 255);
    SDL_RenderDrawRect(g_ren, &rect);
    SDL_SetRenderDrawColor(g_ren, 230, 237, 241, 255);
    draw_text(g_ren, rect.x + 9, rect.y + (rect.h - 8) / 2, label, 1);
}

static void gui_control_value(int y, const char *label, bool active)
{
    if (active)
        SDL_SetRenderDrawColor(g_ren, 134, 232, 199, 255);
    else
        SDL_SetRenderDrawColor(g_ren, 163, 176, 193, 255);
    int x = g_panel_x0 + PANEL_W - 9 - (int)strlen(label) * 9;
    draw_text(g_ren, x, y, label, 1);
}

static void gui_draw_slider(enum GuiSlider id, const char *label, const char *amount,
                            int percent, bool enabled)
{
    SDL_Rect bar = gui_slider_rect(id);
    SDL_SetRenderDrawColor(g_ren, 231, 236, 243, 255);
    draw_text(g_ren, bar.x, bar.y - 12, label, 1);
    gui_control_value(bar.y - 12, amount, enabled);
    SDL_Rect track = {bar.x, bar.y + 8, bar.w, 4};
    SDL_SetRenderDrawColor(g_ren, 54, 65, 78, 255);
    SDL_RenderFillRect(g_ren, &track);
    if (!enabled)
        return;
    int fill = percent < 0 ? 0 : percent > 100 ? 100 : percent;
    track.w = (fill * (bar.w - 1) + 50) / 100;
    SDL_SetRenderDrawColor(g_ren, 86, 196, 161, 255);
    SDL_RenderFillRect(g_ren, &track);
    SDL_Rect thumb = {bar.x + track.w - 4, bar.y + 3, 9, 14};
    SDL_SetRenderDrawColor(g_ren, 207, 247, 233, 255);
    SDL_RenderFillRect(g_ren, &thumb);
}

static void gui_vehicle_switch(bool cradle, bool on, const char *action)
{
    SDL_Rect r = gui_vehicle_button(cradle);
    gui_control_box(r, "", on);
    draw_text(g_ren, r.x + 12, r.y + 11, action, 2);
    SDL_SetRenderDrawColor(g_ren, 177, 196, 206, 255);
    draw_text(g_ren, r.x + 12, r.y + 39, cradle ? "F11  Cradle" : "Ctrl+F11  Ignition", 1);
}

static void gui_vehicle_reader(int x, int y, const char *name, bool present, bool selected)
{
    SDL_SetRenderDrawColor(g_ren, 181, 195, 208, 255);
    draw_text(g_ren, x, y, name, 1);
    if (selected) SDL_SetRenderDrawColor(g_ren, 123, 230, 189, 255);
    else SDL_SetRenderDrawColor(g_ren, 155, 165, 180, 255);
    draw_text(g_ren, x, y + 16, selected ? "In use" : present ? "Loaded" : "Empty", 2);
}

static void gui_vehicle_signal(int x, int y, const char *name, bool asserted)
{
    SDL_Rect lamp = {x, y, 8, 8};
    if (asserted) SDL_SetRenderDrawColor(g_ren, 123, 230, 189, 255);
    else SDL_SetRenderDrawColor(g_ren, 83, 95, 110, 255);
    SDL_RenderFillRect(g_ren, &lamp);
    SDL_SetRenderDrawColor(g_ren, 181, 195, 208, 255);
    draw_text(g_ren, x + 14, y, name, 1);
}

static void gui_draw_vehicle(const GuiVehicle *car)
{
    SDL_SetRenderDrawColor(g_ren, 223, 231, 239, 255);
    draw_text(g_ren, g_lcd_x0 + 4, MARGIN + 12, "Nokia 6090", 2);
    SDL_SetRenderDrawColor(g_ren, 148, 166, 185, 255);
    draw_text(g_ren, g_lcd_x0 + 200, MARGIN + 16, "NME-3  /  RTE-2HJ", 1);
    gui_vehicle_switch(false, car->ignition, car->ignition ? "Turn off" : "Turn on");
    gui_vehicle_switch(true, car->lifted, car->lifted ? "Replace" : "Lift");
    SDL_Rect lower = gui_vehicle_button(true);
    int x = lower.x + 12, y = lower.y + lower.h + 22;
    gui_vehicle_reader(x, y, "Handset SIM", car->handset, car->handset_active);
    gui_vehicle_reader(x, y + 52, "Radio SIM", car->radio, car->radio_active);
    gui_vehicle_signal(x, y + 100, "Antenna", car->antenna);
    gui_vehicle_signal(x + 99, y + 100, "Stereo mute", car->stereo_mute);
}

static void gui_draw_controls(const GuiHandsetFrame *frame)
{
    const GuiDeviceReadings *data = &frame->inputs;
    char value[64];
    SDL_SetRenderDrawColor(g_ren, 237, 243, 250, 255);
    draw_text(g_ren, g_panel_x0, 36, "Power & radio", 2);
    const GuiVehicle *car = &frame->vehicle;
    if (car->fitted) {
        snprintf(value, sizeof value, "Use menu 4-2-5-2 for dimming");
    } else {
        const Dct3BatteryPack *pack = frame->battery_pack;
        snprintf(value, sizeof value, "%s  %u mAh   %u.%02u V", pack ? pack->part_number : "Pack",
                 pack ? pack->capacity_mah : 0u, data->mv / 1000u, data->mv / 10u % 100u);
    }
    SDL_SetRenderDrawColor(g_ren, 169, 183, 200, 255);
    draw_text(g_ren, g_panel_x0 + 8, 60, value, 1);

    unsigned brightness = car->fitted ? car->dimmer : g_controls.brightness;
    snprintf(value, sizeof value, "%u%%", brightness);
    gui_draw_slider(SLIDER_LIGHT, car->fitted ? "Dash dimmer" : "Backlight", value, (int)brightness, true);
    if (car->fitted) {
        gui_control_box(gui_slider_rect(SLIDER_LEVEL),
                        car->lifted ? "Replace handset" : "Lift handset", car->lifted);
    } else {
        snprintf(value, sizeof value, "~%u%%", data->level);
        gui_draw_slider(SLIDER_LEVEL, "Battery", value, (int)data->level, true);
    }
    snprintf(value, sizeof value, "%d dBm", data->dbm);
    gui_draw_slider(SLIDER_SIGNAL, "Cell signal", data->dbm ? value : "No cell",
                    100 * (data->dbm - SIGNAL_MIN_DBM) / (SIGNAL_MAX_DBM - SIGNAL_MIN_DBM),
                    data->dbm != 0);

    if (car->fitted) {
        gui_control_box(gui_supply_button(), car->ignition ? "Turn ignition off" : "Turn ignition on",
                        car->ignition);
    } else {
        SDL_Rect supply = gui_supply_button();
        const char *action = frame->charger_present ? "Unplug charger" : "Plug charger";
        if (frame->pph_attached)
            action = frame->charger_present ? "Power off kit" : "Power on kit";
        gui_control_box(supply, action, frame->charger_present);
        snprintf(value, sizeof value, "%u mA", data->current_ma);
        gui_control_value(supply.y + 9, frame->charger_present ? value : "Unplugged", data->current_ma != 0);
    }

    SDL_SetRenderDrawColor(g_ren, 169, 183, 200, 255);
    draw_text(g_ren, g_panel_x0 + 8, 241, "Mirror this computer", 1);
    const char *names[] = {"Battery level", "External power", "Wi-Fi signal"};
    const GuiHostInputs *sample = &g_controls.sample;
    for (int i = 0; i < 3; ++i) {
        unsigned bit = 1u << i;
        if (car->fitted && bit != GUI_HOST_WIFI) continue;
        bool active = (g_controls.monitor.enabled & bit) != 0;
        SDL_Rect rect = gui_mirror_button(car->fitted ? 0 : i);
        gui_control_box(rect, names[i], active);
        const char *status = active ? "No data" : "Off";
        if (active && bit == GUI_HOST_LEVEL && sample->percent >= 0) {
            snprintf(value, sizeof value, "%d%%", sample->percent);
            status = value;
        } else if (active && bit == GUI_HOST_POWER && sample->external >= 0)
            status = sample->external ? "Plugged" : "On battery";
        else if (active && bit == GUI_HOST_WIFI && sample->wifi_dbm) {
            snprintf(value, sizeof value, "%d dBm", sample->wifi_dbm);
            status = value;
        }
        gui_control_value(rect.y + 9, status, active);
    }
    if (g_win_h >= 393) {
        SDL_SetRenderDrawColor(g_ren, 150, 164, 184, 255);
        draw_text(g_ren, g_panel_x0 + 8, 358, "Drag to set manually", 1);
        draw_text(g_ren, g_panel_x0 + 8, 376, "Shift+F8  Back", 1);
    }
}

#endif
