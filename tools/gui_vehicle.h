/* GM8B radio and AH89 handset. Input runs while the worker is parked.
 * The renderer only sees the captured contacts, outputs and reader state. */
#ifndef DCT3_GUI_VEHICLE_H
#define DCT3_GUI_VEHICLE_H

typedef struct {
    bool fitted, ignition, lifted;
    bool antenna, stereo_mute;
    unsigned dimmer, lcd_light, key_light;
    bool radio, handset, radio_active, handset_active;
} GuiVehicle;

static bool gui_vehicle(const Dct3Machine *mach)
{
    return mach->mad2.model && mach->mad2.model->asic.ignition_mask;
}

static GuiVehicle gui_vehicle_capture(const Dct3Machine *mach)
{
    GuiVehicle state = {0};
#ifdef DCT3_NME3
    if (gui_vehicle(mach)) {
        const Mad2 *m = &mach->mad2;
        const Rte2hjState *hs = &m->mbus.handset;
        state.fitted = true;
        state.dimmer = machine_dimmer(mach);
        if (!m->power_off) {
            state.lcd_light = m->display.handset.light;
            state.key_light = hs->key_light;
        }
        const MachineVehicleOutputs outputs = machine_vehicle_outputs(mach);
        state.antenna = outputs.antenna;
        state.stereo_mute = outputs.stereo_mute;
        state.ignition = !m->ignition_off;
        state.lifted = rte2hj_lifted(hs);
        state.radio = m->sim.present;
        state.handset = hs->reader.present;
        state.handset_active = !m->power_off && state.handset && hs->reader.selected;
        state.radio_active = !m->power_off && state.radio && m->sim.apdus &&
                             !state.handset_active;
    }
#else
    (void)mach;
#endif
    return state;
}

/* Reuse all seventeen contacts, keyboard shortcuts and hit testing.
 * The four navigation keys use the same height as two digit rows. */
static void gui_vehicle_layout(void)
{
    const int pitch = 112, row = KEY_H + KEY_GAP;
    int x = g_lcd_x0, y = g_lcd_y0 + g_lcd_dh + KEYPAD_TOP;
    static const KeyId digits[] = {
        KK_1, KK_2, KK_3, KK_4, KK_5, KK_6, KK_7, KK_8, KK_9, KK_STAR, KK_0, KK_HASH
    };
    for (int i = 0; i < KEYPAD_N; ++i) {
        KeyBtn *key = &KEYPAD[i];
        SDL_Rect r = {x, y, pitch - KEY_GAP, KEY_H};
        switch (key->id) {
        case KK_PWR:
            r.x = x + g_lcd_dw - r.w;
            r.y = MARGIN;
            break;
        case KK_SOFT1:
            key->label = "NAVI";
            r.x += pitch;
            r.h += row;
            break;
        case KK_SOFT2:
            r.h += row;
            break;
        case KK_UP:
        case KK_DOWN:
            r.x += 2 * pitch;
            if (key->id == KK_DOWN) r.y += row;
            break;
        default:
            for (unsigned j = 0; j < sizeof digits / sizeof digits[0]; ++j)
                if (digits[j] == key->id) {
                    r.x += (int)(j % 3) * pitch;
                    r.y += (int)(j / 3 + 2) * row;
                    break;
                }
            break;
        }
        key->rect = r;
    }
}

static SDL_Rect gui_vehicle_button(bool cradle)
{
    int y = g_lcd_y0 + g_lcd_dh + KEYPAD_TOP;
    return (SDL_Rect){g_lcd_x0 + 348, y + (cradle ? 68 : 0), g_lcd_dw - 348, 60};
}

static bool gui_vehicle_click(Dct3Machine *mach, SDL_Point p)
{
    if (!gui_vehicle(mach)) return false;
    SDL_Rect ignition = gui_vehicle_button(false), cradle = gui_vehicle_button(true);
    if (SDL_PointInRect(&p, &ignition))
        return gui_accessory_key(mach, SDLK_F11, true, KMOD_CTRL, NULL);
    if (SDL_PointInRect(&p, &cradle))
        return gui_accessory_key(mach, SDLK_F11, true, 0, NULL);
    return false;
}

#endif
