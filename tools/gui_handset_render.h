/* Private handset frame capture and SDL drawing included by gui_sdl.c. */

typedef struct {
    DisplayState display;
    uint64_t rtc_mono, fiqs_raised, irqs_raised;
    double heap_used;
    const char *accessory_help;  // Static label from gui_accessory_help().
    const Dct3BatteryPack *battery_pack;
    GuiDeviceReadings inputs;
    GuiVehicle vehicle;
    uint32_t glow, buzzer_div;
    GuiAudioOutput audio_output;
    GuiMu4Jacks jacks;
    bool lcd_lit, keypad_lit, has_keypad_led, has_vibra;
    bool buzzer_on, vibra_on, qwerty, headset, pph_attached, charger_present;
} GuiHandsetFrame;

#include "gui_controls_render.h"
#include "gui_sim_render.h"

static void gui_capture_handset(GuiHandsetFrame *frame, struct Dct3Machine *mach)
{
    struct Mad2 *m = &mach->mad2;
    gui_sim_capture(mach);
    const int backlight = emu_led_bits(mach);
    const Dct3AudioAccessory accessory = machine_audio_accessory(mach);
    GuiMu4Jacks jacks;
    const char *accessory_help = gui_accessory_help(mach, &jacks);
    const GuiVehicle vehicle = gui_vehicle_capture(mach);
    *frame = (GuiHandsetFrame){
        .display = m->display,
        .vehicle = vehicle,
        .rtc_mono = m->rtc_mono,
        .fiqs_raised = m->fiqs_raised,
        .irqs_raised = m->irqs_raised,
        .heap_used = heap_shadow_used_d(m),
        .accessory_help = accessory_help,
        .jacks = jacks,
        .audio_output = vehicle.fitted ? GUI_AUDIO_VEHICLE :
                        jacks.stereo ? GUI_AUDIO_STEREO :
                        accessory == DCT3_ACCESSORY_HEADSET ? GUI_AUDIO_HEADSET :
                        dct3_audio_accessory_is_handsfree(accessory) ? GUI_AUDIO_HANDSFREE :
                        GUI_AUDIO_HANDSET,
        .battery_pack = m->model ? model_battery_pack(m->model->battery.pack) : NULL,
        .inputs = g_controls.open && m->model ? gui_device_readings(mach) : (GuiDeviceReadings){0},
        .glow = emu_led_rgb(m, 0),
        .buzzer_div = emu_buzzer_div(m),
        .lcd_lit = (backlight & 1) != 0,
        .keypad_lit = (backlight & 2) != 0,
        .has_keypad_led = !(m->model && m->model->led.no_kbd_led),
        .has_vibra = !(m->model && m->model->led.no_vibra),
        .buzzer_on = emu_buzzer_on(m),
        .vibra_on = emu_vibra_on(m),
        .qwerty = m->model && m->model->keypad.family == KP_FAMILY_5510,
        .headset = accessory == DCT3_ACCESSORY_HEADSET,
        .pph_attached = dct3_audio_accessory_is_handsfree(accessory) &&
                        dct3_audio_connector_is_janette(machine_audio_connector(mach)),
        .charger_present = m->ccont.charger_present,
    };
}

static void gui_draw_handset(const GuiHandsetFrame *frame)
{
    // Background (panel) charcoal.
    SDL_SetRenderDrawColor(g_ren, 18, 20, 24, 255);
    SDL_RenderClear(g_ren);
    if (frame->vehicle.fitted) gui_draw_vehicle(&frame->vehicle);

    // LCD panel. ON = dark, OFF = light; when the backlight LED is on, the glow
    // colour comes from the EmuHost facade (period-correct per profile: 5210
    // orange, 8250 blue, ...). 0 = no profile colour -> classic yellow-green.
    int lit = frame->lcd_lit;
    int keypad_lit = frame->keypad_lit;
    uint32_t glow = frame->glow;
    if (!glow) glow = 0x96C878;
    uint32_t glass_rgb = lit ? glow : 0x78826e;
    uint32_t ink_rgb = lit ? 0x142819 : 0x141919;
    if (g_shell) {
        glass_rgb = lit ? g_shell->lcd_lit : g_shell->lcd_unlit;
        ink_rgb = g_shell->lcd_ink;
    }
    unsigned brightness = frame->vehicle.fitted ? frame->vehicle.lcd_light : g_controls.brightness;
    if (lit && brightness < 100)
        glass_rgb = gui_light_colour(g_shell ? g_shell->lcd_unlit : 0x78826eu,
                                     glass_rgb, brightness);
    Uint8 off_r = glass_rgb >> 16, off_g = glass_rgb >> 8, off_b = glass_rgb;
    Uint8 on_r = ink_rgb >> 16, on_g = ink_rgb >> 8, on_b = ink_rgb;
    // Shell mode: the photo body first — the LCD + key highlights render on top of it.
    if (g_shell && g_shell_tex) {
        SDL_Rect dst = { 0, 0, shpx(g_shell->dw), shpx(g_shell->dh) };
        SDL_RenderCopy(g_ren, g_shell_tex, NULL, &dst);
        if (g_shell_legends && keypad_lit) {
            SDL_SetTextureAlphaMod(g_shell_legends, (Uint8)(255u * g_controls.brightness / 100u));
            SDL_RenderCopy(g_ren, g_shell_legends, NULL, &dst);
        }
        SDL_Rect glass = shell_rect(g_shell->glass);
        if (g_shell_glass) {
            SDL_SetTextureColorMod(g_shell_glass, off_r, off_g, off_b);
            SDL_RenderCopy(g_ren, g_shell_glass, NULL, &glass);
        }
    }

    int lx = g_lcd_x0, ly = g_lcd_y0;
    if (!lcd_texture_frame(&frame->display, frame->rtc_mono, off_r, off_g, off_b, on_r, on_g, on_b, lx, ly)) {
        // Fallback is intentionally the original draw path: it preserves the
        // renderer's old behavior if texture allocation, upload, or copy fails.
        SDL_SetRenderDrawColor(g_ren, off_r, off_g, off_b, 255);
        SDL_Rect lcd_bg = { lx, ly, g_lcd_dw, g_lcd_dh };
        SDL_RenderFillRect(g_ren, &lcd_bg);
        SDL_SetRenderDrawColor(g_ren, on_r, on_g, on_b, 255);
        // Shared unpack (mad2_lcd_px): DDRAM bit + the display-control transform —
        // the old inline unpack skipped blank/all-on/inverse, rendering stale DDRAM
        // during screen transitions (web/main.js applied it; the GUI didn't).
        // Dest mapping by integer division: exact in classic mode (dw = w*SCALE) and
        // handles the shell cutout's non-integer scale (the 3310's tall LCD pixels).
        for (int y = 0; y < g_lcd_h; ++y) {
            int dy0 = (y * g_lcd_dh) / g_lcd_h, dy1 = ((y + 1) * g_lcd_dh) / g_lcd_h;
            for (int x = 0; x < g_lcd_w; ++x) {
                if (mad2_lcd_px(&frame->display, x, y)) {
                    int dx0 = (x * g_lcd_dw) / g_lcd_w, dx1 = ((x + 1) * g_lcd_dw) / g_lcd_w;
                    SDL_Rect px = { lx + dx0, ly + dy0, dx1 - dx0, dy1 - dy0 };
                    SDL_RenderFillRect(g_ren, &px);
                }
            }
        }
    }

    // --- on-screen keypad (clickable; same matrix as the keyboard) ---
    if (g_shell) {
        // Shell mode: the photo already shows the keys — only mark a HELD key, with a
        // soft translucent highlight over its zone.
        SDL_SetRenderDrawBlendMode(g_ren, SDL_BLENDMODE_BLEND);
        for (int i = 0; i < KEYPAD_N; ++i) {
            if (!KEYPAD[i].held) continue;
            SDL_SetRenderDrawColor(g_ren, 0, 0, 0, 41);
            const ShellZone *zone = shell_key[i];
            for (int j = 0; j < zone->n_spans; ++j) {
                SDL_Rect row = shell_mask_span(zone->spans[j], SHELL_PCT);
                if (row.h && row.w) SDL_RenderFillRect(g_ren, &row);
            }
        }
        slide_draw(&g_slide,g_ren,(SDL_Rect){0,0,shpx(g_shell->dw),shpx(g_shell->dh)});
        SDL_SetRenderDrawBlendMode(g_ren, SDL_BLENDMODE_NONE);
    } else
    for (int i = 0; i < KEYPAD_N; ++i) {
        SDL_Rect* rc = &KEYPAD[i].rect;
        // button face: brighter when held
        if (KEYPAD[i].held) SDL_SetRenderDrawColor(g_ren, 90, 130, 90, 255);
        else                SDL_SetRenderDrawColor(g_ren, 46, 50, 58, 255);
        SDL_RenderFillRect(g_ren, rc);
        SDL_SetRenderDrawColor(g_ren, 90, 96, 104, 255);   // border
        SDL_RenderDrawRect(g_ren, rc);
        // centered label (8x8 font, scale 2)
        const int kfs = 2;
        int lw = (int)strlen(KEYPAD[i].label) * (8 * kfs + kfs) - kfs;
        int tx = rc->x + (rc->w - lw) / 2;
        int ty = rc->y + (rc->h - 8 * kfs) / 2;
        uint32_t ink = 0xdce4ec;
        if (frame->vehicle.fitted && keypad_lit)
            ink = gui_light_colour(ink, glow, frame->vehicle.key_light);
        SDL_SetRenderDrawColor(g_ren, ink >> 16, ink >> 8, ink, 255);
        draw_text(g_ren, tx, ty, KEYPAD[i].label, kfs);
    }

}

static void gui_draw_diagnostics(const GuiHandsetFrame *frame, long long step,
                                 const char *halt_reason)
{
    int lit = frame->lcd_lit, keypad_lit = frame->keypad_lit;
    int px0 = g_panel_x0, py = MARGIN + 22;
    const int fs = 2;                 // font scale
    const int lh = 8 * fs + 4;        // line height
    char line[128], hb[24];
    // True cycle total is mad2.rtc_mono (cpu->cycles is rebased/wrapped to dodge 32-bit
    // overflow, so it is NOT the running total). Derive emulated time from it.
    unsigned long long cyc = (unsigned long long)frame->rtc_mono;
    double secs = (double)frame->rtc_mono / 13.0e6;
    double heap_used = frame->heap_used;

#ifndef DCT3_RELEASE
    if (halt_reason && (!strncmp(halt_reason, "D3FP idle ", 10) ||
                        !strncmp(halt_reason, "D3FP busy ", 10))) {
        int busy = !strncmp(halt_reason + 5, "busy ", 5);
        g_charger_btn = g_dump_btn = g_keydump_btn = (SDL_Rect){0, 0, 0, 0};
        SDL_SetRenderDrawColor(g_ren, 210, 220, 230, 255);
        draw_text(g_ren, px0, py, "DCT3 FLASHER", fs); py += lh + 4;
        SDL_SetRenderDrawColor(g_ren, 120, 220, 120, 255);
        draw_text(g_ren, px0, py, halt_reason + 10, fs); py += 2 * lh;
        draw_text(g_ren, px0, py, busy ? "Connected" : "Parked", fs); py += lh;
        SDL_SetRenderDrawColor(g_ren, 160, 170, 180, 255);
        draw_text(g_ren, px0, py, "ARM boot ROM", fs); py += lh;
        snprintf(line, sizeof line, "LCD %s", hnum((double)frame->display.data_writes, hb, sizeof hb));
        draw_text(g_ren, px0, py, line, fs); py += 2 * lh;
        draw_text(g_ren, px0, py, busy ? "Keep flasher" : "Run from", fs); py += lh;
        draw_text(g_ren, px0, py, busy ? "connected" : "host or use", fs); py += lh;
        if (!busy) draw_text(g_ren, px0, py, frame->qwerty ? "F12 reboot" : "R reboot", fs);
        py += 2 * lh;
        draw_text(g_ren, px0, py, "F9 dump flash", fs); py += lh;
        draw_text(g_ren, px0, py, "ESC quit", fs);
        return;
    }
#endif
    /* Use the band below the landscape handset when the shell leaves
     * room. The schematic keypad uses the monitor column instead. */
    const bool below = frame->jacks.present && g_shell &&
                       g_panel_x0 >= 505 && shpx(g_shell->dh) + 116 <= g_win_h;
    if (frame->jacks.present) {
        const char *labels[] = {"MONO", "STEREO", "LINE IN"};
        const char *names[] = {"MONO HEADSET", "HEADPHONES", "LINE IN"};
        const char *shortcuts[] = {"F10", "Ctrl+F10", "Ctrl+F11"};
        const bool active[] = {frame->headset, frame->jacks.stereo, frame->jacks.line_in};
        const int x = below ? MARGIN : px0, y = below ? g_win_h - 109 : py;
        const int gap = below ? MARGIN : 4;
        const int width = below ? (g_panel_x0 - 5 * MARGIN) / 3 : (PANEL_W - 2 * gap) / 3;
        for (unsigned i = 0; i < 3; ++i) {
            SDL_Rect button = {x + (int)i * (width + gap), y, width, below ? 32 : lh};
            g_jack_btn[i] = button;
            gui_control_box(button, below ? names[i] : labels[i], active[i]);
            if (below)
                draw_text(g_ren, button.x + width - 35, y + 12, active[i] ? " IN" : "OUT", 1);
            SDL_SetRenderDrawColor(g_ren, 163, 176, 193, 255);
            draw_text(g_ren, button.x + 9, y + button.h + 6,
                      below && !i && frame->headset ? "F10   F11 Hook" : shortcuts[i], 1);
        }
    }
    if (frame->jacks.present && !below) {
        py += lh + 16;
    } else {
        SDL_SetRenderDrawColor(g_ren, 210, 220, 230, 255);
        draw_text(g_ren, px0, py, "DCT3 MONITOR", fs);
        py += lh + 4;
    }

    if (g_rtf_smooth >= 0.95)      SDL_SetRenderDrawColor(g_ren, 120, 220, 120, 255);
    else if (g_rtf_smooth >= 0.70) SDL_SetRenderDrawColor(g_ren, 220, 200, 120, 255);
    else                           SDL_SetRenderDrawColor(g_ren, 220, 120, 120, 255);
    snprintf(line, sizeof line, "rtf %.2fx", g_rtf_smooth);
    draw_text(g_ren, px0, py, line, fs); py += lh;

    snprintf(line, sizeof line, "step %s", hnum((double)step, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "cyc  %s", hnum((double)cyc, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, secs >= 60.0 ? "time %.1fm" : "time %.1fs",
             secs >= 60.0 ? secs / 60.0 : secs);
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "fiqs %s", hnum((double)frame->fiqs_raised, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "irqs %s", hnum((double)frame->irqs_raised, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "heap %s", hnum(heap_used, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "lcd  %s", hnum((double)frame->display.data_writes, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh + 4;

    // Output-device state row: backlight / keypad-LED / buzzer / vibra. Each glyph lights
    // green when its HAL line is asserted (emu_host facade), so every modelled output is
    // visible at a glance (the LCD panel itself also tints for the backlight). The buzzer
    // adds its divider-derived tone Hz; vibra shows when the ringer motor line is driven.
    { int has_kl = frame->has_keypad_led;   // model has a keypad LED?
      int has_vb = frame->has_vibra;     // model has a vibra motor?
      struct { const char* l; int on; int show; } outs[] = {
        { "BL", lit,   1      },   // LCD/EL backlight
        { "KL", keypad_lit,   has_kl },   // keypad LED (absent on the serial-keypad 5110)
        { "BZ", frame->buzzer_on, 1      },   // PWM buzzer/ringer
        { "VB", frame->vibra_on,  has_vb },   // vibra motor (absent on the 5110 NSE-1)
      };
      int ox = px0;
      for (int i = 0; i < 4; ++i) {
          if (!outs[i].show) continue;        // omit a glyph the model physically lacks
          if (outs[i].on) SDL_SetRenderDrawColor(g_ren, 120, 220, 120, 255);
          else            SDL_SetRenderDrawColor(g_ren,  70,  76,  84, 255);
          draw_text(g_ren, ox, py, outs[i].l, fs);
          ox += 3 * (8 * fs + fs);
      }
      py += lh;
      if (frame->buzzer_on && frame->buzzer_div) {
          SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);
          snprintf(line, sizeof line, "buzz %uHz", 13000000u / frame->buzzer_div);
          draw_text(g_ren, px0, py, line, fs);
      }
      py += lh + 4;
    }

    if (frame->vehicle.fitted) {
        g_charger_btn = (SDL_Rect){0};
        SDL_SetRenderDrawColor(g_ren, 163, 195, 211, 255);
        draw_text(g_ren, px0, py, frame->vehicle.ignition ? "Ignition on" : "Ignition off", fs);
        py += lh + 6;
    } else {
        const char *label = frame->charger_present ? "UNPLUG CHARGER" : "PLUG CHARGER";
        if (frame->pph_attached)
            label = frame->charger_present ? "POWER OFF KIT" : "POWER ON KIT";
        const int glyph = 8 * fs + fs;
        g_charger_btn = (SDL_Rect){px0, py, (int)strlen("UNPLUG CHARGER") * glyph + 14, lh + 6};
        if (frame->charger_present) SDL_SetRenderDrawColor(g_ren, 39, 63, 48, 255);
        else                        SDL_SetRenderDrawColor(g_ren, 46, 50, 58, 255);
        SDL_RenderFillRect(g_ren, &g_charger_btn);
        SDL_SetRenderDrawColor(g_ren, 90, 96, 104, 255);
        SDL_RenderDrawRect(g_ren, &g_charger_btn);
        SDL_SetRenderDrawColor(g_ren, 220, 228, 236, 255);
        draw_text(g_ren, px0 + 8, py + 5, label, fs);
        py += g_charger_btn.h + 6;
    }

    if (frame->battery_pack) {
        const Dct3BatteryPack *pack = frame->battery_pack;
        SDL_SetRenderDrawColor(g_ren, 150, 160, 170, 255);
        snprintf(line, sizeof line, "%s %u mAh", pack->part_number, (unsigned)pack->capacity_mah);
        draw_text(g_ren, px0, py, line, fs); py += lh;
        snprintf(line, sizeof line, "%s %u.%u V", pack->chemistry,
                 pack->nominal_mv / 1000u, pack->nominal_mv / 100u % 10u);
        draw_text(g_ren, px0, py, line, fs); py += lh + 4;
    }

    if (below) {
        const int y = g_win_h - 47;
        g_dump_btn = (SDL_Rect){MARGIN, y, 134, 24};
        g_keydump_btn = (SDL_Rect){MARGIN + g_dump_btn.x + g_dump_btn.w, y, 104, 24};
        gui_control_box(g_dump_btn, "F9 DUMP FLASH", false);
        gui_control_box(g_keydump_btn, "DUMP KEYS", false);
        SDL_SetRenderDrawColor(g_ren, 163, 176, 193, 255);
        draw_text(g_ren, g_keydump_btn.x + g_keydump_btn.w + 12, y + 8,
                  "F8 Pause  F12 Reset  Esc Quit", 1);
        if (halt_reason && *halt_reason) {
            SDL_SetRenderDrawColor(g_ren, 255, 170, 100, 255);
            snprintf(line, sizeof line, "%.55s", halt_reason);
        } else {
            snprintf(line, sizeof line, "%-28.28s %.27s", g_dump_status, g_keydump_status);
        }
        draw_text(g_ren, MARGIN, y + 30, line, 1);
    }
    if (g_paused) {
        SDL_SetRenderDrawColor(g_ren, 255, 220, 80, 255);
        draw_text(g_ren, px0, py, "** PAUSED **", fs);
    } else {
        SDL_SetRenderDrawColor(g_ren, 120, 200, 120, 255);
        draw_text(g_ren, px0, py, below && halt_reason && *halt_reason ? "stopped" : "running", fs);
    }
    if (below)
        return;
    py += lh + 4;

    SDL_SetRenderDrawColor(g_ren, 150, 160, 170, 255);
    draw_text(g_ren, px0, py, "click keypad", fs); py += lh;
    draw_text(g_ren, px0, py, "or kbd keys", fs);  py += lh;
    // 5510 QWERTY owns SPACE/R (phone spacebar/letter): pause/reboot are F8/F12 there.
    { int qw = frame->qwerty;
    draw_text(g_ren, px0, py, qw ? "F8 pause" : "SPACE pause", fs); py += lh;
    draw_text(g_ren, px0, py, qw ? "F12 reboot" : "R reboot", fs);  py += lh; }
    draw_text(g_ren, px0, py, "F9 dump flash", fs);py += lh;
    const char *accessory_help = frame->accessory_help;
    if (accessory_help) {
        const int help_scale = strlen(accessory_help) * (9 * fs) > PANEL_W ? 1 : fs;
        draw_text(g_ren, px0, py, accessory_help, help_scale);
        py += lh;
    }
    if (frame->headset) {
        draw_text(g_ren, px0, py, "F11 Hook", fs); py += lh;
    }
    draw_text(g_ren, px0, py, "ESC quit", fs);     py += lh + 6;

    // Dump-flash button: clickable panel row (hit-tested in the mouse handler)
    // + last-dump status underneath.
    {
        const char* bl = "[DUMP FLASH]";
        int bw = (int)strlen(bl) * (8 * fs + fs) - fs + 16;
        int bh = lh + 6;
        g_dump_btn.x = px0; g_dump_btn.y = py; g_dump_btn.w = bw; g_dump_btn.h = bh;
        SDL_SetRenderDrawColor(g_ren, 46, 50, 58, 255);
        SDL_RenderFillRect(g_ren, &g_dump_btn);
        SDL_SetRenderDrawColor(g_ren, 90, 96, 104, 255);
        SDL_RenderDrawRect(g_ren, &g_dump_btn);
        SDL_SetRenderDrawColor(g_ren, 220, 228, 236, 255);
        draw_text(g_ren, px0 + 8, py + 3, bl, fs);
        py += bh + 2;
        if (g_dump_status[0]) {
            SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);
            char ds[32];
            snprintf(ds, sizeof ds, "%.31s", g_dump_status);
            // wrap the status at panel width (~13 chars at fs=2)
            for (size_t i = 0; i < strlen(ds); i += 13) {
                char ln2[14]; size_t l2 = strlen(ds + i) < 13 ? strlen(ds + i) : 13;
                memcpy(ln2, ds + i, l2); ln2[l2] = 0;
                draw_text(g_ren, px0, py, ln2, fs); py += lh;
            }
        }
    }

    // Dump-keys button: clickable panel row (hit-tested in the mouse handler)
    // + last-dump status underneath. Dumps the always-on key ring, GSM
    // milestone notes and still-held keys to a timestamped JSON file whose
    // key objects stay REPLAY-compatible (net objects are skipped).
    {
        const char* bl = "[DUMP KEYS]";
        int bw = (int)strlen(bl) * (8 * fs + fs) - fs + 16;
        int bh = lh + 6;
        g_keydump_btn.x = px0; g_keydump_btn.y = py; g_keydump_btn.w = bw; g_keydump_btn.h = bh;
        SDL_SetRenderDrawColor(g_ren, 46, 50, 58, 255);
        SDL_RenderFillRect(g_ren, &g_keydump_btn);
        SDL_SetRenderDrawColor(g_ren, 90, 96, 104, 255);
        SDL_RenderDrawRect(g_ren, &g_keydump_btn);
        SDL_SetRenderDrawColor(g_ren, 220, 228, 236, 255);
        draw_text(g_ren, px0 + 8, py + 3, bl, fs);
        py += bh + 2;
        if (g_keydump_status[0]) {
            SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);
            char ds[32];
            snprintf(ds, sizeof ds, "%.31s", g_keydump_status);
            for (size_t i = 0; i < strlen(ds); i += 13) {
                char ln2[14]; size_t l2 = strlen(ds + i) < 13 ? strlen(ds + i) : 13;
                memcpy(ln2, ds + i, l2); ln2[l2] = 0;
                draw_text(g_ren, px0, py, ln2, fs); py += lh;
            }
        }
    }

    if (halt_reason && *halt_reason) {
        // A deliberate power-off is neutral. Colour harness faults red.
        int clean = (strstr(halt_reason, "POWER-OFF") != NULL) ||
                    (strstr(halt_reason, "powered off") != NULL) ||
                    (strstr(halt_reason, "budget") != NULL) ||
                    (strstr(halt_reason, "window closed") != NULL);
        if (clean) {
            SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);   // neutral/green
            draw_text(g_ren, px0, py, "STOPPED:", fs);
        } else {
            SDL_SetRenderDrawColor(g_ren, 255, 70, 70, 255);     // red fault
            draw_text(g_ren, px0, py, "FAULT:", fs);
        }
        py += lh;
        // wrap the reason at ~16 chars per line
        char buf[64]; size_t n = strlen(halt_reason);
        for (size_t i = 0; i < n; i += 16) {
            size_t len = n - i < 16 ? n - i : 16;
            memcpy(buf, halt_reason + i, len); buf[len] = 0;
            draw_text(g_ren, px0, py, buf, fs); py += lh;
        }
        // step + cyc, so the halt context is fully readable on-screen.
        SDL_SetRenderDrawColor(g_ren, 200, 205, 215, 255);
        snprintf(line, sizeof line, "@step %s", hnum((double)step, hb, sizeof hb));
        draw_text(g_ren, px0, py, line, fs); py += lh;
        snprintf(line, sizeof line, "@%s (%.1fs)", hnum((double)cyc, hb, sizeof hb), secs);
        draw_text(g_ren, px0, py, line, fs); py += lh;
    }

}

static void gui_draw_frame(const GuiHandsetFrame *frame, long long step,
                           const char *halt_reason)
{
    uint64_t render_started = g_gui_perf ? SDL_GetPerformanceCounter() : 0;
    if (g_gui_perf) ++g_perf.rendered_frames;
    gui_draw_handset(frame);
    if (!g_paused && (!halt_reason || !*halt_reason))
        rtf_sample(frame->rtc_mono);
    if (gui_rf_monitor_has_provider(&g_rf_monitor))
        gui_rf_monitor_draw_toggle(&g_rf_monitor, g_panel_x0, MARGIN, 1);
    gui_control_box(gui_settings_button(), g_controls.open ? "BACK" : "SETUP", g_controls.open);
    if (g_tray.host)
        gui_control_box(gui_sim_button(), "SIM", g_tray.open);
    memset(g_jack_btn, 0, sizeof g_jack_btn);
    if (g_tray.open)
        gui_draw_sim(frame->vehicle.fitted);
    else if (g_controls.open)
        gui_draw_controls(frame);
    else
        gui_draw_diagnostics(frame, step, halt_reason);

    const int rf_visible = gui_rf_monitor_panel_visible(&g_rf_monitor);
    if (rf_visible || g_gui_audio_meters)
        gui_host_status_update(rf_visible, !g_paused && (!halt_reason || !*halt_reason),
                               frame->audio_output);
    if (rf_visible)
        gui_rf_monitor_draw(&g_rf_monitor, g_panel_x0 + PANEL_W + GUI_RF_PANEL_GAP, MARGIN);

    // GUISHOT=<step>: capture the rendered window to a BMP once at that step (default
    // 6M when set to "1"). Lets the GUI be screenshotted headlessly / when the display
    // is locked (SDL_RenderReadPixels grabs the backbuffer regardless of visibility),
    // then converted to PNG and viewed. GUISHOT_OUT overrides the path.
    {
        if (g_guishot_at >= 0 && !g_guishot_done && step >= g_guishot_at) {
            int w = 0, h = 0; SDL_GetRendererOutputSize(g_ren, &w, &h);
            SDL_Surface* s = SDL_CreateRGBSurfaceWithFormat(0, w, h, 32, SDL_PIXELFORMAT_ARGB8888);
            if (s && SDL_RenderReadPixels(g_ren, NULL, SDL_PIXELFORMAT_ARGB8888, s->pixels, s->pitch) == 0) {
                const char* out = g_guishot_out; if (!out || !*out) out = "/tmp/gui_shot.bmp";
                SDL_SaveBMP(s, out);
                fprintf(stderr, "GUI: screenshot @step %lld -> %s\n", step, out);
            }
            if (s) SDL_FreeSurface(s);
            g_guishot_done = 1;
        }
    }

    if (g_gui_perf && render_started) {
        uint64_t elapsed = SDL_GetPerformanceCounter() - render_started;
        g_perf.render_ticks += elapsed;
        if (elapsed > g_perf.render_max_ticks) g_perf.render_max_ticks = elapsed;
    }
    {
        uint64_t present_started = g_gui_perf ? SDL_GetPerformanceCounter() : 0;
        SDL_RenderPresent(g_ren);
        if (g_gui_perf) {
            uint64_t elapsed = SDL_GetPerformanceCounter() - present_started;
            g_perf.present_ticks += elapsed;
            if (elapsed > g_perf.present_max_ticks) g_perf.present_max_ticks = elapsed;
        }
    }
}
