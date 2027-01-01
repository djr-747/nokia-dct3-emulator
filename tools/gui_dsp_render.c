/* Read-only native host audio, transport and DSP presentation. */
#ifdef DCT3_SDL
#include "gui_rf_monitor.h"
#include <inttypes.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#ifndef DCT3_RELEASE
#include "net/gsm_link_status.h"
#endif

static void draw_level(GuiRfMonitor *rf, int x, int y, int width,
                        const char *label, unsigned peak, int enabled)
{
    char line[80];
    double db = peak ? 20.0 * log10((double)peak / 32768.0) : -60.0;
    double fraction = (db + 60.0) / 60.0;
    if (fraction < 0.0) fraction = 0.0;
    if (fraction > 1.0) fraction = 1.0;
    SDL_SetRenderDrawColor(rf->renderer, enabled ? 200 : 110, enabled ? 215 : 125, 225, 255);
    rf->draw_text(rf->renderer, x, y, label, 1);
    if (!enabled) snprintf(line, sizeof line, "OFF");
    else if (!peak) snprintf(line, sizeof line, "SILENT");
    else snprintf(line, sizeof line, "%+.0f dBFS%s", db, peak >= 32700u ? " CLIP" : "");
    rf->draw_text(rf->renderer, x + width - 9 * (int)strlen(line), y, line, 1);
    for (unsigned segment = 0u; segment < 24u; ++segment) {
        SDL_Rect bar = { x + (int)(segment * (unsigned)width / 24u), y + 12,
                         width / 24 - 2, 8 };
        int lit = enabled && (double)segment / 24.0 < fraction;
        SDL_SetRenderDrawColor(rf->renderer,
            lit ? (segment >= 21u ? 245 : segment >= 17u ? 225 : 70) : 42,
            lit ? (segment >= 21u ? 85 : segment >= 17u ? 190 : 195) : 52,
            lit ? 100 : 64, 255);
        SDL_RenderFillRect(rf->renderer, &bar);
    }
}

void gui_host_render_status(GuiRfMonitor *rf, int x, int y)
{
    if (!rf || !rf->renderer || !rf->draw_text) return;
    static const char *states[] = {"DISABLED", "OFFLINE", "CONNECTING",
        "AUTHENTICATING", "REGISTERING PHONE", "ONLINE", "CONFIGURATION ERROR"};
    char line[96];
    SDL_Rect card = { x + 8, y, GUI_RF_PANEL_W - 16, 76 };
    SDL_SetRenderDrawColor(rf->renderer, 27, 35, 44, 255);
    SDL_RenderFillRect(rf->renderer, &card);
    GuiInternetStatus state = rf->host.internet;
    SDL_SetRenderDrawColor(rf->renderer,
        state == GUI_INTERNET_READY ? 90 : 215,
        state == GUI_INTERNET_CONFIG_ERROR ? 95 : 210, 160, 255);
    snprintf(line, sizeof line, "INTERNET LINK   %s",
             (unsigned)state < sizeof states / sizeof states[0] ? states[state] : "UNKNOWN");
    rf->draw_text(rf->renderer, x + 18, y + 7, line, 1);
    if (rf->host.internet_extension[0]) {
        snprintf(line, sizeof line, "EXT %s", rf->host.internet_extension);
        rf->draw_text(rf->renderer, x + 362, y + 7, line, 1);
    }
    const GuiHostStatus *host = &rf->host;
    const int left = x + 18, right = x + 362;
    const int top = y + 23, bottom = y + 50;
    if (host->mic_routed) {
        draw_level(rf, left, top, 318, "MIC  TO PHONE", host->mic_peak, 1);
    } else {
        SDL_SetRenderDrawColor(rf->renderer, 110, 125, 225, 255);
        rf->draw_text(rf->renderer, left, top, host->mic_enabled ? "MIC  CLOSED" : "MIC  OFF", 1);
    }
    draw_level(rf, left, bottom, 318, "BUZZER", host->buzzer_peak, host->speaker_enabled);
    if (host->audio_output == GUI_AUDIO_STEREO) {
        draw_level(rf, right, top, 318, "HEADSET L", host->headphone_peak[0], host->speaker_enabled);
        draw_level(rf, right, bottom, 318, "HEADSET R", host->headphone_peak[1], host->speaker_enabled);
    } else if (host->audio_output == GUI_AUDIO_VEHICLE) {
        draw_level(rf, right, top, 318, "HANDSET", host->speaker_peak, host->speaker_enabled);
        draw_level(rf, right, bottom, 318, "CAR SPEAKER", host->external_peak, host->speaker_enabled);
    } else {
        draw_level(rf, right, top, 318, "SPEAKER", host->speaker_peak, host->speaker_enabled);
        if (host->audio_output == GUI_AUDIO_HANDSET) {
            SDL_SetRenderDrawColor(rf->renderer, 130, 150, 165, 255);
            rf->draw_text(rf->renderer, right, bottom + 6, "HOST AUDIO / PEAK LEVELS", 1);
        } else {
            const char *label = host->audio_output == GUI_AUDIO_HEADSET ? "HEADSET" : "HANDS FREE";
            draw_level(rf, right, bottom, 318, label, host->external_peak, host->speaker_enabled);
        }
    }
}

void gui_link_status_update(const struct GsmLinkWorker *worker, const char *requested)
{
    GuiInternetStatus status = GUI_INTERNET_DISABLED;
#ifndef DCT3_RELEASE
    if (requested && requested[0] && strcmp(requested, "0")) {
        static const GuiInternetStatus phases[] = {
            GUI_INTERNET_OFFLINE, GUI_INTERNET_CONNECTING,
            GUI_INTERNET_AUTHENTICATING, GUI_INTERNET_REGISTERING,
            GUI_INTERNET_READY
        };
        unsigned phase = (unsigned)gsm_link_worker_phase(worker);
        status = !worker ? GUI_INTERNET_CONFIG_ERROR :
                 phase < sizeof phases / sizeof phases[0] ? phases[phase] : GUI_INTERNET_OFFLINE;
        char extension[GSM_LINK_EXTENSION_CAPACITY];
        if (gsm_link_worker_extension(worker, extension)) gui_internet_extension(extension);
    }
    else gui_internet_extension("");
#else
    (void)worker; (void)requested;
#endif
    gui_internet_status(status);
}

void gui_dsp_render_status(GuiRfMonitor *rf, int x, int y)
{
    char line[160];
    if (!rf || !rf->draw_text || !rf->monitor_enabled)
        return;
    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    if (rf->snapshot_valid && rf->snapshot.dsp.valid) {
        const GuiCosimDspStatus *dsp = &rf->snapshot.dsp;
        snprintf(line, sizeof line, "DSP PC %02X:%04X SP %04X %s INTM %u",
                 dsp->xpc, dsp->pc, dsp->sp, dsp->idle ? "IDLE" : "RUN",
                 (unsigned)((dsp->st1 >> 11) & 1u));
        rf->draw_text(rf->renderer, x, y, line, 1);
        snprintf(line, sizeof line,
                 "IRQ pending %04X known %04X mask %04X ST0 %04X ST1 %04X PMST %04X",
                 dsp->ifr, dsp->ifr_known, dsp->imr, dsp->st0, dsp->st1, dsp->pmst);
        rf->draw_text(rf->renderer, x, y + 14, line, 1);
    } else if (rf->snapshot_valid && rf->snapshot.event_dsp.rom_version) {
        const GuiCosimEventDspStatus *event = &rf->snapshot.event_dsp;
        const char *audio = event->rom4_traffic_audio_enabled ? "  TCH AUDIO GATE ON" : "";
        if (event->rom4_traffic_tx_power_staged) {
            snprintf(line, sizeof line, "HLE V2 ROM%u  %s  TCH TX POWER %u%s",
                     event->rom_version, event->phase, event->rom4_traffic_tx_power, audio);
        } else {
            snprintf(line, sizeof line, "HLE V2 ROM%u  %s%s", event->rom_version, event->phase, audio);
        }
        rf->draw_text(rf->renderer, x, y, line, 1);
        if (event->halt_short_word) {
            snprintf(line, sizeof line, "SHORT %04X  RTC %" PRIu64 "  MDI RD %02X WR %02X",
                     event->halt_short_word, event->halt_rtc,
                     event->mdi_consumer, event->mdi_producer);
        } else if (event->halted) {
            snprintf(line, sizeof line, "OP %02X LEN %u  RTC %" PRIu64 "  MDI RD %02X WR %02X",
                     event->halt_opcode, event->halt_length, event->halt_rtc,
                     event->mdi_consumer, event->mdi_producer);
        } else {
            char wake[32] = "NONE";
            if (event->next_wake != UINT64_MAX)
                snprintf(wake, sizeof wake, "%" PRIu64, event->next_wake);
            snprintf(line, sizeof line, "NEXT RTC %s  MDI RD %02X WR %02X %s  EVENT %04X",
                     wake, event->mdi_consumer, event->mdi_producer,
                     event->mdi_posted ? "POSTED" : "", event->short_event);
        }
        rf->draw_text(rf->renderer, x, y + 14, line, 1);
    } else if (rf->snapshot_valid) {
        rf->draw_text(rf->renderer, x, y, "DSP STATE UNAVAILABLE", 1);
    }
}
#endif
