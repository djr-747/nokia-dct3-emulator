#ifdef DCT3_SDL

#include "gui_rf_monitor.h"
#include "gui_rf_monitor_tx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void rf_text(GuiRfMonitor *rf, int x, int y, const char *text, int scale)
{
    if (rf && rf->draw_text)
        rf->draw_text(rf->renderer, x, y, text, scale);
}

void gui_rf_render_texture_destroy(GuiRfMonitor *rf)
{
    if (rf->panel_tex) {
        SDL_DestroyTexture(rf->panel_tex);
        rf->panel_tex = NULL;
    }
    if (rf->waterfall_tex) {
        SDL_DestroyTexture(rf->waterfall_tex);
        rf->waterfall_tex = NULL;
    }
    if (rf->waterfall_fmt) {
        SDL_FreeFormat(rf->waterfall_fmt);
        rf->waterfall_fmt = NULL;
    }
    if (rf->tx_waterfall_tex) {
        SDL_DestroyTexture(rf->tx_waterfall_tex);
        rf->tx_waterfall_tex = NULL;
    }
    if (rf->tx_waterfall_fmt) {
        SDL_FreeFormat(rf->tx_waterfall_fmt);
        rf->tx_waterfall_fmt = NULL;
    }
    if (rf->overview_tex) {
        SDL_DestroyTexture(rf->overview_tex);
        rf->overview_tex = NULL;
    }
    if (rf->overview_fmt) {
        SDL_FreeFormat(rf->overview_fmt);
        rf->overview_fmt = NULL;
    }
    rf->waterfall_dirty = 1;
    rf->tx_waterfall_dirty = 1;
    rf->overview_dirty = 1;
    rf->panel_dirty = 1;
}

void gui_rf_render_texture_create(GuiRfMonitor *rf)
{
    gui_rf_render_texture_destroy(rf);
    if (!rf->renderer)
        return;
    rf->waterfall_fmt = SDL_AllocFormat(SDL_PIXELFORMAT_ARGB8888);
    rf->waterfall_tex = SDL_CreateTexture(rf->renderer, SDL_PIXELFORMAT_ARGB8888,
                                          SDL_TEXTUREACCESS_STREAMING,
                                          GUI_RF_WF_BINS, GUI_RF_WF_ROWS);
    if (rf->waterfall_fmt && rf->waterfall_tex)
        SDL_SetTextureBlendMode(rf->waterfall_tex, SDL_BLENDMODE_NONE);
    rf->tx_waterfall_fmt = SDL_AllocFormat(SDL_PIXELFORMAT_ARGB8888);
    rf->tx_waterfall_tex = SDL_CreateTexture(rf->renderer,
        SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STREAMING,
        GUI_RF_WF_BINS, GUI_RF_TX_WF_DISPLAY_ROWS);
    if (rf->tx_waterfall_fmt && rf->tx_waterfall_tex)
        SDL_SetTextureBlendMode(rf->tx_waterfall_tex, SDL_BLENDMODE_NONE);
    rf->overview_fmt = SDL_AllocFormat(SDL_PIXELFORMAT_ARGB8888);
    rf->overview_tex = SDL_CreateTexture(rf->renderer, SDL_PIXELFORMAT_ARGB8888,
                                         SDL_TEXTUREACCESS_STREAMING,
                                         GUI_RF_OVERVIEW_BINS,
                                         GUI_RF_OVERVIEW_DISPLAY_ROWS);
    if (rf->overview_fmt && rf->overview_tex)
        SDL_SetTextureBlendMode(rf->overview_tex, SDL_BLENDMODE_NONE);
    rf->panel_tex = SDL_CreateTexture(rf->renderer, SDL_PIXELFORMAT_ARGB8888,
                                      SDL_TEXTUREACCESS_TARGET,
                                      GUI_RF_PANEL_W, GUI_RF_PANEL_H);
    if (rf->panel_tex)
        SDL_SetTextureBlendMode(rf->panel_tex, SDL_BLENDMODE_NONE);
    rf->waterfall_dirty = 1;
    rf->tx_waterfall_dirty = 1;
    rf->overview_dirty = 1;
    rf->panel_dirty = 1;
}

static inline Uint32 rf_opaque_pixel(Uint8 red, Uint8 green, Uint8 blue)
{
    return 0xff000000u | ((Uint32)red << 16) | ((Uint32)green << 8) | (Uint32)blue;
}

static inline void rf_accumulate_peaks(uint8_t *peaks, const uint8_t *source,
                                       unsigned bins)
{
    for (unsigned bin = 0; bin < bins; ++bin)
        if (source[bin] > peaks[bin])
            peaks[bin] = source[bin];
}

static void gui_rf_tx_waterfall_row(const GuiRfMonitor *rf, unsigned display_y,
                                    Uint32 *pixels)
{
    uint8_t peaks[GUI_RF_WF_BINS] = {0};
    const uint8_t *values = peaks;
    int present = 0;
    int valid = 0;
    int gap = 0;
    if (rf->tx_waterfall_detail) {
        const unsigned age = GUI_RF_TX_WF_DISPLAY_ROWS - 1u - display_y;
        const unsigned row = (rf->tx_waterfall_head + GUI_RF_WF_ROWS - 1u - age) %
                             GUI_RF_WF_ROWS;
        values = rf->tx_waterfall[row];
        present = rf->tx_waterfall_present[row];
        valid = rf->tx_waterfall_valid[row];
        gap = rf->tx_waterfall_gap[row];
    } else if (rf->tx_overview_have_bucket) {
        const unsigned group = GUI_RF_TX_OVERVIEW_ROWS / GUI_RF_TX_WF_DISPLAY_ROWS;
        const unsigned delta = (GUI_RF_TX_WF_DISPLAY_ROWS - 1u - display_y) * group;
        if (rf->tx_overview_last_bucket >= delta) {
            const uint64_t end = rf->tx_overview_last_bucket - delta;
            const uint64_t start = end >= group - 1u ? end - (group - 1u) : 0u;
            for (uint64_t bucket = start;; ++bucket) {
                const unsigned row = (unsigned)(bucket % GUI_RF_TX_OVERVIEW_ROWS);
                if (rf->tx_overview_bucket[row] == bucket) {
                    present |= rf->tx_overview_present[row] != 0u;
                    valid |= rf->tx_overview_valid[row] != 0u;
                    gap |= rf->tx_overview_gap[row] != 0u;
                    rf_accumulate_peaks(peaks, rf->tx_overview[row], GUI_RF_WF_BINS);
                }
                if (bucket == end)
                    break;
            }
        }
    }

    if (!present || !valid) {
        Uint32 color = rf_opaque_pixel(35, 42, 52);
        if (gap && !valid)
            color = rf_opaque_pixel(115, 48, 44);
        else if (!present)
            color = rf_opaque_pixel(22, 27, 34);
        for (unsigned bin = 0; bin < GUI_RF_WF_BINS; ++bin)
            pixels[bin] = color;
        return;
    }
    for (unsigned bin = 0; bin < GUI_RF_WF_BINS; ++bin) {
        const uint8_t value = values[bin];
        pixels[bin] = rf_opaque_pixel((Uint8)(8 + value / 5u),
                                      (Uint8)(24 + value / 2u),
                                      (Uint8)(42 + value * 213u / 255u));
    }
}

static void gui_rf_render_tx_waterfall_upload(GuiRfMonitor *rf)
{
    if (!rf->tx_waterfall_tex || !rf->tx_waterfall_fmt ||
        !rf->tx_waterfall_dirty)
        return;
    for (unsigned display_y = 0u; display_y < GUI_RF_TX_WF_DISPLAY_ROWS; ++display_y)
        gui_rf_tx_waterfall_row(rf, display_y,
                                rf->tx_waterfall_px + display_y * GUI_RF_WF_BINS);
    if (SDL_UpdateTexture(rf->tx_waterfall_tex, NULL, rf->tx_waterfall_px,
                          GUI_RF_WF_BINS *
                          (int)sizeof(rf->tx_waterfall_px[0])) != 0) {
        SDL_DestroyTexture(rf->tx_waterfall_tex);
        rf->tx_waterfall_tex = NULL;
        SDL_FreeFormat(rf->tx_waterfall_fmt);
        rf->tx_waterfall_fmt = NULL;
        rf->tx_waterfall_dirty = 1;
    } else {
        rf->tx_waterfall_dirty = 0;
    }
}

void gui_rf_render_texture_upload(GuiRfMonitor *rf)
{
    if (!rf->waterfall_tex || !rf->waterfall_fmt || !rf->waterfall_dirty)
        return;
    for (unsigned display_y = 0u; display_y < GUI_RF_WF_ROWS; ++display_y) {
        unsigned age = GUI_RF_WF_ROWS - 1u - display_y;
        unsigned row = (rf->waterfall_head + GUI_RF_WF_ROWS - 1u - age) %
                       GUI_RF_WF_ROWS;
        for (unsigned bin = 0u; bin < GUI_RF_WF_BINS; ++bin) {
            uint8_t value = rf->waterfall[row][bin];
            if (!rf->waterfall_row_id[row])
                rf->waterfall_px[display_y * GUI_RF_WF_BINS + bin] =
                    rf_opaque_pixel(8, 16, 24);
            else if (!rf->waterfall_valid[row])
                rf->waterfall_px[display_y * GUI_RF_WF_BINS + bin] =
                    rf_opaque_pixel(98, 44, 44);
            else
                rf->waterfall_px[display_y * GUI_RF_WF_BINS + bin] =
                    rf_opaque_pixel((Uint8)(8 + value / 5u),
                                    (Uint8)(24 + value / 2u),
                                    (Uint8)(42 + value * 213u / 255u));
        }
    }
    if (SDL_UpdateTexture(rf->waterfall_tex, NULL, rf->waterfall_px,
                          GUI_RF_WF_BINS * (int)sizeof(rf->waterfall_px[0])) != 0) {
        SDL_DestroyTexture(rf->waterfall_tex);
        rf->waterfall_tex = NULL;
        SDL_FreeFormat(rf->waterfall_fmt);
        rf->waterfall_fmt = NULL;
        rf->waterfall_dirty = 1;
    } else {
        rf->waterfall_dirty = 0;
    }
}

void gui_rf_render_overview_upload(GuiRfMonitor *rf)
{
    const unsigned group = GUI_RF_OVERVIEW_ROWS /
                           GUI_RF_OVERVIEW_DISPLAY_ROWS;
    if (!rf->overview_tex || !rf->overview_fmt || !rf->overview_dirty)
        return;
    for (unsigned display_y = 0u;
         display_y < GUI_RF_OVERVIEW_DISPLAY_ROWS; ++display_y) {
        uint8_t peaks[GUI_RF_OVERVIEW_BINS] = {0};
        int valid = 0;
        int gap = 0;
        const unsigned delta = (GUI_RF_OVERVIEW_DISPLAY_ROWS - 1u - display_y) * group;
        if (rf->overview_have_bucket && rf->overview_last_bucket >= delta) {
            const uint64_t end = rf->overview_last_bucket - delta;
            const uint64_t start = end >= group - 1u ? end - (group - 1u) : 0u;
            for (uint64_t bucket = start;; ++bucket) {
                const unsigned row = (unsigned)(bucket % GUI_RF_OVERVIEW_ROWS);
                if (rf->overview_valid[row] && rf->overview_bucket[row] == bucket) {
                    valid = 1;
                    gap |= rf->overview_gap[row] != 0u;
                    rf_accumulate_peaks(peaks, rf->overview[row], GUI_RF_OVERVIEW_BINS);
                }
                if (bucket == end)
                    break;
            }
        }
        Uint32 *pixels = rf->overview_px + display_y * GUI_RF_OVERVIEW_BINS;
        if (!valid || gap) {
            for (unsigned bin = 0; bin < GUI_RF_OVERVIEW_BINS; ++bin)
                pixels[bin] = rf_opaque_pixel(98, 44, 44);
        } else {
            for (unsigned bin = 0; bin < GUI_RF_OVERVIEW_BINS; ++bin) {
                const uint8_t value = peaks[bin];
                pixels[bin] = rf_opaque_pixel((Uint8)(18 + value / 4u),
                                              (Uint8)(35 + value / 3u),
                                              (Uint8)(48 + value / 2u));
            }
        }
    }
    if (SDL_UpdateTexture(rf->overview_tex, NULL, rf->overview_px,
                          GUI_RF_OVERVIEW_BINS *
                          (int)sizeof(rf->overview_px[0])) != 0) {
        SDL_DestroyTexture(rf->overview_tex);
        rf->overview_tex = NULL;
        SDL_FreeFormat(rf->overview_fmt);
        rf->overview_fmt = NULL;
        rf->overview_dirty = 1;
    } else {
        rf->overview_dirty = 0;
    }
}

static int cosim_rx_timeslot(const GuiCosimRxSample *sample)
{
    if (!sample)
        return -1;
    if (sample->frame_pos < 5000u)
        return (int)(sample->frame_pos / 625u);
    if (sample->source_qs_valid)
        return (int)((sample->source_qs % 5000u) / 625u);
    return -1;
}

static void cosim_rx_span_qs(const GuiCosimRxSample *first,
                             const GuiCosimRxSample *last,
                             int gap, char *line, size_t capacity)
{
    if (first->source_qs_valid && last->source_qs_valid)
        snprintf(line, capacity, "SEL 256 IQ QS %llu..%llu%s",
                 (unsigned long long)first->source_qs,
                 (unsigned long long)last->source_qs,
                 gap ? " GAP" : "");
    else
        snprintf(line, capacity, "SEL 256 IQ QS unavailable (untimed)%s",
                 gap ? " GAP" : "");
}

static void cosim_rx_span_metadata(const GuiCosimRxSample *first,
                                   const GuiCosimRxSample *last,
                                   char *line, size_t capacity)
{
    int first_tn = cosim_rx_timeslot(first);
    int last_tn = cosim_rx_timeslot(last);
    if (first_tn >= 0 && last_tn >= 0)
        snprintf(line, capacity, "FN %u..%u TN %d..%d ARFCN %u..%u",
                 first->frame_fn, last->frame_fn, first_tn, last_tn,
                 (unsigned)first->arfcn, (unsigned)last->arfcn);
    else
        snprintf(line, capacity, "FN %u..%u TN ? ARFCN %u..%u",
                 first->frame_fn, last->frame_fn,
                 (unsigned)first->arfcn, (unsigned)last->arfcn);
}

static const char *cosim_tx_kind_label(uint8_t kind)
{
    switch ((GuiCosimTxKind)kind) {
    case GUI_COSIM_TX_KIND_UPLINK_BURST: return "BURST";
    case GUI_COSIM_TX_KIND_RACH_BURST: return "RACH";
    default: return "EVENT";
    }
}

static void cosim_plot_frame(GuiRfMonitor *rf, SDL_Rect rect);

static void draw_tx_spectrum(GuiRfMonitor *rf, SDL_Rect rect)
{
    char rate[64];

    cosim_plot_frame(rf, rect);
    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    snprintf(rate, sizeof rate, "TX LAST dBFS / %u IQ / FFT%u",
             rf->tx_fft_sample_count, GUI_RF_FFT_N);
    rf_text(rf, rect.x + 5, rect.y + 4, rate, 1);
    if (!rf->tx_fft_available) {
        rf_text(rf, rect.x + 5, rect.y + rect.h / 2,
                rf->tx_fft_gap ? "gap: waiting for 256 contiguous IQ" :
                                 "waiting for captured IQ",
                1);
        return;
    }

    {
        int plot_top = rect.y + 18;
        int plot_bottom = rect.y + rect.h - 5;
        int plot_height = plot_bottom - plot_top;
        int plot_x = rect.x + 31;
        int plot_width = rect.w - 35;
        static const char *tick_labels[] = { "0", "-50", "-100" };
        for (int tick = 0; tick <= 2; ++tick) {
            int yy = plot_top + plot_height * tick / 2;
            SDL_SetRenderDrawColor(rf->renderer, 48, 61, 73, 255);
            SDL_RenderDrawLine(rf->renderer, plot_x, yy,
                               rect.x + rect.w - 3, yy);
            SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
            rf_text(rf, rect.x + 3, yy - 4, tick_labels[tick], 1);
        }
        SDL_SetRenderDrawColor(rf->renderer, 205, 178, 97, 255);
        for (unsigned k = 1u; k < GUI_RF_FFT_BINS; ++k) {
            unsigned a_bin = (k - 1u + GUI_RF_FFT_BINS / 2u) %
                             GUI_RF_FFT_BINS;
            unsigned b_bin = (k + GUI_RF_FFT_BINS / 2u) % GUI_RF_FFT_BINS;
            double a = (rf->tx_fft_db[a_bin] + 100.0) / 100.0;
            double b = (rf->tx_fft_db[b_bin] + 100.0) / 100.0;
            int x0 = plot_x + plot_width * (int)(k - 1u) /
                                     (int)(GUI_RF_FFT_BINS - 1u);
            int x1 = plot_x + plot_width * (int)k /
                                     (int)(GUI_RF_FFT_BINS - 1u);
            int y0 = plot_bottom - (int)(plot_height * a);
            int y1 = plot_bottom - (int)(plot_height * b);
            SDL_RenderDrawLine(rf->renderer, x0, y0, x1, y1);
        }
        SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
        {
            char low[24], high[24];
            snprintf(low, sizeof low, "-%.3fkHz",
                     GUI_RF_TX_NYQUIST_HZ / 1000.0);
            snprintf(high, sizeof high, "+%.3fkHz",
                     GUI_RF_TX_NYQUIST_HZ / 1000.0);
            rf_text(rf, plot_x, rect.y + rect.h - 10, low, 1);
            rf_text(rf, rect.x + rect.w - 100, rect.y + rect.h - 10,
                    high, 1);
        }
    }
}

static void draw_tx_iq_trail(GuiRfMonitor *rf, SDL_Rect rect)
{
    unsigned n = rf->tx_iq_count < 128u ? rf->tx_iq_count : 128u;
    unsigned start = rf->tx_iq_count - n;
    int center_x = rect.x + rect.w / 2;
    int center_y = rect.y + rect.h / 2;
    int scale_x = rect.w / 2 - 6;
    int scale_y = rect.h / 2 - 18;

    cosim_plot_frame(rf, rect);
    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    rf_text(rf, rect.x + 5, rect.y + 4, "TX IQ TRAIL / CAPTURED ONLY", 1);
    SDL_SetRenderDrawColor(rf->renderer, 52, 65, 78, 255);
    SDL_RenderDrawLine(rf->renderer, center_x, rect.y + 17,
                       center_x, rect.y + rect.h - 14);
    SDL_RenderDrawLine(rf->renderer, rect.x + 3, center_y,
                       rect.x + rect.w - 4, center_y);
    if (n < 2u) {
        rf_text(rf, rect.x + 5, rect.y + 24,
                n ? "one captured sample" : "waiting for captured IQ", 1);
        return;
    }
    for (unsigned j = 1u; j < n; ++j) {
        unsigned logical_a = start + j - 1u;
        unsigned logical_b = start + j;
        unsigned index_b = gui_rf_monitor_tx_iq_index(rf, logical_b);
        const GuiCosimTxIqSample *a =
            gui_rf_monitor_tx_iq_at(rf, logical_a);
        const GuiCosimTxIqSample *b =
            gui_rf_monitor_tx_iq_at(rf, logical_b);
        int x0, y0, x1, y1;
        Uint8 fade;
        if (rf->tx_iq_gap_before[index_b])
            continue;
        x0 = center_x + (int)((long)a->i * scale_x / 32768L);
        y0 = center_y - (int)((long)a->q * scale_y / 32768L);
        x1 = center_x + (int)((long)b->i * scale_x / 32768L);
        y1 = center_y - (int)((long)b->q * scale_y / 32768L);
        fade = (Uint8)(70u + 185u * j / n);
        SDL_SetRenderDrawColor(rf->renderer, 235, fade, 105, 255);
        SDL_RenderDrawLine(rf->renderer, x0, y0, x1, y1);
    }
}

static void draw_tx_waterfall(GuiRfMonitor *rf, SDL_Rect rect)
{
    int texture_ok = 0;
    char title[96];
    cosim_plot_frame(rf, rect);
    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    if (rf->tx_waterfall_detail)
        snprintf(title, sizeof title,
                 "TX DETAIL / 625 QS per row / 32 rows / click 10s");
    else
        snprintf(title, sizeof title,
                 "TX 10s OVERVIEW / 32 rows (~312ms each) / click detail");
    rf_text(rf, rect.x + 5, rect.y + 4, title, 1);
    gui_rf_render_tx_waterfall_upload(rf);
    if (rf->tx_waterfall_tex && rf->tx_waterfall_fmt) {
        SDL_Rect dst = { rect.x + 1, rect.y + 16,
                         rect.w - 3, rect.h - 18 };
        texture_ok = SDL_RenderCopy(rf->renderer, rf->tx_waterfall_tex, NULL,
                                    &dst) == 0;
    }
    if (!texture_ok) {
        int content_h = rect.h - 18;
        for (unsigned display_y = 0u;
             display_y < GUI_RF_TX_WF_DISPLAY_ROWS; ++display_y) {
            int yy = rect.y + 16 + content_h * (int)display_y /
                                      (int)GUI_RF_TX_WF_DISPLAY_ROWS;
            Uint32 pixels[GUI_RF_WF_BINS];
            gui_rf_tx_waterfall_row(rf, display_y, pixels);
            for (unsigned bin = 0u; bin < GUI_RF_WF_BINS; ++bin) {
                const Uint32 color = pixels[bin];
                SDL_Rect cell = {
                    rect.x + 1 + (rect.w - 3) * (int)bin /
                                    (int)GUI_RF_WF_BINS,
                    yy, (rect.w - 3) / (int)GUI_RF_WF_BINS + 1,
                    content_h / (int)GUI_RF_TX_WF_DISPLAY_ROWS + 1
                };
                SDL_SetRenderDrawColor(rf->renderer, (Uint8)(color >> 16),
                                       (Uint8)(color >> 8), (Uint8)color, 255);
                SDL_RenderFillRect(rf->renderer, &cell);
            }
        }
    }
}

static void cosim_plot_frame(GuiRfMonitor *rf, SDL_Rect rect)
{
    SDL_SetRenderDrawColor(rf->renderer, 35, 45, 58, 255);
    SDL_RenderDrawRect(rf->renderer, &rect);
    for (int n = 1; n < 4; ++n) {
        int y = rect.y + (rect.h * n) / 4;
        SDL_RenderDrawLine(rf->renderer, rect.x + 1, y, rect.x + rect.w - 2, y);
    }
    for (int n = 1; n < 4; ++n) {
        int x = rect.x + (rect.w * n) / 4;
        SDL_RenderDrawLine(rf->renderer, x, rect.y + 1, x, rect.y + rect.h - 2);
    }
}

static void cosim_button(GuiRfMonitor *rf, SDL_Rect *button, int x, int y, const char *label,
                         int fs, int active)
{
    int width = (int)strlen(label) * (8 * fs + fs) - fs + 14;
    int height = 8 * fs + 8;
    button->x = x; button->y = y; button->w = width; button->h = height;
    SDL_SetRenderDrawColor(rf->renderer, active ? 65 : 46, active ? 92 : 50,
                           active ? 75 : 58, 255);
    SDL_RenderFillRect(rf->renderer, button);
    SDL_SetRenderDrawColor(rf->renderer, 105, 116, 130, 255);
    SDL_RenderDrawRect(rf->renderer, button);
    SDL_SetRenderDrawColor(rf->renderer, 225, 232, 240, 255);
    rf_text(rf, x + 7, y + 4, label, fs);
}

static void cosim_input_field(GuiRfMonitor *rf, SDL_Rect *field, int x, int y, int width,
                              int focus, const char *value)
{
    size_t n, max_chars;
    const char *shown;
    field->x = x; field->y = y; field->w = width; field->h = 20;
    SDL_SetRenderDrawColor(rf->renderer, focus ? 42 : 29, focus ? 58 : 34,
                           focus ? 67 : 42, 255);
    SDL_RenderFillRect(rf->renderer, field);
    SDL_SetRenderDrawColor(rf->renderer, focus ? 125 : 79, focus ? 180 : 92,
                           focus ? 205 : 108, 255);
    SDL_RenderDrawRect(rf->renderer, field);
    n = value ? strlen(value) : 0u;
    max_chars = (size_t)((width - 10) / 9);
    shown = value ? value : "";
    if (n > max_chars) shown += n - max_chars;
    SDL_SetRenderDrawColor(rf->renderer, 225, 232, 240, 255);
    rf_text(rf, x + 5, y + 6, shown, 1);
    if (focus) {
        size_t shown_len = strlen(shown);
        int caret_x = x + 5 + (int)(shown_len * 9u);
        if (caret_x < x + width - 3) {
            SDL_SetRenderDrawColor(rf->renderer, 230, 245, 255, 255);
            SDL_RenderDrawLine(rf->renderer, caret_x, y + 4, caret_x, y + 16);
        }
    }
}

static void draw_cosim_panel(GuiRfMonitor *rf, int x, int y)
{
    const int fs = 2;
    const int inner = GUI_RF_PANEL_W - 16;
    const int gap = 10;
    const int half = (inner - gap) / 2;
    SDL_Rect spectrum = { x + 8, y + 38, half, GUI_RF_PLOT_H };
    SDL_Rect trail = { x + 8 + half + gap, y + 38, half, GUI_RF_PLOT_H };
    SDL_Rect waterfall = { x + 8, y + 192, inner, GUI_RF_WF_H };
    SDL_Rect overview = { x + 8, y + 288, inner, 64 };
    SDL_Rect tx = { x + 8, y + 360, inner, 194 };
    SDL_Rect tx_spectrum = { x + 8, y + 378, half, 60 };
    SDL_Rect tx_trail = { x + 8 + half + gap, y + 378, half, 60 };
    SDL_Rect tx_waterfall = { x + 8, y + 442, inner, 50 };
    char line[160];

    rf->waterfall_view = waterfall;
    rf->tx_waterfall_view = tx_waterfall;

    SDL_SetRenderDrawColor(rf->renderer, 220, 230, 240, 255);
    rf_text(rf, x + 8, y + 6, "CO-SIM CONSOLE", fs);
    SDL_SetRenderDrawColor(rf->renderer, 150, 190, 210, 255);
    rf_text(rf, x + 8, y + 25, "DOWNLINK RF", 1);
    rf_text(rf, x + half + gap + 8, y + 25, "UPLINK RF", 1);
    cosim_button(rf, &rf->pause_btn, x + GUI_RF_PANEL_W - 202, y + 4,
                 rf->monitor_paused ? "[RESUME RF]" : "[PAUSE RF]", 1,
                 rf->monitor_paused);
    cosim_button(rf, &rf->clear_btn, x + GUI_RF_PANEL_W - 93, y + 4,
                 "[CLEAR]", 1, 0);
    SDL_SetRenderDrawColor(rf->renderer, 35, 42, 52, 255);
    SDL_RenderFillRect(rf->renderer, &spectrum);
    SDL_RenderFillRect(rf->renderer, &trail);
    SDL_RenderFillRect(rf->renderer, &waterfall);
    SDL_RenderFillRect(rf->renderer, &tx);
    cosim_plot_frame(rf, spectrum);
    cosim_plot_frame(rf, trail);
    cosim_plot_frame(rf, waterfall);
    cosim_plot_frame(rf, overview);
    cosim_plot_frame(rf, tx);
    gui_rf_monitor_analysis_status(rf, x + 12, y + 364);
    draw_tx_spectrum(rf, tx_spectrum);
    draw_tx_iq_trail(rf, tx_trail);
    draw_tx_waterfall(rf, tx_waterfall);

    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    snprintf(line, sizeof line, "RX LAST dBFS / %u IQ / FFT%u%s",
             rf->fft_sample_count, GUI_RF_FFT_N,
             (rf->fft_gap || rf->rx_gap_pending) ? " GAP" : "");
    rf_text(rf, spectrum.x + 5, spectrum.y + 4, line, 1);
    {
        int plot_x = spectrum.x + 31;
        int plot_top = spectrum.y + 20;
        int plot_bottom = spectrum.y + spectrum.h - 13;
        int plot_height = plot_bottom - plot_top;
        int plot_width = spectrum.w - 35;
        static const char *tick_labels[] = { "0", "-50", "-100" };
        for (int tick = 0; tick <= 2; ++tick) {
            int yy = plot_top + plot_height * tick / 2;
            SDL_SetRenderDrawColor(rf->renderer, 48, 61, 73, 255);
            SDL_RenderDrawLine(rf->renderer, plot_x, yy,
                               spectrum.x + spectrum.w - 3, yy);
            SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
            rf_text(rf, spectrum.x + 3, yy - 4, tick_labels[tick], 1);
        }
    if (rf->fft_available) {
        SDL_SetRenderDrawColor(rf->renderer, 90, 220, 235, 255);
        for (unsigned k = 1u; k < GUI_RF_FFT_BINS; ++k) {
            unsigned a_bin = (k - 1u + GUI_RF_FFT_BINS / 2u) % GUI_RF_FFT_BINS;
            unsigned b_bin = (k + GUI_RF_FFT_BINS / 2u) % GUI_RF_FFT_BINS;
            double a = (rf->fft_db[a_bin] + 100.0) / 100.0;
            double b = (rf->fft_db[b_bin] + 100.0) / 100.0;
            int x0 = plot_x + (int)(plot_width * (k - 1u) /
                                            (GUI_RF_FFT_BINS - 1u));
            int x1 = plot_x + (int)(plot_width * k /
                                            (GUI_RF_FFT_BINS - 1u));
            int y0 = plot_bottom - (int)(plot_height * a);
            int y1 = plot_bottom - (int)(plot_height * b);
            SDL_RenderDrawLine(rf->renderer, x0, y0, x1, y1);
        }
        if (rf->selected_rx_valid &&
            rf->selection_kind == GUI_RF_SELECTION_RX) {
            cosim_rx_span_qs(&rf->selected_rx_first, &rf->selected_rx_last,
                             rf->selected_rx_gap,
                             line, sizeof line);
            rf_text(rf, spectrum.x + 5, spectrum.y + 17, line, 1);
            cosim_rx_span_metadata(&rf->selected_rx_first,
                                   &rf->selected_rx_last, line, sizeof line);
            rf_text(rf, spectrum.x + 5, spectrum.y + 29, line, 1);
        } else if (rf->fft_gap) {
            SDL_SetRenderDrawColor(rf->renderer, 255, 110, 90, 255);
            rf_text(rf, spectrum.x + 5, spectrum.y + 17, "INPUT GAP / LAST SPECTRUM", 1);
        }
    } else {
        SDL_SetRenderDrawColor(rf->renderer, 175, 185, 195, 255);
        rf_text(rf, plot_x, spectrum.y + 50, "waiting 256 IQ", 1);
    }
    }

    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    rf_text(rf, trail.x + 5, trail.y + 4, "IQ TRAIL / PHASE", 1);
    if (rf->rx_count) {
        unsigned age_count = rf->rx_count < 128u ? rf->rx_count : 128u;
        const GuiCosimRxSample *oldest = &rf->rx[gui_rf_monitor_rx_index(rf,
            rf->rx_count - age_count)];
        const GuiCosimRxSample *newest = &rf->rx[gui_rf_monitor_rx_index(rf,
            rf->rx_count - 1u)];
        if (oldest->source_qs_valid && newest->source_qs_valid &&
            newest->source_qs >= oldest->source_qs)
            snprintf(line, sizeof line, "age newest 0..%u / %llu qs",
                     age_count - 1u,
                     (unsigned long long)(newest->source_qs - oldest->source_qs));
        else
            snprintf(line, sizeof line, "age newest 0..%u samples / untimed",
                     age_count - 1u);
        rf_text(rf, trail.x + 5, trail.y + 17, line, 1);
    } else {
        rf_text(rf, trail.x + 5, trail.y + 17,
                "age unavailable (waiting for IQ)", 1);
    }
    SDL_SetRenderDrawColor(rf->renderer, 52, 65, 78, 255);
    SDL_RenderDrawLine(rf->renderer, trail.x + trail.w / 2, trail.y + 1,
                       trail.x + trail.w / 2, trail.y + trail.h - 2);
    SDL_RenderDrawLine(rf->renderer, trail.x + 1, trail.y + trail.h / 2,
                       trail.x + trail.w - 2, trail.y + trail.h / 2);
    if (rf->rx_count) {
        unsigned n = rf->rx_count < 128u ? rf->rx_count : 128u;
        int phase_have = 0;
        double previous_delta = 0.0;
        int phase_x = trail.x + 31;
        int phase_w = trail.w - 37;
        int phase_y = trail.y + 30;
        SDL_SetRenderDrawColor(rf->renderer, 52, 65, 78, 255);
        SDL_RenderDrawLine(rf->renderer, phase_x, phase_y,
                           phase_x + phase_w, phase_y);
        SDL_SetRenderDrawColor(rf->renderer, 235, 180, 90, 255);
        rf_text(rf, trail.x + 5, trail.y + 27, "dphi", 1);
        for (unsigned j = 1u; j < n; ++j) {
            const GuiCosimRxSample *a = &rf->rx[gui_rf_monitor_rx_index(rf,
                rf->rx_count - n + j - 1u)];
            const GuiCosimRxSample *b = &rf->rx[gui_rf_monitor_rx_index(rf,
                rf->rx_count - n + j)];
            int x0 = trail.x + trail.w / 2 + (int)((long)a->i * (trail.w / 2 - 4) / 32768L);
            int y0 = trail.y + trail.h / 2 - (int)((long)a->q * (trail.h / 2 - 4) / 32768L);
            int x1 = trail.x + trail.w / 2 + (int)((long)b->i * (trail.w / 2 - 4) / 32768L);
            int y1 = trail.y + trail.h / 2 - (int)((long)b->q * (trail.h / 2 - 4) / 32768L);
            int fade = 70 + (int)(185u * j / n);
            SDL_SetRenderDrawColor(rf->renderer, 70, (Uint8)fade, 220, 255);
            if (!gui_rf_rx_contiguous(a, b)) {
                SDL_RenderDrawPoint(rf->renderer, x0, y0);
                SDL_RenderDrawPoint(rf->renderer, x1, y1);
                phase_have = 0;
                continue;
            }
            SDL_RenderDrawLine(rf->renderer, x0, y0, x1, y1);
            {
                double delta;
                if (gui_rf_rx_phase_delta(a, b, &delta)) {
                    int px = phase_x + phase_w * (int)j / (int)(n - 1u);
                    int py = phase_y - (int)(delta * 5.0 /
                                             3.14159265358979323846);
                    if (py < phase_y - 6) py = phase_y - 6;
                    if (py > phase_y + 6) py = phase_y + 6;
                    if (phase_have) {
                        int previous_px = phase_x + phase_w * (int)(j - 1u) /
                                          (int)(n - 1u);
                        int previous_py = phase_y - (int)(previous_delta * 5.0 /
                                                   3.14159265358979323846);
                        if (previous_py < phase_y - 6) previous_py = phase_y - 6;
                        if (previous_py > phase_y + 6) previous_py = phase_y + 6;
                        SDL_RenderDrawLine(rf->renderer, previous_px, previous_py,
                                           px, py);
                    }
                    previous_delta = delta;
                    phase_have = 1;
                } else {
                    phase_have = 0;
                }
            }
        }
    } else {
        rf_text(rf, trail.x + 5, trail.y + 27, "dphi unavailable", 1);
    }

    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    snprintf(line, sizeof line, "RX drop ring %llu IQ %llu raw %llu | unpaired %llu",
             (unsigned long long)rf->snapshot.rx_ring_dropped,
             (unsigned long long)rf->snapshot.rx_queue_dropped,
             (unsigned long long)rf->rx_gap_drop_count,
             (unsigned long long)rf->snapshot.rx_pair_discontinuities);
    rf_text(rf, x + 8, y + 168, line, 1);
    if (rf->rx_gap_valid) {
        snprintf(line, sizeof line,
                 "P27 #%llu=%04X %s | srcgap %llu skip %llu under %llu",
                 (unsigned long long)rf->rx_last_gap.sequence,
                 (unsigned)(uint16_t)rf->rx_last_gap.value,
                 gui_rf_monitor_rx_gap_reason(&rf->rx_last_gap),
                 (unsigned long long)rf->snapshot.rx_source_gaps,
                 (unsigned long long)rf->snapshot.rx_source_edge_collapsed,
                 (unsigned long long)rf->snapshot.rx_underruns);
    } else {
        snprintf(line, sizeof line, "P27 none | srcgap %llu skip %llu under %llu",
                 (unsigned long long)rf->snapshot.rx_source_gaps,
                 (unsigned long long)rf->snapshot.rx_source_edge_collapsed,
                 (unsigned long long)rf->snapshot.rx_underruns);
    }
    rf_text(rf, x + 8, y + 180, line, 1);

    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    rf_text(rf, waterfall.x + 5, waterfall.y + 4, "SHORT RX / NEWEST BOTTOM / RED=GAP", 1);
    if (rf->fft_valid) {
        unsigned newest_row = (rf->waterfall_head + GUI_RF_WF_ROWS - 1u) %
                              GUI_RF_WF_ROWS;
        if (!rf->waterfall_time_valid[newest_row] && rf->fft_untimed)
            snprintf(line, sizeof line, "newest untimed scan");
        else if (!rf->waterfall_time_valid[newest_row] &&
                 rf->fft_time_mixed)
            snprintf(line, sizeof line, "newest mixed timebase");
        else
            snprintf(line, sizeof line, "newest qs %llu",
                     (unsigned long long)rf->waterfall_qs[newest_row]);
        rf_text(rf, waterfall.x + waterfall.w - 250, waterfall.y + 4, line, 1);
    }
    {
        int texture_ok = 0;
        gui_rf_render_texture_upload(rf);
        if (rf->waterfall_tex && rf->waterfall_fmt) {
            SDL_Rect dst = { waterfall.x + 1, waterfall.y + 16,
                             waterfall.w - 3, waterfall.h - 18 };
            texture_ok = SDL_RenderCopy(rf->renderer, rf->waterfall_tex, NULL,
                                        &dst) == 0;
        }
        if (!texture_ok) {
            for (unsigned age = 0u; age < GUI_RF_WF_ROWS; ++age) {
                unsigned row = (rf->waterfall_head + GUI_RF_WF_ROWS - 1u - age) %
                               GUI_RF_WF_ROWS;
                int yy = waterfall.y + 16 +
                         (int)((waterfall.h - 18) * (GUI_RF_WF_ROWS - 1u - age) /
                               (GUI_RF_WF_ROWS - 1u));
                for (unsigned bin = 0u; bin < GUI_RF_WF_BINS; ++bin) {
                    uint8_t v = rf->waterfall[row][bin];
                    SDL_Rect cell = {
                        waterfall.x + 1 +
                            (int)((waterfall.w - 3) * bin / GUI_RF_WF_BINS),
                        yy, (waterfall.w - 3) / GUI_RF_WF_BINS + 1, 1
                    };
                    if (!rf->waterfall_row_id[row])
                        SDL_SetRenderDrawColor(rf->renderer, 8, 16, 24, 255);
                    else if (!rf->waterfall_valid[row])
                        SDL_SetRenderDrawColor(rf->renderer, 98, 44, 44, 255);
                    else
                        SDL_SetRenderDrawColor(rf->renderer, (Uint8)(8 + v / 5u),
                                               (Uint8)(24 + v / 2u),
                                               (Uint8)(42 + v * 213u / 255u), 255);
                    SDL_RenderFillRect(rf->renderer, &cell);
                }
            }
        }
        if (rf->selected_rx_valid &&
            rf->selection_kind == GUI_RF_SELECTION_RX &&
            rf->selected_waterfall_row_id) {
            for (unsigned row = 0u; row < GUI_RF_WF_ROWS; ++row) {
                if (rf->waterfall_row_id[row] ==
                    rf->selected_waterfall_row_id) {
                    unsigned display_y = (row + GUI_RF_WF_ROWS -
                                          rf->waterfall_head) % GUI_RF_WF_ROWS;
                    SDL_Rect selected = {
                        waterfall.x + 1,
                        waterfall.y + 16 +
                            (int)((waterfall.h - 18) * display_y /
                                  GUI_RF_WF_ROWS),
                        waterfall.w - 3,
                        (waterfall.h - 18) / GUI_RF_WF_ROWS + 1
                    };
                    SDL_SetRenderDrawColor(rf->renderer, 255, 220, 90, 255);
                    SDL_RenderDrawRect(rf->renderer, &selected);
                    break;
                }
            }
        }
    }

    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    rf_text(rf, overview.x + 5, overview.y + 4,
            "10S OVERVIEW / ~156MS DISPLAY ROWS", 1);
    if (rf->overview_untimed)
        rf_text(rf, overview.x + overview.w - 145, overview.y + 4,
                "UNTIMED OMITTED", 1);
    {
        int texture_ok = 0;
        gui_rf_render_overview_upload(rf);
        if (rf->overview_tex && rf->overview_fmt) {
            SDL_Rect dst = { overview.x + 1, overview.y + 16,
                             overview.w - 3, overview.h - 18 };
            texture_ok = SDL_RenderCopy(rf->renderer, rf->overview_tex, NULL,
                                        &dst) == 0;
        }
        if (!texture_ok) {
            SDL_SetRenderDrawColor(rf->renderer, 98, 44, 44, 255);
            rf_text(rf, overview.x + 5, overview.y + 31,
                    "OVERVIEW TEXTURE UNAVAILABLE", 1);
        }
    }

    SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
    rf_text(rf, tx.x + 5, tx.y + 136, "TX AIR EVENTS / TIMESLOT", 1);
    SDL_SetRenderDrawColor(rf->renderer, 45, 58, 72, 255);
    SDL_Rect strip = { tx.x + 5, tx.y + 147, tx.w - 10, 20 };
    rf->timeline_view = strip;
    SDL_RenderDrawRect(rf->renderer, &strip);
    for (int slot = 1; slot < 8; ++slot) {
        int xx = strip.x + strip.w * slot / 8;
        SDL_RenderDrawLine(rf->renderer, xx, strip.y, xx, strip.y + strip.h - 1);
    }
    for (unsigned i = 0u; i < rf->tx_count; ++i) {
        const GuiCosimTxEvent *event = &rf->tx[i];
        if (event->timeslot >= 8u) continue;
        int xx = strip.x + strip.w * event->timeslot / 8;
        int ww = strip.w / 8;
        SDL_SetRenderDrawColor(rf->renderer,
                               rf->selected_tx_valid &&
                                   rf->selection_kind == GUI_RF_SELECTION_TX &&
                                   event->sequence == rf->selected_tx.sequence
                                   ? 250 :
                                   event->kind == GUI_COSIM_TX_KIND_RACH_BURST
                                   ? 240 : 205,
                               rf->selected_tx_valid &&
                                   rf->selection_kind == GUI_RF_SELECTION_TX &&
                                   event->sequence == rf->selected_tx.sequence
                                   ? 220 :
                                   event->kind == GUI_COSIM_TX_KIND_RACH_BURST
                                   ? 145 : 100,
                               75, 255);
        SDL_Rect mark = { xx + 2, strip.y + 2, ww - 4, strip.h - 4 };
        SDL_RenderFillRect(rf->renderer, &mark);
    }
    SDL_SetRenderDrawColor(rf->renderer, 175, 185, 195, 255);
    if (rf->tx_waterfall_have_bucket) {
        unsigned row = (rf->tx_waterfall_head + GUI_RF_WF_ROWS - 1u) %
                       GUI_RF_WF_ROWS;
        if (rf->tx_waterfall_metadata_valid[row]) {
            snprintf(line, sizeof line,
                     "TX LATEST ROW QS %llu FN %u TN %u ARFCN %u",
                     (unsigned long long)rf->tx_waterfall_qs[row],
                     rf->tx_waterfall_fn[row], rf->tx_waterfall_tn[row],
                     (unsigned)rf->tx_waterfall_arfcn[row]);
        } else {
            snprintf(line, sizeof line, "TX LATEST ROW QS %llu / uncaptured",
                     (unsigned long long)rf->tx_waterfall_qs[row]);
        }
    } else {
        snprintf(line, sizeof line, "TX waterfall waiting for captured samples");
    }
    rf_text(rf, tx.x + 5, tx.y + 170, line, 1);
    snprintf(line, sizeof line,
             "active %llu guard %llu gaps %llu drops %llu / event drops %llu",
             (unsigned long long)rf->snapshot.tx_iq_active_samples,
             (unsigned long long)rf->snapshot.tx_iq_guard_samples,
             (unsigned long long)rf->tx_iq_gap_count,
             (unsigned long long)rf->tx_iq_drop_count,
             (unsigned long long)rf->snapshot.tx_dropped);
    if (rf->selected_tx_valid && rf->selection_kind == GUI_RF_SELECTION_TX) {
        const GuiCosimTxEvent *event = &rf->selected_tx;
        size_t used = strlen(line);
        snprintf(line + used, sizeof line - used, " SEL %s FN%u TN%u",
                 cosim_tx_kind_label(event->kind), event->frame_fn,
                 event->timeslot);
    }
    rf_text(rf, tx.x + 5, tx.y + 182, line, 1);

    /* Network controls only form action records.  The caller adapter decides
     * whether a request can be queued and reports the resulting protocol
     * state on the next snapshot. */
    {
        int cy = y + 558;
        SDL_Rect card = { x + 8, cy - 1, GUI_RF_PANEL_W - 16, 147 };
        SDL_SetRenderDrawColor(rf->renderer, 27, 35, 44, 255);
        SDL_RenderFillRect(rf->renderer, &card);
        SDL_SetRenderDrawColor(rf->renderer, 170, 195, 210, 255);
        rf_text(rf, x + 14, cy + 2, "LOCAL CALL & MESSAGE TOOLS", 1);
        SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
        rf_text(rf, x + 8, cy + 13, "MT CALL NUMBER", 1);
        rf_text(rf, x + 8, cy + 48, "MT SMS SENDER", 1);
        rf_text(rf, x + 226, cy + 48, "TEXT", 1);
        cosim_input_field(rf, &rf->call_field, x + 8, cy + 24, 238,
                          rf->focus == GUI_RF_FOCUS_CALL,
                          rf->call_number);
        cosim_button(rf, &rf->call_page_btn, x + 254, cy + 24,
                     "[PAGE]", 1,
                     gui_rf_monitor_number_valid(rf->call_number, 0));
        cosim_button(rf, &rf->service_settings_btn, x + 334, cy + 24,
                     "[SEND SERVICE SETTINGS]", 1, 0);
        cosim_input_field(rf, &rf->sms_sender_field, x + 8, cy + 60, 210,
                          rf->focus == GUI_RF_FOCUS_SMS_SENDER,
                          rf->sms_sender);
        cosim_input_field(rf, &rf->sms_text_field, x + 226, cy + 60, 330,
                          rf->focus == GUI_RF_FOCUS_SMS_TEXT,
                          rf->sms_text);
        cosim_button(rf, &rf->sms_send_btn, x + 566, cy + 60,
                     "[SEND]", 1,
                     rf->sms_text[0] &&
                     gui_rf_monitor_number_valid(rf->sms_sender, 1));
        cosim_button(rf, &rf->audio_btn, x + 8, cy + 90,
                     rf->audio_mode == GUI_COSIM_AUDIO_ECHO
                         ? "[LOCAL ECHO]" : "[LOCAL FILL]",
                     1, rf->audio_mode == GUI_COSIM_AUDIO_ECHO);
        SDL_SetRenderDrawColor(rf->renderer, 145, 170, 185, 255);
        snprintf(line, sizeof line, "protocol %s",
                 rf->snapshot.protocol.state_name[0]
                     ? rf->snapshot.protocol.state_name : "UNKNOWN");
        rf_text(rf, x + 178, cy + 94, line, 1);
        snprintf(line, sizeof line, "reason %s",
                 rf->snapshot.protocol.reason_name[0]
                     ? rf->snapshot.protocol.reason_name : "NONE");
        rf_text(rf, x + 178, cy + 107, line, 1);
        snprintf(line, sizeof line, "progress %s",
                 rf->snapshot.protocol.progress_name[0]
                     ? rf->snapshot.protocol.progress_name : "WAITING");
        rf_text(rf, x + 340, cy + 94, line, 1);
        snprintf(line, sizeof line, "MT clear %s",
                 rf->snapshot.protocol.mt_call_clear_name[0]
                     ? rf->snapshot.protocol.mt_call_clear_name : "UNAVAILABLE");
        rf_text(rf, x + 340, cy + 107, line, 1);
        snprintf(line, sizeof line, "peer call %s mt-sms %s",
                 rf->snapshot.protocol.called_number[0]
                     ? rf->snapshot.protocol.called_number : "-",
                 rf->snapshot.protocol.sms_sender[0]
                     ? rf->snapshot.protocol.sms_sender : "-");
        rf_text(rf, x + 8, cy + 120, line, 1);
        snprintf(line, sizeof line, "mo-sms %s local %s pending %u done %u/%u",
                 rf->snapshot.protocol.sms_recipient[0]
                     ? rf->snapshot.protocol.sms_recipient : "-",
                 rf->snapshot.protocol.audio_mode == GUI_COSIM_AUDIO_ECHO ? "ECHO" : "FISH",
                 (unsigned)rf->snapshot.protocol.request_pending,
                 (unsigned)rf->snapshot.protocol.protocol_complete,
                 (unsigned)rf->snapshot.protocol.physical_complete);
        rf_text(rf, x + 8, cy + 133, line, 1);
        if (rf->snapshot.protocol.loopback_pending) {
            SDL_SetRenderDrawColor(rf->renderer, 240, 190, 100, 255);
            rf_text(rf, x + 8, cy + 146, "MO SMS LOOPBACK PENDING", 1);
        }
    }
    gui_host_render_status(rf, x, y + 710);
    gui_dsp_render_status(rf, x + 8, y + 797);
    if (!rf->snapshot_valid) {
        SDL_SetRenderDrawColor(rf->renderer, 255, 110, 90, 255);
        rf_text(rf, x + 8, y + 797, "NO SNAPSHOT", 1);
    }
}

void gui_rf_monitor_draw_toggle(GuiRfMonitor *rf, int x, int y, int scale)
{
    if (!rf)
        return;
    rf->toggle_btn = (SDL_Rect){ 0, 0, 0, 0 };
    if (rf->monitor_enabled && rf->provider.snapshot) {
        const char *label = rf->qwerty_keys ? "[SHIFT+F6 RF]" : "[F6 RF PANEL]";
        cosim_button(rf, &rf->toggle_btn, x, y, label, scale, rf->panel_visible);
    }
}

static void rf_offset_rects(GuiRfMonitor *rf, int dx, int dy)
{
    SDL_Rect *rects[] = {
        &rf->pause_btn, &rf->clear_btn, &rf->call_field,
        &rf->call_page_btn, &rf->sms_sender_field, &rf->sms_text_field,
        &rf->sms_send_btn, &rf->service_settings_btn, &rf->audio_btn, &rf->waterfall_view,
        &rf->tx_waterfall_view, &rf->timeline_view
    };
    for (unsigned i = 0u; i < sizeof rects / sizeof rects[0]; ++i) {
        rects[i]->x += dx;
        rects[i]->y += dy;
    }
}

static int rf_render_panel_texture(GuiRfMonitor *rf, int x, int y)
{
    SDL_Texture *previous;

    previous = SDL_GetRenderTarget(rf->renderer);
    if (SDL_SetRenderTarget(rf->renderer, rf->panel_tex) != 0)
        return 0;
    SDL_SetRenderDrawColor(rf->renderer, 18, 20, 24, 255);
    SDL_RenderClear(rf->renderer);
    draw_cosim_panel(rf, 0, 0);
    if (SDL_SetRenderTarget(rf->renderer, previous) != 0)
        return 0;
    rf_offset_rects(rf, x, y);
    rf->panel_origin_x = x;
    rf->panel_origin_y = y;
    rf->panel_dirty = 0;
    return 1;
}

void gui_rf_monitor_draw(GuiRfMonitor *rf, int x, int y)
{
    if (!rf || !rf->monitor_enabled || !rf->renderer)
        return;
    if (!rf->panel_tex) {
        draw_cosim_panel(rf, x, y);
        return;
    }
    if (rf->panel_dirty || rf->panel_origin_x != x ||
        rf->panel_origin_y != y) {
        if (!rf->panel_dirty) {
            rf_offset_rects(rf, x - rf->panel_origin_x,
                            y - rf->panel_origin_y);
            rf->panel_origin_x = x;
            rf->panel_origin_y = y;
        } else if (!rf_render_panel_texture(rf, x, y)) {
            draw_cosim_panel(rf, x, y);
            return;
        }
    }
    {
        SDL_Rect dst = { x, y, GUI_RF_PANEL_W, GUI_RF_PANEL_H };
        if (SDL_RenderCopy(rf->renderer, rf->panel_tex, NULL, &dst) != 0)
            draw_cosim_panel(rf, x, y);
    }
}

#endif /* DCT3_SDL */
