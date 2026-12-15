/* Caller-owned native co-simulation RF monitor for the SDL GUI. */
#ifndef DCT3_GUI_RF_MONITOR_H
#define DCT3_GUI_RF_MONITOR_H

#ifdef DCT3_SDL

#include <SDL.h>
#include <stdbool.h>
#include <stdint.h>

#include "gui.h"

#include "gui_rf_fft.h"
#include "gui_rf_worker.h"
#ifdef __APPLE__
#define GUI_WINDOW_SCALE_PERCENT 75
#else
#define GUI_WINDOW_SCALE_PERCENT 100
#endif
#define GUI_RF_FFT_BINS    GUI_RF_FFT_N
#define GUI_RF_RX_HISTORY  2048u
#define GUI_RF_WF_ROWS     64u
#define GUI_RF_WF_BINS     128u
#define GUI_RF_TX_HISTORY  32u
#define GUI_RF_TX_IQ_HISTORY 1024u
/* 1 QS is about 0.923 us; each exposed IQ sample advances by 2 QS. */
#define GUI_RF_TX_SAMPLE_RATE_HZ 541666.5
#define GUI_RF_TX_NYQUIST_HZ (GUI_RF_TX_SAMPLE_RATE_HZ / 2.0)
#define GUI_RF_TX_WF_BUCKET_QS 625u
#define GUI_RF_TX_OVERVIEW_ROWS GUI_RF_OVERVIEW_ROWS
#define GUI_RF_TX_WF_DISPLAY_ROWS 32u
#define GUI_RF_PANEL_W     700
#define GUI_RF_PANEL_GAP   8
#define GUI_RF_PANEL_H     830
#define GUI_RF_PLOT_H      126
#define GUI_RF_WF_H        88
#define GUI_RF_TX_ROWS     6
#define GUI_RF_MARGIN      8
#define GUI_RF_UI_HZ       25u
#define GUI_RF_POLL_BATCHES 8u
#define GUI_RF_OVERVIEW_SECONDS       10u
#define GUI_RF_OVERVIEW_ROWS          512u
#define GUI_RF_OVERVIEW_DISPLAY_ROWS  64u
#define GUI_RF_OVERVIEW_BINS          128u
#define GUI_RF_OVERVIEW_QS_PER_SECOND 1083333u
#define GUI_RF_OVERVIEW_WINDOW_QS \
    ((uint64_t)GUI_RF_OVERVIEW_SECONDS * GUI_RF_OVERVIEW_QS_PER_SECOND)
#define GUI_RF_OVERVIEW_BUCKET_QS \
    (GUI_RF_OVERVIEW_WINDOW_QS / GUI_RF_OVERVIEW_ROWS)

typedef void (*GuiRfDrawTextFn)(SDL_Renderer *renderer, int x, int y,
                                const char *text, int scale);

typedef enum GuiRfFocus {
    GUI_RF_FOCUS_NONE = 0,
    GUI_RF_FOCUS_CALL = 1,
    GUI_RF_FOCUS_SMS_SENDER = 2,
    GUI_RF_FOCUS_SMS_TEXT = 3
} GuiRfFocus;

typedef enum GuiRfSelectionKind {
    GUI_RF_SELECTION_NONE = 0,
    GUI_RF_SELECTION_RX = 1,
    GUI_RF_SELECTION_TX = 2
} GuiRfSelectionKind;

typedef struct GuiRfMonitor {
    GuiCosimProvider provider;
    GuiHostStatus host;
    GuiRfWorker *worker;
    GuiRfFftJob analysis_pending[2];
    unsigned analysis_pending_mask;
    uint64_t analysis_generation, analysis_serial;
    uint64_t analysis_rejected, analysis_input_dropped, analysis_output_dropped;
    uint64_t tx_fft_submitted_qs;
    int tx_fft_have_submission;
    GuiCosimRxSample fft_first, fft_last;
    uint64_t rx_segment_samples, rx_window_submitted, rx_segment_id;
    uint64_t rx_waterfall_segment;
    int rx_window_gap_before;
    /* GUICOSIM=1 is an explicit opt-in for RF observer work and this panel. */
    uint8_t monitor_enabled;
    bool qwerty_keys;
    int panel_visible;
    /* Local observer freeze; this must not gate the caller's emulation loop. */
    int monitor_paused;
    int snapshot_valid;
    int skip_snapshot_after_clear;
    GuiCosimSnapshot snapshot;
    GuiCosimRxSample rx_batch[GUI_COSIM_RX_BATCH_MAX];
    GuiCosimRxGap rx_gap_batch[GUI_COSIM_RX_GAP_BATCH_MAX];
    GuiCosimTxEvent tx_batch[GUI_COSIM_TX_BATCH_MAX];
    GuiCosimRxSample rx[GUI_RF_RX_HISTORY];
    unsigned rx_head;
    unsigned rx_count;
    uint64_t rx_last_sequence;
    int rx_have_sequence;
    GuiCosimTxEvent tx[GUI_RF_TX_HISTORY];
    unsigned tx_count;
    uint64_t tx_last_sequence;
    int tx_have_sequence;
    GuiCosimTxIqSample tx_iq[GUI_RF_TX_IQ_HISTORY];
    uint8_t tx_iq_gap_before[GUI_RF_TX_IQ_HISTORY];
    unsigned tx_iq_head;
    unsigned tx_iq_count;
    unsigned tx_iq_segment_count;
    uint64_t tx_segment_samples;
    int tx_iq_mark_next_gap;
    uint64_t tx_iq_last_sequence;
    int tx_iq_have_sequence;
    uint64_t tx_iq_drop_seen;
    uint64_t tx_iq_drop_count;
    uint64_t tx_iq_gap_count;
    int tx_iq_have_drop_seen;
    double tx_fft_db[GUI_RF_FFT_BINS];
    unsigned tx_fft_sample_count;
    int tx_fft_valid, tx_fft_available;
    int tx_fft_gap;
    uint64_t tx_fft_first_qs;
    uint64_t tx_fft_last_qs;
    GuiCosimTxIqSample tx_fft_first;
    GuiCosimTxIqSample tx_fft_last;
    uint8_t tx_waterfall[GUI_RF_WF_ROWS][GUI_RF_WF_BINS];
    uint8_t tx_waterfall_valid[GUI_RF_WF_ROWS];
    uint8_t tx_waterfall_present[GUI_RF_WF_ROWS];
    uint8_t tx_waterfall_gap[GUI_RF_WF_ROWS];
    uint8_t tx_waterfall_metadata_valid[GUI_RF_WF_ROWS];
    uint8_t tx_waterfall_tn[GUI_RF_WF_ROWS];
    uint32_t tx_waterfall_fn[GUI_RF_WF_ROWS];
    uint64_t tx_waterfall_qs[GUI_RF_WF_ROWS];
    uint16_t tx_waterfall_arfcn[GUI_RF_WF_ROWS];
    unsigned tx_waterfall_head;
    uint64_t tx_waterfall_last_bucket;
    int tx_waterfall_have_bucket;
    int tx_waterfall_gap_pending;
    int tx_waterfall_detail;
    uint8_t tx_overview[GUI_RF_TX_OVERVIEW_ROWS][GUI_RF_OVERVIEW_BINS];
    uint8_t tx_overview_valid[GUI_RF_TX_OVERVIEW_ROWS];
    uint8_t tx_overview_present[GUI_RF_TX_OVERVIEW_ROWS];
    uint8_t tx_overview_gap[GUI_RF_TX_OVERVIEW_ROWS];
    uint8_t tx_overview_metadata_valid[GUI_RF_TX_OVERVIEW_ROWS];
    uint8_t tx_overview_tn[GUI_RF_TX_OVERVIEW_ROWS];
    uint32_t tx_overview_fn[GUI_RF_TX_OVERVIEW_ROWS];
    uint64_t tx_overview_qs[GUI_RF_TX_OVERVIEW_ROWS];
    uint16_t tx_overview_arfcn[GUI_RF_TX_OVERVIEW_ROWS];
    uint64_t tx_overview_bucket[GUI_RF_TX_OVERVIEW_ROWS];
    uint64_t tx_overview_last_bucket;
    int tx_overview_have_bucket;
    double fft_db[GUI_RF_FFT_BINS];
    unsigned fft_sample_count;
    int fft_valid, fft_available;
    int fft_gap;
    uint64_t fft_first_qs;
    uint64_t fft_last_qs;
    int fft_time_mixed;
    uint8_t waterfall[GUI_RF_WF_ROWS][GUI_RF_WF_BINS];
    uint8_t waterfall_valid[GUI_RF_WF_ROWS];
    uint8_t waterfall_time_valid[GUI_RF_WF_ROWS];
    uint64_t waterfall_qs[GUI_RF_WF_ROWS];
    unsigned waterfall_head;
    GuiCosimRxSample waterfall_first[GUI_RF_WF_ROWS];
    GuiCosimRxSample waterfall_last[GUI_RF_WF_ROWS];
    uint64_t waterfall_row_id[GUI_RF_WF_ROWS];
    uint64_t waterfall_next_id;
    uint8_t waterfall_metadata_valid[GUI_RF_WF_ROWS];
    uint8_t overview[GUI_RF_OVERVIEW_ROWS][GUI_RF_OVERVIEW_BINS];
    uint8_t overview_valid[GUI_RF_OVERVIEW_ROWS];
    uint8_t overview_gap[GUI_RF_OVERVIEW_ROWS];
    uint64_t overview_bucket[GUI_RF_OVERVIEW_ROWS];
    uint64_t overview_last_bucket;
    int overview_have_bucket;
    int overview_untimed;
    SDL_Texture *waterfall_tex;
    SDL_PixelFormat *waterfall_fmt;
    uint32_t waterfall_px[GUI_RF_WF_ROWS * GUI_RF_WF_BINS];
    int waterfall_dirty;
    SDL_Texture *tx_waterfall_tex;
    SDL_PixelFormat *tx_waterfall_fmt;
    uint32_t tx_waterfall_px[GUI_RF_TX_WF_DISPLAY_ROWS * GUI_RF_WF_BINS];
    int tx_waterfall_dirty;
    SDL_Texture *overview_tex;
    SDL_PixelFormat *overview_fmt;
    uint32_t overview_px[GUI_RF_OVERVIEW_DISPLAY_ROWS * GUI_RF_OVERVIEW_BINS];
    int overview_dirty;
    SDL_Texture *panel_tex;
    int panel_dirty;
    int panel_origin_x;
    int panel_origin_y;
    uint64_t rx_ring_drop_seen;
    uint64_t rx_queue_drop_seen;
    uint64_t rx_source_gap_seen;
    uint64_t rx_source_edge_seen;
    uint64_t rx_pair_discontinuity_seen;
    uint64_t rx_gap_drop_seen;
    uint64_t rx_gap_drop_count;
    uint64_t rx_gap_total;
    GuiCosimRxGap rx_last_gap;
    int rx_have_ring_drop_seen;
    int rx_have_queue_drop_seen;
    int rx_have_source_gap_seen;
    int rx_have_source_edge_seen;
    int rx_have_pair_discontinuity_seen;
    int rx_have_gap_drop_seen;
    int rx_gap_valid;
    int rx_gap_run_open;
    int rx_gap_pending;
    int rx_mark_next_gap;
    int fft_untimed;

    SDL_Rect toggle_btn;
    SDL_Rect pause_btn;
    SDL_Rect clear_btn;
    SDL_Rect call_field;
    SDL_Rect call_page_btn;
    SDL_Rect sms_sender_field;
    SDL_Rect sms_text_field;
    SDL_Rect sms_send_btn;
    SDL_Rect service_settings_btn;
    SDL_Rect audio_btn;
    SDL_Rect waterfall_view;
    SDL_Rect tx_waterfall_view;
    SDL_Rect timeline_view;
    char call_number[GUI_COSIM_NUMBER_MAX + 1u];
    char sms_sender[GUI_COSIM_NUMBER_MAX + 1u];
    char sms_text[GUI_COSIM_SMS_TEXT_MAX + 1u];
    GuiCosimAudioMode audio_mode;
    int focus;
    GuiRfSelectionKind selection_kind;
    GuiCosimRxSample selected_rx_first;
    GuiCosimRxSample selected_rx_last;
    GuiCosimTxEvent selected_tx;
    uint64_t selected_waterfall_row_id;
    int selected_rx_valid;
    int selected_rx_gap;
    int selected_tx_valid;

    SDL_Window *window;
    SDL_Renderer *renderer;
    int base_width;
    int base_height;
    /* Caller-owned emulator pause level, controlled by the general SPACE key. */
    int *paused;
    GuiRfDrawTextFn draw_text;
    uint64_t ui_last_counter;
    uint64_t ui_interval_ticks;
    uint64_t ui_last_emulated_qs;
    int ui_counter_valid;
    int ui_have_emulated_qs;
} GuiRfMonitor;

/* Renderer-owned texture hooks used by the state/action translation unit. */
void gui_rf_render_texture_create(GuiRfMonitor *monitor);
void gui_dsp_render_status(GuiRfMonitor *rf, int x, int y);
void gui_host_render_status(GuiRfMonitor *rf, int x, int y);
void gui_rf_render_texture_destroy(GuiRfMonitor *monitor);
void gui_rf_render_overview_upload(GuiRfMonitor *monitor);
unsigned gui_rf_monitor_rx_index(const GuiRfMonitor *monitor, unsigned logical);
int gui_rf_monitor_number_valid(const char *value, int allow_empty);
const char *gui_rf_monitor_rx_gap_reason(const GuiCosimRxGap *gap);

void gui_rf_monitor_bind(GuiRfMonitor *monitor, SDL_Window *window,
                         SDL_Renderer *renderer, int base_width,
                         int base_height, int *paused,
                         GuiRfDrawTextFn draw_text);
void gui_rf_monitor_shutdown(GuiRfMonitor *monitor);
void gui_rf_monitor_reset(GuiRfMonitor *monitor);
void gui_rf_monitor_set_provider(GuiRfMonitor *monitor,
                                 const GuiCosimProvider *provider);
int gui_rf_monitor_has_provider(const GuiRfMonitor *monitor);
int gui_rf_monitor_panel_visible(const GuiRfMonitor *monitor);
void gui_rf_monitor_draw_toggle(GuiRfMonitor *monitor, int x, int y, int scale);
int gui_rf_monitor_handle_event(GuiRfMonitor *monitor, const SDL_Event *event);
void gui_rf_monitor_poll(GuiRfMonitor *monitor);
int gui_rf_rx_contiguous(const GuiCosimRxSample *a, const GuiCosimRxSample *b);
int gui_rf_rx_phase_delta(const GuiCosimRxSample *a, const GuiCosimRxSample *b, double *delta);
void gui_rf_monitor_rx_window_reset(GuiRfMonitor *monitor, int gap);
void gui_rf_monitor_rx_window_before(GuiRfMonitor *monitor, const GuiCosimRxSample *sample);
void gui_rf_monitor_rx_window_after(GuiRfMonitor *monitor);
void gui_rf_monitor_rx_window_flush(GuiRfMonitor *monitor, int short_only);
void gui_rf_monitor_analysis_poll(GuiRfMonitor *monitor);
void gui_rf_monitor_analysis_status(GuiRfMonitor *monitor, int x, int y);
void gui_rf_monitor_analysis_submit(GuiRfMonitor *monitor, GuiRfFftJob *job);
void gui_rf_monitor_rx_result(GuiRfMonitor *monitor, const GuiRfFftResult *result);
void gui_rf_monitor_tx_result(GuiRfMonitor *monitor, const GuiRfFftResult *result);
void gui_rf_monitor_draw(GuiRfMonitor *monitor, int x, int y);

#endif /* DCT3_SDL */

#endif /* DCT3_GUI_RF_MONITOR_H */
