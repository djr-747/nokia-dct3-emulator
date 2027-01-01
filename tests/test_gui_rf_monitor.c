#include "gui_rf_monitor.h"
#include "gui_audio_meter.h"

#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;
static char latest_row_label[160];
static int saw_tx_rate_label;
static int saw_tx_low_axis;
static int saw_tx_high_axis;
static int saw_tx_detail_title;
static int saw_tx_overview_title;

#define CHECK(condition) do { \
    if (!(condition)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); \
        ++failures; \
    } \
} while (0)

static void poll_and_finish_analysis(GuiRfMonitor *monitor)
{
    gui_rf_monitor_poll(monitor);
    if (monitor->monitor_paused) return;
    for (unsigned n = 0; n < 1000; ++n) {
        gui_rf_monitor_analysis_poll(monitor);
        if (!monitor->analysis_pending_mask && gui_rf_worker_idle(monitor->worker)) return;
        SDL_Delay(1);
    }
    CHECK(!"FFT worker did not drain within one second");
}

typedef struct {
    GuiCosimRxSample view[2u * GUI_RF_FFT_N];
    size_t count;
    GuiCosimRxGap gap_view[4];
    unsigned gap_count;
    uint64_t gap_dropped;
    uint64_t pair_discontinuities;
    int gap_view_typed;
    GuiCosimTxIqSample tx_iq[2u * GUI_RF_FFT_N + 44u];
    size_t tx_iq_count;
    uint64_t tx_iq_ring_dropped;
    uint64_t ring_dropped;
    unsigned snapshots;
    unsigned clear_actions;
    unsigned actions;
    GuiCosimAction last_action;
} Feed;

static void feed_sequences(Feed *feed, uint64_t first);

static int feed_snapshot(void *opaque, GuiCosimSnapshot *out)
{
    Feed *feed = (Feed *)opaque;

    if (!feed || !out)
        return 0;
    ++feed->snapshots;
    out->abi_version = GUI_COSIM_ABI_VERSION;
    out->rx_iq = feed->view;
    out->rx_iq_count = feed->count;
    out->rx_iq_capacity = sizeof feed->view / sizeof feed->view[0];
    out->rx_pair_discontinuities = feed->pair_discontinuities;
    if (feed->gap_view_typed) {
        out->rx_gaps = feed->gap_view;
        out->rx_gap_count = feed->gap_count;
        out->rx_gap_dropped = feed->gap_dropped;
    }
    out->rx_ring_dropped = feed->ring_dropped;
    out->tx_iq = feed->tx_iq;
    out->tx_iq_count = feed->tx_iq_count;
    out->tx_iq_capacity = sizeof feed->tx_iq / sizeof feed->tx_iq[0];
    out->tx_iq_ring_dropped = feed->tx_iq_ring_dropped;
    out->tx_iq_active_samples = feed->tx_iq_count;
    return 1;
}

static void feed_action(void *opaque, const GuiCosimAction *action)
{
    Feed *feed = (Feed *)opaque;
    if (feed && action) {
        ++feed->actions;
        feed->last_action = *action;
    }
    if (feed && action && action->code == GUI_COSIM_ACTION_MONITOR_CLEAR)
        ++feed->clear_actions;
}

static void test_explicit_monitor_gate(void)
{
    Feed feed;
    GuiRfMonitor monitor;
    GuiCosimProvider provider;
    SDL_Event event;

    memset(&feed, 0, sizeof feed);
    feed_sequences(&feed, 10u);
    memset(&monitor, 0, sizeof monitor);
    memset(&provider, 0, sizeof provider);
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;

    setenv("GUICOSIM", "0", 1);
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(!gui_rf_monitor_has_provider(&monitor));
    CHECK(!gui_rf_monitor_panel_visible(&monitor));
    CHECK(feed.snapshots == 0u);
    CHECK(monitor.worker == NULL);
    CHECK(monitor.rx_count == 0u);
    CHECK(!monitor.snapshot_valid);
    CHECK(!monitor.fft_valid);
    CHECK(!monitor.tx_fft_valid);
    CHECK(monitor.tx_iq_count == 0u);
    CHECK(monitor.waterfall_next_id == 0u);
    CHECK(!monitor.overview_have_bucket);
    monitor.panel_dirty = 0;
    monitor.tx_waterfall_dirty = 0;
    gui_rf_monitor_draw_toggle(&monitor, 0, 0, 1);
    gui_rf_monitor_draw(&monitor, 0, 0);
    CHECK(monitor.toggle_btn.w == 0);
    CHECK(!monitor.panel_dirty);
    CHECK(!monitor.tx_waterfall_dirty);

    setenv("GUICOSIM", "1", 1);
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(gui_rf_monitor_has_provider(&monitor));
    CHECK(gui_rf_monitor_panel_visible(&monitor));
    CHECK(feed.snapshots == 1u);
    CHECK(monitor.rx_count == 4u);
    memset(&event, 0, sizeof event);
    event.type = SDL_KEYDOWN;
    event.key.keysym.sym = SDLK_F6;
    monitor.focus = GUI_RF_FOCUS_CALL;
    CHECK(gui_rf_monitor_handle_event(&monitor, &event) == 1);
    CHECK(!gui_rf_monitor_panel_visible(&monitor));
    CHECK(monitor.focus == GUI_RF_FOCUS_NONE);
    unsigned snapshots_before_hide = feed.snapshots;
    strcpy(monitor.call_number, "12345");
    monitor.ui_counter_valid = 0;
    gui_rf_monitor_poll(&monitor);
    CHECK(feed.snapshots == snapshots_before_hide);
    CHECK(!monitor.snapshot_valid && monitor.rx_count == 0u);
    CHECK(!monitor.fft_valid && !monitor.tx_fft_valid);
    CHECK(gui_rf_monitor_handle_event(&monitor, &event) == 1);
    CHECK(gui_rf_monitor_panel_visible(&monitor));
    CHECK(strcmp(monitor.call_number, "12345") == 0);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(feed.snapshots == snapshots_before_hide + 1u);
    CHECK(monitor.snapshot_valid && monitor.rx_count == 4u);
    unsetenv("GUICOSIM");
    gui_rf_monitor_shutdown(&monitor);
}

static void feed_sequences(Feed *feed, uint64_t first)
{
    const size_t count = 4u;
    memset(feed->view, 0, sizeof feed->view);
    feed->count = count;
    for (size_t i = 0u; i < feed->count; ++i) {
        feed->view[i].sequence = first + i;
        feed->view[i].lane = 'B';
        feed->view[i].sequence_step = 1u;
        feed->view[i].i = (int16_t)(100 + i);
        feed->view[i].q = (int16_t)(-100 - (int)i);
    }
}

static void feed_tx_iq(Feed *feed, uint64_t first_sequence,
                       uint64_t first_qs, size_t count,
                       uint64_t generation)
{
    if (count > sizeof feed->tx_iq / sizeof feed->tx_iq[0])
        count = sizeof feed->tx_iq / sizeof feed->tx_iq[0];
    feed->tx_iq_count = count;
    for (size_t i = 0u; i < count; ++i) {
        GuiCosimTxIqSample *sample = &feed->tx_iq[i];
        memset(sample, 0, sizeof *sample);
        sample->sequence = first_sequence + i;
        sample->absolute_qs = first_qs + i * 2u;
        sample->start_qs = first_qs;
        sample->source_generation = generation;
        sample->frame_fn = 42u;
        sample->arfcn = 71u;
        sample->i = (int16_t)(10000 + (int)(i % 17u) * 20);
        sample->q = (int16_t)(-3000 + (int)(i % 13u) * 15);
        sample->timeslot = 3u;
        sample->lane = 'B';
        sample->source = GUI_COSIM_TX_IQ_SOURCE_P39;
        sample->status = GUI_COSIM_TX_IQ_STATUS_ACTIVE;
    }
}

static void capture_draw_text(SDL_Renderer *renderer, int x, int y,
                              const char *text, int scale)
{
    (void)renderer;
    (void)x;
    (void)y;
    (void)scale;
    if (text && strncmp(text, "TX LATEST ROW QS ", 17u) == 0)
        snprintf(latest_row_label, sizeof latest_row_label, "%s", text);
    if (text && strstr(text, "TX SAMPLE RATE 541.667 kS/s / FFT LOSS ") == text)
        saw_tx_rate_label = 1;
    if (text && strcmp(text, "-270.833kHz") == 0)
        saw_tx_low_axis = 1;
    if (text && strcmp(text, "+270.833kHz") == 0)
        saw_tx_high_axis = 1;
    if (text && strcmp(text,
        "TX DETAIL / 625 QS per row / 32 rows / click 10s") == 0)
        saw_tx_detail_title = 1;
    if (text && strcmp(text,
        "TX 10s OVERVIEW / 32 rows (~312ms each) / click detail") == 0)
        saw_tx_overview_title = 1;
}

static void feed_full_scale_tones(Feed *feed)
{
    memset(feed, 0, sizeof *feed);
    feed->count = GUI_RF_FFT_N;
    for (size_t i = 0u; i < feed->count; ++i) {
        GuiCosimRxSample *sample = &feed->view[i];
        sample->sequence = i + 1u;
        sample->sequence_step = 1u;
        sample->i = 32767;
        sample->q = 0;
        sample->source_qs_valid = 1u;
        sample->source_qs = i * 2u;
    }
    feed->tx_iq_count = GUI_RF_FFT_N;
    feed_tx_iq(feed, 1u, 0u, feed->tx_iq_count, 1u);
    for (size_t i = 0u; i < feed->tx_iq_count; ++i) {
        feed->tx_iq[i].i = 32767;
        feed->tx_iq[i].q = 0;
    }
}

static char meter_rows[2][2][64];

static void capture_meter_text(SDL_Renderer *renderer, int x, int y, const char *text, int scale)
{
    (void)renderer;
    if (y < 20) return; /* Internet status above both rows. */
    CHECK(scale == 1 && x >= 0 && x + (int)strlen(text) * 9 <= GUI_RF_PANEL_W && y + 8 <= 76);
    char *row = meter_rows[y >= 45][x >= GUI_RF_PANEL_W / 2];
    size_t used = strlen(row);
    snprintf(row + used, sizeof meter_rows[0][0] - used, "%s%s", used ? " " : "", text);
}

static void test_host_audio_routing(void)
{
    static GuiRfMonitor monitor;
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(0, GUI_RF_PANEL_W, 76, 32,
                                                          SDL_PIXELFORMAT_ARGB8888);
    CHECK(surface != NULL);
    if (!surface) return;
    monitor.renderer = SDL_CreateSoftwareRenderer(surface);
    CHECK(monitor.renderer != NULL);
    if (monitor.renderer) {
        monitor.draw_text = capture_meter_text;
        monitor.host = (GuiHostStatus){
            .speaker_enabled = 1, .speaker_peak = 0, .buzzer_peak = 16384,
            .external_peak = 4096, .headphone_peak = {32768, 8192},
        };
        static const struct {
            GuiAudioOutput output;
            const char *upper, *lower;
        } cases[] = {
            {GUI_AUDIO_HANDSET, "SPEAKER SILENT", "HOST AUDIO / PEAK LEVELS"},
            {GUI_AUDIO_HEADSET, "SPEAKER SILENT", "HEADSET -18 dBFS"},
            {GUI_AUDIO_HANDSFREE, "SPEAKER SILENT", "HANDS FREE -18 dBFS"},
            {GUI_AUDIO_STEREO, "HEADSET L +0 dBFS CLIP", "HEADSET R -12 dBFS"},
            {GUI_AUDIO_VEHICLE, "HANDSET SILENT", "CAR SPEAKER -18 dBFS"},
            {GUI_AUDIO_HANDSET, "SPEAKER SILENT", "HOST AUDIO / PEAK LEVELS"},
        };
        for (unsigned pass = 0; pass < sizeof cases / sizeof cases[0]; ++pass) {
            monitor.host.audio_output = cases[pass].output;
            memset(meter_rows, 0, sizeof meter_rows);
            gui_host_render_status(&monitor, 0, 0);
            CHECK(strcmp(meter_rows[0][0], "MIC  OFF") == 0);
            CHECK(strcmp(meter_rows[1][0], "BUZZER -6 dBFS") == 0);
            CHECK(strcmp(meter_rows[0][1], cases[pass].upper) == 0);
            CHECK(strcmp(meter_rows[1][1], cases[pass].lower) == 0);
        }
        monitor.host.audio_output = GUI_AUDIO_HEADSET;
        monitor.host.speaker_peak = 8192;
        monitor.host.external_peak = monitor.host.buzzer_peak = 0;
        memset(meter_rows, 0, sizeof meter_rows);
        gui_host_render_status(&monitor, 0, 0);
        CHECK(strcmp(meter_rows[1][0], "BUZZER SILENT") == 0);
        CHECK(strcmp(meter_rows[0][1], "SPEAKER -12 dBFS") == 0);
        CHECK(strcmp(meter_rows[1][1], "HEADSET SILENT") == 0);
        SDL_DestroyRenderer(monitor.renderer);
        monitor.renderer = NULL;
    }
    SDL_FreeSurface(surface);
}

static void render_panel_once(GuiRfMonitor *monitor)
{
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(
        0, GUI_RF_PANEL_W, GUI_RF_PANEL_H, 32, SDL_PIXELFORMAT_ARGB8888);
    SDL_Renderer *renderer;

    CHECK(surface != NULL);
    if (!surface)
        return;
    renderer = SDL_CreateSoftwareRenderer(surface);
    CHECK(renderer != NULL);
    if (!renderer) {
        SDL_FreeSurface(surface);
        return;
    }
    gui_rf_monitor_bind(monitor, NULL, renderer, 320, 240, NULL,
                        capture_draw_text);
    gui_rf_monitor_draw(monitor, 0, 0);
    if (monitor->tx_waterfall_tex)
        CHECK(!monitor->tx_waterfall_dirty);
    gui_rf_monitor_bind(monitor, NULL, NULL, 320, 240, NULL, capture_draw_text);
    SDL_DestroyRenderer(renderer);
    SDL_FreeSurface(surface);
}

static void click_control(GuiRfMonitor *monitor, SDL_Rect rect)
{
    SDL_Event event = {0};
    CHECK(rect.w > 0 && rect.h > 0);
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = rect.x + rect.w / 2;
    event.button.y = rect.y + rect.h / 2;
    CHECK(gui_rf_monitor_handle_event(monitor, &event));
}

static void type_control(GuiRfMonitor *monitor, const char *text)
{
    SDL_Event event = {0};
    event.type = SDL_TEXTINPUT;
    snprintf(event.text.text, sizeof event.text.text, "%s", text);
    CHECK(gui_rf_monitor_handle_event(monitor, &event));
}

static void test_network_control_events(void)
{
    Feed feed = {0};
    GuiRfMonitor monitor = {0};
    GuiCosimProvider provider = {0};
    SDL_Surface *surface = SDL_CreateRGBSurfaceWithFormat(
        0, GUI_RF_PANEL_W, GUI_RF_PANEL_H, 32, SDL_PIXELFORMAT_ARGB8888);
    SDL_Renderer *renderer = surface ? SDL_CreateSoftwareRenderer(surface) : NULL;
    int emulator_paused = 0;
    CHECK(renderer != NULL);
    if (!renderer) { SDL_FreeSurface(surface); return; }
    feed.gap_view_typed = 1;
    feed.gap_count = 1u;
    feed.gap_view[0].sequence = 1u;
    feed.gap_view[0].value = 0;
    feed.gap_view[0].status = GUI_COSIM_RX_STATUS_RX_CLOSED;
    feed.gap_view[0].source = GUI_COSIM_RX_SOURCE_UNKNOWN;
    feed.gap_view[0].lane = '-';
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    provider.action = feed_action;
    gui_rf_monitor_set_provider(&monitor, &provider);
    gui_rf_monitor_bind(&monitor, NULL, renderer, 320, 240,
                        &emulator_paused, capture_draw_text);
    gui_rf_monitor_draw(&monitor, 0, 0);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.rx_gap_total == 1u && monitor.rx_gap_valid);
    CHECK(monitor.rx_last_gap.sequence == 1u);
    unsigned before = feed.actions;
    click_control(&monitor, monitor.call_page_btn);
    CHECK(feed.actions == before); /* empty number cannot page */
    click_control(&monitor, monitor.call_field);
    type_control(&monitor, "+61412345678");
    click_control(&monitor, monitor.call_page_btn);
    CHECK(feed.last_action.code == GUI_COSIM_ACTION_MT_CALL_PAGE);
    CHECK(strcmp(feed.last_action.called_number, "+61412345678") == 0);
    click_control(&monitor, monitor.sms_sender_field);
    type_control(&monitor, "12345");
    click_control(&monitor, monitor.sms_text_field);
    type_control(&monitor, "hello handset");
    click_control(&monitor, monitor.sms_send_btn);
    CHECK(feed.last_action.code == GUI_COSIM_ACTION_MT_SMS_SEND);
    CHECK(strcmp(feed.last_action.sms_sender, "12345") == 0);
    CHECK(strcmp(feed.last_action.sms_text, "hello handset") == 0);
    CHECK(feed.last_action.sms_text_len == 13);
    CHECK(monitor.audio_mode == GUI_COSIM_AUDIO_FISH);
    click_control(&monitor, monitor.audio_btn);
    CHECK(feed.last_action.code == GUI_COSIM_ACTION_AUDIO_MODE);
    CHECK(feed.last_action.audio_mode == GUI_COSIM_AUDIO_ECHO);
    click_control(&monitor, monitor.audio_btn);
    CHECK(feed.last_action.audio_mode == GUI_COSIM_AUDIO_FISH);
    feed.gap_view[0].sequence = 2u;
    unsigned snapshots = feed.snapshots;
    click_control(&monitor, monitor.pause_btn);
    CHECK(monitor.monitor_paused);
    CHECK(!emulator_paused);
    gui_rf_monitor_poll(&monitor);
    CHECK(feed.snapshots == snapshots);
    CHECK(monitor.rx_gap_total == 1u && monitor.rx_last_gap.sequence == 1u);
    click_control(&monitor, monitor.pause_btn);
    CHECK(!monitor.monitor_paused);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(feed.snapshots == snapshots + 1u);
    CHECK(monitor.rx_gap_total == 2u && monitor.rx_last_gap.sequence == 2u);
    click_control(&monitor, monitor.clear_btn);
    CHECK(feed.clear_actions == 1);
    CHECK(monitor.rx_gap_total == 0u && !monitor.rx_gap_valid);
    CHECK(monitor.rx_last_gap.sequence == 0u);
    CHECK(monitor.rx_gap_drop_count == 0u && !monitor.rx_gap_run_open);
    gui_rf_monitor_shutdown(&monitor);
    SDL_DestroyRenderer(renderer);
    SDL_FreeSurface(surface);
}

static unsigned oldest_index(const GuiRfMonitor *monitor)
{
    return gui_rf_monitor_rx_index(monitor, 0u);
}

static void test_sequence_rewind_marks_gap(void)
{
    Feed feed;
    GuiRfMonitor monitor;
    GuiCosimProvider provider;
    unsigned oldest;

    memset(&feed, 0, sizeof feed);
    feed_sequences(&feed, 10u);
    memset(&monitor, 0, sizeof monitor);
    memset(&provider, 0, sizeof provider);
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);

    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.rx_count == 4u);
    oldest = oldest_index(&monitor);
    CHECK(!(monitor.rx[oldest].status & GUI_COSIM_RX_STATUS_GAP));

    feed_sequences(&feed, 1u);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.rx_count == 4u);
    oldest = oldest_index(&monitor);
    CHECK(monitor.rx[oldest].sequence == 1u);
    CHECK(monitor.rx[oldest].status & GUI_COSIM_RX_STATUS_GAP);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_initial_loss_counter_marks_gap(void)
{
    Feed feed;
    GuiRfMonitor monitor;
    GuiCosimProvider provider;
    unsigned oldest;

    memset(&feed, 0, sizeof feed);
    feed_sequences(&feed, 20u);
    feed.ring_dropped = 3u;
    memset(&monitor, 0, sizeof monitor);
    memset(&provider, 0, sizeof provider);
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    oldest = oldest_index(&monitor);
    CHECK(monitor.rx[oldest].status & GUI_COSIM_RX_STATUS_GAP);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_loss_preserves_waterfall(void)
{
    Feed feed = {0};
    GuiRfMonitor monitor = {0};
    GuiCosimProvider provider = {0};
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    feed.count = GUI_RF_FFT_N;
    for (unsigned i = 0; i < GUI_RF_FFT_N; ++i) {
        feed.view[i].sequence = i + 1u;
        feed.view[i].sequence_step = 1;
        feed.view[i].i = 1000;
    }
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.waterfall_valid[0]);
    CHECK(monitor.waterfall_row_id[0] == 1u);
    for (unsigned i = 0; i < GUI_RF_FFT_N; ++i)
        feed.view[i].sequence += GUI_RF_FFT_N + 10u;
    feed.ring_dropped = 10;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.waterfall_valid[0]);
    CHECK(monitor.waterfall_row_id[0] == 1u);
    CHECK(monitor.waterfall_row_id[1] == 2u);
    CHECK(!monitor.waterfall_valid[1]);
    CHECK(!monitor.waterfall_metadata_valid[1]);
    CHECK(monitor.rx_count == GUI_RF_FFT_N);
    CHECK(!monitor.fft_gap); /* gap precedes this complete clean window */
    CHECK(monitor.waterfall_next_id == 3u);
    for (unsigned i = 0; i < GUI_RF_FFT_N; ++i)
        feed.view[i].sequence += GUI_RF_FFT_N;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(!monitor.fft_gap);
    CHECK(monitor.waterfall_valid[3]);
    CHECK(monitor.waterfall_valid[0]);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_tx_iq_batch_pause_and_resume(void)
{
    Feed feed;
    GuiRfMonitor monitor;
    GuiCosimProvider provider;
    unsigned snapshots;
    unsigned rx_count;
    uint64_t last_qs;
    unsigned tx_head;
    uint64_t overview_bucket;

    memset(&feed, 0, sizeof feed);
    feed_sequences(&feed, 10u);
    feed_tx_iq(&feed, 100u, 1000u, 300u, 5u);
    memset(&monitor, 0, sizeof monitor);
    memset(&provider, 0, sizeof provider);
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);

    CHECK(feed.snapshots == 1u);
    CHECK(monitor.tx_iq_count == 300u);
    CHECK(monitor.tx_iq_segment_count == 300u);
    CHECK(monitor.tx_fft_valid);
    CHECK(monitor.tx_fft_first.absolute_qs == 1000u);
    CHECK(monitor.tx_fft_last.absolute_qs == 1598u);
    CHECK(monitor.tx_fft_last.frame_fn == 42u);
    CHECK(monitor.tx_fft_last.timeslot == 3u);
    CHECK(monitor.tx_fft_last.arfcn == 71u);
    CHECK(GUI_RF_TX_SAMPLE_RATE_HZ == 541666.5);
    CHECK(GUI_RF_TX_NYQUIST_HZ == 270833.25);
    CHECK(monitor.tx_waterfall_head == 2u);
    CHECK(monitor.tx_waterfall_valid[1]);
    CHECK(monitor.tx_waterfall_metadata_valid[1]);
    CHECK(monitor.tx_waterfall_qs[1] == 1598u);
    CHECK(monitor.tx_waterfall_arfcn[1] == 71u);
    CHECK(monitor.tx_overview_have_bucket);
    CHECK(monitor.tx_overview_valid[0]);
    saw_tx_rate_label = 0;
    saw_tx_low_axis = 0;
    saw_tx_high_axis = 0;
    saw_tx_detail_title = 0;
    render_panel_once(&monitor);
    CHECK(saw_tx_rate_label);
    CHECK(saw_tx_low_axis);
    CHECK(saw_tx_high_axis);
    CHECK(saw_tx_detail_title);

    snapshots = feed.snapshots;
    rx_count = monitor.rx_count;
    last_qs = monitor.tx_fft_last_qs;
    tx_head = monitor.tx_waterfall_head;
    overview_bucket = monitor.tx_overview_last_bucket;
    feed_tx_iq(&feed, 400u, 1600u, 1u, 5u);
    monitor.monitor_paused = 1;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(feed.snapshots == snapshots);
    CHECK(monitor.tx_iq_count == 300u);
    CHECK(monitor.tx_fft_last_qs == last_qs);
    CHECK(monitor.rx_count == rx_count);
    CHECK(monitor.tx_waterfall_head == tx_head);
    CHECK(monitor.tx_overview_last_bucket == overview_bucket);

    monitor.monitor_paused = 0;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(feed.snapshots == snapshots + 1u);
    CHECK(monitor.tx_iq_count == 301u);
    CHECK(monitor.tx_fft_last_qs == 1600u);
    CHECK(monitor.tx_waterfall_head == tx_head);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_tx_iq_drop_gap_and_clear(void)
{
    Feed feed;
    GuiRfMonitor monitor;
    GuiCosimProvider provider;
    SDL_Event event;
    unsigned newest;

    memset(&feed, 0, sizeof feed);
    feed_tx_iq(&feed, 1u, 2000u, 300u, 8u);
    memset(&monitor, 0, sizeof monitor);
    memset(&provider, 0, sizeof provider);
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    provider.action = feed_action;
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_fft_valid);
    CHECK(monitor.tx_iq_gap_count == 0u);
    CHECK(monitor.tx_waterfall_head == 2u);

    feed.tx_iq_ring_dropped = 2u;
    feed_tx_iq(&feed, 500u, 9000u, 5u, 9u);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_iq_gap_count == 1u);
    CHECK(monitor.tx_iq_drop_count == 2u);
    CHECK(!monitor.tx_fft_valid);
    CHECK(monitor.tx_fft_available); /* Last completed window survives input gap. */
    newest = (monitor.tx_waterfall_head + GUI_RF_WF_ROWS - 1u) %
             GUI_RF_WF_ROWS;
    CHECK(!monitor.tx_waterfall_valid[newest]);
    CHECK(monitor.tx_waterfall_present[newest]);
    CHECK(monitor.tx_waterfall_gap[newest]);
    CHECK(monitor.tx_waterfall_metadata_valid[newest]);
    CHECK(monitor.tx_waterfall_qs[newest] == 9008u);
    CHECK(monitor.tx_waterfall_head == 12u);

    feed_tx_iq(&feed, 505u, 9010u, 256u, 9u);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_iq_gap_count == 1u);
    CHECK(monitor.tx_fft_valid);
    newest = (monitor.tx_waterfall_head + GUI_RF_WF_ROWS - 1u) %
             GUI_RF_WF_ROWS;
    CHECK(monitor.tx_waterfall_valid[newest]);
    CHECK(monitor.tx_waterfall_qs[newest] == 9520u);

    /* A sequence/QS hole is visible even when the producer drop counter did
     * not change between these snapshots. */
    feed_tx_iq(&feed, 800u, 10000u, 2u, 9u);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_iq_gap_count == 2u);
    CHECK(monitor.tx_iq_drop_count == 2u);
    CHECK(!monitor.tx_fft_valid);
    CHECK(monitor.tx_fft_available); /* Last completed window survives input gap. */
    newest = (monitor.tx_waterfall_head + GUI_RF_WF_ROWS - 1u) %
             GUI_RF_WF_ROWS;
    CHECK(!monitor.tx_waterfall_valid[newest]);
    CHECK(monitor.tx_waterfall_present[newest]);
    CHECK(monitor.tx_waterfall_gap[newest]);
    CHECK(monitor.tx_waterfall_qs[newest] == 10002u);

    monitor.panel_visible = 1;
    monitor.clear_btn = (SDL_Rect){ 10, 20, 40, 20 };
    memset(&event, 0, sizeof event);
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = 20;
    event.button.y = 25;
    CHECK(gui_rf_monitor_handle_event(&monitor, &event) == 1);
    CHECK(feed.clear_actions == 1u);
    CHECK(monitor.tx_iq_count == 0u);
    CHECK(monitor.tx_iq_drop_count == 0u);
    CHECK(monitor.tx_iq_gap_count == 0u);
    CHECK(!monitor.tx_iq_have_drop_seen);
    CHECK(!monitor.tx_fft_valid);
    CHECK(monitor.tx_waterfall_head == 0u);
    CHECK(!monitor.tx_overview_have_bucket);
    CHECK(!monitor.tx_overview_present[0]);
    CHECK(monitor.snapshot_valid == 0);
    for (unsigned row = 0u; row < GUI_RF_WF_ROWS; ++row)
        CHECK(!monitor.tx_waterfall_present[row]);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_tx_waterfall_detail_overview_timing(void)
{
    Feed feed;
    GuiRfMonitor monitor;
    GuiCosimProvider provider;
    unsigned newest;
    uint64_t latest_bucket;
    uint64_t first_bucket;
    SDL_Event event;

    memset(&feed, 0, sizeof feed);
    feed_tx_iq(&feed, 1u, 1000u, 1u, 11u);
    memset(&monitor, 0, sizeof monitor);
    memset(&provider, 0, sizeof provider);
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_waterfall_detail);
    CHECK(monitor.tx_waterfall_head == 1u);
    CHECK(monitor.tx_waterfall_qs[0] == 1000u);
    CHECK(monitor.tx_waterfall_fn[0] == 42u);
    CHECK(monitor.tx_waterfall_tn[0] == 3u);
    CHECK(monitor.tx_waterfall_arfcn[0] == 71u);

    /* One odd 625-QS slot interval lands in the adjacent slot row. */
    feed_tx_iq(&feed, 2u, 1625u, 1u, 11u);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_waterfall_head == 2u);
    CHECK(monitor.tx_waterfall_qs[1] == 1625u);
    CHECK(monitor.tx_waterfall_metadata_valid[1]);
    CHECK(monitor.tx_waterfall_arfcn[1] == 71u);

    /* Two slot intervals leave one explicit uncaptured row. */
    feed_tx_iq(&feed, 3u, 2875u, 1u, 11u);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_waterfall_head == 4u);
    CHECK(!monitor.tx_waterfall_present[2]);
    CHECK(!monitor.tx_waterfall_metadata_valid[2]);
    CHECK(monitor.tx_waterfall_present[3]);
    CHECK(monitor.tx_waterfall_qs[3] == 2875u);
    CHECK(monitor.tx_waterfall_fn[3] == 42u);
    CHECK(monitor.tx_waterfall_tn[3] == 3u);

    /* A timestamp jump fills a bounded 10-second overview with time buckets,
     * leaving uncaptured buckets blank rather than fabricating spectrum. */
    feed_tx_iq(&feed, 4u, 11000000u, 1u, 11u);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    latest_bucket = 11000000u / GUI_RF_OVERVIEW_BUCKET_QS;
    first_bucket = latest_bucket - (GUI_RF_TX_OVERVIEW_ROWS - 1u);
    CHECK(monitor.tx_overview_have_bucket);
    CHECK(monitor.tx_overview_last_bucket == latest_bucket);
    CHECK(monitor.tx_overview_bucket[first_bucket %
                                     GUI_RF_TX_OVERVIEW_ROWS] == first_bucket);
    CHECK(!monitor.tx_overview_present[first_bucket %
                                       GUI_RF_TX_OVERVIEW_ROWS]);
    CHECK((uint64_t)GUI_RF_TX_OVERVIEW_ROWS * GUI_RF_OVERVIEW_BUCKET_QS >=
          GUI_RF_OVERVIEW_WINDOW_QS - GUI_RF_OVERVIEW_ROWS);
    CHECK((uint64_t)GUI_RF_TX_OVERVIEW_ROWS * GUI_RF_OVERVIEW_BUCKET_QS <=
          GUI_RF_OVERVIEW_WINDOW_QS);
    newest = (monitor.tx_waterfall_head + GUI_RF_WF_ROWS - 1u) %
             GUI_RF_WF_ROWS;
    CHECK(monitor.tx_waterfall_qs[newest] == 11000000u);
    CHECK(monitor.tx_waterfall_metadata_valid[newest]);

    memset(latest_row_label, 0, sizeof latest_row_label);
    saw_tx_overview_title = 0;
    render_panel_once(&monitor);
    CHECK(strcmp(latest_row_label,
                 "TX LATEST ROW QS 11000000 FN 42 TN 3 ARFCN 71") == 0);
    CHECK(monitor.tx_waterfall_view.h >= GUI_RF_TX_WF_DISPLAY_ROWS + 18u);
    memset(&event, 0, sizeof event);
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = monitor.tx_waterfall_view.x + 2;
    event.button.y = monitor.tx_waterfall_view.y + 2;
    CHECK(gui_rf_monitor_handle_event(&monitor, &event) == 1);
    CHECK(!monitor.tx_waterfall_detail);
    CHECK(monitor.tx_waterfall_dirty);
    render_panel_once(&monitor);
    CHECK(saw_tx_overview_title);
    CHECK(gui_rf_monitor_handle_event(&monitor, &event) == 1);
    CHECK(monitor.tx_waterfall_detail);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_tx_hann_coherent_gain(void)
{
    Feed feed;
    GuiRfMonitor monitor;
    GuiCosimProvider provider;

    feed_full_scale_tones(&feed);
    memset(&monitor, 0, sizeof monitor);
    memset(&provider, 0, sizeof provider);
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.fft_valid);
    CHECK(monitor.tx_fft_valid);
    CHECK(monitor.fft_db[0] > -0.01 && monitor.fft_db[0] <= 0.0);
    CHECK(monitor.tx_fft_db[0] > -0.01 && monitor.tx_fft_db[0] <= 0.0);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_fft_stops_at_source_gap(void)
{
    Feed feed = {0};
    GuiRfMonitor monitor = {0};
    GuiCosimProvider provider = {0};
    provider.opaque = &feed; provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    feed.count = 300;
    for (unsigned pass = 0; pass < 2; ++pass) {
        for (unsigned i = 0; i < feed.count; ++i) {
            feed.view[i].sequence = pass * 300u + i + 1u;
            feed.view[i].sequence_step = 1;
            feed.view[i].source_qs_valid = 1;
            feed.view[i].source_qs = pass * 5000u + i * 2u;
            feed.view[i].i = pass ? 16384 : -16384;
        }
        monitor.ui_counter_valid = 0;
        poll_and_finish_analysis(&monitor);
        CHECK(monitor.fft_valid && !monitor.fft_gap);
        CHECK(monitor.fft_sample_count == 300);
        CHECK(monitor.fft_first_qs == pass * 5000u);
        CHECK(fabs(monitor.fft_db[0] + 6.020599913) < 0.002);
    }
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_continuity_and_phase(void)
{
    GuiCosimRxSample a = {0}, b = {0};
    double delta = 0;
    a.sequence = 1; b.sequence = 2;
    a.sequence_step = b.sequence_step = 1;
    a.source_qs_valid = b.source_qs_valid = 1;
    a.source_qs = 100; b.source_qs = 102;
    a.i = 16384; b.q = 16384;
    CHECK(gui_rf_rx_contiguous(&a, &b));
    CHECK(gui_rf_rx_phase_delta(&a, &b, &delta));
    CHECK(fabs(delta - 3.14159265358979323846 / 2.0) < 1e-12);
    b.status = GUI_COSIM_RX_STATUS_GAP;
    CHECK(!gui_rf_rx_phase_delta(&a, &b, &delta));
    b.status = GUI_COSIM_RX_STATUS_FIFO_DROP;
    CHECK(!gui_rf_rx_contiguous(&a, &b));
    b.status = 0; a.status = GUI_COSIM_RX_STATUS_GAP;
    CHECK(gui_rf_rx_contiguous(&a, &b)); /* Gap precedes a, not the a->b edge. */
    b.sequence = 4; CHECK(!gui_rf_rx_contiguous(&a, &b)); b.sequence = 2;
    b.source_qs = 500; CHECK(!gui_rf_rx_contiguous(&a, &b)); b.source_qs = 102;
    b.arfcn = 1; CHECK(!gui_rf_rx_contiguous(&a, &b)); b.arfcn = 0;
    b.source = 1; CHECK(!gui_rf_rx_contiguous(&a, &b)); b.source = 0;
    b.source_qs_valid = 0; CHECK(!gui_rf_rx_contiguous(&a, &b));
    a.source_qs_valid = 0; CHECK(gui_rf_rx_contiguous(&a, &b));
    b.q = 0;
    CHECK(gui_rf_rx_contiguous(&a, &b)); /* Zero IQ is still a captured sample. */
    CHECK(!gui_rf_rx_phase_delta(&a, &b, &delta));
}

static void test_tx_overlapping_windows_in_one_batch(void)
{
    GuiRfMonitor monitor = {0};
    Feed feed = {0};
    GuiCosimProvider provider = {0};
    provider.opaque = &feed; provider.snapshot = feed_snapshot;
    feed_tx_iq(&feed, 1, 1000, 1024, 9);
    gui_rf_monitor_set_provider(&monitor, &provider);
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.analysis_serial == 3);
    CHECK(monitor.tx_fft_sample_count == 512);
    CHECK(monitor.tx_fft_first_qs == 2024 && monitor.tx_fft_last_qs == 3046);
    CHECK(monitor.tx_iq_gap_count == 0);
    /* A later burst must not borrow the preceding burst's tail. */
    feed_tx_iq(&feed, 1025, 9000, 300, 10);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.tx_fft_sample_count == 300);
    CHECK(monitor.tx_fft_first_qs == 9000 && monitor.tx_fft_last_qs == 9598);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_overlapping_windows_in_one_batch(void)
{
    GuiRfMonitor monitor = {0};
    Feed feed = {0};
    GuiCosimProvider provider = {0};
    provider.opaque = &feed; provider.snapshot = feed_snapshot;
    feed.count = 1024;
    for (unsigned n = 0; n < feed.count; ++n) {
        feed.view[n].sequence = n + 1u;
        feed.view[n].sequence_step = 1;
        feed.view[n].source_qs_valid = 1;
        feed.view[n].source_qs = 2u * n;
        feed.view[n].i = 16384;
    }
    gui_rf_monitor_set_provider(&monitor, &provider);
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.analysis_serial == 3); /* [0,512),[256,768),[512,1024). */
    CHECK(monitor.fft_sample_count == 512 && monitor.fft_first_qs == 1024);
    CHECK(monitor.fft_last_qs == 2046);
    unsigned spectra = 0;
    for (unsigned row = 0; row < GUI_RF_WF_ROWS; ++row) {
        if (!monitor.waterfall_metadata_valid[row]) continue;
        ++spectra;
        uint64_t first = monitor.waterfall_first[row].sequence;
        CHECK(first == 1 || first == 257 || first == 513);
        CHECK(monitor.waterfall_last[row].sequence == first + 511);
    }
    CHECK(spectra + monitor.analysis_rejected + monitor.analysis_input_dropped +
          monitor.analysis_output_dropped == 3);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_ordered_gap_batch_splits_fft_and_coalesces(void)
{
    Feed feed = {0};
    GuiRfMonitor monitor = {0};
    GuiCosimProvider provider = {0};
    unsigned segment_before;
    unsigned windows = 0u;
    int saw_before = 0, saw_after = 0;
    const uint64_t first_gap = (uint64_t)GUI_RF_FFT_N * 2u + 1u;
    const uint64_t post_first = first_gap + 3u;

    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    feed.gap_view_typed = 1;
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor); /* Establish typed-counter baseline. */
    segment_before = monitor.rx_segment_id;

    feed.count = 2u * GUI_RF_FFT_N;
    for (unsigned n = 0u; n < feed.count; ++n) {
        GuiCosimRxSample *sample = &feed.view[n];
        memset(sample, 0, sizeof *sample);
        sample->sequence = 2u * (n + 1u) + (n >= GUI_RF_FFT_N ? 2u : 0u);
        sample->sequence_step = 2u;
        sample->source_qs_valid = 1u;
        sample->source_qs = sample->sequence;
        sample->lane = 'B';
        sample->i = n < GUI_RF_FFT_N ? -16384 : 16384;
    }
    feed.gap_count = 2u;
    feed.gap_view[0].sequence = first_gap;
    feed.gap_view[0].value = 0;
    feed.gap_view[0].status = GUI_COSIM_RX_STATUS_RX_CLOSED;
    feed.gap_view[0].source = GUI_COSIM_RX_SOURCE_UNKNOWN;
    feed.gap_view[0].lane = '-';
    feed.gap_view[1] = feed.gap_view[0];
    feed.gap_view[1].sequence = first_gap + 1u;
    feed.pair_discontinuities = 2u;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);

    CHECK(monitor.rx_gap_total == 2u);
    CHECK(monitor.rx_last_gap.sequence == first_gap + 1u);
    CHECK(strcmp(gui_rf_monitor_rx_gap_reason(&monitor.rx_last_gap),
                 "closed") == 0);
    CHECK(monitor.rx_segment_id == segment_before + 1u);
    CHECK(monitor.analysis_serial == 2u);
    CHECK(monitor.fft_valid && monitor.fft_first.sequence == post_first);
    CHECK(monitor.fft_last.sequence == 4u * GUI_RF_FFT_N + 2u);
    CHECK(!monitor.rx_gap_run_open && !monitor.rx_gap_pending);
    for (unsigned row = 0u; row < GUI_RF_WF_ROWS; ++row) {
        if (!monitor.waterfall_metadata_valid[row])
            continue;
        ++windows;
        if (monitor.waterfall_first[row].sequence < first_gap) {
            saw_before = 1;
            CHECK(monitor.waterfall_last[row].sequence < first_gap);
        } else {
            saw_after = 1;
            CHECK(monitor.waterfall_first[row].sequence >= post_first);
        }
    }
    CHECK(windows == 2u && saw_before && saw_after);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_aggregate_waits_for_typed_gap_and_drop_breaks(void)
{
    Feed feed = {0};
    GuiRfMonitor monitor = {0};
    GuiCosimProvider provider = {0};
    unsigned segment_before;
    unsigned oldest;

    feed_sequences(&feed, 10u);
    feed.gap_view_typed = 1;
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    segment_before = monitor.rx_segment_id;
    CHECK(monitor.rx_count == 4u);

    /* The producer's aggregate count moves first, while its typed gap remains
     * queued behind these IQ records.  Typed providers must wait for position. */
    feed_sequences(&feed, 14u);
    feed.pair_discontinuities = 1u;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.rx_count == 8u);
    CHECK(monitor.rx_gap_total == 0u);
    CHECK(monitor.rx_segment_id == segment_before);

    feed_sequences(&feed, 19u);
    feed.gap_count = 1u;
    feed.gap_view[0].sequence = 18u;
    feed.gap_view[0].value = 0;
    feed.gap_view[0].status = GUI_COSIM_RX_STATUS_RX_CLOSED;
    feed.gap_view[0].source = GUI_COSIM_RX_SOURCE_UNKNOWN;
    feed.gap_view[0].lane = '-';
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.rx_gap_total == 1u && monitor.rx_last_gap.sequence == 18u);
    CHECK(monitor.rx_segment_id == segment_before + 1u);

    feed_sequences(&feed, 23u);
    feed.gap_count = 0u;
    feed.gap_dropped = 2u;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.rx_gap_total == 1u && monitor.rx_last_gap.sequence == 18u);
    CHECK(monitor.rx_gap_drop_count == 2u);
    CHECK(monitor.rx_segment_id == segment_before + 2u);
    CHECK(monitor.rx_count == 4u);
    oldest = oldest_index(&monitor);
    CHECK(monitor.rx[oldest].sequence == 23u);
    CHECK(monitor.rx[oldest].status & GUI_COSIM_RX_STATUS_GAP);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_rx_result_gap_order(void)
{
    GuiRfMonitor monitor = {0};
    GuiRfFftResult result = {0};
    result.count = 300;
    result.stamp.rx_segment = 1;
    result.stamp.rx_first.source_qs_valid = result.stamp.rx_last.source_qs_valid = 1;
    result.stamp.rx_last.source_qs = 598;
    gui_rf_monitor_rx_result(&monitor, &result);
    result.stamp.rx_segment = 2;
    result.stamp.gap_before = 1;
    result.stamp.rx_first.source_qs = 5000;
    result.stamp.rx_last.source_qs = 5598;
    gui_rf_monitor_rx_result(&monitor, &result);
    CHECK(monitor.waterfall_valid[0] && monitor.waterfall_qs[0] == 598);
    CHECK(!monitor.waterfall_metadata_valid[1] && !monitor.waterfall_valid[1]);
    CHECK(monitor.waterfall_valid[2] && monitor.waterfall_qs[2] == 5598);
    /* A longer preview of the same segment must not repeat its separator. */
    result.count = 400;
    result.stamp.rx_last.source_qs = 5798;
    gui_rf_monitor_rx_result(&monitor, &result);
    CHECK(monitor.waterfall_next_id == 4 && monitor.waterfall_valid[3]);
}

static void test_late_rx_result_keeps_gap_pending_and_tx_result(void)
{
    Feed feed = {0};
    GuiRfMonitor monitor = {0};
    GuiCosimProvider provider = {0};
    GuiRfFftResult old_rx = {0}, current_rx = {0}, tx = {0};
    uint64_t generation;
    unsigned pre_gap_segment;

    feed.gap_view_typed = 1;
    feed.gap_count = 1u;
    feed.gap_view[0].sequence = 600u;
    feed.gap_view[0].status = GUI_COSIM_RX_STATUS_RX_CLOSED;
    feed.gap_view[0].source = GUI_COSIM_RX_SOURCE_UNKNOWN;
    feed.gap_view[0].lane = '-';
    provider.opaque = &feed;
    provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    generation = monitor.analysis_generation;
    pre_gap_segment = monitor.rx_segment_id;
    monitor.ui_counter_valid = 0;
    poll_and_finish_analysis(&monitor);
    CHECK(monitor.rx_gap_pending && monitor.rx_gap_valid);
    CHECK(monitor.rx_last_gap.sequence == 600u);
    CHECK(monitor.analysis_generation == generation);

    /* A queued pre-gap result may arrive after the typed gap. It keeps its
     * historical spectrum row and cannot clear the newer gap marker. */
    old_rx.count = 300u;
    old_rx.stamp.rx_segment = pre_gap_segment;
    old_rx.stamp.rx_first.sequence = 10u;
    old_rx.stamp.rx_first.source_qs_valid = 1u;
    old_rx.stamp.rx_last.sequence = 599u;
    old_rx.stamp.rx_last.source_qs_valid = 1u;
    old_rx.stamp.rx_last.source_qs = 598u;
    gui_rf_monitor_rx_result(&monitor, &old_rx);
    CHECK(monitor.waterfall_valid[0] && monitor.waterfall_metadata_valid[0]);
    CHECK(monitor.waterfall_last[0].sequence == 599u);
    CHECK(monitor.rx_gap_pending);

    /* An older TX FFT remains admissible across the RX-only boundary. */
    tx.count = 300u;
    tx.stamp.direction = 1u;
    tx.stamp.generation = generation;
    tx.stamp.tx_first.absolute_qs = 1000u;
    tx.stamp.tx_last.absolute_qs = 1598u;
    gui_rf_monitor_tx_result(&monitor, &tx);
    CHECK(monitor.analysis_generation == generation);
    CHECK(monitor.tx_fft_valid && monitor.tx_fft_sample_count == 300u);
    CHECK(monitor.tx_fft_last_qs == 1598u);

    current_rx.count = 300u;
    current_rx.stamp.rx_segment = pre_gap_segment + 1u;
    current_rx.stamp.gap_before = 1;
    current_rx.stamp.rx_first.sequence = 601u;
    current_rx.stamp.rx_first.source_qs_valid = 1u;
    current_rx.stamp.rx_first.source_qs = 600u;
    current_rx.stamp.rx_last.sequence = 900u;
    current_rx.stamp.rx_last.source_qs_valid = 1u;
    current_rx.stamp.rx_last.source_qs = 1198u;
    gui_rf_monitor_rx_result(&monitor, &current_rx);
    CHECK(monitor.waterfall_valid[0]);
    CHECK(!monitor.waterfall_metadata_valid[1] && !monitor.waterfall_valid[1]);
    CHECK(monitor.waterfall_valid[2]);
    CHECK(!monitor.rx_gap_pending);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_worker_bounds_and_metadata(void)
{
    GuiRfWorker *worker = gui_rf_worker_create();
    GuiRfFftJob job = {0};
    GuiRfFftResult result;
    uint64_t in_drop = 0, out_drop = 0, last = 0;
    CHECK(worker != NULL);
    if (!worker) return;
    job.count = 300;
    job.stamp.generation = 987;
    job.stamp.rx_first.source_qs = 1234;
    job.stamp.rx_last.source_qs = 1832;
    for (unsigned n = 0; n < job.count; ++n) job.i[n] = 16384;
    /* Fill faster than a consumer: accepted input must remain bounded and
     * retain the newest job through either input or output overflow. */
    for (unsigned n = 1; n <= 4u * GUI_RF_WORKER_DEPTH; ++n) {
        job.stamp.serial = n;
        unsigned attempts = 0;
        while (!gui_rf_worker_submit(worker, &job) && ++attempts < 1000) SDL_Delay(1);
        CHECK(attempts < 1000);
    }
    for (unsigned n = 0; n < 1000; ++n) {
        while (gui_rf_worker_take(worker, &result, &in_drop, &out_drop)) {
            CHECK(result.stamp.serial > last);
            last = result.stamp.serial;
            CHECK(result.count == 300 && result.stamp.generation == 987);
            CHECK(result.stamp.rx_first.source_qs == 1234);
            CHECK(result.stamp.rx_last.source_qs == 1832);
            CHECK(fabs(result.db[0] + 6.020599913) < 0.002);
        }
        if (gui_rf_worker_idle(worker)) break;
        SDL_Delay(1);
    }
    CHECK(last == 4u * GUI_RF_WORKER_DEPTH);
    CHECK(in_drop + out_drop > 0);
    gui_rf_worker_destroy(worker);
}

static void test_delayed_tx_result_uses_original_row(void)
{
    GuiRfMonitor monitor = {0};
    GuiRfFftResult result = {0};
    monitor.tx_waterfall_have_bucket = 1;
    monitor.tx_waterfall_head = 2;
    monitor.tx_waterfall_last_bucket = 4;
    monitor.tx_waterfall_present[0] = monitor.tx_waterfall_present[1] = 1;
    monitor.tx_waterfall_qs[0] = 1000;
    monitor.tx_waterfall_qs[1] = 3000;
    result.count = 300;
    result.stamp.tx_last.absolute_qs = 1000;
    for (unsigned n = 0; n < GUI_RF_FFT_N; ++n) result.db[n] = -6.0;
    gui_rf_monitor_tx_result(&monitor, &result);
    CHECK(monitor.tx_waterfall_valid[0]);
    CHECK(!monitor.tx_waterfall_valid[1]);
    CHECK(monitor.tx_waterfall_qs[1] == 3000);
    CHECK(monitor.tx_waterfall[0][0] > 230);
}

static void test_worker_reset_discards_pending_result(void)
{
    GuiRfMonitor monitor = {0};
    Feed feed = {0};
    GuiCosimProvider provider = {0};
    GuiRfFftJob job = {0};
    provider.opaque = &feed; provider.snapshot = feed_snapshot;
    gui_rf_monitor_set_provider(&monitor, &provider);
    CHECK(monitor.worker != NULL);
    job.count = 300;
    for (unsigned n = 0; n < job.count; ++n) job.i[n] = 16384;
    job.stamp.generation = monitor.analysis_generation;
    unsigned attempts = 0;
    while (!gui_rf_worker_submit(monitor.worker, &job) && ++attempts < 1000) SDL_Delay(1);
    CHECK(attempts < 1000);
    gui_rf_monitor_reset(&monitor);
    poll_and_finish_analysis(&monitor);
    CHECK(!monitor.fft_valid && !monitor.fft_available && monitor.waterfall_next_id == 0);
    setenv("GUICOSIM", "0", 1);
    gui_rf_monitor_set_provider(&monitor, &provider);
    CHECK(monitor.worker == NULL);
    setenv("GUICOSIM", "1", 1);
    gui_rf_monitor_shutdown(&monitor);
}

static void test_waterfall_preserves_offset_peak(void)
{
    double re[GUI_RF_FFT_N], im[GUI_RF_FFT_N], db[GUI_RF_FFT_N];
    for (unsigned n = 0; n < GUI_RF_FFT_N; ++n) {
        double phase = 2.0 * 3.14159265358979323846 * 65u * n / GUI_RF_FFT_N;
        re[n] = 16384.0 * cos(phase);
        im[n] = 16384.0 * sin(phase);
    }
    CHECK(gui_rf_fft_power(re, im, GUI_RF_FFT_N, db));
    const unsigned widths[] = {GUI_RF_WF_BINS, GUI_RF_OVERVIEW_BINS};
    for (unsigned k = 0; k < 2; ++k) {
        unsigned column = (65u + GUI_RF_FFT_N / 2u) * widths[k] / GUI_RF_FFT_N;
        CHECK(fabs(gui_rf_fft_column_peak(db, column, widths[k]) +
                   6.020599913) < 0.002);
    }
}

static void test_shared_fft_short_and_full_tone(void)
{
    const unsigned lengths[] = {256u, 300u, GUI_RF_FFT_N};
    for (unsigned case_n = 0; case_n < 3; ++case_n) {
        double re[GUI_RF_FFT_N], im[GUI_RF_FFT_N], db[GUI_RF_FFT_N];
        unsigned count = lengths[case_n], peak = 0;
        for (unsigned n = 0; n < GUI_RF_FFT_N; ++n) {
            double phase = 2.0 * 3.14159265358979323846 * 64u * n / GUI_RF_FFT_N;
            re[n] = n < count ? 16384.0 * cos(phase) : NAN;
            im[n] = n < count ? 16384.0 * sin(phase) : NAN;
        }
        CHECK(gui_rf_fft_power(re, im, count, db));
        for (unsigned n = 0; n < GUI_RF_FFT_N; ++n) {
            CHECK(isfinite(db[n]));
            if (db[n] > db[peak]) peak = n;
        }
        CHECK(peak == 64u);
        CHECK(fabs(db[peak] + 6.020599913) < 0.002);
    }
}

int main(void)
{
    {
        GuiAudioMeter meter = {0};
        const int16_t loud[] = {0, -32768, 32767};
        const int16_t quiet[] = {5, -9};
        gui_audio_meter_push(&meter, loud, 3u);
        gui_audio_meter_push(&meter, quiet, 2u);
        CHECK(gui_audio_meter_take(&meter) == 32768u);
        CHECK(gui_audio_meter_take(&meter) == 0u);
        gui_audio_meter_push(&meter, quiet, 2u);
        CHECK(gui_audio_meter_take(&meter) == 9u);
        gui_audio_meter_push(&meter, loud, 3u);
        CHECK(gui_audio_meter_level(&meter, 100, true) == 32768u);
        CHECK(gui_audio_meter_level(&meter, 116, true) == 32768u);
        CHECK(gui_audio_meter_level(&meter, 195, true) == 32768u);
        CHECK(gui_audio_meter_level(&meter, 316, true) == 16384u);
        CHECK(gui_audio_meter_level(&meter, 436, true) == 0u);
        gui_audio_meter_push(&meter, loud, 3u);
        CHECK(gui_audio_meter_level(&meter, 440, false) == 0u);
        CHECK(gui_audio_meter_level(&meter, 441, true) == 0u);
        gui_audio_meter_publish(&meter, 301u, 0.5);
        CHECK(gui_audio_meter_take(&meter) == 151u);
        gui_audio_meter_publish(&meter, 20000u, 2.0);
        CHECK(gui_audio_meter_take(&meter) == 32768u);
    }
    test_host_audio_routing();
    test_shared_fft_short_and_full_tone();
    test_waterfall_preserves_offset_peak();
    test_explicit_monitor_gate();
    setenv("GUICOSIM", "1", 1);
    test_rx_continuity_and_phase();
    test_tx_overlapping_windows_in_one_batch();
    test_rx_overlapping_windows_in_one_batch();
    test_rx_result_gap_order();
    test_late_rx_result_keeps_gap_pending_and_tx_result();
    test_rx_ordered_gap_batch_splits_fft_and_coalesces();
    test_rx_aggregate_waits_for_typed_gap_and_drop_breaks();
    test_worker_bounds_and_metadata();
    test_delayed_tx_result_uses_original_row();
    test_worker_reset_discards_pending_result();
    test_network_control_events();
    test_sequence_rewind_marks_gap();
    test_initial_loss_counter_marks_gap();
    test_rx_loss_preserves_waterfall();
    test_rx_fft_stops_at_source_gap();
    test_tx_iq_batch_pause_and_resume();
    test_tx_iq_drop_gap_and_clear();
    test_tx_waterfall_detail_overview_timing();
    test_rx_tx_hann_coherent_gain();
    unsetenv("GUICOSIM");
    if (failures)
        return 1;
    puts("GUI RF monitor RX/TX tests: ok");
    return 0;
}
