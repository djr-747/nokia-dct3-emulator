/* Caller-owned co-simulation RF monitor state and actions. */
#ifdef DCT3_SDL

#include "gui_rf_monitor.h"
#include "gui_rf_monitor_tx.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void cosim_selection_clear(GuiRfMonitor *rf)
{
    rf->selection_kind = GUI_RF_SELECTION_NONE;
    memset(&rf->selected_rx_first, 0, sizeof rf->selected_rx_first);
    memset(&rf->selected_rx_last, 0, sizeof rf->selected_rx_last);
    memset(&rf->selected_tx, 0, sizeof rf->selected_tx);
    rf->selected_waterfall_row_id = 0;
    rf->selected_rx_valid = 0;
    rf->selected_rx_gap = 0;
    rf->selected_tx_valid = 0;
    rf->panel_dirty = 1;
}

static int cosim_monitor_env_enabled(void)
{
    const char *value = getenv("GUICOSIM");
    return value && atoi(value) != 0;
}

static void cosim_overview_reset(GuiRfMonitor *rf)
{
    memset(rf->overview, 0, sizeof rf->overview);
    memset(rf->overview_valid, 0, sizeof rf->overview_valid);
    memset(rf->overview_gap, 0, sizeof rf->overview_gap);
    memset(rf->overview_bucket, 0, sizeof rf->overview_bucket);
    rf->overview_last_bucket = 0;
    rf->overview_have_bucket = 0;
    rf->overview_untimed = 0;
    rf->overview_dirty = 1;
}

static void cosim_rx_history_reset(GuiRfMonitor *rf)
{
    ++rf->analysis_generation;
    gui_rf_monitor_rx_window_reset(rf, 0);
    rf->rx_waterfall_segment = 0;
    memset(rf->rx, 0, sizeof rf->rx);
    memset(rf->fft_db, 0, sizeof rf->fft_db);
    memset(rf->waterfall, 0, sizeof rf->waterfall);
    memset(rf->waterfall_valid, 0, sizeof rf->waterfall_valid);
    memset(rf->waterfall_time_valid, 0,
           sizeof rf->waterfall_time_valid);
    memset(rf->waterfall_qs, 0, sizeof rf->waterfall_qs);
    memset(rf->waterfall_first, 0, sizeof rf->waterfall_first);
    memset(rf->waterfall_last, 0, sizeof rf->waterfall_last);
    memset(rf->waterfall_row_id, 0, sizeof rf->waterfall_row_id);
    memset(rf->waterfall_metadata_valid, 0,
           sizeof rf->waterfall_metadata_valid);
    rf->waterfall_next_id = 0;
    rf->rx_head = 0;
    rf->rx_count = 0;
    rf->rx_last_sequence = 0;
    rf->rx_have_sequence = 0;
    rf->rx_mark_next_gap = 0;
    rf->rx_gap_run_open = 0;
    rf->rx_gap_pending = 0;
    rf->fft_valid = 0;
    rf->fft_sample_count = 0;
    rf->fft_available = 0;
    /* Keep a visible discontinuity marker until a complete clean window is
     * available after the reset. */
    rf->fft_gap = 1;
    rf->fft_untimed = 0;
    rf->fft_time_mixed = 0;
    rf->fft_first_qs = 0;
    rf->fft_last_qs = 0;
    rf->waterfall_head = 0;
    rf->waterfall_dirty = 1;
    cosim_selection_clear(rf);
}

/* A capture discontinuity invalidates the FFT input, not previously captured
 * spectra. Keep a visible separator without inventing samples or timestamps. */
static void cosim_rx_discontinuity(GuiRfMonitor *rf)
{
    gui_rf_monitor_rx_window_flush(rf, 0);
    gui_rf_monitor_rx_window_reset(rf, 1);
    rf->rx_head = 0;
    rf->rx_count = 0;
    rf->rx_last_sequence = 0;
    rf->rx_have_sequence = 0;
    rf->rx_mark_next_gap = 1;
    rf->rx_gap_run_open = 1;
    rf->rx_gap_pending = 1;
    rf->fft_valid = 0;
    rf->fft_gap = 1;
}

static void cosim_local_clear(GuiRfMonitor *rf)
{
    ++rf->analysis_generation;
    rf->analysis_pending_mask = 0;
    memset(&rf->snapshot, 0, sizeof rf->snapshot);
    cosim_rx_history_reset(rf);
    cosim_overview_reset(rf);
    memset(rf->tx, 0, sizeof rf->tx);
    gui_rf_monitor_tx_history_reset(rf);
    rf->snapshot_valid = 0;
    rf->skip_snapshot_after_clear = 0;
    rf->tx_count = 0;
    rf->tx_last_sequence = 0;
    rf->tx_have_sequence = 0;
    rf->rx_ring_drop_seen = 0;
    rf->rx_queue_drop_seen = 0;
    rf->rx_source_gap_seen = 0;
    rf->rx_source_edge_seen = 0;
    rf->rx_pair_discontinuity_seen = 0;
    rf->rx_gap_drop_seen = 0;
    rf->rx_gap_drop_count = 0;
    rf->rx_gap_total = 0;
    memset(&rf->rx_last_gap, 0, sizeof rf->rx_last_gap);
    rf->rx_have_ring_drop_seen = 0;
    rf->rx_have_queue_drop_seen = 0;
    rf->rx_have_source_gap_seen = 0;
    rf->rx_have_source_edge_seen = 0;
    rf->rx_have_pair_discontinuity_seen = 0;
    rf->rx_have_gap_drop_seen = 0;
    rf->rx_gap_valid = 0;
    rf->rx_gap_run_open = 0;
    rf->rx_gap_pending = 0;
    rf->panel_dirty = 1;
}

static void cosim_resize_window(GuiRfMonitor *rf)
{
    int width, height;
    if (!rf->window)
        return;
    width = rf->base_width + (rf->panel_visible ? GUI_RF_PANEL_W + GUI_RF_PANEL_GAP : 0);
    height = rf->base_height;
    if (rf->panel_visible && height < GUI_RF_PANEL_H + GUI_RF_MARGIN)
        height = GUI_RF_PANEL_H + GUI_RF_MARGIN;
    SDL_SetWindowSize(rf->window, width * GUI_WINDOW_SCALE_PERCENT / 100,
                      height * GUI_WINDOW_SCALE_PERCENT / 100);
    /* SDL maps mouse events back into the same coordinates used to draw. */
    if (GUI_WINDOW_SCALE_PERCENT != 100)
        SDL_RenderSetLogicalSize(rf->renderer, width, height);
}

static void cosim_provider_action(GuiRfMonitor *rf, const GuiCosimAction *action)
{
    if (rf->provider.action && action)
        rf->provider.action(rf->provider.opaque, action);
}

static void cosim_provider_code(GuiRfMonitor *rf, GuiCosimActionCode code)
{
    GuiCosimAction action;
    memset(&action, 0, sizeof action);
    action.code = code;
    cosim_provider_action(rf, &action);
}

static void cosim_set_panel_visible(GuiRfMonitor *rf, int visible)
{
    int next = visible && rf->monitor_enabled && rf->provider.snapshot ? 1 : 0;
    if (next == rf->panel_visible)
        return;
    rf->panel_visible = next;
    cosim_local_clear(rf);
    rf->panel_dirty = 1;
    cosim_provider_code(rf, next ? GUI_COSIM_ACTION_PANEL_SHOW
                             : GUI_COSIM_ACTION_PANEL_HIDE);
    cosim_resize_window(rf);
}

static void cosim_toggle_emulator_pause(GuiRfMonitor *rf)
{
    if (!rf->paused)
        return;
    *rf->paused = !*rf->paused;
    if (rf->provider.snapshot)
        cosim_provider_code(rf, *rf->paused ? GUI_COSIM_ACTION_PAUSE_INSPECT
                                     : GUI_COSIM_ACTION_RESUME);
}

static void cosim_toggle_monitor_pause(GuiRfMonitor *rf)
{
    rf->monitor_paused = !rf->monitor_paused;
    ++rf->analysis_generation;
    rf->analysis_pending_mask = 0;
    rf->panel_dirty = 1;
}

static void cosim_clear_history(GuiRfMonitor *rf)
{
    if (rf->provider.snapshot)
        cosim_provider_code(rf, GUI_COSIM_ACTION_MONITOR_CLEAR);
    cosim_local_clear(rf);
    /* gui_frame() emits actions before its final snapshot poll, while the
     * caller applies the queue only after gui_frame returns.  Skip that one
     * stale view; the next frame observes the post-clear producer state. */
    rf->skip_snapshot_after_clear = 1;
}

static char *cosim_focus_buffer(GuiRfMonitor *rf, size_t *capacity)
{
    if (capacity) *capacity = 0u;
    switch (rf->focus) {
    case GUI_RF_FOCUS_CALL:
        if (capacity) *capacity = GUI_COSIM_NUMBER_MAX;
        return rf->call_number;
    case GUI_RF_FOCUS_SMS_SENDER:
        if (capacity) *capacity = GUI_COSIM_NUMBER_MAX;
        return rf->sms_sender;
    case GUI_RF_FOCUS_SMS_TEXT:
        if (capacity) *capacity = GUI_COSIM_SMS_TEXT_MAX;
        return rf->sms_text;
    default:
        return NULL;
    }
}

static void cosim_focus_set(GuiRfMonitor *rf, int focus)
{
    rf->focus = focus;
    rf->panel_dirty = 1;
    if (focus == GUI_RF_FOCUS_NONE) {
        if (rf->window) SDL_StopTextInput();
    }
    else
        SDL_StartTextInput();
}

static void cosim_inputs_clear(GuiRfMonitor *rf)
{
    memset(rf->call_number, 0, sizeof rf->call_number);
    memset(rf->sms_sender, 0, sizeof rf->sms_sender);
    memset(rf->sms_text, 0, sizeof rf->sms_text);
    rf->audio_mode = GUI_COSIM_AUDIO_FISH;
    cosim_focus_set(rf, GUI_RF_FOCUS_NONE);
}

static void cosim_text_backspace(GuiRfMonitor *rf)
{
    size_t n, capacity;
    char *buffer = cosim_focus_buffer(rf, &capacity);
    (void)capacity;
    if (!buffer) return;
    n = strlen(buffer);
    while (n && (((unsigned char)buffer[n - 1u] & 0xC0u) == 0x80u)) --n;
    if (n) {
        buffer[n - 1u] = 0;
        rf->panel_dirty = 1;
    }
}

static int cosim_number_char(int c, size_t position)
{
    return (c >= '0' && c <= '9') || (c == '+' && position == 0u);
}

int gui_rf_monitor_number_valid(const char *value, int allow_empty)
{
    size_t i = 0u;
    int digits = 0;

    if (!value || (!allow_empty && !value[0]))
        return 0;
    if (value[0] == '+')
        i = 1u;
    for (; value[i]; ++i) {
        if (value[i] < '0' || value[i] > '9')
            return 0;
        digits = 1;
    }
    return digits || (allow_empty && !value[0]);
}

static void cosim_text_append(GuiRfMonitor *rf, const char *text)
{
    size_t n, capacity, i;
    char *buffer = cosim_focus_buffer(rf, &capacity);
    if (!buffer || !text) return;
    n = strlen(buffer);
    for (i = 0u; text[i] && n < capacity; ++i) {
        unsigned char c = (unsigned char)text[i];
        if ((rf->focus == GUI_RF_FOCUS_CALL ||
             rf->focus == GUI_RF_FOCUS_SMS_SENDER) &&
            !cosim_number_char(c, n))
            continue;
        if (rf->focus != GUI_RF_FOCUS_SMS_TEXT && c < 0x20u)
            continue;
        buffer[n++] = (char)c;
    }
    buffer[n] = 0;
    rf->panel_dirty = 1;
}

static void cosim_submit_call(GuiRfMonitor *rf)
{
    GuiCosimAction action;
    if (!gui_rf_monitor_number_valid(rf->call_number, 0))
        return;
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_CALL_PAGE;
    memcpy(action.called_number, rf->call_number,
           sizeof action.called_number);
    cosim_provider_action(rf, &action);
}

static void cosim_submit_sms(GuiRfMonitor *rf)
{
    GuiCosimAction action;
    if (!gui_rf_monitor_number_valid(rf->sms_sender, 1) || !rf->sms_text[0])
        return;
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_MT_SMS_SEND;
    memcpy(action.sms_sender, rf->sms_sender, sizeof action.sms_sender);
    memcpy(action.sms_text, rf->sms_text, sizeof action.sms_text);
    action.sms_text_len = (uint16_t)strlen(action.sms_text);
    cosim_provider_action(rf, &action);
}

static void cosim_select_audio_mode(GuiRfMonitor *rf)
{
    GuiCosimAction action;
    rf->audio_mode = rf->audio_mode == GUI_COSIM_AUDIO_FISH
                       ? GUI_COSIM_AUDIO_ECHO : GUI_COSIM_AUDIO_FISH;
    memset(&action, 0, sizeof action);
    action.code = GUI_COSIM_ACTION_AUDIO_MODE;
    action.audio_mode = rf->audio_mode;
    cosim_provider_action(rf, &action);
    rf->panel_dirty = 1;
}

unsigned gui_rf_monitor_rx_index(const GuiRfMonitor *rf, unsigned logical)
{
    unsigned oldest = (rf->rx_head + GUI_RF_RX_HISTORY - rf->rx_count) %
                      GUI_RF_RX_HISTORY;
    return (oldest + logical) % GUI_RF_RX_HISTORY;
}

static uint64_t cosim_rx_sequence_step(const GuiCosimRxSample *sample)
{
    if (sample && sample->sequence_step)
        return sample->sequence_step;
    /* The live console's paired record keeps the final component sequence
     * (2,4,...) for a pair.  Preserve that component-step identity while
     * allowing future adapters to declare an explicit pair sequence above. */
    return sample && sample->lane == 'B' ? 2u : 1u;
}

static int cosim_append_rx(GuiRfMonitor *rf, const GuiCosimRxSample *sample)
{
    GuiCosimRxSample copy;
    GuiCosimRxSample *dst;
    uint64_t sequence_step;

    if (!sample)
        return 0;
    if (sample->sequence && rf->rx_have_sequence) {
        if (sample->sequence == rf->rx_last_sequence)
            return 0;
        if (sample->sequence < rf->rx_last_sequence) {
            /* A backend/rebind epoch can restart the source ordinal without
             * changing the GUI-visible cumulative loss counters.  Do not
             * blend the new epoch into the old FFT; retain the first sample
             * with an explicit gap marker so the reset is inspectable. */
            cosim_rx_history_reset(rf);
            copy = *sample;
            copy.status = (uint16_t)(copy.status | GUI_COSIM_RX_STATUS_GAP);
            sample = &copy;
        }
    }
    sequence_step = cosim_rx_sequence_step(sample);
    if (sample->sequence && rf->rx_have_sequence &&
        sample->sequence > rf->rx_last_sequence &&
        sample->sequence - rf->rx_last_sequence > sequence_step) {
        /* A forward sequence jump means the bounded producer ring lost
         * records.  Do not blend samples on either side into one FFT. */
        cosim_rx_discontinuity(rf);
        copy = *sample;
        copy.status = (uint16_t)(copy.status | GUI_COSIM_RX_STATUS_GAP);
        sample = &copy;
    }
    if (rf->rx_mark_next_gap) {
        copy = *sample;
        copy.status = (uint16_t)(copy.status | GUI_COSIM_RX_STATUS_GAP);
        sample = &copy;
        rf->rx_mark_next_gap = 0;
    }
    gui_rf_monitor_rx_window_before(rf, sample);
    dst = &rf->rx[rf->rx_head];
    *dst = *sample;
    rf->rx_head = (rf->rx_head + 1u) % GUI_RF_RX_HISTORY;
    if (rf->rx_count < GUI_RF_RX_HISTORY)
        ++rf->rx_count;
    if (sample->sequence) {
        rf->rx_last_sequence = sample->sequence;
        rf->rx_have_sequence = 1;
    }
    gui_rf_monitor_rx_window_after(rf);
    rf->rx_gap_run_open = 0;
    return 1;
}

static void cosim_append_rx_gap(GuiRfMonitor *rf,
                               const GuiCosimRxGap *gap)
{
    if (!rf || !gap)
        return;
    rf->rx_last_gap = *gap;
    rf->rx_gap_valid = 1;
    ++rf->rx_gap_total;
    rf->rx_gap_pending = 1;
    if (!rf->rx_gap_run_open)
        cosim_rx_discontinuity(rf);
    rf->rx_gap_run_open = 1;
}

const char *gui_rf_monitor_rx_gap_reason(const GuiCosimRxGap *gap)
{
    if (!gap)
        return "none";
    if (gap->status & GUI_COSIM_RX_STATUS_RX_CLOSED)
        return "closed";
    if (gap->status & GUI_COSIM_RX_STATUS_UNDERRUN)
        return "underrun";
    return gap->lane == 'I' || gap->lane == 'Q' ? "unpaired" : "unknown";
}

static int cosim_append_tx(GuiRfMonitor *rf, const GuiCosimTxEvent *event)
{
    if (!event)
        return 0;
    if (event->sequence && rf->tx_have_sequence &&
        event->sequence <= rf->tx_last_sequence)
        return 0;
    if (rf->tx_count < GUI_RF_TX_HISTORY) {
        rf->tx[rf->tx_count++] = *event;
    } else {
        memmove(rf->tx, rf->tx + 1,
                (GUI_RF_TX_HISTORY - 1u) * sizeof rf->tx[0]);
        rf->tx[GUI_RF_TX_HISTORY - 1u] = *event;
    }
    if (event->sequence) {
        rf->tx_last_sequence = event->sequence;
        rf->tx_have_sequence = 1;
    }
    return 1;
}

static void cosim_select_waterfall(GuiRfMonitor *rf, int x, int y)
{
    int content_y = rf->waterfall_view.y + 16;
    int content_h = rf->waterfall_view.h - 18;
    int display_y;
    unsigned row;

    (void)x;
    if (content_h <= 0 || y < content_y || y >= content_y + content_h)
        return;
    display_y = (y - content_y) * (int)GUI_RF_WF_ROWS / content_h;
    if (display_y >= (int)GUI_RF_WF_ROWS)
        display_y = (int)GUI_RF_WF_ROWS - 1;
    row = (rf->waterfall_head + (unsigned)display_y) % GUI_RF_WF_ROWS;
    if (!rf->waterfall_metadata_valid[row]) {
        cosim_selection_clear(rf);
        return;
    }
    rf->selection_kind = GUI_RF_SELECTION_RX;
    rf->selected_rx_first = rf->waterfall_first[row];
    rf->selected_rx_last = rf->waterfall_last[row];
    rf->selected_waterfall_row_id = rf->waterfall_row_id[row];
    rf->selected_rx_valid = 1;
    rf->selected_rx_gap = rf->waterfall_valid[row] ? 0 : 1;
    rf->selected_tx_valid = 0;
    rf->panel_dirty = 1;
}

static void cosim_select_timeline(GuiRfMonitor *rf, int x, int y)
{
    int timeslot;
    const GuiCosimTxEvent *selected = NULL;

    if (!SDL_PointInRect(&(SDL_Point){ x, y }, &rf->timeline_view))
        return;
    timeslot = (x - rf->timeline_view.x) * 8 / rf->timeline_view.w;
    if (timeslot < 0 || timeslot >= 8)
        return;
    for (unsigned i = 0u; i < rf->tx_count; ++i)
        if (rf->tx[i].timeslot == (uint8_t)timeslot)
            selected = &rf->tx[i];
    if (!selected) {
        cosim_selection_clear(rf);
        return;
    }
    rf->selection_kind = GUI_RF_SELECTION_TX;
    rf->selected_tx = *selected;
    rf->selected_tx_valid = 1;
    rf->selected_rx_valid = 0;
    rf->selected_waterfall_row_id = 0;
    rf->panel_dirty = 1;
}

static void cosim_waterfall_push(GuiRfMonitor *rf)
{
    unsigned row;

    if (!rf->fft_valid)
        return;
    row = rf->waterfall_head;
    for (unsigned i = 0u; i < GUI_RF_WF_BINS; ++i) {
        double level = (gui_rf_fft_column_peak(rf->fft_db, i,
                            GUI_RF_WF_BINS) + 100.0) * 2.55;
        if (level < 0.0) level = 0.0;
        if (level > 255.0) level = 255.0;
        rf->waterfall[row][i] = (uint8_t)level;
    }
    rf->waterfall_valid[row] = rf->fft_gap ? 0u : 1u;
    rf->waterfall_time_valid[row] =
        (!rf->fft_untimed && !rf->fft_time_mixed) ? 1u : 0u;
    rf->waterfall_qs[row] = rf->fft_last_qs;
    rf->waterfall_first[row] = rf->fft_first;
    rf->waterfall_last[row] = rf->fft_last;
    rf->waterfall_metadata_valid[row] = 1u;
    rf->waterfall_row_id[row] = ++rf->waterfall_next_id;
    rf->waterfall_head = (row + 1u) % GUI_RF_WF_ROWS;
    rf->waterfall_dirty = 1;
}

static void cosim_overview_push(GuiRfMonitor *rf)
{
    unsigned row;
    uint64_t bucket;

    if (!rf->fft_valid)
        return;
    if (rf->fft_untimed || rf->fft_time_mixed) {
        rf->overview_untimed = 1;
        return;
    }
    bucket = rf->fft_last_qs / GUI_RF_OVERVIEW_BUCKET_QS;
    if (rf->overview_have_bucket && bucket < rf->overview_last_bucket)
        cosim_overview_reset(rf);
    row = (unsigned)(bucket % GUI_RF_OVERVIEW_ROWS);
    if (!rf->overview_valid[row] || rf->overview_bucket[row] != bucket) {
        memset(rf->overview[row], 0, sizeof rf->overview[row]);
        rf->overview_valid[row] = 1;
        rf->overview_gap[row] = 0;
        rf->overview_bucket[row] = bucket;
    }
    for (unsigned i = 0u; i < GUI_RF_OVERVIEW_BINS; ++i) {
        double level = (gui_rf_fft_column_peak(rf->fft_db, i,
                            GUI_RF_OVERVIEW_BINS) + 100.0) * 2.55;
        uint8_t value;
        if (level < 0.0) level = 0.0;
        if (level > 255.0) level = 255.0;
        value = (uint8_t)level;
        if (value > rf->overview[row][i])
            rf->overview[row][i] = value;
    }
    if (rf->fft_gap)
        rf->overview_gap[row] = 1;
    rf->overview_last_bucket = bucket;
    rf->overview_have_bucket = 1;
    rf->overview_dirty = 1;
}

static int cosim_ui_update_due(GuiRfMonitor *rf)
{
    uint64_t now;

    now = SDL_GetPerformanceCounter();
    if (!rf->ui_interval_ticks) {
        uint64_t frequency = SDL_GetPerformanceFrequency();
        rf->ui_interval_ticks = frequency / GUI_RF_UI_HZ;
        if (!rf->ui_interval_ticks)
            rf->ui_interval_ticks = 1u;
    }
    if (rf->ui_counter_valid &&
        now - rf->ui_last_counter < rf->ui_interval_ticks)
        return 0;
    rf->ui_last_counter = now;
    rf->ui_counter_valid = 1;
    return 1;
}

static int cosim_counter_changed(uint64_t value, uint64_t *seen, int *have)
{
    int changed = (!*have && value != 0u) ||
                  (*have && value != *seen);
    if (!*have)
        *have = 1;
    *seen = value;
    return changed;
}

static int cosim_gap_drop_changed(GuiRfMonitor *rf, uint64_t value)
{
    int changed = (!rf->rx_have_gap_drop_seen && value != 0u) ||
                  (rf->rx_have_gap_drop_seen &&
                   value != rf->rx_gap_drop_seen);
    if (!rf->rx_have_gap_drop_seen) {
        rf->rx_gap_drop_count += value;
        rf->rx_have_gap_drop_seen = 1;
    } else if (value >= rf->rx_gap_drop_seen) {
        rf->rx_gap_drop_count += value - rf->rx_gap_drop_seen;
    } else {
        rf->rx_gap_drop_count += value;
    }
    rf->rx_gap_drop_seen = value;
    return changed;
}

static void cosim_waterfall_gap(GuiRfMonitor *rf)
{
    unsigned row = rf->waterfall_head;
    rf->waterfall_valid[row] = 0;
    rf->waterfall_time_valid[row] = 0;
    rf->waterfall_metadata_valid[row] = 0;
    rf->waterfall_row_id[row] = ++rf->waterfall_next_id;
    rf->waterfall_head = (row + 1u) % GUI_RF_WF_ROWS;
    rf->waterfall_dirty = 1;
}

void gui_rf_monitor_rx_result(GuiRfMonitor *rf, const GuiRfFftResult *result)
{
    const GuiCosimRxSample *first = &result->stamp.rx_first;
    int gap = result->stamp.gap_before &&
              result->stamp.rx_segment != rf->rx_waterfall_segment;
    if (rf->fft_available && first->source_qs_valid && rf->fft_last.source_qs_valid &&
        first->source_qs > rf->fft_last.source_qs + 2u) gap = 1;
    if (gap) cosim_waterfall_gap(rf);
    rf->rx_waterfall_segment = result->stamp.rx_segment;
    memcpy(rf->fft_db, result->db, sizeof rf->fft_db);
    rf->fft_sample_count = result->count;
    rf->fft_first = result->stamp.rx_first;
    rf->fft_last = result->stamp.rx_last;
    rf->fft_first_qs = rf->fft_first.source_qs;
    rf->fft_last_qs = rf->fft_last.source_qs;
    rf->fft_untimed = result->stamp.untimed;
    rf->fft_time_mixed = result->stamp.time_mixed;
    rf->fft_gap = result->stamp.gap;
    rf->fft_valid = rf->fft_available = 1;
    cosim_waterfall_push(rf);
    cosim_overview_push(rf);
    if (result->stamp.rx_segment == rf->rx_segment_id &&
        (!rf->rx_gap_valid || !rf->rx_last_gap.sequence ||
         result->stamp.rx_last.sequence > rf->rx_last_gap.sequence))
        rf->rx_gap_pending = 0;
}

static void cosim_poll_snapshot(GuiRfMonitor *rf)
{
    GuiCosimSnapshot snapshot;
    int appended = 0;
    int have_snapshot = 0;

    if (!rf->monitor_enabled || !rf->provider.snapshot ||
        !cosim_ui_update_due(rf))
        return;
    if (rf->skip_snapshot_after_clear) {
        rf->skip_snapshot_after_clear = 0;
        return;
    }
    /* A 25 Hz UI callback may have several 4K batches waiting.  Bound the
     * per-frame work while draining whole batches so a clean FFT window does
     * not depend on the emulator service tick coinciding with the UI poll. */
    for (unsigned batch = 0u; batch < GUI_RF_POLL_BATCHES; ++batch) {
        const GuiCosimRxSample *rx_view;
        const GuiCosimRxGap *rx_gap_view;
        const GuiCosimTxEvent *tx_view;
        const GuiCosimTxIqSample *tx_iq_view;
        size_t i, start, limit;
        size_t rx_count, tx_count, tx_iq_count, rx_gap_count;
        int rx_discontinuity = 0, pair_discontinuity = 0;
        int gap_drop_changed;

        memset(&snapshot, 0, sizeof snapshot);
        snapshot.rx_iq = rf->rx_batch;
        snapshot.rx_iq_capacity = GUI_COSIM_RX_BATCH_MAX;
        snapshot.tx_events = rf->tx_batch;
        snapshot.tx_event_capacity = GUI_COSIM_TX_BATCH_MAX;
        if (!rf->provider.snapshot(rf->provider.opaque, &snapshot) ||
            snapshot.abi_version != GUI_COSIM_ABI_VERSION) {
            if (!have_snapshot) {
                rf->snapshot_valid = 0;
                rf->panel_dirty = 1;
            }
            break;
        }
        have_snapshot = 1;
        if (rf->ui_have_emulated_qs &&
            snapshot.emulated_qs < rf->ui_last_emulated_qs) {
            ++rf->analysis_generation;
            cosim_overview_reset(rf);
        }
        rf->ui_last_emulated_qs = snapshot.emulated_qs;
        rf->ui_have_emulated_qs = 1;
        rx_view = snapshot.rx_iq;
        tx_view = snapshot.tx_events;
        tx_iq_view = snapshot.tx_iq;
        rx_gap_view = snapshot.rx_gaps;
        if ((snapshot.rx_iq_count && !rx_view) ||
            (snapshot.rx_iq_capacity &&
             snapshot.rx_iq_count > snapshot.rx_iq_capacity) ||
            (snapshot.rx_gap_count && !rx_gap_view) ||
            snapshot.rx_gap_count > GUI_COSIM_RX_GAP_BATCH_MAX ||
            (snapshot.tx_event_count && !tx_view) ||
            (snapshot.tx_event_capacity &&
             snapshot.tx_event_count > snapshot.tx_event_capacity) ||
            (snapshot.tx_iq_count && !tx_iq_view) ||
            (snapshot.tx_iq_capacity &&
             snapshot.tx_iq_count > snapshot.tx_iq_capacity)) {
            rf->snapshot_valid = 0;
            rf->panel_dirty = 1;
            break;
        }
        rx_count = snapshot.rx_iq_count > GUI_COSIM_RX_BATCH_MAX
                 ? GUI_COSIM_RX_BATCH_MAX : snapshot.rx_iq_count;
        rx_gap_count = snapshot.rx_gap_count;
        tx_count = snapshot.tx_event_count > GUI_COSIM_TX_BATCH_MAX
                 ? GUI_COSIM_TX_BATCH_MAX : snapshot.tx_event_count;
        tx_iq_count = snapshot.tx_iq_count > GUI_COSIM_TX_IQ_BATCH_MAX
                    ? GUI_COSIM_TX_IQ_BATCH_MAX : snapshot.tx_iq_count;
        if (rx_count)
            memmove(rf->rx_batch, rx_view,
                    rx_count * sizeof rf->rx_batch[0]);
        if (rx_gap_count)
            memmove(rf->rx_gap_batch, rx_gap_view,
                    rx_gap_count * sizeof rf->rx_gap_batch[0]);
        if (tx_count)
            memmove(rf->tx_batch, tx_view,
                    tx_count * sizeof rf->tx_batch[0]);
        snapshot.rx_iq_count = rx_count;
        snapshot.rx_gap_count = (unsigned)rx_gap_count;
        snapshot.tx_event_count = tx_count;
        snapshot.tx_iq_count = tx_iq_count;
        /* These are cumulative producer counters.  Any nonzero delta means
         * the bounded view has a discontinuity, while each category remains
         * visible separately in the panel.  A backwards value is a provider
         * reset. */
        rx_discontinuity |= cosim_counter_changed(
            snapshot.rx_ring_dropped, &rf->rx_ring_drop_seen,
            &rf->rx_have_ring_drop_seen);
        rx_discontinuity |= cosim_counter_changed(
            snapshot.rx_queue_dropped, &rf->rx_queue_drop_seen,
            &rf->rx_have_queue_drop_seen);
        rx_discontinuity |= cosim_counter_changed(
            snapshot.rx_source_gaps, &rf->rx_source_gap_seen,
            &rf->rx_have_source_gap_seen);
        rx_discontinuity |= cosim_counter_changed(
            snapshot.rx_source_edge_collapsed, &rf->rx_source_edge_seen,
            &rf->rx_have_source_edge_seen);
        pair_discontinuity = cosim_counter_changed(
            snapshot.rx_pair_discontinuities, &rf->rx_pair_discontinuity_seen,
            &rf->rx_have_pair_discontinuity_seen);
        gap_drop_changed = cosim_gap_drop_changed(rf,
                                                   snapshot.rx_gap_dropped);
        /* Typed gap records carry their own read position.  The aggregate
         * pair counter can include records still queued beyond this batch's
         * cutoff, so use it only for providers that do not expose gap views. */
        if (pair_discontinuity && !rx_gap_view)
            rx_discontinuity = 1;
        rx_discontinuity |= gap_drop_changed;
        if (rx_discontinuity) {
            cosim_rx_discontinuity(rf);
            rf->rx_mark_next_gap = 1;
        }
        rf->snapshot = snapshot;
        rf->snapshot.rx_iq = NULL;
        rf->snapshot.rx_iq_capacity = 0;
        rf->snapshot.rx_gaps = NULL;
        rf->snapshot.rx_gap_count = 0;
        rf->snapshot.tx_events = NULL;
        rf->snapshot.tx_event_capacity = 0;
        rf->snapshot.tx_iq = NULL;
        rf->snapshot.tx_iq_capacity = 0;
        rf->snapshot.protocol.state_name[GUI_COSIM_STATE_NAME_MAX] = 0;
        rf->snapshot.protocol.reason_name[GUI_COSIM_REASON_NAME_MAX] = 0;
        rf->snapshot.protocol.progress_name[GUI_COSIM_PROGRESS_NAME_MAX] = 0;
        rf->snapshot.protocol.mt_call_clear_name[GUI_COSIM_CLEAR_NAME_MAX] = 0;
        rf->snapshot.protocol.called_number[GUI_COSIM_NUMBER_MAX] = 0;
        rf->snapshot.protocol.sms_sender[GUI_COSIM_NUMBER_MAX] = 0;
        rf->snapshot_valid = 1;
        rf->panel_dirty = 1;

        limit = rx_count;
        start = limit > GUI_COSIM_RX_BATCH_MAX
              ? limit - GUI_COSIM_RX_BATCH_MAX : 0u;
        i = start;
        {
            size_t g = 0u;
            while (i < limit || g < rx_gap_count) {
                if (g < rx_gap_count &&
                    (i == limit || !rf->rx_batch[i].sequence ||
                     !rf->rx_gap_batch[g].sequence ||
                     rf->rx_gap_batch[g].sequence <=
                         rf->rx_batch[i].sequence)) {
                    cosim_append_rx_gap(rf, &rf->rx_gap_batch[g++]);
                } else {
                    appended |= cosim_append_rx(rf, &rf->rx_batch[i++]);
                }
            }
        }
        if (tx_count) {
            limit = tx_count;
            start = limit > GUI_RF_TX_HISTORY ? limit - GUI_RF_TX_HISTORY : 0u;
            for (i = start; i < limit; ++i)
                (void)cosim_append_tx(rf, &rf->tx_batch[i]);
        }
        gui_rf_monitor_tx_consume(rf, tx_iq_view, tx_iq_count,
                                  snapshot.tx_iq_ring_dropped);
        if (rx_count < GUI_COSIM_RX_BATCH_MAX &&
            tx_count < GUI_COSIM_TX_BATCH_MAX &&
            tx_iq_count < GUI_COSIM_TX_IQ_BATCH_MAX)
            break;
    }
    if (appended)
        gui_rf_monitor_rx_window_flush(rf, 1);
}

void gui_rf_monitor_bind(GuiRfMonitor *rf, SDL_Window *window,
                         SDL_Renderer *renderer, int base_width,
                         int base_height, int *paused,
                         GuiRfDrawTextFn draw_text)
{
    if (!rf)
        return;
    if (rf->renderer != renderer)
        gui_rf_render_texture_destroy(rf);
    rf->window = window;
    rf->renderer = renderer;
    rf->base_width = base_width;
    rf->base_height = base_height;
    rf->paused = paused;
    rf->draw_text = draw_text;
    if (rf->monitor_enabled)
        gui_rf_render_texture_create(rf);
    else
        gui_rf_render_texture_destroy(rf);
    cosim_resize_window(rf);
}

void gui_rf_monitor_shutdown(GuiRfMonitor *rf)
{
    if (!rf)
        return;
    if (rf->focus != GUI_RF_FOCUS_NONE)
        SDL_StopTextInput();
    gui_rf_worker_destroy(rf->worker);
    rf->worker = NULL;
    gui_rf_render_texture_destroy(rf);
    rf->window = NULL;
    rf->renderer = NULL;
}

void gui_rf_monitor_reset(GuiRfMonitor *rf)
{
    if (!rf)
        return;
    cosim_local_clear(rf);
    cosim_inputs_clear(rf);
    rf->tx_waterfall_detail = 1;
    rf->monitor_paused = 0;
    rf->ui_counter_valid = 0;
    rf->ui_have_emulated_qs = 0;
    rf->panel_dirty = 1;
}

void gui_rf_monitor_set_provider(GuiRfMonitor *rf,
                                 const GuiCosimProvider *provider)
{
    if (!rf)
        return;
    gui_rf_worker_destroy(rf->worker);
    rf->worker = NULL;
    if (provider)
        rf->provider = *provider;
    else
        memset(&rf->provider, 0, sizeof rf->provider);
    rf->monitor_enabled = rf->provider.snapshot &&
                          cosim_monitor_env_enabled();
    gui_rf_monitor_reset(rf);
    if (rf->monitor_enabled) {
        rf->worker = gui_rf_worker_create();
        rf->panel_visible = 1;
        if (rf->renderer)
            gui_rf_render_texture_create(rf);
    } else {
        rf->panel_visible = 0;
        gui_rf_render_texture_destroy(rf);
    }
    cosim_resize_window(rf);
}

int gui_rf_monitor_has_provider(const GuiRfMonitor *rf)
{
    return rf && rf->monitor_enabled && rf->provider.snapshot ? 1 : 0;
}

int gui_rf_monitor_panel_visible(const GuiRfMonitor *rf)
{
    return rf && rf->monitor_enabled && rf->panel_visible ? 1 : 0;
}
int gui_rf_monitor_handle_event(GuiRfMonitor *rf, const SDL_Event *event)
{
    SDL_Point point;
    int down;
    SDL_Keycode key;

    if (!rf || !rf->monitor_enabled || !event)
        return 0;
    if (event->type == SDL_KEYDOWN || event->type == SDL_KEYUP) {
        down = event->type == SDL_KEYDOWN;
        key = event->key.keysym.sym;
        if (down && event->key.repeat)
            return 1;
        if (down && key == SDLK_ESCAPE) {
            if (rf->focus != GUI_RF_FOCUS_NONE) {
                cosim_focus_set(rf, GUI_RF_FOCUS_NONE);
                return 1;
            }
            if (rf->selection_kind != GUI_RF_SELECTION_NONE) {
                cosim_selection_clear(rf);
                return 1;
            }
            return 0;
        }
        if (down && key == SDLK_F6 && (!rf->qwerty_keys || (event->key.keysym.mod & KMOD_SHIFT))) {
            /* F6 is a panel command, so it must remain reachable while a
             * call/SMS field owns text input.  Hiding the panel also ends
             * that field's focus instead of swallowing later handset keys. */
            if (rf->focus != GUI_RF_FOCUS_NONE)
                cosim_focus_set(rf, GUI_RF_FOCUS_NONE);
            cosim_set_panel_visible(rf, !rf->panel_visible);
            return 1;
        }
        if (rf->focus != GUI_RF_FOCUS_NONE) {
            if (down && key == SDLK_BACKSPACE)
                cosim_text_backspace(rf);
            else if (down && key == SDLK_RETURN) {
                if (rf->focus == GUI_RF_FOCUS_CALL)
                    cosim_submit_call(rf);
                else if (rf->focus == GUI_RF_FOCUS_SMS_TEXT ||
                         rf->focus == GUI_RF_FOCUS_SMS_SENDER)
                    cosim_submit_sms(rf);
            }
            return 1;
        }
        if (down && key == SDLK_SPACE && !rf->qwerty_keys) {
            cosim_toggle_emulator_pause(rf);
            return 1;
        }
        return 0;
    }
    if (event->type == SDL_TEXTINPUT && rf->focus != GUI_RF_FOCUS_NONE) {
        cosim_text_append(rf, event->text.text);
        return 1;
    }
    if (event->type != SDL_MOUSEBUTTONDOWN ||
        event->button.button != SDL_BUTTON_LEFT)
        return 0;
    point.x = event->button.x;
    point.y = event->button.y;
    if (rf->provider.snapshot && rf->toggle_btn.w > 0 &&
        SDL_PointInRect(&point, &rf->toggle_btn)) {
        cosim_set_panel_visible(rf, !rf->panel_visible);
        return 1;
    }
    if (rf->panel_visible && rf->pause_btn.w > 0 &&
        SDL_PointInRect(&point, &rf->pause_btn)) {
        cosim_toggle_monitor_pause(rf);
        return 1;
    }
    if (rf->panel_visible && rf->clear_btn.w > 0 &&
        SDL_PointInRect(&point, &rf->clear_btn)) {
        cosim_clear_history(rf);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->call_field)) {
        cosim_focus_set(rf, GUI_RF_FOCUS_CALL);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->call_page_btn)) {
        cosim_submit_call(rf);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->sms_sender_field)) {
        cosim_focus_set(rf, GUI_RF_FOCUS_SMS_SENDER);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->sms_text_field)) {
        cosim_focus_set(rf, GUI_RF_FOCUS_SMS_TEXT);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->sms_send_btn)) {
        cosim_submit_sms(rf);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->service_settings_btn)) {
        GuiCosimAction action = { .code = GUI_COSIM_ACTION_SEND_SERVICE_SETTINGS };
        cosim_focus_set(rf, GUI_RF_FOCUS_NONE);
        cosim_provider_action(rf, &action);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->audio_btn)) {
        cosim_select_audio_mode(rf);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->tx_waterfall_view)) {
        rf->tx_waterfall_detail = !rf->tx_waterfall_detail;
        rf->tx_waterfall_dirty = 1;
        rf->panel_dirty = 1;
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->waterfall_view)) {
        cosim_select_waterfall(rf, point.x, point.y);
        return 1;
    }
    if (rf->panel_visible && SDL_PointInRect(&point, &rf->timeline_view)) {
        cosim_select_timeline(rf, point.x, point.y);
        return 1;
    }
    if (rf->focus != GUI_RF_FOCUS_NONE)
        cosim_focus_set(rf, GUI_RF_FOCUS_NONE);
    return 0;
}

void gui_rf_monitor_poll(GuiRfMonitor *rf)
{
    if (rf && rf->monitor_enabled && rf->panel_visible && !rf->monitor_paused) {
        gui_rf_monitor_analysis_poll(rf);
        cosim_poll_snapshot(rf);
        gui_rf_monitor_analysis_poll(rf);
    }
}

#endif /* DCT3_SDL */
