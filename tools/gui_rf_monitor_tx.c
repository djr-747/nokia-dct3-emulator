/* TX IQ history, coherent FFT, gap tracking, and time-scaled waterfalls. */
#ifdef DCT3_SDL

#include "gui_rf_monitor_tx.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

static unsigned cosim_tx_iq_index(const GuiRfMonitor *rf, unsigned logical)
{
    unsigned oldest = (rf->tx_iq_head + GUI_RF_TX_IQ_HISTORY -
                       rf->tx_iq_count) % GUI_RF_TX_IQ_HISTORY;
    return (oldest + logical) % GUI_RF_TX_IQ_HISTORY;
}

unsigned gui_rf_monitor_tx_iq_index(const GuiRfMonitor *rf,
                                    unsigned logical)
{
    if (!rf || logical >= rf->tx_iq_count)
        return 0u;
    return cosim_tx_iq_index(rf, logical);
}

static const GuiCosimTxIqSample *cosim_tx_iq_at(const GuiRfMonitor *rf,
                                                unsigned logical)
{
    return &rf->tx_iq[cosim_tx_iq_index(rf, logical)];
}

const GuiCosimTxIqSample *gui_rf_monitor_tx_iq_at(
    const GuiRfMonitor *rf, unsigned logical)
{
    if (!rf || logical >= rf->tx_iq_count)
        return NULL;
    return cosim_tx_iq_at(rf, logical);
}

static void cosim_tx_waterfall_mark_gap(GuiRfMonitor *rf)
{
    rf->tx_waterfall_gap_pending = 1;
}

static void cosim_tx_overview_add_bucket(GuiRfMonitor *rf, uint64_t bucket)
{
    unsigned row = (unsigned)(bucket % GUI_RF_TX_OVERVIEW_ROWS);
    memset(rf->tx_overview[row], 0, sizeof rf->tx_overview[row]);
    rf->tx_overview_valid[row] = 0u;
    rf->tx_overview_present[row] = 0u;
    rf->tx_overview_gap[row] = 0u;
    rf->tx_overview_metadata_valid[row] = 0u;
    rf->tx_overview_tn[row] = 0u;
    rf->tx_overview_fn[row] = 0u;
    rf->tx_overview_qs[row] = bucket * GUI_RF_OVERVIEW_BUCKET_QS;
    rf->tx_overview_arfcn[row] = 0u;
    rf->tx_overview_bucket[row] = bucket;
    rf->tx_overview_last_bucket = bucket;
    rf->tx_overview_have_bucket = 1;
}

static void cosim_tx_overview_note_sample(GuiRfMonitor *rf,
                                          const GuiCosimTxIqSample *sample,
                                          int gap)
{
    uint64_t bucket = sample->absolute_qs / GUI_RF_OVERVIEW_BUCKET_QS;

    if (rf->tx_overview_have_bucket && bucket < rf->tx_overview_last_bucket) {
        memset(rf->tx_overview, 0, sizeof rf->tx_overview);
        memset(rf->tx_overview_valid, 0, sizeof rf->tx_overview_valid);
        memset(rf->tx_overview_present, 0, sizeof rf->tx_overview_present);
        memset(rf->tx_overview_gap, 0, sizeof rf->tx_overview_gap);
        memset(rf->tx_overview_metadata_valid, 0,
               sizeof rf->tx_overview_metadata_valid);
        memset(rf->tx_overview_tn, 0, sizeof rf->tx_overview_tn);
        memset(rf->tx_overview_fn, 0, sizeof rf->tx_overview_fn);
        memset(rf->tx_overview_qs, 0, sizeof rf->tx_overview_qs);
        memset(rf->tx_overview_arfcn, 0, sizeof rf->tx_overview_arfcn);
        memset(rf->tx_overview_bucket, 0, sizeof rf->tx_overview_bucket);
        rf->tx_overview_have_bucket = 0;
    }

    if (!rf->tx_overview_have_bucket) {
        cosim_tx_overview_add_bucket(rf, bucket);
    } else if (bucket > rf->tx_overview_last_bucket) {
        uint64_t first = rf->tx_overview_last_bucket + 1u;
        if (bucket - rf->tx_overview_last_bucket > GUI_RF_TX_OVERVIEW_ROWS)
            first = bucket - (GUI_RF_TX_OVERVIEW_ROWS - 1u);
        for (uint64_t missing = first; missing <= bucket; ++missing)
            cosim_tx_overview_add_bucket(rf, missing);
    }

    {
        unsigned row = (unsigned)(bucket % GUI_RF_TX_OVERVIEW_ROWS);
        rf->tx_overview_present[row] = 1u;
        rf->tx_overview_metadata_valid[row] = 1u;
        rf->tx_overview_qs[row] = sample->absolute_qs;
        rf->tx_overview_fn[row] = sample->frame_fn;
        rf->tx_overview_tn[row] = sample->timeslot;
        rf->tx_overview_arfcn[row] = sample->arfcn;
        if (gap)
            rf->tx_overview_gap[row] = 1u;
    }
    rf->tx_waterfall_dirty = 1;
}

static void cosim_tx_waterfall_push_spectrum(GuiRfMonitor *rf)
{
    unsigned row, overview_row;
    uint64_t overview_bucket;
    if (!rf->tx_waterfall_have_bucket)
        return;
    uint64_t bucket = rf->tx_fft_last.absolute_qs / GUI_RF_TX_WF_BUCKET_QS;
    for (row = 0; row < GUI_RF_WF_ROWS; ++row) {
        if (!rf->tx_waterfall_present[row] ||
            rf->tx_waterfall_qs[row] / GUI_RF_TX_WF_BUCKET_QS != bucket)
            continue;
        for (unsigned i = 0u; i < GUI_RF_WF_BINS; ++i) {
            double level = (gui_rf_fft_column_peak(rf->tx_fft_db, i,
                                GUI_RF_WF_BINS) + 100.0) * 2.55;
            if (level < 0.0) level = 0.0;
            if (level > 255.0) level = 255.0;
            rf->tx_waterfall[row][i] = (uint8_t)level;
        }
        rf->tx_waterfall_valid[row] = 1u;
        rf->tx_waterfall_present[row] = 1u;
        rf->tx_waterfall_qs[row] = rf->tx_fft_last.absolute_qs;
        rf->tx_waterfall_fn[row] = rf->tx_fft_last.frame_fn;
        rf->tx_waterfall_tn[row] = rf->tx_fft_last.timeslot;
        rf->tx_waterfall_arfcn[row] = rf->tx_fft_last.arfcn;
        rf->tx_waterfall_metadata_valid[row] = 1u;
        rf->tx_waterfall_dirty = 1;
        break;
    }

    overview_bucket = rf->tx_fft_last.absolute_qs /
                      GUI_RF_OVERVIEW_BUCKET_QS;
    overview_row = (unsigned)(overview_bucket % GUI_RF_TX_OVERVIEW_ROWS);
    if (rf->tx_overview_bucket[overview_row] == overview_bucket &&
        rf->tx_overview_present[overview_row]) {
        for (unsigned i = 0u; i < GUI_RF_OVERVIEW_BINS; ++i) {
            double level = (gui_rf_fft_column_peak(rf->tx_fft_db, i,
                            GUI_RF_OVERVIEW_BINS) + 100.0) * 2.55;
            uint8_t value;
            if (level < 0.0) level = 0.0;
            if (level > 255.0) level = 255.0;
            value = (uint8_t)level;
            if (value > rf->tx_overview[overview_row][i])
                rf->tx_overview[overview_row][i] = value;
        }
        rf->tx_overview_valid[overview_row] = 1u;
        rf->tx_waterfall_dirty = 1;
    }
}

static void cosim_tx_waterfall_add_row(GuiRfMonitor *rf, uint64_t bucket,
                                       const GuiCosimTxIqSample *sample,
                                       int gap)
{
    unsigned row = rf->tx_waterfall_head;
    memset(rf->tx_waterfall[row], 0, sizeof rf->tx_waterfall[row]);
    rf->tx_waterfall_valid[row] = 0u;
    rf->tx_waterfall_present[row] = sample ? 1u : 0u;
    rf->tx_waterfall_gap[row] = gap ? 1u : 0u;
    rf->tx_waterfall_metadata_valid[row] = sample ? 1u : 0u;
    rf->tx_waterfall_qs[row] = sample ? sample->absolute_qs
                                      : bucket * GUI_RF_TX_WF_BUCKET_QS;
    rf->tx_waterfall_fn[row] = sample ? sample->frame_fn : 0u;
    rf->tx_waterfall_tn[row] = sample ? sample->timeslot : 0u;
    rf->tx_waterfall_arfcn[row] = sample ? sample->arfcn : 0u;
    rf->tx_waterfall_head = (row + 1u) % GUI_RF_WF_ROWS;
    rf->tx_waterfall_last_bucket = bucket;
    rf->tx_waterfall_have_bucket = 1;
    rf->tx_waterfall_dirty = 1;
}

static void cosim_tx_waterfall_note_sample(GuiRfMonitor *rf,
                                           const GuiCosimTxIqSample *sample,
                                           int gap)
{
    uint64_t bucket = sample->absolute_qs / GUI_RF_TX_WF_BUCKET_QS;

    if (rf->tx_waterfall_have_bucket &&
        bucket < rf->tx_waterfall_last_bucket) {
        memset(rf->tx_waterfall_valid, 0, sizeof rf->tx_waterfall_valid);
        memset(rf->tx_waterfall_present, 0, sizeof rf->tx_waterfall_present);
        memset(rf->tx_waterfall_gap, 0, sizeof rf->tx_waterfall_gap);
        memset(rf->tx_waterfall_metadata_valid, 0,
               sizeof rf->tx_waterfall_metadata_valid);
        memset(rf->tx_waterfall_arfcn, 0,
               sizeof rf->tx_waterfall_arfcn);
        rf->tx_waterfall_head = 0u;
        rf->tx_waterfall_have_bucket = 0;
    }

    if (!rf->tx_waterfall_have_bucket) {
        cosim_tx_waterfall_add_row(rf, bucket, sample, gap);
    } else if (bucket > rf->tx_waterfall_last_bucket) {
        uint64_t first_blank = rf->tx_waterfall_last_bucket + 1u;
        if (bucket - rf->tx_waterfall_last_bucket > GUI_RF_WF_ROWS)
            first_blank = bucket - (GUI_RF_WF_ROWS - 1u);
        for (uint64_t missing = first_blank; missing < bucket; ++missing)
            cosim_tx_waterfall_add_row(rf, missing, NULL, 0);
        cosim_tx_waterfall_add_row(rf, bucket, sample, gap);
    } else {
        unsigned row = (rf->tx_waterfall_head + GUI_RF_WF_ROWS - 1u) %
                       GUI_RF_WF_ROWS;
        rf->tx_waterfall_qs[row] = sample->absolute_qs;
        rf->tx_waterfall_fn[row] = sample->frame_fn;
        rf->tx_waterfall_tn[row] = sample->timeslot;
        rf->tx_waterfall_arfcn[row] = sample->arfcn;
        rf->tx_waterfall_metadata_valid[row] = 1u;
        if (gap)
            rf->tx_waterfall_gap[row] = 1u;
        rf->tx_waterfall_dirty = 1;
    }
}

static void cosim_tx_fft_submit(GuiRfMonitor *rf)
{
    GuiRfFftJob job = {0};
    unsigned count = rf->tx_iq_segment_count;
    if (count > rf->tx_iq_count) count = rf->tx_iq_count;
    if (count > GUI_RF_FFT_N) count = GUI_RF_FFT_N;
    if (count < GUI_RF_FFT_MIN_SAMPLES)
        return;
    for (unsigned i = 0; i < count; ++i) {
        unsigned index = cosim_tx_iq_index(rf, rf->tx_iq_count - count + i);
        const GuiCosimTxIqSample *sample = &rf->tx_iq[index];
        if (i && rf->tx_iq_gap_before[index])
            return;
        job.i[i] = sample->i; job.q[i] = sample->q;
    }
    job.count = count;
    job.stamp.direction = 1;
    job.stamp.tx_first = *cosim_tx_iq_at(rf, rf->tx_iq_count - count);
    job.stamp.tx_last = *cosim_tx_iq_at(rf, rf->tx_iq_count - 1u);
    if (rf->tx_fft_have_submission &&
        rf->tx_fft_submitted_qs == job.stamp.tx_last.absolute_qs)
        return;
    rf->tx_fft_submitted_qs = job.stamp.tx_last.absolute_qs;
    rf->tx_fft_have_submission = 1;
    gui_rf_monitor_analysis_submit(rf, &job);
}

void gui_rf_monitor_tx_result(GuiRfMonitor *rf, const GuiRfFftResult *result)
{
    memcpy(rf->tx_fft_db, result->db, sizeof rf->tx_fft_db);
    rf->tx_fft_sample_count = result->count;
    rf->tx_fft_first = result->stamp.tx_first;
    rf->tx_fft_last = result->stamp.tx_last;
    rf->tx_fft_first_qs = rf->tx_fft_first.absolute_qs;
    rf->tx_fft_last_qs = rf->tx_fft_last.absolute_qs;
    rf->tx_fft_gap = result->stamp.gap;
    rf->tx_fft_valid = rf->tx_fft_available = 1;
    cosim_tx_waterfall_push_spectrum(rf);
}

static void cosim_tx_iq_mark_gap(GuiRfMonitor *rf)
{
    if (rf->tx_iq_segment_count >= GUI_RF_FFT_MIN_SAMPLES &&
        (!rf->tx_fft_valid ||
         rf->tx_fft_last_qs != cosim_tx_iq_at(
             rf, rf->tx_iq_count - 1u)->absolute_qs))
        cosim_tx_fft_submit(rf);
    ++rf->tx_iq_gap_count;
    rf->tx_iq_segment_count = 0u;
    rf->tx_segment_samples = 0u;
    rf->tx_iq_have_sequence = 0;
    rf->tx_iq_mark_next_gap = 1;
    rf->tx_fft_valid = 0;
    rf->tx_fft_have_submission = 0;
    rf->tx_fft_gap = 1;
    cosim_tx_waterfall_mark_gap(rf);
    rf->panel_dirty = 1;
}

static int cosim_append_tx_iq(GuiRfMonitor *rf,
                              const GuiCosimTxIqSample *sample)
{
    int gap = 0;
    unsigned index;

    if (!sample)
        return 0;
    if (sample->sequence && rf->tx_iq_have_sequence) {
        if (sample->sequence == rf->tx_iq_last_sequence)
            return 0;
        if (sample->sequence < rf->tx_iq_last_sequence ||
            sample->sequence - rf->tx_iq_last_sequence != 1u)
            gap = 1;
    }
    if (rf->tx_iq_segment_count) {
        const GuiCosimTxIqSample *last = cosim_tx_iq_at(
            rf, rf->tx_iq_count - 1u);
        if (sample->absolute_qs <= last->absolute_qs ||
            sample->absolute_qs - last->absolute_qs != 2u ||
            sample->source_generation != last->source_generation ||
            sample->arfcn != last->arfcn || sample->timeslot != last->timeslot ||
            sample->lane != last->lane || sample->source != last->source)
            gap = 1;
    }
    if (gap)
        cosim_tx_iq_mark_gap(rf);

    index = rf->tx_iq_head;
    rf->tx_iq[index] = *sample;
    rf->tx_iq_gap_before[index] = rf->tx_iq_mark_next_gap ? 1u : 0u;
    rf->tx_iq_mark_next_gap = 0;
    rf->tx_iq_head = (index + 1u) % GUI_RF_TX_IQ_HISTORY;
    if (rf->tx_iq_count < GUI_RF_TX_IQ_HISTORY)
        ++rf->tx_iq_count;
    if (rf->tx_iq_segment_count < GUI_RF_TX_IQ_HISTORY)
        ++rf->tx_iq_segment_count;
    ++rf->tx_segment_samples;
    if (sample->sequence) {
        rf->tx_iq_last_sequence = sample->sequence;
        rf->tx_iq_have_sequence = 1;
    }
    gap = rf->tx_waterfall_gap_pending;
    cosim_tx_waterfall_note_sample(rf, sample, gap);
    cosim_tx_overview_note_sample(rf, sample, gap);
    rf->tx_waterfall_gap_pending = 0;
    if (rf->tx_segment_samples >= GUI_RF_FFT_N &&
        (rf->tx_segment_samples - GUI_RF_FFT_N) % (GUI_RF_FFT_N / 2u) == 0)
        cosim_tx_fft_submit(rf);
    return 1;
}

static int cosim_tx_iq_drop_update(GuiRfMonitor *rf, uint64_t dropped)
{
    uint64_t delta = 0u;
    int reset = 0;

    if (!rf->tx_iq_have_drop_seen) {
        delta = dropped;
        rf->tx_iq_have_drop_seen = 1;
    } else if (dropped >= rf->tx_iq_drop_seen) {
        delta = dropped - rf->tx_iq_drop_seen;
    } else {
        reset = 1;
        delta = dropped;
    }
    rf->tx_iq_drop_seen = dropped;
    if (UINT64_MAX - rf->tx_iq_drop_count < delta)
        rf->tx_iq_drop_count = UINT64_MAX;
    else
        rf->tx_iq_drop_count += delta;
    if (delta || reset) {
        cosim_tx_iq_mark_gap(rf);
        return 1;
    }
    return 0;
}

void gui_rf_monitor_tx_history_reset(GuiRfMonitor *rf)
{
    memset(rf->tx_iq, 0, sizeof rf->tx_iq);
    memset(rf->tx_iq_gap_before, 0, sizeof rf->tx_iq_gap_before);
    memset(rf->tx_fft_db, 0, sizeof rf->tx_fft_db);
    memset(rf->tx_waterfall, 0, sizeof rf->tx_waterfall);
    memset(rf->tx_waterfall_valid, 0, sizeof rf->tx_waterfall_valid);
    memset(rf->tx_waterfall_present, 0, sizeof rf->tx_waterfall_present);
    memset(rf->tx_waterfall_gap, 0, sizeof rf->tx_waterfall_gap);
    memset(rf->tx_waterfall_metadata_valid, 0,
           sizeof rf->tx_waterfall_metadata_valid);
    memset(rf->tx_waterfall_qs, 0, sizeof rf->tx_waterfall_qs);
    memset(rf->tx_waterfall_fn, 0, sizeof rf->tx_waterfall_fn);
    memset(rf->tx_waterfall_tn, 0, sizeof rf->tx_waterfall_tn);
    memset(rf->tx_waterfall_arfcn, 0, sizeof rf->tx_waterfall_arfcn);
    memset(rf->tx_overview, 0, sizeof rf->tx_overview);
    memset(rf->tx_overview_valid, 0, sizeof rf->tx_overview_valid);
    memset(rf->tx_overview_present, 0, sizeof rf->tx_overview_present);
    memset(rf->tx_overview_gap, 0, sizeof rf->tx_overview_gap);
    memset(rf->tx_overview_metadata_valid, 0,
           sizeof rf->tx_overview_metadata_valid);
    memset(rf->tx_overview_tn, 0, sizeof rf->tx_overview_tn);
    memset(rf->tx_overview_fn, 0, sizeof rf->tx_overview_fn);
    memset(rf->tx_overview_qs, 0, sizeof rf->tx_overview_qs);
    memset(rf->tx_overview_arfcn, 0, sizeof rf->tx_overview_arfcn);
    memset(rf->tx_overview_bucket, 0, sizeof rf->tx_overview_bucket);
    memset(&rf->tx_fft_first, 0, sizeof rf->tx_fft_first);
    memset(&rf->tx_fft_last, 0, sizeof rf->tx_fft_last);
    rf->tx_iq_head = 0u;
    rf->tx_iq_count = 0u;
    rf->tx_iq_segment_count = 0u;
    rf->tx_segment_samples = 0u;
    rf->tx_iq_mark_next_gap = 0;
    rf->tx_iq_last_sequence = 0u;
    rf->tx_iq_have_sequence = 0;
    rf->tx_iq_drop_seen = 0u;
    rf->tx_iq_drop_count = 0u;
    rf->tx_iq_gap_count = 0u;
    rf->tx_iq_have_drop_seen = 0;
    rf->tx_fft_valid = 0;
    rf->tx_fft_sample_count = 0;
    rf->tx_fft_available = 0;
    rf->tx_fft_have_submission = 0;
    rf->tx_fft_gap = 0;
    rf->tx_fft_first_qs = 0u;
    rf->tx_fft_last_qs = 0u;
    rf->tx_waterfall_head = 0u;
    rf->tx_waterfall_last_bucket = 0u;
    rf->tx_waterfall_have_bucket = 0;
    rf->tx_waterfall_gap_pending = 0;
    rf->tx_waterfall_dirty = 1;
    rf->tx_overview_last_bucket = 0u;
    rf->tx_overview_have_bucket = 0;
    rf->tx_waterfall_dirty = 1;
}

void gui_rf_monitor_tx_consume(GuiRfMonitor *rf,
                               const GuiCosimTxIqSample *samples,
                               size_t count, uint64_t dropped)
{
    int appended = 0;

    if (!rf)
        return;
    (void)cosim_tx_iq_drop_update(rf, dropped);
    for (size_t i = 0u; samples && i < count; ++i)
        appended |= cosim_append_tx_iq(rf, &samples[i]);
    if (appended && rf->tx_segment_samples < GUI_RF_FFT_N)
        cosim_tx_fft_submit(rf);
}

#endif /* DCT3_SDL */
