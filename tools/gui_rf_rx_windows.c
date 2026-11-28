/* RX window scheduling follows captured samples, never GUI refresh cadence. */
#include "gui_rf_monitor.h"
#include <math.h>

int gui_rf_rx_contiguous(const GuiCosimRxSample *a, const GuiCosimRxSample *b)
{
    if (!a || !b || (b->status & (GUI_COSIM_RX_STATUS_GAP | GUI_COSIM_RX_STATUS_FIFO_DROP)) ||
        a->source != b->source || a->arfcn != b->arfcn ||
        a->source_qs_valid != b->source_qs_valid) return 0;
    uint64_t step = b->sequence_step ? b->sequence_step : (b->lane == 'B' ? 2u : 1u);
    if ((a->sequence || b->sequence) &&
        (b->sequence <= a->sequence || b->sequence - a->sequence != step)) return 0;
    return !a->source_qs_valid || (b->source_qs > a->source_qs && b->source_qs - a->source_qs == 2u);
}

int gui_rf_rx_phase_delta(const GuiCosimRxSample *a,
                          const GuiCosimRxSample *b, double *delta)
{
    if (!delta || !gui_rf_rx_contiguous(a, b) ||
        (!a->i && !a->q) || (!b->i && !b->q)) return 0;
    /* arg(b * conj(a)); double multiplication avoids signed-int overflow. */
    *delta = atan2((double)b->q * a->i - (double)b->i * a->q,
                   (double)b->i * a->i + (double)b->q * a->q);
    return 1;
}

void gui_rf_monitor_rx_window_reset(GuiRfMonitor *rf, int gap)
{
    rf->rx_segment_samples = rf->rx_window_submitted = 0;
    ++rf->rx_segment_id;
    rf->rx_window_gap_before = gap;
}

void gui_rf_monitor_rx_window_flush(GuiRfMonitor *rf, int short_only)
{
    GuiRfFftJob job = {0};
    uint64_t available = rf->rx_segment_samples;
    if ((short_only && available >= GUI_RF_FFT_N) ||
        available == rf->rx_window_submitted) return;
    if (available > rf->rx_count) available = rf->rx_count;
    if (available > GUI_RF_FFT_N) available = GUI_RF_FFT_N;
    if (available < GUI_RF_FFT_MIN_SAMPLES) return;
    job.count = (unsigned)available;
    for (unsigned n = 0; n < job.count; ++n) {
        const GuiCosimRxSample *sample = &rf->rx[gui_rf_monitor_rx_index(
            rf, rf->rx_count - job.count + n)];
        job.i[n] = sample->i; job.q[n] = sample->q;
        if (sample->status & (GUI_COSIM_RX_STATUS_UNDERRUN |
                              GUI_COSIM_RX_STATUS_RX_CLOSED)) job.stamp.gap = 1;
    }
    job.stamp.rx_first = rf->rx[gui_rf_monitor_rx_index(rf, rf->rx_count - job.count)];
    job.stamp.rx_last = rf->rx[gui_rf_monitor_rx_index(rf, rf->rx_count - 1u)];
    job.stamp.untimed = !job.stamp.rx_first.source_qs_valid;
    job.stamp.rx_segment = rf->rx_segment_id;
    job.stamp.gap_before = rf->rx_window_gap_before;
    rf->rx_window_submitted = rf->rx_segment_samples;
    gui_rf_monitor_analysis_submit(rf, &job);
}

void gui_rf_monitor_rx_window_before(GuiRfMonitor *rf,
                                      const GuiCosimRxSample *sample)
{
    int boundary = (sample->status & (GUI_COSIM_RX_STATUS_GAP |
                                      GUI_COSIM_RX_STATUS_FIFO_DROP)) != 0;
    if (rf->rx_count && rf->rx_segment_samples) {
        const GuiCosimRxSample *prev = &rf->rx[gui_rf_monitor_rx_index(rf, rf->rx_count - 1u)];
        boundary |= !gui_rf_rx_contiguous(prev, sample);
        if (boundary) {
            gui_rf_monitor_rx_window_flush(rf, 0);
            gui_rf_monitor_rx_window_reset(rf, 1);
        }
    } else if (boundary) {
        rf->rx_window_gap_before = 1;
    }
}

void gui_rf_monitor_rx_window_after(GuiRfMonitor *rf)
{
    ++rf->rx_segment_samples;
    if (rf->rx_segment_samples >= GUI_RF_FFT_N &&
        (rf->rx_segment_samples - GUI_RF_FFT_N) % (GUI_RF_FFT_N / 2u) == 0)
        gui_rf_monitor_rx_window_flush(rf, 0);
}
