#include "mad2/cobba.h"
#include "harness/diagnostics/rf_monitor.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>


/* This acceptance test consumes the same direct P27 sample path as the native
 * monitor.  A window is 256 complex samples (512 serialized components), the
 * size used by the GUI's Hann FFT.  No IQ values are synthesized here. */
#define FFT_N 256u
#define COMPONENTS (FFT_N * 2u)
#define RF_QS_PER_FRAME 5000u
#define RF_QS_PER_SLOT 625u
#define FCCH_HZ 67708.3333333333
#define COMPONENT_RATE_HZ 1083333.3333333333

typedef struct SpectrumWindow {
    int16_t i[FFT_N];
    int16_t q[FFT_N];
    CobbaRfSampleEvent events[COMPONENTS];
    size_t event_count;
    CobbaRfMonitorSnapshot snapshot;
    uint64_t first_qs;
    uint64_t last_qs;
    uint32_t fn;
    unsigned tn;
    char burst;
} SpectrumWindow;

typedef struct SpectrumMetrics {
    unsigned peak_bin;
    unsigned occupied_bins;
    unsigned nonzero_iq;
    double peak_hz;
    double peak_power;
    double mean_abs_phase_delta;
} SpectrumMetrics;

static CobbaRfMonitor g_monitor;

static void fft_hann(const SpectrumWindow *window, SpectrumMetrics *metrics)
{
    double re[FFT_N];
    double im[FFT_N];
    double power[FFT_N];
    unsigned i, j, len;

    for (i = 0u; i < FFT_N; ++i) {
        double phase = 2.0 * 3.14159265358979323846 * (double)i /
                       (double)(FFT_N - 1u);
        double window_value = 0.5 - 0.5 * cos(phase);
        re[i] = (double)window->i[i] * window_value;
        im[i] = (double)window->q[i] * window_value;
    }

    /* In-place radix-2 FFT, matching the native GUI monitor's 256-point
     * implementation while keeping the acceptance metric self-contained. */
    for (i = 1u, j = 0u; i < FFT_N; ++i) {
        unsigned bit = FFT_N >> 1u;
        for (; j & bit; bit >>= 1u)
            j ^= bit;
        j ^= bit;
        if (i < j) {
            double t = re[i];
            re[i] = re[j];
            re[j] = t;
            t = im[i];
            im[i] = im[j];
            im[j] = t;
        }
    }
    for (len = 2u; len <= FFT_N; len <<= 1u) {
        double angle = -2.0 * 3.14159265358979323846 / (double)len;
        double wr_step = cos(angle);
        double wi_step = sin(angle);
        unsigned half = len >> 1u;

        for (unsigned base = 0u; base < FFT_N; base += len) {
            double wr = 1.0;
            double wi = 0.0;
            for (j = 0u; j < half; ++j) {
                unsigned a = base + j;
                unsigned b = a + half;
                double tr = wr * re[b] - wi * im[b];
                double ti = wr * im[b] + wi * re[b];
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
                {
                    double next_wr = wr * wr_step - wi * wi_step;
                    wi = wr * wi_step + wi * wr_step;
                    wr = next_wr;
                }
            }
        }
    }

    memset(metrics, 0, sizeof *metrics);
    for (i = 0u; i < FFT_N; ++i) {
        power[i] = re[i] * re[i] + im[i] * im[i];
        if (power[i] > metrics->peak_power) {
            metrics->peak_power = power[i];
            metrics->peak_bin = i;
        }
    }
    {
        int signed_bin = metrics->peak_bin <= FFT_N / 2u
                       ? (int)metrics->peak_bin
                       : (int)metrics->peak_bin - (int)FFT_N;
        metrics->peak_hz = (double)signed_bin *
                           (COMPONENT_RATE_HZ / 2.0) /
                           (double)FFT_N;
    }
    if (metrics->peak_power > 0.0) {
        double threshold = metrics->peak_power * 0.01; /* -20 dB. */
        for (i = 0u; i < FFT_N; ++i)
            if (power[i] >= threshold)
                ++metrics->occupied_bins;
    }
    for (i = 0u; i < FFT_N; ++i)
        if (window->i[i] != 0 || window->q[i] != 0)
            ++metrics->nonzero_iq;
    {
        double total = 0.0;
        unsigned count = 0u;
        for (i = 1u; i < FFT_N; ++i) {
            if ((window->i[i - 1u] == 0 && window->q[i - 1u] == 0) ||
                (window->i[i] == 0 && window->q[i] == 0))
                continue;
            {
                double previous = atan2((double)window->q[i - 1u],
                                        (double)window->i[i - 1u]);
                double current = atan2((double)window->q[i],
                                       (double)window->i[i]);
                double delta = current - previous;
                while (delta > 3.14159265358979323846)
                    delta -= 2.0 * 3.14159265358979323846;
                while (delta < -3.14159265358979323846)
                    delta += 2.0 * 3.14159265358979323846;
                total += fabs(delta);
                ++count;
            }
        }
        metrics->mean_abs_phase_delta = count ? total / (double)count : 0.0;
    }
}

static void rf_fixture_common(CobbaRfState *rf)
{
    cobba_rf_state_init(rf);
    rf->radio.init = 1;
    rf->radio.on = 1;
    rf->radio.acquisition.fcch_on = 1;
    rf->radio.acquisition.fcch_len = 592;
    rf->radio.acquisition.fcch_step = 2;
    rf->radio.acquisition.rpf = RF_QS_PER_FRAME;
    rf->radio.nreads = 0u;
    rf->radio.rx_assignment.valid = 0u;
    rf->handset.rx_enabled = 1;
    rf->handset.synth_arfcn = 1u;
    rf->handset.chforce = -1;
    rf->observer.raw_amp = 28000;
    rf->observer.noise_dbm = -110;
    rf->observer.fs_dbm = -40;
    /* rf_lazy() has no mutable model configuration to install in this
     * fixture.  Mark its host trace setup complete so these fields stay
     * exactly as configured above on the first sample. */
    rf->observer.tx_trace_init = 1;
}

static void rf_prepare_cursor(CobbaRfState *rf, uint64_t start_qs,
                              int bts_on)
{
    rf->bts_on = bts_on;
    rf->bts_phase_qs = 0u;
    rf->lastch = UINT32_MAX;
    rf->phase = 0u;
    rf->parity = 0u;
    if (bts_on)
        rf->bts_emit_qs = start_qs;
    else
        rf->radio.nreads = (uint32_t)start_qs;
}

static void capture_window(CobbaRfState *rf, uint64_t start_qs,
                           int bts_on, SpectrumWindow *window)
{
    CobbaRfSampleEvent records[COMPONENTS];
    CobbaRfMonitorSnapshot snapshot;

    memset(window, 0, sizeof *window);
    cobba_rf_monitor_clear(&g_monitor);
    rf_prepare_cursor(rf, start_qs, bts_on);
    for (unsigned i = 0u; i < COMPONENTS; ++i)
        (void)cobba_rf_monitor_sample(&g_monitor, 1u);
    window->event_count = cobba_rf_monitor_drain(
        &g_monitor, records, COMPONENTS, &snapshot);
    assert(window->event_count == COMPONENTS);
    window->snapshot = snapshot;
    memcpy(window->events, records, sizeof records);
    for (unsigned i = 0u; i < COMPONENTS; ++i) {
        const CobbaRfSampleEvent *event = &records[i];
        assert(event->sequence == i + 1u);
        assert(event->status & COBBA_RF_SAMPLE_STATUS_DIRECT);
        assert(event->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
        assert(event->source == COBBA_RF_SAMPLE_SOURCE_DIRECT);
        assert(event->source_qs == start_qs + i);
        assert(event->source_fn == (uint32_t)(event->source_qs /
                                              RF_QS_PER_FRAME));
        assert(event->source_pos == (uint32_t)(event->source_qs %
                                               RF_QS_PER_FRAME));
        assert(event->lane == ((event->source_pos & 1u) ? 'Q' : 'I'));
        if (i != 0u) {
            assert(event->source_qs == records[i - 1u].source_qs + 1u);
            assert(event->source_fn == records[i - 1u].source_fn ||
                   event->source_pos == 0u);
        }
        if ((i & 1u) == 0u) {
            assert(i + 1u < COMPONENTS);
            assert(records[i + 1u].source_qs == event->source_qs + 1u);
            assert(records[i + 1u].lane != event->lane);
            if (event->lane == 'I') {
                window->i[i / 2u] = event->value;
                window->q[i / 2u] = records[i + 1u].value;
            } else {
                window->q[i / 2u] = event->value;
                window->i[i / 2u] = records[i + 1u].value;
            }
        }
    }
    window->first_qs = records[0].source_qs;
    window->last_qs = records[COMPONENTS - 1u].source_qs;
    window->fn = records[0].source_fn;
    window->tn = (unsigned)(records[0].source_pos / RF_QS_PER_SLOT);
    window->burst = records[0].burst;
    assert(snapshot.ring_dropped == 0u);
    assert(snapshot.source_gaps == 0u);
    assert(snapshot.source_edge_collapsed == 0u);
    assert(snapshot.fifo_dropped == 0u);
    assert(snapshot.underruns == 0u);
}

static void assert_slot_window(const SpectrumWindow *window, uint32_t fn,
                               unsigned tn, char burst, unsigned pos)
{
    assert(window->fn == fn);
    assert(window->tn == tn);
    assert(window->burst == burst);
    assert(window->first_qs == (uint64_t)fn * RF_QS_PER_FRAME + pos);
    assert(window->last_qs == window->first_qs + COMPONENTS - 1u);
    assert(window->last_qs / RF_QS_PER_FRAME == fn);
    assert((window->first_qs % RF_QS_PER_FRAME) / RF_QS_PER_SLOT == tn);
}

static void configure_tch_fixture(CobbaRfState *rf)
{
    rf_fixture_common(rf);
    rf->bts_on = 1;
    rf->bts_locked = 1;
    rf->bts.frozen = 1;
    rf->bts.epoch = 1u;
    rf->bts.cfg.arfcn = 1u;
    rf->bts.cfg.bsic = 5u;
    rf->radio.rx_assignment.valid = 1u;
    rf->radio.rx_assignment.locked = 1u;
    rf->radio.rx_assignment.config_frozen = 1u;
    rf->radio.rx_assignment.channel_type = 1u; /* TCH/F. */
    rf->radio.rx_assignment.tn = 1u;
    rf->radio.rx_assignment.subslot = 0u;
    rf->radio.rx_assignment.tsc = 5u;
    rf->radio.rx_assignment.arfcn = 1u;
    rf->radio.rx_assignment.bsic = 5u;
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(rf);
    cobba_rf_tchfill_enable(&cobba_owner, 5u);
    assert(rf->radio.tchfill.on);
    assert(rf->radio.tchfill.wave_ready);
}

static void write_capture(const char *path, const SpectrumWindow *fcch,
                          const SpectrumMetrics *fcch_metrics,
                          const SpectrumWindow *tch,
                          const SpectrumMetrics *tch_metrics)
{
    FILE *out;
    if (!path || !*path)
        return;
    out = fopen(path, "w");
    assert(out != NULL);
    fprintf(out, "cosim-rf-spectrum-v1\n");
    fprintf(out, "fft_complex=%u component_count=%u component_rate_hz=%.6f\n",
            FFT_N, COMPONENTS, COMPONENT_RATE_HZ);
    fprintf(out, "fcch fn=%u tn=%u burst=%c qs=%llu..%llu peak_bin=%u peak_hz=%.3f occupied_bins=%u nonzero_iq=%u phase_delta=%.6f\n",
            fcch->fn, fcch->tn, fcch->burst,
            (unsigned long long)fcch->first_qs,
            (unsigned long long)fcch->last_qs,
            fcch_metrics->peak_bin, fcch_metrics->peak_hz,
            fcch_metrics->occupied_bins, fcch_metrics->nonzero_iq,
            fcch_metrics->mean_abs_phase_delta);
    fprintf(out, "fcch counters ring_drop=%llu source_gap=%llu edge_collapsed=%llu fifo_drop=%llu underrun=%llu\n",
            (unsigned long long)fcch->snapshot.ring_dropped,
            (unsigned long long)fcch->snapshot.source_gaps,
            (unsigned long long)fcch->snapshot.source_edge_collapsed,
            (unsigned long long)fcch->snapshot.fifo_dropped,
            (unsigned long long)fcch->snapshot.underruns);
    fprintf(out, "tch fn=%u tn=%u burst=%c qs=%llu..%llu peak_bin=%u peak_hz=%.3f occupied_bins=%u nonzero_iq=%u phase_delta=%.6f\n",
            tch->fn, tch->tn, tch->burst,
            (unsigned long long)tch->first_qs,
            (unsigned long long)tch->last_qs,
            tch_metrics->peak_bin, tch_metrics->peak_hz,
            tch_metrics->occupied_bins, tch_metrics->nonzero_iq,
            tch_metrics->mean_abs_phase_delta);
    fprintf(out, "tch counters ring_drop=%llu source_gap=%llu edge_collapsed=%llu fifo_drop=%llu underrun=%llu\n",
            (unsigned long long)tch->snapshot.ring_dropped,
            (unsigned long long)tch->snapshot.source_gaps,
            (unsigned long long)tch->snapshot.source_edge_collapsed,
            (unsigned long long)tch->snapshot.fifo_dropped,
            (unsigned long long)tch->snapshot.underruns);
    fclose(out);
}

int main(void)
{
    CobbaRfState rf;
    SpectrumWindow fcch;
    SpectrumWindow tch;
    SpectrumMetrics fcch_metrics;
    SpectrumMetrics tch_metrics;
    const char *capture_path = getenv("COSIM_RF_SPECTRUM_CAPTURE");

    cobba_rf_monitor_init(&g_monitor);
    cobba_rf_state_init(&rf);
    assert(cobba_rf_monitor_attach(&g_monitor, &rf));

    /* The untimed handset cursor begins at FN0/TS0, where the real RF model
     * emits its FCCH edge and +67.7 kHz tone. */
    rf_fixture_common(&rf);
    capture_window(&rf, 0u, 0, &fcch);
    assert_slot_window(&fcch, 0u, 0u, 'F', 0u);
    fft_hann(&fcch, &fcch_metrics);
    assert(fabs(fcch_metrics.peak_hz - FCCH_HZ) < 4500.0);
    assert(fcch_metrics.occupied_bins <= 8u);
    assert(fcch_metrics.nonzero_iq == FFT_N);
    assert(fcch_metrics.mean_abs_phase_delta > 0.4);

    /* FN7/TS1 is a normal traffic opportunity.  The configured TCH/F filler
     * uses the production GSM normal-burst + Laurent GMSK path. */
    configure_tch_fixture(&rf);
    capture_window(&rf,
                   (uint64_t)7u * RF_QS_PER_FRAME + RF_QS_PER_SLOT + 56u,
                   1, &tch);
    assert_slot_window(&tch, 7u, 1u, 'C', RF_QS_PER_SLOT + 56u);
    fft_hann(&tch, &tch_metrics);
    assert(tch_metrics.nonzero_iq > FFT_N / 2u);
    assert(tch_metrics.occupied_bins >= 6u);
    assert(tch_metrics.mean_abs_phase_delta > 0.05);

    write_capture(capture_path, &fcch, &fcch_metrics, &tch, &tch_metrics);
    printf("cosim RF spectrum: FCCH %.1f Hz bin=%u occupied=%u; "
           "TCH/GMSK bin=%u occupied=%u; QS windows aligned\n",
           fcch_metrics.peak_hz, fcch_metrics.peak_bin,
           fcch_metrics.occupied_bins, tch_metrics.peak_bin,
           tch_metrics.occupied_bins);
    if (capture_path && *capture_path)
        printf("capture artifact: %s\n", capture_path);
    cobba_rf_monitor_detach(&g_monitor);
    return 0;
}
