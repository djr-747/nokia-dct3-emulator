/* Bounded native observer joining one early RSSI measurement across the
 * synthesizer, P03/P27 RF boundary, and the resident DSP's data[0x00AB]
 * raw/mapped stores. Observation only: no sample, timing, or DSP state is
 * changed here. */
#include <stdint.h>
#include <string.h>

#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"
#include "gsm/radio/radio_contract.h"
#include "harness/rf_trace.h"

typedef struct {
    int enabled;
    int active;
    int raw_pending;
    unsigned limit;
    unsigned emitted;
    unsigned windows;
    unsigned blocks;
    unsigned reads;
    unsigned fifo_reads;
    unsigned empty_reads;
    unsigned nonzero_reads;
    unsigned source_reads;
    uint16_t channel;
    uint16_t raw;
    uint16_t raw_pc;
    uint64_t first_src_qs;
    uint64_t last_src_qs;
    uint32_t first_src_fn;
    uint32_t first_src_pos;
    uint32_t last_src_fn;
    uint32_t last_src_pos;
    char first_src_burst;
    char last_src_burst;
} RssiSweepTrace;

static RssiSweepTrace g_rssi_sweep;

void dsp54_diag_rssi_sweep_init(unsigned limit)
{
    memset(&g_rssi_sweep, 0, sizeof g_rssi_sweep);
    g_rssi_sweep.enabled = limit != 0u;
    g_rssi_sweep.limit = limit;
}

static int rssi_sweep_mode_active(void)
{
    uint16_t mode = 0u;

    (void)rf_window_core_state(&mode, NULL, NULL, NULL);
    return g_rssi_sweep.enabled && mode == 0x000Cu;
}

void dsp54_diag_rssi_sweep_window_begin(void)
{
    CobbaRfContractState rf;

    if (!rssi_sweep_mode_active() ||
        g_rssi_sweep.emitted >= g_rssi_sweep.limit)
        return;
    memset(&rf, 0, sizeof rf);
    dsp54_diag_rf_contract_state(&rf);
    if (!g_rssi_sweep.active) {
        g_rssi_sweep.active = 1;
        g_rssi_sweep.channel =
            rf.synth_programmed ? rf.synth_arfcn : 0xFFFFu;
    }
    ++g_rssi_sweep.windows;
}

void dsp54_diag_rssi_sweep_note_read(uint16_t sample)
{
    CobbaRfContractState rf;

    if (!g_rssi_sweep.active || !rssi_sweep_mode_active())
        return;
    memset(&rf, 0, sizeof rf);
    dsp54_diag_rf_contract_state(&rf);
    ++g_rssi_sweep.reads;
    if (rf.last_sample_from_fifo)
        ++g_rssi_sweep.fifo_reads;
    if (rf.last_sample_empty)
        ++g_rssi_sweep.empty_reads;
    if (sample != 0u)
        ++g_rssi_sweep.nonzero_reads;
    if (rf.last_sample_prov_valid) {
        if (!g_rssi_sweep.source_reads) {
            g_rssi_sweep.first_src_qs = rf.last_sample_src_qs;
            g_rssi_sweep.first_src_fn = rf.last_sample_src_fn;
            g_rssi_sweep.first_src_pos = rf.last_sample_src_pos;
            g_rssi_sweep.first_src_burst = rf.last_sample_src_burst;
        }
        ++g_rssi_sweep.source_reads;
        g_rssi_sweep.last_src_qs = rf.last_sample_src_qs;
        g_rssi_sweep.last_src_fn = rf.last_sample_src_fn;
        g_rssi_sweep.last_src_pos = rf.last_sample_src_pos;
        g_rssi_sweep.last_src_burst = rf.last_sample_src_burst;
    }
}

void dsp54_diag_rssi_sweep_note_block(unsigned events)
{
    if (g_rssi_sweep.active && rssi_sweep_mode_active())
        g_rssi_sweep.blocks += events;
}

void dsp54_diag_rssi_sweep_write(struct Dsp54 *dsp, uint16_t addr,
                                 uint16_t old_val, uint16_t new_val)
{
    Dsp54Status st;

    (void)old_val;
    if (!g_rssi_sweep.enabled || addr != 0x00ABu || !dsp ||
        g_rssi_sweep.emitted >= g_rssi_sweep.limit)
        return;
    memset(&st, 0, sizeof st);
    dsp54_diag_status(dsp, &st);
    if (g_rssi_sweep.active && g_rssi_sweep.reads) {
        g_rssi_sweep.raw = new_val;
        g_rssi_sweep.raw_pc = st.pc;
        g_rssi_sweep.raw_pending = 1;
        g_rssi_sweep.active = 0;
        return;
    }
    if (!g_rssi_sweep.raw_pending)
        return;
    {
        RfRssiSweepRow row = {
            .n = ++g_rssi_sweep.emitted,
            .channel = g_rssi_sweep.channel,
            .raw = g_rssi_sweep.raw,
            .mapped = new_val,
            .raw_pc = g_rssi_sweep.raw_pc,
            .mapped_pc = st.pc,
            .windows = g_rssi_sweep.windows,
            .blocks = g_rssi_sweep.blocks,
            .reads = g_rssi_sweep.reads,
            .fifo = g_rssi_sweep.fifo_reads,
            .empty = g_rssi_sweep.empty_reads,
            .nonzero = g_rssi_sweep.nonzero_reads,
            .source = g_rssi_sweep.source_reads,
            .first_qs = g_rssi_sweep.first_src_qs,
            .first_fn = g_rssi_sweep.first_src_fn,
            .first_pos = g_rssi_sweep.first_src_pos,
            .first_burst = g_rssi_sweep.first_src_burst,
            .last_qs = g_rssi_sweep.last_src_qs,
            .last_fn = g_rssi_sweep.last_src_fn,
            .last_pos = g_rssi_sweep.last_src_pos,
            .last_burst = g_rssi_sweep.last_src_burst,
        };
        rf_trace_rssi_sweep(&row);
    }
    {
        int enabled = g_rssi_sweep.enabled;
        unsigned limit = g_rssi_sweep.limit;
        unsigned emitted = g_rssi_sweep.emitted;
        memset(&g_rssi_sweep, 0, sizeof g_rssi_sweep);
        g_rssi_sweep.enabled = enabled;
        g_rssi_sweep.limit = limit;
        g_rssi_sweep.emitted = emitted;
    }
}
