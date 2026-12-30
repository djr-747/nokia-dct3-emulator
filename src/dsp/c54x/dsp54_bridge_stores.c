/* Select the pages which need device callbacks. Every other plain
 * DARAM page keeps the CPU's direct write mapping. An enabled observer
 * can add words to a handset's map without changing its TX aperture. */
#include "dsp54_bridge_stores.h"
#include "dsp54_bridge_hot_env.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_coded_xcch_tx.h"
#include "dsp54_device_internal.h"
#include "dsp/mdi/mdi_trace.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"

#include <string.h>

typedef void (*StoreTap)(Dsp54 *dsp, uint64_t cycle, uint16_t addr,
                          uint16_t old_val, uint16_t new_val);

/* Native observation requests are resolved once per process. The
 * fallback map is used with no attached RF runtime, including teardown. */
static struct {
    bool initialized, active;
    unsigned count, rssi_limit;
    StoreTap taps[4];
    uint64_t observed[UINT16_MAX / 64u + 1u];
    uint64_t fallback[UINT16_MAX / 64u + 1u];
} plan;

static void add_range(uint64_t *words, uint16_t lo, uint16_t hi)
{
    for (uint32_t a = lo; a <= hi; ++a)
        words[a >> 6] |= UINT64_C(1) << (a & 63u);
}

static bool selected(const uint64_t *words, uint16_t addr)
{
    return (words[addr >> 6] >> (addr & 63u)) & 1u;
}

static void note_op80(Dsp54 *dsp, uint64_t cycle, uint16_t addr,
                      uint16_t old_val, uint16_t new_val)
{
    (void)cycle;
    if (addr == DSP_HPI_MDIRCV_TAIL)
        dsp54_diag_edge_first_op80_producer_write(dsp, old_val, new_val);
}

static void note_window(Dsp54 *dsp, uint64_t cycle, uint16_t addr,
                        uint16_t old_val, uint16_t new_val)
{
    (void)cycle; (void)old_val;
    dsp54_diag_rf_window_note_core_write(dsp, addr, new_val);
}

static void note_range(Dsp54 *dsp, uint64_t cycle, uint16_t addr,
                       uint16_t old_val, uint16_t new_val)
{
    dsp54_diag_edge_daramtrace_write(dsp, addr, old_val, new_val, cycle);
}

static void note_rssi(Dsp54 *dsp, uint64_t cycle, uint16_t addr,
                      uint16_t old_val, uint16_t new_val)
{
    (void)cycle;
    if (addr == 0x00ABu)
        dsp54_diag_rssi_sweep_write(dsp, addr, old_val, new_val);
}

void dsp54_store_filter_init(void)
{
    if (plan.initialized) return;
    hot_env_lazy();
    const unsigned rssi_limit = g_hot_env.rssi_sweep_trace_limit;
    const Dsp54DiagEdgeConfig *config = dsp54_diag_edge_config();
    const bool mdi = mdi_trace_level() != 0;
    if (mdi) {
        add_range(plan.observed, DSP_HPI_MDISND_TAIL, DSP_HPI_MDISND_TAIL + 1u);
        add_range(plan.observed, DSP_HPI_MDIRCV_TAIL, DSP_HPI_MDIRCV_TAIL + 1u);
    }
    if (config->first_op80_producer_on) {
        add_range(plan.observed, DSP_HPI_MDIRCV_TAIL, DSP_HPI_MDIRCV_TAIL);
        plan.taps[plan.count++] = note_op80;
    }
    /* The unknown-profile report and RSSI sweep both need the current
     * mode, descriptor and word count even without a window trace. */
    if (config->write_rf_window || config->write_unknown_profile_halt || rssi_limit) {
        add_range(plan.observed, 0x00ACu, 0x00ACu);
        add_range(plan.observed, 0x194Cu, 0x194Cu);
        add_range(plan.observed, 0x00AFu, 0x00AFu);
        add_range(plan.observed, 0x00B1u, 0x00B1u);
        plan.taps[plan.count++] = note_window;
    }
    if (config->daramtrace_range_count) {
        for (unsigned i = 0; i < config->daramtrace_range_count; ++i)
            add_range(plan.observed, config->daramtrace_ranges[i].lo,
                      config->daramtrace_ranges[i].hi);
        plan.taps[plan.count++] = note_range;
    }
    if (rssi_limit) {
        add_range(plan.observed, 0x00ABu, 0x00ABu);
        plan.taps[plan.count++] = note_rssi;
        plan.rssi_limit = rssi_limit;
    }
    memcpy(plan.fallback, plan.observed, sizeof plan.observed);
    add_range(plan.fallback, 0x0284u, 0x028Bu);
    plan.active = mdi || plan.count;
    plan.initialized = true;
}

void dsp54_store_map_bind(Dsp54 *dsp, uint64_t *words, uint16_t tx_base, bool coded)
{
    if (!dsp) return;
    if (words) {
        /* The low ROM4 lane is ordinary stack RAM on ROM5 and ROM6.
         * Start with only user subscriptions, then add fitted devices. */
        memcpy(words, plan.observed, sizeof plan.observed);
        add_range(words, tx_base, tx_base + 7u);
        if (coded)
            add_range(words, DSP54_CODED_XCCH_TX_LAST_ADDR, DSP54_CODED_XCCH_TX_FIRST_ADDR);
    }
    dsp54_set_data_write_interest(dsp, words ? words : plan.fallback);
    if (plan.rssi_limit)
        dsp54_diag_rssi_sweep_init(plan.rssi_limit);
}

bool dsp54_store_trace_active(void)
{
    return plan.active;
}

void dsp54_store_trace_write(Dsp54 *dsp, uint64_t cycle, uint16_t addr,
                             uint16_t old_val, uint16_t new_val)
{
    if (!selected(plan.observed, addr)) return;
    dsp54_note_mdi_write(dsp, addr);
    for (unsigned i = 0; i < plan.count; ++i)
        plan.taps[i](dsp, cycle, addr, old_val, new_val);
}

#ifdef DSP54_TEST_HOOKS
int mad2_dsp_c54x_test_data_write_relevant(uint16_t addr)
{
    dsp54_store_filter_init();
    return selected(plan.fallback, addr);
}
#endif
