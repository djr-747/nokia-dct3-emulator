/* Convert elapsed MCU cycles into C54x clocks. Split a grant at PLL
 * transitions and service any ports issued inside a projected RF window. */
#include "dsp54_bridge_internal.h"
#include "dct3_dsp54.h"
#include "mad2_dsp_c54x.h"
#include "dsp54_bridge_diag.h"
#include <limits.h>

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
static Dsp54GrantStats grant_stats;
static bool collect_grant_stats;

bool dsp54_grant_stats_active(void)
{
    return collect_grant_stats;
}

void mad2_dsp_c54x_collect_grant_stats(int enabled)
{
    grant_stats = (Dsp54GrantStats){0};
    collect_grant_stats = enabled != 0;
}

Dsp54GrantStats mad2_dsp_c54x_grant_stats(void)
{
    return grant_stats;
}
#endif

/* Convert elapsed host clocks and carry the fractional remainder. */
uint64_t dsp54_tick_ratio_clocks(uint64_t elapsed_host_cycles, uint64_t num,
                                uint64_t den, uint64_t *remainder)
{
    uint64_t scaled;
    uint64_t budget;

    /* Keep the common ROM4 ratio in the uint64_t domain without a variable
     * multiply or divide. The shift/add expression has the same wrap
     * semantics as elapsed_host_cycles * 7. */
    if (num == 7u && den == 2u) {
        scaled = (elapsed_host_cycles << 2) +
                 (elapsed_host_cycles << 1) + elapsed_host_cycles +
                 *remainder;
        budget = scaled >> 1;
        *remainder = scaled & 1u;
    } else if (den == 2u) {
        scaled = elapsed_host_cycles * num + *remainder;
        budget = scaled >> 1;
        *remainder = scaled & 1u;
    } else if (den == 1u) {
        /* A denominator of one has no carry state.  Retain the generic
         * unsigned multiply's wrap semantics for arbitrary integer numerators
         * while removing the needless divide/modulo pair. */
        scaled = elapsed_host_cycles * num + *remainder;
        budget = scaled;
        *remainder = 0u;
    } else {
        scaled = elapsed_host_cycles * num + *remainder;
        budget = scaled / den;
        *remainder = scaled % den;
    }
    return budget;
}

uint64_t dsp54_tick_mcu_issue_offset(uint64_t used, uint64_t num,
                                    uint64_t den, uint64_t remainder)
{
    if (num == 7u && den == 2u && used < UINT64_MAX / 2u)
        return (2u * used + 1u - remainder) / 7u + 1u;
    /* An integral PLL rate discards the half-clock remainder.
     * Dividing used directly also avoids overflow when doubling it. */
    if (den == 2u && num && !(num & 1u) && remainder < 2u)
        return used / (num >> 1) + 1u;
    __uint128_t before_issue = ((__uint128_t)used + 1u) * den - remainder - 1u;
    return (uint64_t)(before_issue / num + 1u);
}

/* A port instruction can span a fine tick even if its grant does not.
 * Map the data strobe from the slice origin, including HPI stalls. The
 * issue offset counts through the current clock, hence the zero origin. */
bool dsp54_bridge_phase_cycle(const Dsp54BridgeCtx *ctx, bool write, uint64_t *rtc)
{
    uint64_t transfer;
    if (!dsp54_bridge_rom4_selected(ctx->selected_image_protocol,
                                    ctx->selected_image_protocol_valid) ||
        !dsp54_port_transfer_clock(ctx->dsp, write, &transfer) ||
        transfer < ctx->slice_dsp)
        return false;
    unsigned rate = dsp54_clock_state(ctx->dsp).pll_rate;
    uint64_t elapsed = dsp54_tick_mcu_issue_offset(transfer - ctx->slice_dsp,
        rate ? 2u * rate : 1u, 2u, ctx->slice_remainder) - 1u;
    if (elapsed > UINT64_MAX - ctx->slice_rtc)
        return false;
    *rtc = ctx->slice_rtc + elapsed;
    return true;
}

/* The PLL switches to the divider on a whole MCU clock boundary.
 * In the opposite direction, the first DSP clock uses the input phase. */
static uint64_t host_clocks_to_mux(unsigned pll_rate, uint64_t clocks,
                                   uint64_t phase)
{
    return pll_rate ? (clocks + pll_rate - 1u) / pll_rate : clocks * 2u - phase;
}

typedef struct {
    Dsp54BridgeCtx *bridge;
    struct CobbaRfOwner *owner;
    uint64_t rtc_start, rtc_end;
    uint64_t dsp_start, remainder;
    uint64_t ratio_num;
    uint64_t deadline, service_rtc;
    Dsp54GrantPortHooks port;
} Dsp54RfGrant;

static void rf_grant_stamp(Dsp54RfGrant *grant, uint64_t rtc)
{
    grant->bridge->sem.host_cycle = rtc;
    grant->bridge->tick_svc.clock.rtc_mono = rtc;
}

static uint64_t rf_grant_port_issue(Dsp54RfGrant *grant)
{
    uint64_t elapsed = dsp54_elapsed_cycles(grant->bridge->dsp) - grant->dsp_start;
    uint64_t rtc = grant->rtc_start + dsp54_tick_mcu_issue_offset(
        elapsed, grant->ratio_num, grant->bridge->sem.ratio_den,
        grant->remainder);
    rf_grant_stamp(grant, rtc);
    dsp54_bridge_rf_master_at(grant->owner, rtc);
    return rtc;
}

static uint16_t rf_grant_read(void *opaque, uint16_t port, uint16_t pc)
{
    Dsp54RfGrant *grant = opaque;
    rf_grant_port_issue(grant);
    uint16_t value = grant->port.read(grant->port.opaque, port, pc);
    rf_grant_stamp(grant, grant->rtc_end);
    return value;
}

static void rf_grant_schedule(Dsp54RfGrant *grant, uint64_t rtc,
                              bool serviced)
{
    grant->deadline = 0;
    if (rtc >= grant->rtc_end)
        return;
    const uint64_t due = dsp54_bridge_port_deadline(grant->bridge,
                                                     serviced ? rtc + 1u : 0u);
    if (due > grant->rtc_end)
        return;

    /* PA04 handles its own equality write. Immediately due PA09/PA0F
     * compares use post-slice service; future compares run before the
     * DSP clocks at their MCU deadline. */
    uint64_t last = due > rtc ? due - 1u : rtc;
    uint64_t remainder = grant->remainder;
    grant->deadline = grant->dsp_start + dsp54_tick_ratio_clocks(
        last - grant->rtc_start, grant->ratio_num,
        grant->bridge->sem.ratio_den, &remainder);
    grant->service_rtc = due > rtc ? due : rtc;
}

static void rf_grant_write(void *opaque, uint16_t port, uint16_t value,
                             uint16_t pc)
{
    Dsp54RfGrant *grant = opaque;
    uint64_t issue = rf_grant_port_issue(grant);
    grant->port.write(grant->port.opaque, port, value, pc);
    if (port == 3u || port == 4u || port == 9u || port == DSP54_ACCIF_TX_PORT ||
        (port == 1u && (value & DSP54_ACCIF_P1_RX)) ||
        (port >= 0x0du && port <= 0x0fu))
        rf_grant_schedule(grant, issue, false);
    rf_grant_stamp(grant, grant->rtc_end);
}

static __attribute__((noinline)) void rf_grant_step(
    Dsp54BridgeCtx *bridge, struct CobbaRfOwner *owner, uint64_t rtc_start,
    bool resuming, uint64_t remainder, uint64_t ratio_num, int stalls, int clocks)
{
    Dsp54 *dsp = bridge->dsp;
    const uint64_t rtc_end = bridge->sem.dsp_advanced_cycle;
    /* Replace the core hooks only while this grant runs. The existing
     * Dsp54 port binding still owns handset routing and monitor identity. */
    Dsp54RfGrant grant = {
        .bridge = bridge, .owner = owner, .rtc_start = rtc_start,
        .rtc_end = rtc_end, .dsp_start = dsp54_elapsed_cycles(dsp) - (unsigned)stalls,
        .remainder = remainder, .ratio_num = ratio_num,
    };
    /* An earlier slice may have armed a compare before the clock
     * switched. Recompute its deadline at the new rate. Port callbacks
     * always return to the outer tick, even if the last slice has no I/O. */
    if (resuming)
        rf_grant_schedule(&grant, rtc_start, true);
    grant.port = dsp54_exchange_grant_port_hooks(dsp, (Dsp54GrantPortHooks){
        rf_grant_read, rf_grant_write, &grant
    });
    for (;;) {
        uint64_t before = dsp54_elapsed_cycles(dsp);
        if (grant.deadline && before >= grant.deadline) {
            uint64_t rtc = grant.service_rtc;
            rf_grant_stamp(&grant, rtc);
            Dsp54MachineStamp now = {rtc, bridge->tick_svc.clock.dsp_steps};
            if (dsp54_accessory_deadline(&bridge->accessory) <= rtc)
                dsp54_bridge_accif_service(bridge, now);
            dsp54_bridge_timed_output_service(bridge, now, rtc);
            dsp54_bridge_rf_master_at(owner, rtc);
            (void)dsp54_bridge_pa09_probe_service(bridge, now, rtc, owner);
            dsp54_bridge_slottimer_service(bridge, now);
            rf_grant_stamp(&grant, rtc_end);
            rf_grant_schedule(&grant, rtc, true);
            continue;
        }
        if (!clocks)
            break;
        int slice = clocks;
        /* A reprogrammed compare may move later than the previous bound
         * observed by the core. Carry it across that earlier return. */
        if (grant.deadline && grant.deadline - before < (unsigned)slice)
            slice = (int)(grant.deadline - before);
        dsp54_step_cycles_until_port_deadline(dsp, slice, &grant.deadline);
        uint64_t after = dsp54_elapsed_cycles(dsp);
        if (after == before || dsp54_clock_edge_due(dsp))
            break;
        clocks -= (int)(after - before);
    }
    dsp54_exchange_grant_port_hooks(dsp, grant.port);
}

bool dsp54_bridge_run_grant(Dsp54BridgeCtx *bridge, struct CobbaRfOwner *projection,
                            Dsp54MachineStamp now)
{
    Dsp54 *dsp = bridge->dsp;
    bool advanced = false;
    const uint64_t grant_start = bridge->sem.dsp_advanced_cycle;
    uint64_t start = grant_start;
    const uint64_t end = bridge->sem.host_cycle;
    bridge->sem.dsp_advanced_cycle = end;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    dsp54_diag_pre_step(dsp, now.dsp_steps);
    uint64_t stalls = 0;
    int measure_grant = collect_grant_stats && bridge->dsp_run;
    uint64_t clocks_granted = 0;
    uint64_t clocks_before = 0;
    uint32_t retired_before = 0;
    if (measure_grant) {
        clocks_before = dsp54_elapsed_cycles(dsp);
        retired_before = dsp54_insn_count(dsp);
    }
#endif

    /* HPI SAM conflicts debit DSP clocks, including across slices.
     * A DSP held in reset cannot contend for the bus. */
    if (!bridge->dsp_run)
        dsp54_hpi_drop_stall(dsp);
    do {
        uint64_t initial_remainder = bridge->dsp_cycle_remainder;
        uint64_t slice_end = end;
        unsigned ratio_num = (unsigned)bridge->sem.ratio_num;
        Dsp54ClockState clock = dsp54_clock_state(dsp);
        if (clock.enabled) {
            ratio_num = clock.pll_rate ? 2u * clock.pll_rate : 1u;
            /* Limit stalls as well as instructions to a known edge. */
            if (bridge->dsp_run && clock.edge > clock.elapsed) {
                uint64_t span = host_clocks_to_mux(clock.pll_rate,
                    clock.edge - clock.elapsed, initial_remainder);
                if (span < end - start)
                    slice_end = start + span;
            }
        }
        uint64_t dsp_budget = dsp54_tick_ratio_clocks(
            slice_end - start, ratio_num, bridge->sem.ratio_den,
            &bridge->dsp_cycle_remainder);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        uint64_t charged_budget = dsp_budget;
#endif

        bridge->slice_rtc = start;
        bridge->slice_dsp = clock.elapsed;
        bridge->slice_remainder = initial_remainder;
        /* Keep the whole grant even though the core step API takes an int. */
        while (bridge->dsp_run && dsp_budget > 0) {
            int slice = dsp_budget > INT_MAX ? INT_MAX : (int)dsp_budget;
            dsp_budget -= (unsigned)slice;
            int stalled = dsp54_hpi_take_stall(dsp, slice);
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
            stalls += (unsigned)stalled;
#endif
            advanced = true;
            if (stalled)
                dsp54_stall_cycles(dsp, stalled);
            slice -= stalled;
            if (slice > 0) {
                if (projection)
                    rf_grant_step(bridge, projection, start,
                                  start != grant_start, initial_remainder,
                                  ratio_num, stalled, slice);
                else
                    dsp54_step_cycles(dsp, slice);
            }
            if (clock.enabled && dsp54_clock_edge_due(dsp)) {
                /* CLKMD may have scheduled this edge after the grant
                 * started. Charge only clocks before the rate change. */
                uint64_t consumed = dsp54_elapsed_cycles(dsp) - clock.elapsed;
                if (!consumed)
                    break;
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
                charged_budget = consumed;
#endif
                slice_end = start + host_clocks_to_mux(
                    clock.pll_rate, consumed, initial_remainder);
                if (!clock.pll_rate)
                    bridge->dsp_cycle_remainder = 0;
                break;
            }
        }
#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
        if (measure_grant)
            clocks_granted += charged_budget;
#endif
        start = slice_end;
    } while (start < end);

    if (projection)
        dsp54_bridge_rf_master_at(projection, now.mono_cycles);

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
    if (measure_grant && clocks_granted) {
        grant_stats.grants++;
        grant_stats.clocks_granted += clocks_granted;
        grant_stats.clocks_elapsed += dsp54_elapsed_cycles(dsp) - clocks_before;
        grant_stats.instructions_retired +=
            (uint32_t)(dsp54_insn_count(dsp) - retired_before);
        grant_stats.hpi_stall_clocks += stalls;
    }
#endif

    return advanced;
}
