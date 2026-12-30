/* Read-only timer observations. Budgets and windows apply only after
 * the dispatcher has completed a register transaction. */
#include "dsp54_bridge_hot_env.h"
#include "dsp54_bridge_port_trace.h"
#include "dsp54_bridge_rf_counter.h"
#include "dsp54_bridge_requests.h"
#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"

#include <stdio.h>

/* Read each word in the original order. A denied observation still counts
 * towards the diagnostic audit, while a missing core produces no reads. */
typedef struct CtsiDescriptor {
    uint16_t mode, desc, idx, limit;
} CtsiDescriptor;

static CtsiDescriptor ctsi_descriptor(const Dsp54 *dsp)
{
    CtsiDescriptor d = {0};
    if (dsp) {
        d.mode = dsp54_diag_data_peek(dsp, 0x00ACu);
        d.desc = dsp54_diag_data_peek(dsp, 0x194Cu);
        d.idx = dsp54_diag_data_peek(dsp, 0x19FEu);
        d.limit = dsp54_diag_data_peek(dsp, 0x19FFu);
    }
    return d;
}

typedef struct CtsiPeriod {
    CtsiDescriptor descriptor;
    uint16_t state, correction, sample, saved, timing, schedule, event;
    Dsp54Status status;
    Dsp54TraceAir air;
} CtsiPeriod;

static CtsiPeriod ctsi_period(const Dsp54 *dsp)
{
    CtsiPeriod p = {0};
    if (dsp) {
        p.descriptor = ctsi_descriptor(dsp);
        p.state = dsp54_diag_data_peek(dsp, 0x195Bu);
        p.correction = dsp54_diag_data_peek(dsp, 0x06D7u);
        p.sample = dsp54_diag_data_peek(dsp, 0x06E9u);
        p.saved = dsp54_diag_data_peek(dsp, 0x1977u);
        p.timing = dsp54_diag_data_peek(dsp, 0x17ADu);
        p.schedule = dsp54_diag_data_peek(dsp, 0x1933u);
        p.event = dsp54_diag_data_peek(dsp, 0x091Fu);
        dsp54_diag_status(dsp, &p.status);
    }
    p.air = dsp54_trace_air();
    return p;
}

static void dsp54_ctsi_trace_p0e_read(Dsp54CtsiTrace trace, uint16_t rv,
                              uint64_t sync_generation, unsigned record)
{
    const Dsp54MachineStamp now = trace.now;
    const CtsiPeriod p = ctsi_period(trace.dsp);
    const CtsiDescriptor d = p.descriptor;
    fprintf(stderr,
            "[dsp54] CTSI-PORT0E-RD #%u rtc=%llu host=%llu dsp=%llu "
            "pc=%04x rv=%04x p0d=%04x p10=%04x "
            "corr06d7=%04x sample06e9=%04x saved1977=%04x "
            "op0217ad=%04x sched1933=%04x event091f=%04x "
            "mode=%04x desc=%04x idx=%04x limit=%04x state=%04x "
            "local=%04x/%04x/%04x/%04x p0f_gen=%llu p0f_deadline=%llu "
            "epoch_gen=%llu air=%u/%u/%c ifr=%04x imr=%04x st_ifr_known=%04x\n",
            record,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)trace.host_cycle,
            (unsigned long long)now.dsp_steps,
            p.status.pc, rv,
            ctsi_fine_sample(now), ctsi_port10_return_value(now),
            p.correction, p.sample, p.saved, p.timing,
            p.schedule, p.event,
            d.mode, d.desc, d.idx, d.limit, p.state,
            dsp54_diag_data_peek(trace.dsp, 0x0913u),
            dsp54_diag_data_peek(trace.dsp, 0x0914u),
            dsp54_diag_data_peek(trace.dsp, 0x0915u),
            dsp54_diag_data_peek(trace.dsp, 0x0916u),
            (unsigned long long)trace.generation,
            (unsigned long long)trace.counter->fine_deadline,
            (unsigned long long)sync_generation,
            p.air.frame, p.air.pos, p.air.burst ? p.air.burst : '-',
            p.status.ifr, p.status.imr, p.status.ifr_known);
}

static void dsp54_ctsi_trace_p0e_write(Dsp54CtsiTrace trace, uint16_t value,
                               uint16_t old_top, uint64_t frame_deadline,
                               unsigned record)
{
    const Dsp54MachineStamp now = trace.now;
    const CtsiPeriod p = ctsi_period(trace.dsp);
    const CtsiDescriptor d = p.descriptor;
    const uint32_t new_period = dsp54_bridge_frame_period_qs(trace.counter);
    const uint64_t deadline = trace.counter->fine_deadline;
    const uint64_t deadline_remaining = deadline > now.mono_cycles
        ? deadline - now.mono_cycles : 0u;
    const uint64_t frame_remaining = frame_deadline > now.mono_cycles
        ? frame_deadline - now.mono_cycles : 0u;
    fprintf(stderr,
            "[dsp54] CTSI-PORT0E-WR #%u rtc=%llu host=%llu dsp=%llu "
            "pc=%04x val=%04x period=%u p0d=%04x p10=%04x "
            "host_subtick=%u old_framelen=%04x "
            "corr06d7=%04x sample06e9=%04x saved1977=%04x "
            "op0217ad=%04x sched1933=%04x event091f=%04x "
            "p0f_last=%04x p0f_gen=%llu p0f_armed=%u "
            "deadline=%llu deadline_remaining=%llu "
            "deadline_subtick=%u frame_deadline=%llu "
            "frame_remaining=%llu frame_subtick=%u "
            "mode=%04x desc=%04x idx=%04x "
            "limit=%04x 195b=%04x air=%u/%u/%c master_qs=%llu "
            "imr=%04x ifr=%04x st1=%04x st_ifr_known=%04x\n",
            record,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)trace.host_cycle,
            (unsigned long long)now.dsp_steps,
            p.status.pc, value, (unsigned)new_period,
            ctsi_fine_sample(now), ctsi_port10_return_value(now),
            (unsigned)(now.mono_cycles % GSM_QS_PER_MCU_CYCLE), old_top,
            p.correction, p.sample, p.saved, p.timing,
            p.schedule, p.event,
            trace.counter->compare,
            (unsigned long long)trace.generation,
            (unsigned)trace.counter->compare_armed,
            (unsigned long long)deadline,
            (unsigned long long)deadline_remaining,
            (unsigned)(deadline % GSM_QS_PER_MCU_CYCLE),
            (unsigned long long)frame_deadline,
            (unsigned long long)frame_remaining,
            (unsigned)(frame_deadline % GSM_QS_PER_MCU_CYCLE),
            d.mode, d.desc, d.idx, d.limit, p.state,
            p.air.frame, p.air.pos, p.air.burst ? p.air.burst : '-',
            (unsigned long long)p.air.master_qs,
            p.status.imr, p.status.ifr, p.status.st1, p.status.ifr_known);
}

static void dsp54_ctsi_trace_p0f_write(Dsp54CtsiTrace trace, uint16_t value,
                               const struct Dsp54BridgeRequests *requests,
                               uint64_t old_deadline, unsigned record)
{
    const Dsp54MachineStamp now = trace.now;
    const Dsp54 *dsp = trace.dsp;
    const CtsiDescriptor d = ctsi_descriptor(dsp);
    uint16_t state = dsp ? dsp54_diag_data_peek(dsp, 0x195Bu) : 0u;
    uint16_t cb = dsp ? dsp54_diag_data_peek(dsp, 0x194Eu) : 0u;
    uint16_t saved = dsp ? dsp54_diag_data_peek(dsp, 0x1977u) : 0u;
    uint16_t p1 = dsp54_bridge_requests_state_read_pa1(requests);
    uint16_t corr06d7 = dsp ? dsp54_diag_data_peek(dsp, 0x06D7u) : 0u;
    uint16_t sample06e9 = dsp ? dsp54_diag_data_peek(dsp, 0x06E9u) : 0u;
    uint16_t timing17ad = dsp ? dsp54_diag_data_peek(dsp, 0x17ADu) : 0u;
    uint16_t sched1933 = dsp ? dsp54_diag_data_peek(dsp, 0x1933u) : 0u;
    uint16_t event091f = dsp ? dsp54_diag_data_peek(dsp, 0x091Fu) : 0u;
    fprintf(stderr,
            "[dsp54] CTSI-PORT0F-WR #%u rtc=%llu host=%llu dsp=%llu "
            "pc=%04x val=%04x p0d=%04x p10=%04x old_deadline=%llu "
            "corr06d7=%04x sample06e9=%04x saved1977=%04x "
            "op0217ad=%04x sched1933=%04x event091f=%04x "
            "mode=%04x desc=%04x idx=%04x limit=%04x 195b=%04x "
            "194e=%04x saved=%04x p1=%04x\n",
            record,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)trace.host_cycle,
            (unsigned long long)now.dsp_steps,
            dsp ? dsp54_diag_pc() : 0u, value, ctsi_fine_sample(now),
            ctsi_port10_return_value(now), (unsigned long long)old_deadline,
            corr06d7, sample06e9, saved, timing17ad,
            sched1933, event091f,
            d.mode, d.desc, d.idx, d.limit, state, cb, saved, p1);
}

static void dsp54_ctsi_trace_p10_read(Dsp54CtsiTrace trace, uint16_t rv, unsigned record)
{
    const Dsp54MachineStamp now = trace.now;
    const Dsp54 *dsp = trace.dsp;
    const CtsiDescriptor d = ctsi_descriptor(dsp);
    Dsp54Status st = {0};
    uint16_t local_fn = dsp ? dsp54_diag_data_peek(dsp, 0x0913u) : 0u;
    uint16_t local_t3 = dsp ? dsp54_diag_data_peek(dsp, 0x0915u) : 0u;
    uint16_t phase = dsp ? dsp54_diag_data_peek(dsp, 0x193Du) : 0u;
    uint16_t saved = dsp ? dsp54_diag_data_peek(dsp, 0x1977u) : 0u;
    uint16_t sched_time = dsp ? dsp54_diag_data_peek(dsp, 0x1933u) : 0u;
    uint16_t callback_state = dsp ? dsp54_diag_data_peek(dsp, 0x194Eu) : 0u;
    if (dsp)
        dsp54_diag_status(dsp, &st);
    fprintf(stderr,
            "[dsp54] CTSI-PORT10-RD #%u rtc=%llu host=%llu dsp=%llu "
            "pc=%04x rv=%04x mode=%04x desc=%04x "
            "local=%04x/t3=%04x phase=%04x idx=%04x limit=%04x "
            "saved=%04x sched=%04x cb=%04x "
            "deadline=%llu p0e=%u\n",
            record,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)trace.host_cycle,
            (unsigned long long)now.dsp_steps,
            st.pc, rv,
            d.mode, d.desc, local_fn, local_t3,
            phase, d.idx, d.limit, saved, sched_time, callback_state,
            (unsigned long long)trace.counter->fine_deadline,
            trace.counter->counter.top);
}

static void dsp54_ctsi_trace_p12(Dsp54CtsiTrace trace, uint16_t value, unsigned record)
{
    const Dsp54MachineStamp now = trace.now;
    const CtsiDescriptor d = ctsi_descriptor(trace.dsp);
    Dsp54Status st = {0};
    uint16_t state = dsp54_diag_data_peek(trace.dsp, 0x195Bu);
    dsp54_diag_status(trace.dsp, &st);
    Dsp54TraceAir rf = dsp54_trace_air();
    fprintf(stderr,
            "[dsp54] CTSI-PORT12-WR #%u rtc=%llu host=%llu "
            "dsp=%llu pc=%04x val=%04x mode=%04x desc=%04x "
            "idx=%04x/%04x state=%04x local=%04x/%04x/%04x/%04x "
            "p0e=%04x p0f=%04x p0f_gen=%llu deadline=%llu "
            "p0d=%04x p10=%04x ifr=%04x imr=%04x st1=%04x air=%u/t3=%u/pos=%u/%c "
            "master_qs=%llu emit_qs=%llu lock=%u st_ifr_known=%04x\n",
            record,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)trace.host_cycle,
            (unsigned long long)now.dsp_steps,
            st.pc, value, d.mode, d.desc, d.idx, d.limit, state,
            dsp54_diag_data_peek(trace.dsp, 0x0913u),
            dsp54_diag_data_peek(trace.dsp, 0x0914u),
            dsp54_diag_data_peek(trace.dsp, 0x0915u),
            dsp54_diag_data_peek(trace.dsp, 0x0916u),
            trace.counter->counter.top, trace.counter->compare,
            (unsigned long long)trace.generation,
            (unsigned long long)trace.counter->fine_deadline,
            ctsi_fine_sample(now), ctsi_port10_return_value(now), st.ifr, st.imr,
            st.st1, rf.frame, rf.frame % 51u, rf.pos,
            rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs,
            (unsigned long long)rf.emitted_qs, rf.bts_locked, st.ifr_known);
}

/* A restored frame may still be in range before the BTS stream has
 * re-locked. Preserve the trace budget until the handoff. */
static int ctsi_in_trace_window(Dsp54TraceAir air)
{
    return air.bts_locked && air.frame >= g_hot_env.ctsi_int2_window_lo &&
           air.frame <= g_hot_env.ctsi_int2_window_hi;
}

static int ctsi_trace_window_matches(void)
{
    return !g_hot_env.ctsi_int2_window_on || ctsi_in_trace_window(dsp54_trace_air());
}

/* Observe lock once per enabled write. The 64-record boot prefix and
 * 512-record post-SCH budget are independent. AFTER only gates a custom
 * boot prefix with a valid MAX. A zero record means skip this observation. */
static unsigned ctsi_compare_record(Dsp54CtsiCounts *counts, uint64_t step)
{
    const Dsp54TraceAir air = dsp54_trace_air();
    if (g_hot_env.ctsi_int2_window_on && !ctsi_in_trace_window(air))
        return 0u;
    if (air.bts_locked)
        return counts->p0f_writes < 512u ? ++counts->p0f_writes : 0u;

    unsigned limit = g_hot_env.ctsi_port0f_prelock_max;
    if (limit && step < g_hot_env.ctsi_port0f_trace_after)
        return 0u;
    if (!limit)
        limit = 64u;
    return counts->p0f_before_lock < limit ? ++counts->p0f_before_lock : 0u;
}

/* P13 reads the low latch bits. P14/P15 have no modelled readback yet.
 * Separate quotas preserve the boot prefix and the post-SCH lifecycle. */
static void trace_tuple(Dsp54CtsiTrace trace, Dsp54CtsiCounts *counts,
                        bool is_write, uint16_t pa, uint16_t value)
{
    const Dsp54MachineStamp now = trace.now;
    Dsp54Status st = {0};
    unsigned *quota;
    unsigned cap;
    uint16_t mode, desc, found, idx, limit, state;

    if (!trace.dsp)
        return;

    const Dsp54TraceAir rf = dsp54_trace_air();
    if (g_hot_env.ctsi_int2_window_on &&
        (rf.frame < g_hot_env.ctsi_int2_window_lo ||
         rf.frame > g_hot_env.ctsi_int2_window_hi))
        return;
    if (is_write)
        quota = rf.bts_locked ? &counts->tuple_writes
                              : &counts->tuple_writes_before_lock;
    else
        quota = rf.bts_locked ? &counts->tuple_reads
                              : &counts->tuple_reads_before_lock;
    cap = rf.bts_locked ? 256u : 16u;
    if (*quota >= cap)
        return;

    dsp54_diag_status(trace.dsp, &st);
    mode = dsp54_diag_data_peek(trace.dsp, 0x00ACu);
    desc = dsp54_diag_data_peek(trace.dsp, 0x194Cu);
    found = dsp54_diag_data_peek(trace.dsp, 0x1949u);
    idx = dsp54_diag_data_peek(trace.dsp, 0x19FEu);
    limit = dsp54_diag_data_peek(trace.dsp, 0x19FFu);
    state = dsp54_diag_data_peek(trace.dsp, 0x195Bu);

    fprintf(stderr,
            "[dsp54] CTSI-PORT1315-%s #%u p%02x=%04x rtc=%llu host=%llu "
            "dsp=%llu pc=%04x image=live mode=%04x desc=%04x "
            "found=%04x idx=%04x/%04x state=%04x local=%04x/%04x/%04x/%04x "
            "op02_17ad=%04x p0d=%04x p10=%04x "
            "p0e_last=%04x p0f_last=%04x p0f_gen=%llu p0f_deadline=%llu "
            "fcch=%u/%u det=%u scharm=%u lock=%u "
            "air=%u/t3=%u/pos=%u/%c master_qs=%llu emit_qs=%llu\n",
            is_write ? "WR" : "RD", ++*quota, pa, value,
            (unsigned long long)now.mono_cycles,
            (unsigned long long)trace.host_cycle,
            (unsigned long long)now.dsp_steps, st.pc,
            mode, desc, found, idx, limit, state,
            dsp54_diag_data_peek(trace.dsp, 0x0913u),
            dsp54_diag_data_peek(trace.dsp, 0x0914u),
            dsp54_diag_data_peek(trace.dsp, 0x0915u),
            dsp54_diag_data_peek(trace.dsp, 0x0916u),
            dsp54_diag_data_peek(trace.dsp, 0x17ADu),
            ctsi_fine_sample(now), ctsi_port10_return_value(now),
            trace.counter->counter.top, trace.counter->compare,
            (unsigned long long)trace.generation,
            (unsigned long long)trace.counter->fine_deadline,
            rf.last_fcch_valid, rf.fcch_reference_valid,
            rf.detector_synced, rf.sch_capture_armed, rf.bts_locked,
            rf.frame, rf.frame % 51u, rf.pos, rf.burst ? rf.burst : '-',
            (unsigned long long)rf.master_qs,
            (unsigned long long)rf.emitted_qs);
}

void dsp54_ctsi_trace_read(Dsp54CtsiTrace trace, Dsp54CtsiCounts *counts,
                           uint16_t pa, uint16_t value, uint64_t sync_generation)
{
    if (pa == 0x0Eu && trace.dsp && g_hot_env.ctsi_port0e_trace &&
        counts->p0e_reads < 256u && ctsi_trace_window_matches())
        dsp54_ctsi_trace_p0e_read(trace, value, sync_generation, ++counts->p0e_reads);
    if (pa == 0x10u && g_hot_env.ctsi_port10_trace &&
        counts->p10_reads < 128u && ctsi_trace_window_matches())
        dsp54_ctsi_trace_p10_read(trace, value, ++counts->p10_reads);
    if (pa >= 0x13u && pa <= 0x15u && g_hot_env.ctsi_port1315_trace)
        trace_tuple(trace, counts, false, pa, value);
}

void dsp54_ctsi_trace_write(Dsp54CtsiTrace trace, Dsp54CtsiCounts *counts,
                            uint16_t pa, uint16_t value, uint16_t old_top,
                            uint64_t frame_deadline, uint64_t old_deadline,
                            const Dsp54BridgeRequests *requests)
{
    if (pa == 0x0Eu && g_hot_env.ctsi_port0e_trace && counts->p0e_writes < 128u &&
        ctsi_trace_window_matches())
        dsp54_ctsi_trace_p0e_write(trace, value, old_top, frame_deadline, ++counts->p0e_writes);
    if (pa == 0x0Fu && g_hot_env.ctsi_port0f_trace) {
        unsigned record = ctsi_compare_record(counts, trace.now.dsp_steps);
        if (record)
            dsp54_ctsi_trace_p0f_write(trace, value, requests, old_deadline, record);
    }
    if (pa == 0x12u && trace.dsp && g_hot_env.ctsi_port12_trace && counts->p12_writes < 256u)
        dsp54_ctsi_trace_p12(trace, value, ++counts->p12_writes);
    if (pa >= 0x13u && pa <= 0x15u && g_hot_env.ctsi_port1315_trace)
        trace_tuple(trace, counts, true, pa, value);
}
