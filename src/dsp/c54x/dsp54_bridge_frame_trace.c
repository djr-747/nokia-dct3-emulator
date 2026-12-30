/* SPDX-License-Identifier: GPL-2.0-or-later */
/* Observe a CTSI frame after the deadline advances. No callback here
 * produces samples, delivers interrupts or changes the frame clock. */
#include "dsp54_bridge_frame_trace.h"
#include "dsp54_bridge_diag.h"
#include "dsp54_bridge_rf_counter.h"
#include "dsp54_bridge_hot_env.h"

#include <stdio.h>

void dsp54_frame_trace_suppressed(uint64_t host, Dsp54MachineStamp now, uint64_t events)
{
    static unsigned count;
    if (host < g_hot_env.ctsi_int0_source_trace_after || count >= 4096u)
        return;
    ++count;
    fprintf(stderr,
            "[dsp54] INT0-SOURCE source=ctsi-frame "
            "suppressed=1 events=%llu host=%llu rtc=%llu\n",
            (unsigned long long)events,
            (unsigned long long)host,
            (unsigned long long)now.mono_cycles);
}

#if C54X_DIAGNOSTIC_BUILD || defined(DSP54_TEST_HOOKS)
#include <stdlib.h>

/* One budget per record family and channel class. The trace has always
 * spanned resets and snapshot loads during a diagnostic run. */
static unsigned frame_rows, irq_rows[2];
static unsigned timer_rows[2], block_rows[2], int0_rows[2];
static unsigned row_limit = 512u;

int dsp54_diag_hwtrace_active(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *flag = getenv("DSP54_HWTRACE");
        enabled = flag && *flag && strtol(flag, NULL, 0) != 0;
        if (enabled) {
            const char *limit = getenv("DSP54_HWTRACE_MAX");
            long value = limit && *limit ? strtol(limit, NULL, 0) : 0;
            if (value > 0)
                row_limit = (unsigned)value;
            fprintf(stderr, "[hwtrace] enabled cap=%u\n", row_limit);
        }
    }
    return enabled;
}

static void hwtrace_rf_state(const CobbaRfContractState *rf)
{
    fprintf(stderr,
            "rf=%c seq=%u airfn=%u pos=%u sync=%u interval=%u "
            "fifo=%u drop=%u underrun=%u trseq=%u pending=%u next=%u "
            "det=%u sch=%u bts=%u/%u master=%llu/%llu emit=%llu phase=%u "
            "synth=%04x/%u",
            rf->burst ? rf->burst : '-', rf->sample_seq, rf->frame, rf->pos,
            rf->sync_advance, rf->interval_reads, rf->fifo_count,
            rf->fifo_dropped, rf->fifo_underruns, rf->transport_seq,
            rf->xcch_pending, rf->xcch_next, rf->detector_synced,
            rf->sch_capture_armed, rf->bts_timeline, rf->bts_locked,
            (unsigned long long)rf->master_cycle,
            (unsigned long long)rf->master_qs,
            (unsigned long long)rf->emitted_qs, rf->bts_phase_qs,
            rf->synth_arfcn, rf->synth_programmed);
}

static bool take_row(unsigned rows[2], bool xcch)
{
    if (rows[xcch] >= row_limit)
        return false;
    ++rows[xcch];
    return true;
}

static bool read_channel(const Dsp54 *dsp, uint16_t *mode, uint16_t *desc)
{
    *mode = dsp54_diag_data_peek(dsp, 0x00acu);
    *desc = dsp54_diag_data_peek(dsp, 0x194cu);
    return *mode == 2u && *desc == 0x0050u;
}

static void trace_deadline(const Dsp54FrameTrace *t)
{
    if (frame_rows >= 512u || !dsp54_diag_rf_bts_timeline())
        return;
    const Dsp54TraceAir air = dsp54_trace_air();
    if (!air.bts_locked)
        return;
    fprintf(stderr,
            "[dsp54] CTSILEDGER fire#%u host=%llu events=%llu "
            "ft_qs=%u ft_cur=%ld deadline=%llu->%llu "
            "mode=%04x desc=%04x local=%04x/%04x/%04x/%04x "
            "air=%u/%u/%c master_qs=%llu\n",
            ++frame_rows,
            (unsigned long long)t->edge.host,
            (unsigned long long)t->edge.events, t->edge.period_qs,
            (long)t->edge.period_qs * GSM_QS_PER_MCU_CYCLE,
            (unsigned long long)t->edge.deadline,
            (unsigned long long)t->edge.next,
            dsp54_diag_data_peek(t->edge.dsp, 0x00acu),
            dsp54_diag_data_peek(t->edge.dsp, 0x194cu),
            dsp54_diag_data_peek(t->edge.dsp, 0x0913u),
            dsp54_diag_data_peek(t->edge.dsp, 0x0914u),
            dsp54_diag_data_peek(t->edge.dsp, 0x0915u),
            dsp54_diag_data_peek(t->edge.dsp, 0x0916u),
            air.frame, air.pos,
            air.burst ? air.burst : '-',
            (unsigned long long)air.master_qs);
}

static void trace_timer(const Dsp54FrameTrace *t, uint16_t mode, uint16_t desc, bool xcch)
{
    if (!take_row(timer_rows, xcch))
        return;
    fprintf(stderr,
            "[hwtrace] TIMER fire host=%llu dsp=%llu mcu=%llu "
            "events=%llu ft_qs=%u ft_cur=%ld deadline=%llu "
            "pc=%04x mode=%04x desc=%04x fn=%04x phase=%04x capture=%u ",
            (unsigned long long)t->edge.host,
            (unsigned long long)t->edge.now.dsp_steps,
            (unsigned long long)t->edge.now.mono_cycles,
            (unsigned long long)t->edge.events, t->edge.period_qs,
            (long)t->edge.period_qs * GSM_QS_PER_MCU_CYCLE,
            (unsigned long long)t->edge.next,
            dsp54_diag_pc(), mode, desc,
            dsp54_diag_data_peek(t->edge.dsp, 0x0913u),
            dsp54_diag_data_peek(t->edge.dsp, 0x193Du), (unsigned)xcch);
    hwtrace_rf_state(&t->rf_before);
    fprintf(stderr, "\n");
}

void dsp54_frame_trace_begin(Dsp54FrameTrace *t, Dsp54FrameEvent edge, bool radio_on)
{
    /* Leave the large RF and core snapshots untouched until admitted.
     * Each observer keeps its own audited reads and trace budget. */
    t->ledger = t->int0 = t->block = false;
    t->hardware = dsp54_diag_hwtrace_active() && radio_on;
    if (!t->hardware && !g_hot_env.ctsi_ledger)
        return;

    t->edge = edge;
    uint16_t mode, desc;
    if (g_hot_env.ctsi_ledger) {
        trace_deadline(t);
        if (dsp54_diag_rf_bts_timeline()) {
            t->air = dsp54_trace_air();
            if (t->air.bts_locked) {
                bool xcch = read_channel(edge.dsp, &mode, &desc);
                t->ledger = irq_rows[xcch] < 128u;
                dsp54_diag_status(edge.dsp, &t->ledger_before);
            }
        }
    }
    if (t->hardware) {
        dsp54_diag_rf_contract_state(&t->rf_before);
        bool xcch = read_channel(edge.dsp, &mode, &desc);
        trace_timer(t, mode, desc, xcch);
        t->block_xcch = read_channel(edge.dsp, &mode, &desc);
        t->block = take_row(block_rows, t->block_xcch);
    }
}

void dsp54_frame_trace_block(const Dsp54FrameTrace *t, uint64_t elapsed_qs)
{
    if (!t->block)
        return;
    CobbaRfContractState rf_after;
    dsp54_diag_rf_contract_state(&rf_after);
    fprintf(stderr,
            "[hwtrace] BLOCK host=%llu dsp=%llu mcu=%llu "
            "events=%llu elapsed_qs=%llu words=32 capture=%u ",
            (unsigned long long)t->edge.host,
            (unsigned long long)t->edge.now.dsp_steps,
            (unsigned long long)t->edge.now.mono_cycles,
            (unsigned long long)t->edge.events,
            (unsigned long long)elapsed_qs, (unsigned)t->block_xcch);
    hwtrace_rf_state(&t->rf_before);
    fprintf(stderr, " -> ");
    hwtrace_rf_state(&rf_after);
    fprintf(stderr, "\n");
}

void dsp54_frame_trace_before_int0(Dsp54FrameTrace *t)
{
    if (!t->hardware)
        return;
    t->int0_xcch = read_channel(t->edge.dsp, &t->int0_mode, &t->int0_desc);
    t->int0 = take_row(int0_rows, t->int0_xcch);
    if (t->int0)
        dsp54_diag_status(t->edge.dsp, &t->int0_before);
}

static void trace_int0(const Dsp54FrameTrace *t)
{
    Dsp54Status after;
    dsp54_diag_status(t->edge.dsp, &after);
    fprintf(stderr,
            "[hwtrace] INT0 host=%llu dsp=%llu mcu=%llu "
            "events=%llu mode=%04x desc=%04x capture=%u "
            "pre_pc=%04x post_pc=%04x pre_ifr=%04x post_ifr=%04x "
            "imr=%04x pre_st1=%04x post_st1=%04x "
            "pre_idle=%u post_idle=%u serviced=%u  "
            "before_ifr_known=%04x after_ifr_known=%04x",
            (unsigned long long)t->edge.host,
            (unsigned long long)t->edge.now.dsp_steps,
            (unsigned long long)t->edge.now.mono_cycles,
            (unsigned long long)t->edge.events, t->int0_mode, t->int0_desc,
            (unsigned)t->int0_xcch, t->int0_before.pc, after.pc, t->int0_before.ifr,
            after.ifr, after.imr, t->int0_before.st1, after.st1,
            (unsigned)t->int0_before.idle, (unsigned)after.idle,
            (unsigned)((after.ifr & 0x0001u) == 0),
            t->int0_before.ifr_known, after.ifr_known);
    hwtrace_rf_state(&t->rf_before);
    fprintf(stderr, "\n");
}

void dsp54_frame_trace_end(const Dsp54FrameTrace *t, uint64_t sync_generation,
                           uint64_t p0f_generation)
{
    if (t->int0)
        trace_int0(t);
    if (!t->ledger)
        return;
    Dsp54Status after;
    dsp54_diag_status(t->edge.dsp, &after);
    uint16_t mode, desc;
    bool irq_xcch = read_channel(t->edge.dsp, &mode, &desc);
    unsigned irq_n = ++irq_rows[irq_xcch];
    fprintf(stderr,
            "[dsp54] CTSIIRQ family=%s #%u host=%llu events=%llu "
            "deadline=%llu ft_qs=%u mode=%04x desc=%04x "
            "pre_pc=%04x post_pc=%04x pre_ifr=%04x "
            "post_ifr=%04x imr=%04x pre_st1=%04x post_st1=%04x "
            "pre_idle=%u post_idle=%u serviced=%u "
            "local=%04x/%04x/%04x/%04x p0d=%04x p10=%04x "
            "epoch_gen=%llu p0f_gen=%llu air=%u/%u/%c "
            "ctsi_irq_before_ifr_known=%04x ctsi_irq_after_ifr_known=%04x\n",
            irq_xcch ? "xcch" : "other", irq_n,
            (unsigned long long)t->edge.host,
            (unsigned long long)t->edge.events,
            (unsigned long long)t->edge.deadline,
            t->edge.period_qs,
            dsp54_diag_data_peek(t->edge.dsp, 0x00acu),
            dsp54_diag_data_peek(t->edge.dsp, 0x194cu),
            t->ledger_before.pc, after.pc,
            t->ledger_before.ifr, after.ifr,
            t->ledger_before.imr, t->ledger_before.st1,
            after.st1,
            (unsigned)t->ledger_before.idle,
            (unsigned)after.idle,
            (unsigned)((after.ifr & 0x0001u) == 0),
            dsp54_diag_data_peek(t->edge.dsp, 0x0913u),
            dsp54_diag_data_peek(t->edge.dsp, 0x0914u),
            dsp54_diag_data_peek(t->edge.dsp, 0x0915u),
            dsp54_diag_data_peek(t->edge.dsp, 0x0916u),
            ctsi_fine_sample(t->edge.now), ctsi_port10_return_value(t->edge.now),
            (unsigned long long)sync_generation,
            (unsigned long long)p0f_generation,
            t->air.frame, t->air.pos,
            t->air.burst ? t->air.burst : '-',
            t->ledger_before.ifr_known, after.ifr_known);
}
#endif
