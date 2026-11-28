/* Pure printf formatting for bounded DSP-port diagnostics.
 *
 * Formatting-only split of dsp54_bridge_ports.c: every trace gate, quota,
 * permission check and hardware query stays at the call site.  The helpers
 * below take snapshots by value (or const struct pointer) and emit one
 * stderr line each; they never read bridge globals, never consult env, and
 * never mutate quota counters.  Mirrors dsp54_capture_trace_format.h.
 */
#ifndef DSP54_PORTS_TRACE_H
#define DSP54_PORTS_TRACE_H

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "../../gsm/bts/gsm_bts_rx_assignment.h"
#include "../../gsm/radio/radio.h"
#include "../../gsm/radio/radio_contract.h"
#include "../../hw/cobba/cobba.h"

/* Trace-string construction for the RF setup observers: the config-epoch
 * numeral when the host observation contract is available, else the
 * "unavailable" marker.  Callers own the 16-byte buffer. */
static inline void dsp54_ports_trace_rf_config(char cfg[16], int available,
                                               unsigned epoch)
{
    if (available)
        (void)snprintf(cfg, 16u, "%u", epoch);
    else
        memcpy(cfg, "unavailable", sizeof "unavailable");
}

static inline void dsp54_ports_trace_life(
    unsigned n, const char *event, const char *reason,
    uint64_t host, uint64_t rtc, uint64_t dsp, uint16_t mode, uint16_t desc,
    const CobbaRfContractState *rf, const CobbaRfCaptureSetupState *cap,
    uint64_t block_next, uint64_t retained_next, unsigned rx)
{
    fprintf(stderr,
            "[dsp54] RF-CAP-LIFE #%u ev=%s why=%s host=%llu rtc=%llu dsp=%llu "
            "mode=%04x desc=%04x localqs=%llu fn=%u pos=%u/%c "
            "cap=e%u v%u a%u tok=%u/%u/%u/%u cur=%u/%u src=%llu/%u/%u/%c "
            "fifo=g%u n%u bts=emit:%llu master:%llu cfg:%u asg:%u/%u/%u "
            "deadline=%llu retained=%llu rx=%u\n",
            n, event, reason ? reason : "-",
            (unsigned long long)host,
            (unsigned long long)rtc,
            (unsigned long long)dsp,
            mode, desc,
            (unsigned long long)rf->detector_local_qs, rf->frame, rf->pos,
            rf->burst ? rf->burst : '-', cap->capture_epoch, cap->capture_valid,
            cap->capture_active, cap->token_valid, cap->token_config_epoch,
            cap->token_assignment_generation, cap->token_native_config_epoch,
            cap->capture_cursor, cap->capture_count,
            (unsigned long long)cap->source_qs, cap->source_fn, cap->source_pos,
            cap->source_burst ? cap->source_burst : '-', cap->fifo_block_generation,
            cap->fifo_count, (unsigned long long)rf->emitted_qs,
            (unsigned long long)rf->master_qs, rf->config_epoch,
            rf->assignment_generation, rf->assignment_config_epoch,
            rf->assignment_native_config_epoch,
            (unsigned long long)block_next,
            (unsigned long long)retained_next, rx);
}

/* Host-only consumed-source group; no receiver queries or emulated state. */
typedef struct Dsp54P27WindowTrace {
    CobbaRfSampleResult first;
    CobbaRfSampleResult last;
    uint64_t first_host;
    uint64_t last_host;
    uint64_t first_dsp;
    uint64_t last_dsp;
    uint64_t words;
} Dsp54P27WindowTrace;

typedef struct Dsp54P27CaptureTrace {
    uint64_t host;
    uint64_t dsp;
    const char *reason;
    unsigned activated;
    unsigned discarded;
    const CobbaRfCaptureSetupState *before;
    const CobbaRfCaptureSetupState *after;
} Dsp54P27CaptureTrace;

/* One sink for the two typed P27 observation records. Formatting has no
 * hardware access or quota policy; callers supply one of these value views. */
static inline void dsp54_ports_trace_p27_event(
    unsigned sequence, const Dsp54P27WindowTrace *window,
    const Dsp54P27CaptureTrace *capture)
{
    char line[1024];
    if (window) {
        const CobbaRfSampleResult *first = &window->first;
        const CobbaRfSampleResult *last = &window->last;
        (void)snprintf(line, sizeof line,
                "[dsp54] P27WINDOW #%u scope=observed group_end=transition "
                "words=%llu host=%llu..%llu dsp=%llu..%llu "
                "source=%u flags=%04x..%04x capture=%u cap_epoch=%u "
                "cap_index=%u..%u source_arfcn=%04x "
                "src_fn=%u..%u src_pos=%u..%u burst=%c..%c lane=%c..%c "
                "src_qs=%llu..%llu block=%u..%u\n",
                sequence, (unsigned long long)window->words,
                (unsigned long long)window->first_host,
                (unsigned long long)window->last_host,
                (unsigned long long)window->first_dsp,
                (unsigned long long)window->last_dsp,
                (unsigned)first->source, (unsigned)first->status,
                (unsigned)last->status,
                (first->status & COBBA_RF_SAMPLE_STATUS_CAPTURE) != 0u,
                first->capture_epoch, first->capture_index, last->capture_index,
                first->source_arfcn, first->source_fn, last->source_fn,
                first->source_pos, last->source_pos,
                first->burst ? first->burst : '-', last->burst ? last->burst : '-',
                first->lane ? first->lane : '-', last->lane ? last->lane : '-',
                (unsigned long long)first->source_qs,
                (unsigned long long)last->source_qs,
                first->source_block, last->source_block);
    } else {
        uint64_t host = capture->host;
        uint64_t dsp = capture->dsp;
        const char *reason = capture->reason;
        unsigned activated = capture->activated;
        unsigned discarded = capture->discarded;
        const CobbaRfCaptureSetupState *before = capture->before;
        const CobbaRfCaptureSetupState *after = capture->after;
        (void)snprintf(line, sizeof line,
                "[dsp54] RF-CAPTURE-OBS P27 host=%llu dsp=%llu reason=%s "
                "act=%u discard=%u pre=e%u g%u/%u tok=%u/%u/%u/%u v%u a%u p%u c%u/%u "
                "post=e%u g%u/%u tok=%u/%u/%u/%u v%u a%u p%u c%u/%u\n",
                (unsigned long long)host,
                (unsigned long long)dsp, reason,
                activated, discarded, before->capture_epoch,
                before->capture_block_generation, before->fifo_block_generation,
                before->token_valid, before->token_config_epoch,
                before->token_assignment_generation,
                before->token_native_config_epoch, before->capture_valid,
                before->capture_active, before->setup_pending,
                before->capture_cursor, before->capture_count,
                after->capture_epoch, after->capture_block_generation,
                after->fifo_block_generation, after->token_valid,
                after->token_config_epoch, after->token_assignment_generation,
                after->token_native_config_epoch, after->capture_valid,
                after->capture_active, after->setup_pending,
                after->capture_cursor, after->capture_count);
    }
    fprintf(stderr, "%s", line);
}

static inline void dsp54_ports_trace_p27_window(
    unsigned sequence, const Dsp54P27WindowTrace *window)
{
    dsp54_ports_trace_p27_event(sequence, window, NULL);
}

static inline void dsp54_ports_trace_p27(
    uint64_t host, uint64_t dsp, const char *reason,
    unsigned activated, unsigned discarded,
    const CobbaRfCaptureSetupState *before,
    const CobbaRfCaptureSetupState *after)
{
    const Dsp54P27CaptureTrace capture = {
        host, dsp, reason, activated, discarded, before, after
    };
    dsp54_ports_trace_p27_event(0u, NULL, &capture);
}

static inline void dsp54_ports_trace_p03_handoff(
    uint64_t host, uint64_t dsp,
    unsigned pipeline,
    unsigned eligible, unsigned armed, const char *reason,
    const CobbaRfCaptureSetupState *cap, const GsmBtsRxAssignment *asg,
    uint32_t native_generation, unsigned native_valid,
    unsigned native_channel_type,
    unsigned asg_locked, unsigned asg_frozen, unsigned synth_arfcn,
    unsigned bts_frozen, int bts_on, int bts_lock,
    unsigned bts_gen, unsigned bts_ep)
{
    fprintf(stderr,
            "[dsp54] RF-CAPTURE-P03-HANDOFF host=%llu dsp=%llu "
            "pipeline=%u eligible=%u armed=%u reason=%s "
            "cap=e%u g%u/%u tok=%u/%u/%u/%u v%u a%u p%u c%u/%u "
            "carry=%u src=%u/%u prev=%u/e%u/%u/%u "
            "phase=%u/%u prevphase=%u/%u block=%u/%u/%u "
            "asg=%u/%u/%u/%u/%u/%u synth=%u btsfrozen=%u "
            "btson=%d btslock=%d btsgen=%u btsep=%u native=%u/%u/%u\n",
            (unsigned long long)host,
            (unsigned long long)dsp,
            pipeline, eligible, armed, reason ? reason : "none",
            cap->capture_epoch, cap->capture_block_generation,
            cap->fifo_block_generation, cap->token_valid,
            cap->token_config_epoch, cap->token_assignment_generation,
            cap->token_native_config_epoch, cap->capture_valid,
            cap->capture_active, cap->setup_pending, cap->capture_cursor,
            cap->capture_count, cap->assigned_slot_carried,
            cap->source_fn, cap->source_pos, cap->previous_valid,
            cap->previous_epoch, cap->previous_source_fn,
            cap->previous_source_pos, cap->local_phase_valid,
            cap->local_mod51, cap->previous_phase_valid,
            cap->previous_mod51, cap->block_phase_active,
            cap->block_phase_index, cap->block_phase_use_current,
            asg->generation,
            asg->config_epoch, asg->native_config_epoch,
            asg->valid ? 1u : 0u, asg_locked, asg_frozen,
            synth_arfcn, bts_frozen, bts_on, bts_lock,
            bts_gen, bts_ep, native_generation,
            native_valid, native_channel_type);
}

static inline void dsp54_ports_trace_portledger(
    char dir, unsigned pa, unsigned val,
    uint64_t host, uint64_t rtc, uint64_t dsp, int have_timers,
    uint64_t slot_deadline, uint64_t frame_next, unsigned last_mode,
    unsigned free_valid, uint64_t free_next, unsigned free_generation,
    const char *pc, const char *pc_source)
{
    char timers[160];

    if (have_timers) {
        (void)snprintf(timers, sizeof timers,
                       "timers=slot:%llu,frame:%llu,mode:%u,free:%u,next:%llu,gen:%u",
                       (unsigned long long)slot_deadline,
                       (unsigned long long)frame_next, last_mode, free_valid,
                       (unsigned long long)free_next, free_generation);
    } else {
        (void)snprintf(timers, sizeof timers, "timers=unavailable");
    }
    fprintf(stderr,
            "[dsp54] PORTLEDGER dir=%c pa=%02x val=%04x "
            "host=%llu rtc=%llu dsp=%llu %s pc=%s pc_source=%s\n",
            dir, pa, val,
            (unsigned long long)host,
            (unsigned long long)rtc,
            (unsigned long long)dsp,
            timers,
            pc ? pc : "unavailable", pc_source ? pc_source : "unavailable");
}

static inline void dsp54_ports_trace_p29(
    unsigned seq, char dir, unsigned pa, unsigned val,
    uint64_t host, uint64_t rtc, uint64_t dsp, unsigned p03, unsigned p04,
    unsigned counter_count, unsigned counter_period,
    unsigned counter_shadow_valid, unsigned counter_shadow_period,
    unsigned counter_shadow_edges, unsigned p0e_last,
    uint64_t frame_tick_next, uint64_t block_next, uint64_t slot_deadline,
    unsigned free_valid, uint64_t free_next, unsigned free_generation,
    unsigned bc_active_value, unsigned bc_active_phasebank,
    unsigned bc_selected, unsigned bc_hold, unsigned fcch_stage,
    unsigned fcch_p29_stage, unsigned capture_p29_stage,
    const CobbaRfCaptureSetupState *cap)
{
    fprintf(stderr,
            "[dsp54] P29TRACE #%u dir=%c pa=%02x val=%04x host=%llu "
            "rtc=%llu dsp=%llu p03=%04x p04=%04x "
            "counter=%u/%u shadow=%u/%u/%u p0e=%04x "
            "deadline=frame:%llu block:%llu p0f:%llu free:%u/%llu/%u "
            "bank=p0f:%04x/%u sel:%u hold:%u "
            "stage=fcch:%u/%u capture:%u "
            "fifo=%u/g%u cap=e%u/v%u/a%u/setup%u/cur%u/%u\n",
            seq, dir, pa, val,
            (unsigned long long)host,
            (unsigned long long)rtc,
            (unsigned long long)dsp,
            p03, p04,
            counter_count, counter_period,
            counter_shadow_valid,
            counter_shadow_period,
            counter_shadow_edges,
            p0e_last,
            (unsigned long long)frame_tick_next,
            (unsigned long long)block_next,
            (unsigned long long)slot_deadline,
            free_valid,
            (unsigned long long)free_next,
            free_generation,
            bc_active_value,
            bc_active_phasebank,
            bc_selected,
            bc_hold,
            fcch_stage,
            fcch_p29_stage,
            capture_p29_stage,
            cap->fifo_count, cap->fifo_block_generation,
            cap->capture_epoch, cap->capture_valid, cap->capture_active,
            cap->setup_pending, cap->capture_cursor, cap->capture_count);
}

static inline void dsp54_ports_trace_port040b(
    unsigned seq, const char *kind,
    uint64_t rtc, uint64_t host, uint64_t dsp,
    unsigned pc, unsigned pa, unsigned val, unsigned repeat, unsigned rx,
    unsigned mode, unsigned desc, unsigned idx, unsigned limit, unsigned state,
    unsigned local_fn, unsigned local_slot, unsigned local_phase,
    unsigned p0e, unsigned p0f, uint64_t p0f_generation,
    uint64_t slot_deadline, unsigned slot_qs,
    unsigned raw_p10, unsigned returned_p10, unsigned frame_len,
    const CobbaRfContractState *rf, unsigned ifr, unsigned ifr_known, unsigned imr)
{
    fprintf(stderr,
            "[dsp54] PORT040B-CLUSTER #%u kind=%s rtc=%llu host=%llu dsp=%llu "
            "pc=%04x pa=%02x val=%04x post_rpt=%u rx=%u "
            "mode=%04x desc=%04x idx=%04x/%04x state=%04x "
            "local=fn:%04x/t3:%u/slot:%04x/phase:%04x "
            "p0e=%04x p0f=%04x/gen:%llu/deadline:%llu/qs:%u "
            "p10=raw:%04x/returned:%04x frame_len:%04x "
            "air=fn:%u/t3:%u/pos:%u/%c lock:%u master_qs:%llu emit_qs:%llu "
            "ifr=%04x ifr_known=%04x imr=%04x\n",
            seq, kind,
            (unsigned long long)rtc,
            (unsigned long long)host,
            (unsigned long long)dsp,
            pc, pa, val, repeat, rx,
            mode, desc, idx, limit, state,
            local_fn, local_fn % 51u, local_slot, local_phase,
            p0e, p0f,
            (unsigned long long)p0f_generation,
            (unsigned long long)slot_deadline,
            slot_qs,
            raw_p10, returned_p10, frame_len,
            rf->frame, rf->frame % 51u, rf->pos, rf->burst ? rf->burst : '-',
            rf->bts_locked,
            (unsigned long long)rf->master_qs,
            (unsigned long long)rf->emitted_qs,
            ifr, ifr_known, imr);
}

static inline void dsp54_ports_trace_ctsi_p29_sweep(
    unsigned edge, uint64_t host, uint64_t dsp,
    unsigned p03, unsigned p04)
{
    fprintf(stderr,
            "[dsp54] CTSI-P29-SWEEP terminal edge=p29-%04x "
            "host=%llu dsp=%llu p03=%04x p04=%04x\n",
            edge, (unsigned long long)host,
            (unsigned long long)dsp, p03, p04);
}

static inline void dsp54_ports_trace_setup32_arm(
    uint64_t host, uint64_t dsp, uint64_t rtc, unsigned stage)
{
    fprintf(stderr,
            "[dsp54] RF-CAPTURE-SETUP32 ARM "
            "edge=p29-terminal host=%llu dsp=%llu rtc=%llu "
            "stage=%u\n",
            (unsigned long long)host,
            (unsigned long long)dsp,
            (unsigned long long)rtc,
            stage);
}

#endif /* DSP54_PORTS_TRACE_H */
