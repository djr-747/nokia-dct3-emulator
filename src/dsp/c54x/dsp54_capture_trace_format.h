/* Pure printf formatting for bounded RF capture diagnostics. */
#ifndef DSP54_CAPTURE_TRACE_FORMAT_H
#define DSP54_CAPTURE_TRACE_FORMAT_H

#include <stdint.h>
#include <stdio.h>

#include "../../hw/cobba/cobba.h"
#include "../../gsm/bts/gsm_bts_rx_assignment.h"
#include "../../gsm/radio/radio.h"

static inline void dsp54_trace_setup_discard(uint64_t host, uint64_t dsp, uint64_t rtc)
{
    fprintf(stderr, "[dsp54] RF-CAPTURE-SETUP32 DISCARD host=%llu "
            "dsp=%llu rtc=%llu effective_offset=64\n",
            (unsigned long long)host, (unsigned long long)dsp, (unsigned long long)rtc);
}

static inline void dsp54_trace_setup_latch(
    uint64_t host, uint64_t dsp, uint64_t rtc,
    const CobbaRfCaptureSetupState *before, const CobbaRfCaptureSetupState *after,
    CobbaRfLatchResult result)
{
    /* P04 only publishes the token. P29 owns the later readout arm. */
    fprintf(stderr, "[dsp54] RF-CAPTURE-SETUP32 P04 host=%llu dsp=%llu rtc=%llu "
            "pre=e%u g%u/%u ag%u v%u a%u p%u c%u/%u f%u "
            "post=e%u g%u/%u ag%u v%u a%u p%u c%u/%u f%u "
            "published=%u rearm=0 latch=%u\n",
            (unsigned long long)host, (unsigned long long)dsp, (unsigned long long)rtc,
            before->capture_epoch, before->capture_block_generation,
            before->fifo_block_generation, before->capture_setup_arm_generation,
            before->capture_valid, before->capture_active, before->setup_pending,
            before->capture_cursor, before->capture_count, before->fifo_count,
            after->capture_epoch, after->capture_block_generation,
            after->fifo_block_generation, after->capture_setup_arm_generation,
            after->capture_valid, after->capture_active, after->setup_pending,
            after->capture_cursor, after->capture_count, after->fifo_count,
            after->capture_epoch != before->capture_epoch ? 1u : 0u, (unsigned)result);
}

/* Both P04 and P29 report one observation of the selected receiver. */
typedef struct Dsp54CaptureTrace {
    GsmBtsRxAssignment assignment;
    CobbaRfNativeChannelState native;
    char config[16];
    unsigned synth_arfcn, readout;
    uint64_t air_qs, lock_read, src0_qs;
    uint32_t phase_qs, lock_fn, src0_fn;
    unsigned src0_valid;
} Dsp54CaptureTrace;

static inline void dsp54_trace_capture_p04(
    uint64_t host, uint64_t dsp,
    const CobbaRfCaptureSetupState *before,
    const CobbaRfCaptureSetupState *after, const Dsp54CaptureTrace *trace)
{
    const GsmBtsRxAssignment *assignment = &trace->assignment;
    fprintf(stderr,
            "[dsp54] RF-CAPTURE-OBS P04 host=%llu dsp=%llu "
            "pre=e%u g%u/%u tok=%u/%u/%u/%u/%u v%u a%u p%u c%u/%u "
            "post=e%u g%u/%u tok=%u/%u/%u/%u/%u v%u a%u p%u c%u/%u "
            "cfg=%s asg=%u/%u/%u/%u/%u native=%u/%u/%u synth=%u readout=%u "
            "air=%llu phase=%u lock=%u/%llu src0=%u/%u/%llu "
            "slot=%u/%u/%u/%u/%u loc=%u/%u prevloc=%u/%u "
            "bank=%u/%u/%u prevbank=%u/%u carry=%u\n",
            (unsigned long long)host, (unsigned long long)dsp,
            before->capture_epoch, before->capture_block_generation,
            before->fifo_block_generation, before->token_valid,
            before->token_config_epoch, before->token_assignment_generation,
            before->token_native_config_epoch, (unsigned)before->token_arfcn,
            before->capture_valid, before->capture_active,
            before->setup_pending, before->capture_cursor,
            before->capture_count,
            after->capture_epoch, after->capture_block_generation,
            after->fifo_block_generation, after->token_valid,
            after->token_config_epoch, after->token_assignment_generation,
            after->token_native_config_epoch, (unsigned)after->token_arfcn,
            after->capture_valid, after->capture_active,
            after->setup_pending, after->capture_cursor, after->capture_count,
            trace->config, assignment->generation, assignment->config_epoch,
            assignment->native_config_epoch, assignment->valid ? 1u : 0u,
            (unsigned)assignment->arfcn, trace->native.generation,
            trace->native.valid ? 1u : 0u,
            (unsigned)trace->native.channel_type, trace->synth_arfcn, trace->readout,
            (unsigned long long)trace->air_qs, trace->phase_qs, trace->lock_fn,
            (unsigned long long)trace->lock_read, trace->src0_valid, trace->src0_fn,
            (unsigned long long)trace->src0_qs,
            (unsigned)assignment->channel_type, (unsigned)assignment->tn,
            (unsigned)assignment->subslot, (unsigned)assignment->tsc,
            (unsigned)assignment->bsic, after->local_phase_valid,
            after->local_mod51, after->previous_phase_valid,
            after->previous_mod51, after->block_phase_use_current,
            after->block_phase_active, after->block_phase_index,
            after->previous_valid, after->previous_epoch,
            after->assigned_slot_carried);
}

static inline void dsp54_trace_capture_p29(
    uint16_t value, uint64_t host, uint64_t dsp,
    unsigned terminal, unsigned old_stage, const char *reason,
    const CobbaRfCaptureSetupState *cap, const Dsp54CaptureTrace *trace)
{
    const GsmBtsRxAssignment *assignment = &trace->assignment;
    fprintf(stderr,
            "[dsp54] RF-CAPTURE-OBS P29 value=%04x host=%llu dsp=%llu "
            "terminal=%u stage=%u readout=%u reason=%s "
            "cap=e%u g%u/%u tok=%u/%u/%u/%u/%u v%u a%u p%u c%u/%u "
            "cfg=%s asg=%u/%u/%u/%u/%u native=%u/%u/%u synth=%u "
            "air=%llu phase=%u lock=%u/%llu src0=%u/%u/%llu "
            "slot=%u/%u/%u/%u/%u loc=%u/%u prevloc=%u/%u "
            "bank=%u/%u/%u prevbank=%u/%u carry=%u\n",
            value, (unsigned long long)host, (unsigned long long)dsp,
            terminal, old_stage, trace->readout, reason,
            cap->capture_epoch, cap->capture_block_generation,
            cap->fifo_block_generation, cap->token_valid,
            cap->token_config_epoch, cap->token_assignment_generation,
            cap->token_native_config_epoch, (unsigned)cap->token_arfcn,
            cap->capture_valid, cap->capture_active, cap->setup_pending,
            cap->capture_cursor, cap->capture_count, trace->config,
            assignment->generation, assignment->config_epoch,
            assignment->native_config_epoch, assignment->valid ? 1u : 0u,
            (unsigned)assignment->arfcn, trace->native.generation,
            trace->native.valid ? 1u : 0u,
            (unsigned)trace->native.channel_type, trace->synth_arfcn, (unsigned long long)trace->air_qs,
            trace->phase_qs, trace->lock_fn, (unsigned long long)trace->lock_read, trace->src0_valid,
            trace->src0_fn, (unsigned long long)trace->src0_qs,
            (unsigned)assignment->channel_type, (unsigned)assignment->tn,
            (unsigned)assignment->subslot, (unsigned)assignment->tsc,
            (unsigned)assignment->bsic, cap->local_phase_valid,
            cap->local_mod51, cap->previous_phase_valid,
            cap->previous_mod51, cap->block_phase_use_current,
            cap->block_phase_active, cap->block_phase_index,
            cap->previous_valid, cap->previous_epoch,
            cap->assigned_slot_carried);
}

/* read_arfcn is read-time tune context, not FIFO producer channel attribution. */
static inline void dsp54_trace_p27_source(
    unsigned sequence, uint64_t host, uint64_t dsp,
    const CobbaRfSampleResult *sample, uint16_t p03, uint16_t p04, unsigned rx)
{
    /* The legacy coordinates describe FIFO words only. Direct samples
     * still carry their explicit source and reason. */
    unsigned fifo = (sample->status & COBBA_RF_SAMPLE_STATUS_FIFO) != 0u;
    unsigned have_source = fifo && (sample->status & COBBA_RF_SAMPLE_STATUS_PROVENANCE);
    unsigned from_capture = have_source && (sample->status & COBBA_RF_SAMPLE_STATUS_CAPTURE);
    unsigned empty = (sample->status &
        (COBBA_RF_SAMPLE_STATUS_RX_CLOSED | COBBA_RF_SAMPLE_STATUS_UNDERRUN)) != 0u;
    CobbaRfSampleReason reason = sample->reason;
    enum CobbaRfSampleSource source = sample->source;
    fprintf(stderr,
            "[dsp54] P27SOURCE #%u host=%llu dsp=%llu "
            "value=%04x have=%u capture=%u cap_epoch=%u cap_index=%u "
            "src_qs=%llu src_fn=%u src_pos=%u burst=%c lane=%c block=%u "
            "p03=%04x p04=%04x empty=%u fifo=%u rx=%u "
            "read_arfcn=%04x reason=%s(%u) source_arfcn=%04x "
            "source=%s provider=%u window=%u window_offset=%llu\n",
            sequence, (unsigned long long)host, (unsigned long long)dsp,
            sample->value, have_source, from_capture, sample->capture_epoch,
            sample->capture_index, have_source ? (unsigned long long)sample->source_qs : 0ull,
            have_source ? sample->source_fn : 0u, have_source ? sample->source_pos : 0u,
            have_source && sample->burst ? sample->burst : '-',
            have_source && sample->lane ? sample->lane : '-',
            have_source ? sample->source_block : 0u, p03, p04, empty, fifo,
            rx, (unsigned)sample->arfcn,
            reason == COBBA_RF_SAMPLE_REASON_FIFO ? "fifo" :
            reason == COBBA_RF_SAMPLE_REASON_RX_CLOSED ? "rx-closed" :
            reason == COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN ? "fifo-underrun" :
            reason == COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT
                ? "preclock-direct" : "unknown",
            (unsigned)reason, (unsigned)sample->source_arfcn,
            source == COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC ? "diagnostic-UNFAITHFULL" :
            source == COBBA_RF_SAMPLE_SOURCE_FIFO ? "fifo" :
            source == COBBA_RF_SAMPLE_SOURCE_CAPTURE ? "capture" :
            source == COBBA_RF_SAMPLE_SOURCE_DIRECT ? "direct" : "unknown",
            sample->diagnostic_provider, sample->diagnostic_window,
            (unsigned long long)sample->diagnostic_offset);
}

#endif /* DSP54_CAPTURE_TRACE_FORMAT_H */
