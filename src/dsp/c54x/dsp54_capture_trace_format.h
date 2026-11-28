/* Pure printf formatting for bounded RF capture diagnostics. */
#ifndef DSP54_CAPTURE_TRACE_FORMAT_H
#define DSP54_CAPTURE_TRACE_FORMAT_H

#include <stdint.h>
#include <stdio.h>

#include "../../hw/cobba/cobba.h"
#include "../../gsm/bts/gsm_bts_rx_assignment.h"
#include "../../gsm/radio/radio.h"

static inline void dsp54_trace_capture_p04(
    uint64_t host, uint64_t dsp,
    const CobbaRfCaptureSetupState *before,
    const CobbaRfCaptureSetupState *after, const char *rf_config,
    const GsmBtsRxAssignment *assignment,
    uint32_t native_generation, unsigned native_valid,
    unsigned native_channel_type, unsigned synth_arfcn, unsigned readout,
    uint64_t air_qs, uint32_t phase_qs, uint32_t lock_fn,
    uint64_t lock_read, unsigned src0_valid, uint32_t src0_fn,
    uint64_t src0_qs)
{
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
            rf_config, assignment->generation, assignment->config_epoch,
            assignment->native_config_epoch, assignment->valid ? 1u : 0u,
            (unsigned)assignment->arfcn, native_generation, native_valid,
            native_channel_type, synth_arfcn, readout,
            (unsigned long long)air_qs, phase_qs, lock_fn,
            (unsigned long long)lock_read, src0_valid, src0_fn,
            (unsigned long long)src0_qs,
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
    unsigned terminal, unsigned old_stage, unsigned readout,
    const char *reason, const CobbaRfCaptureSetupState *cap,
    const char *rf_config, const GsmBtsRxAssignment *assignment,
    uint32_t native_generation, unsigned native_valid,
    unsigned native_channel_type, unsigned synth_arfcn, uint64_t air_qs,
    uint32_t phase_qs, uint32_t lock_fn, uint64_t lock_read,
    unsigned src0_valid, uint32_t src0_fn, uint64_t src0_qs)
{
    fprintf(stderr,
            "[dsp54] RF-CAPTURE-OBS P29 value=%04x host=%llu dsp=%llu "
            "terminal=%u stage=%u readout=%u reason=%s "
            "cap=e%u g%u/%u tok=%u/%u/%u/%u/%u v%u a%u p%u c%u/%u "
            "cfg=%s asg=%u/%u/%u/%u/%u native=%u/%u/%u synth=%u "
            "air=%llu phase=%u lock=%u/%llu src0=%u/%u/%llu "
            "slot=%u/%u/%u/%u/%u loc=%u/%u prevloc=%u/%u "
            "bank=%u/%u/%u prevbank=%u/%u carry=%u\n",
            value, (unsigned long long)host, (unsigned long long)dsp,
            terminal, old_stage, readout, reason,
            cap->capture_epoch, cap->capture_block_generation,
            cap->fifo_block_generation, cap->token_valid,
            cap->token_config_epoch, cap->token_assignment_generation,
            cap->token_native_config_epoch, (unsigned)cap->token_arfcn,
            cap->capture_valid, cap->capture_active, cap->setup_pending,
            cap->capture_cursor, cap->capture_count, rf_config,
            assignment->generation, assignment->config_epoch,
            assignment->native_config_epoch, assignment->valid ? 1u : 0u,
            (unsigned)assignment->arfcn, native_generation, native_valid,
            native_channel_type, synth_arfcn, (unsigned long long)air_qs,
            phase_qs, lock_fn, (unsigned long long)lock_read, src0_valid,
            src0_fn, (unsigned long long)src0_qs,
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
    uint16_t value, unsigned have_source, unsigned from_capture,
    uint32_t capture_epoch, uint32_t capture_index, uint64_t source_qs,
    uint32_t source_fn, uint32_t source_pos, char source_burst,
    char source_lane, uint32_t source_block, uint16_t p03, uint16_t p04,
    unsigned empty, unsigned fifo, unsigned rx, uint16_t arfcn,
    CobbaRfSampleReason reason, uint16_t source_arfcn,
    enum CobbaRfSampleSource source, uint32_t diagnostic_provider,
    uint32_t diagnostic_window, uint64_t diagnostic_offset)
{
    fprintf(stderr,
            "[dsp54] P27SOURCE #%u host=%llu dsp=%llu "
            "value=%04x have=%u capture=%u cap_epoch=%u cap_index=%u "
            "src_qs=%llu src_fn=%u src_pos=%u burst=%c lane=%c block=%u "
            "p03=%04x p04=%04x empty=%u fifo=%u rx=%u "
            "read_arfcn=%04x reason=%s(%u) source_arfcn=%04x "
            "source=%s provider=%u window=%u window_offset=%llu\n",
            sequence, (unsigned long long)host, (unsigned long long)dsp,
            value, have_source, from_capture, capture_epoch, capture_index,
            (unsigned long long)source_qs, source_fn, source_pos,
            source_burst, source_lane, source_block, p03, p04, empty, fifo,
            rx, (unsigned)arfcn,
            reason == COBBA_RF_SAMPLE_REASON_FIFO ? "fifo" :
            reason == COBBA_RF_SAMPLE_REASON_RX_CLOSED ? "rx-closed" :
            reason == COBBA_RF_SAMPLE_REASON_FIFO_UNDERRUN ? "fifo-underrun" :
            reason == COBBA_RF_SAMPLE_REASON_PRECLOCK_DIRECT
                ? "preclock-direct" : "unknown",
            (unsigned)reason, (unsigned)source_arfcn,
            source == COBBA_RF_SAMPLE_SOURCE_DIAGNOSTIC ? "diagnostic-UNFAITHFULL" :
            source == COBBA_RF_SAMPLE_SOURCE_FIFO ? "fifo" :
            source == COBBA_RF_SAMPLE_SOURCE_CAPTURE ? "capture" :
            source == COBBA_RF_SAMPLE_SOURCE_DIRECT ? "direct" : "unknown",
            diagnostic_provider, diagnostic_window,
            (unsigned long long)diagnostic_offset);
}

#endif /* DSP54_CAPTURE_TRACE_FORMAT_H */
