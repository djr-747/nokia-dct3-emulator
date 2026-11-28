#include "dsp/hle/rom6_csd_trace.h"

#include "dsp/hle/rom6.h"
#include "dsp/host/dsp_rom6_csd_trace.h"

#include <string.h>

static void copy_string(char *dst, size_t size, const char *src)
{
    if (!size)
        return;
    memcpy(dst, src, size);
    dst[size - 1u] = '\0';
}

static DspRom6CsdTraceBearer bearer_value(uint8_t bearer)
{
    switch (bearer) {
        case ROM6_BEARER_SPEECH: return DSP_ROM6_CSD_TRACE_BEARER_SPEECH;
        case ROM6_BEARER_UDI: return DSP_ROM6_CSD_TRACE_BEARER_UDI;
        case ROM6_BEARER_AUDIO31: return DSP_ROM6_CSD_TRACE_BEARER_AUDIO31;
        case ROM6_BEARER_FAX_G3: return DSP_ROM6_CSD_TRACE_BEARER_FAX_G3;
        default: return DSP_ROM6_CSD_TRACE_BEARER_OTHER;
    }
}

static void emit_kind(DspRom6CsdTraceKind kind)
{
    DspRom6CsdTraceEvent event = { .kind = kind };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_rlp_d2m(uint16_t header, uint8_t vs, uint8_t vr,
                            uint8_t established)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_RLP_D2M,
        .rlp_header = header,
        .rlp_vs = vs,
        .rlp_vr = vr,
        .rlp_established = established,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_assignment_command(uint8_t timeslot, uint16_t arfcn,
                                       uint8_t tsc, uint8_t mode)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMMAND,
        .timeslot = timeslot,
        .arfcn = arfcn,
        .tsc = tsc,
        .mode = mode,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_assignment_complete(uint8_t cause, uint64_t dsp_steps)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMPLETE,
        .cause = cause,
        .dsp_steps = dsp_steps,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_assignment_done(void)
{
    emit_kind(DSP_ROM6_CSD_TRACE_ASSIGNMENT_DONE);
}

void rom6_csd_trace_assignment_failure(uint8_t cause)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_ASSIGNMENT_FAILURE,
        .cause = cause,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_cipher_complete(void)
{
    emit_kind(DSP_ROM6_CSD_TRACE_CIPHER_COMPLETE);
}

void rom6_csd_trace_duplicate_setup(uint8_t ti, uint8_t call_state)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_DUPLICATE_SETUP,
        .ti = ti,
        .call_state = call_state,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_cc_proceeding(uint8_t bcap_len)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_CALL_PROCEEDING,
        .bcap_len = bcap_len,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_mo_setup(const char *remote_number, uint8_t bearer,
                             uint8_t transfer_mode)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_MO_SETUP,
        .bearer = bearer_value(bearer),
        .transfer_mode = transfer_mode,
    };
    copy_string(event.remote_number, sizeof event.remote_number, remote_number);
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_mt_confirmed(void)
{
    emit_kind(DSP_ROM6_CSD_TRACE_MT_CONFIRMED);
}

void rom6_csd_trace_mt_alerting(void)
{
    emit_kind(DSP_ROM6_CSD_TRACE_MT_ALERTING);
}

void rom6_csd_trace_mt_answered(void)
{
    emit_kind(DSP_ROM6_CSD_TRACE_MT_ANSWERED);
}

void rom6_csd_trace_cc_connected(uint64_t dsp_steps)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_CALL_CONNECTED,
        .dsp_steps = dsp_steps,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_data_armed(uint8_t logch, uint8_t frames)
{
    DspRom6CsdTraceEvent event = {
        .kind = DSP_ROM6_CSD_TRACE_DATA_ARMED,
        .logch = logch,
        .frames = frames,
    };
    dsp_rom6_csd_trace_emit(&event);
}

void rom6_csd_trace_cc_disconnect(void)
{
    emit_kind(DSP_ROM6_CSD_TRACE_CALL_DISCONNECT);
}

void rom6_csd_trace_cc_release_complete(void)
{
    emit_kind(DSP_ROM6_CSD_TRACE_CALL_RELEASE_COMPLETE);
}

void rom6_csd_trace_text_submit(const char *remote_number, const char *sms_text)
{
    DspRom6CsdTraceEvent event = { .kind = DSP_ROM6_CSD_TRACE_MO_SMS };
    copy_string(event.remote_number, sizeof event.remote_number, remote_number);
    copy_string(event.sms_text, sizeof event.sms_text, sms_text);
    dsp_rom6_csd_trace_emit(&event);
}
