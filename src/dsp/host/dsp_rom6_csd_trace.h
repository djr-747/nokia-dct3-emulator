#ifndef DSP_HOST_ROM6_CSD_TRACE_H
#define DSP_HOST_ROM6_CSD_TRACE_H

#include <stdint.h>

/* Value-only records for the ROM6 CSD diagnostic observer.  The HLE owns
 * protocol state and event order; this port carries copied values to the
 * harness formatter without exposing Rom6Dsp or protocol storage. */
typedef enum DspRom6CsdTraceKind {
    DSP_ROM6_CSD_TRACE_RLP_D2M = 0,
    DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMMAND,
    DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMPLETE,
    DSP_ROM6_CSD_TRACE_ASSIGNMENT_DONE,
    DSP_ROM6_CSD_TRACE_ASSIGNMENT_FAILURE,
    DSP_ROM6_CSD_TRACE_CIPHER_COMPLETE,
    DSP_ROM6_CSD_TRACE_DUPLICATE_SETUP,
    DSP_ROM6_CSD_TRACE_CALL_PROCEEDING,
    DSP_ROM6_CSD_TRACE_MO_SETUP,
    DSP_ROM6_CSD_TRACE_MT_CONFIRMED,
    DSP_ROM6_CSD_TRACE_MT_ALERTING,
    DSP_ROM6_CSD_TRACE_MT_ANSWERED,
    DSP_ROM6_CSD_TRACE_CALL_CONNECTED,
    DSP_ROM6_CSD_TRACE_DATA_ARMED,
    DSP_ROM6_CSD_TRACE_CALL_DISCONNECT,
    DSP_ROM6_CSD_TRACE_CALL_RELEASE_COMPLETE,
    DSP_ROM6_CSD_TRACE_MO_SMS,
} DspRom6CsdTraceKind;

/* Semantic bearer values crossing the HLE/harness boundary.  The producer
 * explicitly maps ROM6_BEARER_* values into this contract; the formatter does
 * not depend on private ROM6 constants or their numeric layout. */
typedef enum DspRom6CsdTraceBearer {
    DSP_ROM6_CSD_TRACE_BEARER_SPEECH = 0,
    DSP_ROM6_CSD_TRACE_BEARER_UDI,
    DSP_ROM6_CSD_TRACE_BEARER_AUDIO31,
    DSP_ROM6_CSD_TRACE_BEARER_FAX_G3,
    DSP_ROM6_CSD_TRACE_BEARER_OTHER,
} DspRom6CsdTraceBearer;

typedef struct DspRom6CsdTraceEvent {
    DspRom6CsdTraceKind kind;
    uint64_t dsp_steps;

    uint16_t rlp_header;
    uint8_t rlp_vs;
    uint8_t rlp_vr;
    uint8_t rlp_established;

    uint8_t cause;
    uint8_t timeslot;
    uint16_t arfcn;
    uint8_t tsc;
    uint8_t mode;
    uint8_t ti;
    uint8_t call_state;
    uint8_t bcap_len;
    DspRom6CsdTraceBearer bearer;
    uint8_t transfer_mode;
    uint8_t logch;
    uint8_t frames;

    char remote_number[21];
    char sms_text[161];
} DspRom6CsdTraceEvent;

/* The producer calls this synchronously while ROM6_LOG is enabled. */
void dsp_rom6_csd_trace_emit(const DspRom6CsdTraceEvent *event);

#endif /* DSP_HOST_ROM6_CSD_TRACE_H */
