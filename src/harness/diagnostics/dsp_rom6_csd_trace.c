/* Exact formatter for the ROM6 CSD diagnostic observer. */

#include "dsp/host/dsp_rom6_csd_trace.h"

#include <stdio.h>

static const char *bearer_name(DspRom6CsdTraceBearer bearer)
{
    switch (bearer) {
        case DSP_ROM6_CSD_TRACE_BEARER_SPEECH: return "speech";
        case DSP_ROM6_CSD_TRACE_BEARER_UDI: return "UDI/CSD-data";
        case DSP_ROM6_CSD_TRACE_BEARER_AUDIO31: return "3.1kHz-audio";
        case DSP_ROM6_CSD_TRACE_BEARER_FAX_G3: return "fax-G3";
        case DSP_ROM6_CSD_TRACE_BEARER_OTHER: return "other";
    }
    return "other";
}

void dsp_rom6_csd_trace_emit(const DspRom6CsdTraceEvent *event)
{
    if (!event)
        return;

    switch (event->kind) {
        case DSP_ROM6_CSD_TRACE_RLP_D2M:
            fprintf(stderr,
                    "[rom6] CSD: d2m RLP frame hdr=0x%04X vs=%u vr=%u est=%u\n",
                    (unsigned)event->rlp_header,
                    (unsigned)event->rlp_vs,
                    (unsigned)event->rlp_vr,
                    (unsigned)event->rlp_established);
            break;
        case DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMMAND:
            fprintf(stderr,
                    "[rom6] CSD: ASSIGNMENT COMMAND -> TCH/F TN%u ARFCN %u TSC %u mode=0x%02X (data 12.0k)\n",
                    (unsigned)event->timeslot,
                    (unsigned)event->arfcn,
                    (unsigned)event->tsc,
                    (unsigned)event->mode);
            break;
        case DSP_ROM6_CSD_TRACE_ASSIGNMENT_COMPLETE:
            fprintf(stderr,
                    "[rom6] CSD: ASSIGNMENT COMPLETE (cause 0x%02X) — MS established on TCH @step=%llu\n",
                    (unsigned)event->cause,
                    (unsigned long long)event->dsp_steps);
            break;
        case DSP_ROM6_CSD_TRACE_ASSIGNMENT_DONE:
            fprintf(stderr,
                    "[rom6] CSD: assignment done -> CONNECT on the traffic channel\n");
            break;
        case DSP_ROM6_CSD_TRACE_ASSIGNMENT_FAILURE:
            fprintf(stderr,
                    "[rom6] CSD: ASSIGNMENT FAILURE (cause 0x%02X) — MS stayed on the old channel\n",
                    (unsigned)event->cause);
            break;
        case DSP_ROM6_CSD_TRACE_CIPHER_COMPLETE:
            fprintf(stderr,
                    "[rom6] Ciphering-Mode-Complete -> MM connection active\n");
            break;
        case DSP_ROM6_CSD_TRACE_DUPLICATE_SETUP:
            fprintf(stderr,
                    "[rom6] CSD: duplicate SETUP on TI 0x%02X (call already in state %u)"
                    " — ignored, no handshake replay\n",
                    (unsigned)event->ti,
                    (unsigned)event->call_state);
            break;
        case DSP_ROM6_CSD_TRACE_CALL_PROCEEDING:
            fprintf(stderr,
                    "[rom6] CSD: CALL PROCEEDING confirms bearer (%u octets)\n",
                    (unsigned)event->bcap_len);
            break;
        case DSP_ROM6_CSD_TRACE_MO_SETUP:
            fprintf(stderr,
                    "[rom6] MO %s SETUP to %s bearer=%s (%s) -> PROCEEDING/ALERTING/CONNECT\n",
                    event->bearer == DSP_ROM6_CSD_TRACE_BEARER_UDI ? "DATA(CSD)" : "CALL",
                    event->remote_number,
                    bearer_name(event->bearer),
                    event->transfer_mode ? "packet" : "circuit");
            break;
        case DSP_ROM6_CSD_TRACE_MT_CONFIRMED:
            fprintf(stderr, "[rom6] MT CALL CONFIRMED received\n");
            break;
        case DSP_ROM6_CSD_TRACE_MT_ALERTING:
            fprintf(stderr, "[rom6] MT CALL ALERTING received\n");
            break;
        case DSP_ROM6_CSD_TRACE_MT_ANSWERED:
            fprintf(stderr,
                    "[rom6] MT CALL answered -> CONNECT ACKNOWLEDGE\n");
            break;
        case DSP_ROM6_CSD_TRACE_CALL_CONNECTED:
            fprintf(stderr, "[rom6] CALL connected @step=%llu\n",
                    (unsigned long long)event->dsp_steps);
            break;
        case DSP_ROM6_CSD_TRACE_DATA_ARMED:
            fprintf(stderr,
                    "[rom6] CSD: data path armed on logch=0x%02X — d2m 0x9C every %u frames\n",
                    (unsigned)event->logch,
                    (unsigned)event->frames);
            break;
        case DSP_ROM6_CSD_TRACE_CALL_DISCONNECT:
            fprintf(stderr, "[rom6] CALL DISCONNECT -> RELEASE\n");
            break;
        case DSP_ROM6_CSD_TRACE_CALL_RELEASE_COMPLETE:
            fprintf(stderr,
                    "[rom6] CALL RELEASE COMPLETE -> channel release\n");
            break;
        case DSP_ROM6_CSD_TRACE_MO_SMS:
            fprintf(stderr, "[rom6] MO SMS to %s text=\"%s\" -> CP/RP ACK\n",
                    event->remote_number, event->sms_text);
            break;
    }
}
