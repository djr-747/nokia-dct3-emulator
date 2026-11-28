#include "dsp/host/dsp54_rf_schedule_trace.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>

#define DSP54_RF_COUNTER_TRACE_DEFAULT_MAX 128u
#define DSP54_RF_COUNTER_TRACE_ERROR_MAX 32u

/* Counter rows are a separate, bounded channel.  The bridge may keep a
 * per-instance quota as well; this process-side cap prevents a malformed or
 * repeated producer from turning an opt-in diagnostic into an unbounded log. */
static int g_counter_trace_configured;
static int g_counter_trace_enabled;
static unsigned g_counter_trace_quota = DSP54_RF_COUNTER_TRACE_DEFAULT_MAX;
static uint64_t g_counter_trace_after;
static uint64_t g_counter_trace_sequence;
static uint64_t g_counter_trace_emitted;
static uint64_t g_counter_trace_dropped;
static unsigned g_counter_trace_errors;

static int parse_u64(const char *text, uint64_t *out);

static void counter_trace_configure_once(void)
{
    const char *enabled;
    const char *after;
    const char *max;
    uint64_t value;

    if (g_counter_trace_configured)
        return;
    g_counter_trace_configured = 1;
    enabled = getenv("DSP54_CTSI_PORT0FTRACE");
    after = getenv("DSP54_CTSI_PORT0FTRACE_AFTER");
    max = getenv("DSP54_CTSI_PORT0FTRACE_MAX");
    g_counter_trace_enabled = parse_u64(enabled, &value) && value != 0u;
    if (after && *after && !parse_u64(after, &g_counter_trace_after))
        g_counter_trace_enabled = 0;
    if (max && *max) {
        if (!parse_u64(max, &value)) {
            g_counter_trace_enabled = 0;
        } else if (value > DSP54_RF_COUNTER_TRACE_DEFAULT_MAX) {
            g_counter_trace_quota = DSP54_RF_COUNTER_TRACE_DEFAULT_MAX;
        } else {
            g_counter_trace_quota = (unsigned)value;
        }
    }
}

int dsp54_diag_rf_counter_trace_window_open(uint64_t dsp_steps)
{
    counter_trace_configure_once();
    return g_counter_trace_enabled && dsp_steps >= g_counter_trace_after;
}

static int parse_u64(const char *text, uint64_t *out)
{
    char *end;
    unsigned long long value;

    if (!text || !*text || !out || *text == '-' || *text == '+' ||
        *text == ' ' || (*text >= '\t' && *text <= '\r'))
        return 0;
    errno = 0;
    value = strtoull(text, &end, 0);
    if (errno == ERANGE || end == text || *end != '\0')
        return 0;
    *out = (uint64_t)value;
    return 1;
}

static const char *counter_event_kind_name(Dsp54RfCounterEventKind kind)
{
    switch (kind) {
    case DSP54_RF_COUNTER_EVENT_WRITE: return "write";
    case DSP54_RF_COUNTER_EVENT_SCHEDULE: return "schedule";
    case DSP54_RF_COUNTER_EVENT_EXPIRY: return "expiry";
    case DSP54_RF_COUNTER_EVENT_REJECTED: return "rejected";
    case DSP54_RF_COUNTER_EVENT_UNBOUND: return "unbound";
    case DSP54_RF_COUNTER_EVENT_REARM_ERROR: return "rearm-error";
    case DSP54_RF_COUNTER_EVENT_P01: return "p01";
    case DSP54_RF_COUNTER_EVENT_UNKNOWN:
    default: return "unknown";
    }
}

static const char *counter_p01_cause_name(Dsp54RfCounterP01Cause cause)
{
    switch (cause) {
    case DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE: return "api-payload-write";
    case DSP54_RF_COUNTER_P01_CAUSE_TIMER_ASSERT: return "timer-assert";
    case DSP54_RF_COUNTER_P01_CAUSE_DSP_ACK: return "dsp-ack";
    case DSP54_RF_COUNTER_P01_CAUSE_MCU_FIQ_ACK_STROBE:
        return "mcu-fiq-ack-strobe";
    case DSP54_RF_COUNTER_P01_CAUSE_DSP_PA1_ACK:
        return "dsp-pa1-ack";
    case DSP54_RF_COUNTER_P01_CAUSE_OUTPUT_TRANSFER_COMPLETE:
        return "output-transfer-complete";
    case DSP54_RF_COUNTER_P01_CAUSE_NONE:
    default: return "unknown";
    }
}

static const char *counter_op_name(Dsp54RfCounterOp op)
{
    switch (op) {
    case DSP54_RF_COUNTER_OP_TOP: return "top";
    case DSP54_RF_COUNTER_OP_LOAD: return "load";
    case DSP54_RF_COUNTER_OP_COMPARE: return "compare";
    case DSP54_RF_COUNTER_OP_READ: return "read";
    case DSP54_RF_COUNTER_OP_SCHEDULE: return "schedule";
    case DSP54_RF_COUNTER_OP_EXPIRY: return "expiry";
    case DSP54_RF_COUNTER_OP_REARM: return "rearm";
    case DSP54_RF_COUNTER_OP_UNKNOWN:
    default: return "unknown";
    }
}

static int counter_event_is_error(Dsp54RfCounterEventKind kind)
{
    return kind == DSP54_RF_COUNTER_EVENT_REJECTED ||
           kind == DSP54_RF_COUNTER_EVENT_UNBOUND ||
           kind == DSP54_RF_COUNTER_EVENT_REARM_ERROR;
}

static int counter_event_well_formed(const Dsp54RfCounterEvent *event)
{
    int p01;

    if (!event || event->kind < DSP54_RF_COUNTER_EVENT_WRITE ||
        event->kind > DSP54_RF_COUNTER_EVENT_P01)
        return 0;
    p01 = event->kind == DSP54_RF_COUNTER_EVENT_P01;
    if ((!p01 && (event->op < DSP54_RF_COUNTER_OP_TOP ||
                  event->op > DSP54_RF_COUNTER_OP_REARM)) ||
        (p01 && (event->op != DSP54_RF_COUNTER_OP_UNKNOWN ||
                 !event->p01_valid ||
                 event->p01_cause <= DSP54_RF_COUNTER_P01_CAUSE_NONE ||
                 event->p01_cause > DSP54_RF_COUNTER_P01_CAUSE_OUTPUT_TRANSFER_COMPLETE ||
                 !event->timestamp_valid)) ||
        (!p01 && (event->p01_valid ||
                  event->p01_cause != DSP54_RF_COUNTER_P01_CAUSE_NONE)) ||
        event->selected_protocol_valid > 1u || event->timestamp_valid > 1u ||
        event->port_valid > 1u || event->count_valid > 1u ||
        event->configured > 1u || event->loaded > 1u ||
        event->target_valid > 1u || event->candidate_armed > 1u ||
        event->active_armed > 1u || event->p01_valid > 1u ||
        event->p01_request_detail_valid > 1u ||
        event->p01_mask_valid > 1u || event->p01_fiq_ack_valid > 1u ||
        event->port_status > 7u ||
        event->read_status > 7u || event->match_status > 7u ||
        (event->loaded && !event->configured))
        return 0;
    return 1;
}

static int counter_trace_next_sequence(uint64_t *sequence)
{
    if (!sequence || g_counter_trace_sequence == UINT64_MAX)
        return 0;
    *sequence = ++g_counter_trace_sequence;
    return 1;
}

static void counter_trace_format(const Dsp54RfCounterEvent *event,
                                 uint64_t sequence)
{
    if (event->p01_valid) {
        if (event->p01_cause == DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE)
            fprintf(stderr,
                    "[dsp54] CTSI-API-PAYLOAD #%llu cause=%s proto=%u/%u",
                    (unsigned long long)sequence,
                    counter_p01_cause_name(event->p01_cause),
                    (unsigned)event->selected_protocol,
                    (unsigned)event->selected_protocol_valid);
        else
            fprintf(stderr,
                    "[dsp54] CTSI-PA1-REQUEST #%llu cause=%s "
                    "owner=peripheral proto=%u/%u",
                    (unsigned long long)sequence,
                    counter_p01_cause_name(event->p01_cause),
                    (unsigned)event->selected_protocol,
                    (unsigned)event->selected_protocol_valid);
    } else {
        fprintf(stderr,
                "[dsp54] CTSI-RF-COUNTER %s #%llu op=%s proto=%u/%u",
                counter_event_kind_name(event->kind),
                (unsigned long long)sequence, counter_op_name(event->op),
                (unsigned)event->selected_protocol,
                (unsigned)event->selected_protocol_valid);
    }
    if (event->timestamp_valid) {
        fprintf(stderr, " rtc=%llu host=%llu dsp=%llu",
                (unsigned long long)event->rtc_mono,
                (unsigned long long)event->host_cycle,
                (unsigned long long)event->dsp_steps);
    } else {
        fputs(" time=unavailable", stderr);
    }
    if (event->p01_valid) {
        if (event->p01_cause == DSP54_RF_COUNTER_P01_CAUSE_API_PAYLOAD_WRITE)
            fprintf(stderr,
                    " payload_addr=%05x payload_old=%04x payload_input=%04x "
                    "payload_effective=%04x",
                    (unsigned)event->p01_cell_addr,
                    (unsigned)event->p01_old, (unsigned)event->p01_input,
                    (unsigned)event->p01_effective);
        else
            fprintf(stderr,
                    " request_old=%04x request_input=%04x "
                    "request_effective=%04x",
                    (unsigned)event->p01_old, (unsigned)event->p01_input,
                    (unsigned)event->p01_effective);
        if (event->p01_request_detail_valid)
            fprintf(stderr, " request_mask=%04x/%u",
                    (unsigned)event->p01_mask,
                    (unsigned)event->p01_mask_valid);
        if (event->p01_fiq_ack_valid)
            fprintf(stderr, " fiq_written=%02x fiq_cleared=%02x",
                    (unsigned)event->p01_fiq_written_mask,
                    (unsigned)event->p01_fiq_cleared_mask);
    } else if (event->port_valid) {
        fprintf(stderr, " port=%04x/%u", (unsigned)event->port_value,
                (unsigned)event->port_valid);
    } else {
        fputs(" port=unavailable/0", stderr);
    }
    fprintf(stderr, " port_status=%u count=%04x/%u read_status=%u"
                    " top=%04x configured=%u loaded=%u"
                    " target=%04x/%u match_status=%u"
                    " candidate=%llu/%u active=%llu/%u\n",
            (unsigned)event->port_status, (unsigned)event->count,
            (unsigned)event->count_valid, (unsigned)event->read_status,
            (unsigned)event->top, (unsigned)event->configured,
            (unsigned)event->loaded, (unsigned)event->target,
            (unsigned)event->target_valid, (unsigned)event->match_status,
            (unsigned long long)event->candidate_deadline,
            (unsigned)event->candidate_armed,
            (unsigned long long)event->active_deadline,
            (unsigned)event->active_armed);
    fflush(stderr);
}

void dsp54_diag_rf_counter_trace_observe(const Dsp54RfCounterEvent *event)
{
    uint64_t sequence;

    if (!event)
        return;
    counter_trace_configure_once();
    if (!counter_event_well_formed(event))
        return;
    if (counter_event_is_error(event->kind)) {
        if (!counter_trace_next_sequence(&sequence))
            return;
        if (g_counter_trace_errors >= DSP54_RF_COUNTER_TRACE_ERROR_MAX)
            return;
        ++g_counter_trace_errors;
        counter_trace_format(event, sequence);
        return;
    }
    if (!dsp54_diag_rf_counter_trace_window_open(event->dsp_steps) ||
        !counter_trace_next_sequence(&sequence))
        return;
    if (g_counter_trace_emitted >= g_counter_trace_quota) {
        if (g_counter_trace_dropped != UINT64_MAX)
            ++g_counter_trace_dropped;
        return;
    }
    ++g_counter_trace_emitted;
    counter_trace_format(event, sequence);
}

void dsp54_diag_rf_request_fault(const Dsp54RfRequestFault *event)
{
    static unsigned emitted;
    const char *reason;

    if (!event || emitted >= 8u || event->selected_protocol_valid > 1u)
        return;
    switch (event->reason) {
    case DSP54_RF_REQUEST_FAULT_MASK_UNINITIALIZED:
        reason = "pa2-mask-uninitialized";
        break;
    case DSP54_RF_REQUEST_FAULT_UNSUPPORTED_SOURCE:
        reason = "unsupported-source";
        break;
    default:
        return;
    }
    ++emitted;
    fprintf(stderr,
            "[dsp54] CTSI-REQUEST-FAULT reason=%s proto=%u/%u "
            "pending=%04x source=%04x rtc=%llu dsp=%llu\n",
            reason,
            (unsigned)event->selected_protocol,
            (unsigned)event->selected_protocol_valid,
            (unsigned)event->pending,
            (unsigned)event->source_bits,
            (unsigned long long)event->rtc_mono,
            (unsigned long long)event->dsp_steps);
    fflush(stderr);
}

