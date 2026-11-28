#include "dsp/host/dsp54_rf_schedule_trace.h"
#include "dsp/host/dsp54_irq_contract_trace.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DSP54_RF_SCHEDULE_TRACE_DEFAULT_MAX 256u
#define DSP54_RF_SCHEDULE_TRACE_MAX_LIMIT 1000000u

void dsp54_diag_irq_tape_export_refused(Dsp54IrqTapeExportFault reason)
{
    fprintf(stderr, "[dsp54] tape export refused: %s\n",
            reason == DSP54_IRQ_TAPE_UNKNOWN_IFR ? "IFR validity unsupported" :
                                                 "possible IRQ edge");
    fflush(stderr);
}

void dsp54_diag_irq_contract_terminate(void)
{
    exit(EXIT_FAILURE);
}

void dsp54_diag_irq_contract_fault(const Dsp54IrqContractFault *fault)
{
    static const char *const reasons[] = {
        "ifr-read", "irq-accept", "idle-decision", "diagnostic-export"
    };
    if (!fault)
        return;
    const char *reason = (unsigned)fault->reason < sizeof reasons / sizeof reasons[0]
                       ? reasons[fault->reason] : "invalid-reason";
    fprintf(stderr, "[dsp54] IRQ-CONTRACT-FAULT reason=%s pc=%04x xpc=%04x "
            "unknown=%04x imr=%04x st1=%04x vec=%d bit=%d\n",
            reason, (unsigned)fault->pc, (unsigned)fault->xpc,
            (unsigned)fault->unknown_bits, (unsigned)fault->imr,
            (unsigned)fault->st1, fault->irq_vector, fault->imr_bit);
    fflush(stderr);
}

static int g_configured;
static int g_enabled;
static uint64_t g_range_after;
static uint64_t g_range_until = UINT64_MAX;
static unsigned g_quota = DSP54_RF_SCHEDULE_TRACE_DEFAULT_MAX;
static const char *g_site_filter;
static const char *g_trigger_filter;

/* One diagnostic-owned ledger spans every epoch in the selected trace. */
static int g_active;
static int g_have_last_dsp_steps;
static int g_overflow_reported;
static int g_truncated;
static int g_counter_wrap;
static int g_generation_wrap;
static int g_generation_unknown;
static int g_state_unknown;
static int g_semantic_unknown;
static int g_have_rf_block_generation;
static int g_have_fifo_generation;
static uint64_t g_epoch;
static uint64_t g_sequence;
static uint64_t g_emitted;
static uint64_t g_dropped;
static uint64_t g_last_dsp_steps;
static uint32_t g_last_rf_block_generation;
static uint32_t g_last_fifo_generation;

static void trace_process_exit(void);
static int parse_u64(const char *text, uint64_t *out);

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

static void configure_once(void)
{
    const char *enabled;
    const char *after;
    const char *until;
    const char *max;
    uint64_t value;

    if (g_configured)
        return;
    g_configured = 1;
    enabled = getenv("DSP54_RF_SCHEDULE_TRACE");
    after = getenv("DSP54_RF_SCHEDULE_TRACE_AFTER");
    until = getenv("DSP54_RF_SCHEDULE_TRACE_UNTIL");
    max = getenv("DSP54_RF_SCHEDULE_TRACE_MAX");
    g_site_filter = getenv("DSP54_RF_SCHEDULE_TRACE_SITE");
    g_trigger_filter = getenv("DSP54_RF_SCHEDULE_TRACE_TRIGGER");
    g_enabled = parse_u64(enabled, &value) && value != 0u;

    if (after && *after && !parse_u64(after, &g_range_after))
        g_enabled = 0;
    if (until && *until && !parse_u64(until, &g_range_until))
        g_enabled = 0;
    if (g_range_after > g_range_until)
        g_enabled = 0;

    if (max && *max) {
        if (!parse_u64(max, &value)) {
            g_enabled = 0;
        } else if (value > DSP54_RF_SCHEDULE_TRACE_MAX_LIMIT) {
            g_quota = DSP54_RF_SCHEDULE_TRACE_MAX_LIMIT;
        } else {
            g_quota = (unsigned)value;
        }
    }

    if (g_enabled)
        (void)atexit(trace_process_exit);
}

static int site_known(Dsp54RfScheduleReason reason)
{
    return reason >= DSP54_RF_SCHEDULE_REASON_FCCH_SEED &&
           reason <= DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM;
}

static int event_well_formed(const Dsp54RfScheduleEvent *event)
{
    if (!site_known(event->reason) || event->state_valid > 1u ||
        event->fifo_generation_valid > 1u || event->fifo_valid > 1u ||
        event->timestamp_valid > 1u || event->consumed_valid > 1u ||
        event->producer_valid > 1u || event->producer_gates_valid > 1u ||
        event->timing_profile < DSP54_RF_TIMING_PROFILE_UNKNOWN ||
        event->timing_profile > DSP54_RF_TIMING_PROFILE_DEFERRED)
        return 0;
    if (event->state_valid &&
        (event->before.retained_valid > 1u ||
         event->after.retained_valid > 1u))
        return 0;
    if (event->kind < DSP54_RF_SCHEDULE_EVENT_EDGE ||
        event->kind > DSP54_RF_SCHEDULE_EVENT_RESTORE)
        return 0;
    /* A producer must identify its FIFO; consumer identity is optional. */
    if (event->reason == DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER &&
        (!event->fifo_valid || !event->producer_valid))
        return 0;
    if (event->producer_valid && !event->producer_gates_valid)
        return 0;
    if (event->producer_valid &&
        (event->reason != DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER ||
         event->producer_trigger < DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE ||
         event->producer_trigger > DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE ||
         event->producer_mode < DSP54_RF_PRODUCER_MODE_SCAN ||
         event->producer_mode > DSP54_RF_PRODUCER_MODE_TIMED_AIR ||
         event->producer_window_reason < DSP54_RF_WINDOW_P04_SCAN ||
         event->producer_window_reason > DSP54_RF_WINDOW_PA09_COMPARE))
        return 0;
    if (event->producer_gates_valid &&
        (event->reason != DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER ||
         !event->producer_valid ||
         event->producer_gates.clock_enabled > 1u ||
         event->producer_gates.async_force > 1u ||
         event->producer_gates.rx_enabled > 1u ||
         event->producer_gates.rf_enabled > 1u ||
         event->producer_gates.short_profile > 1u ||
         event->producer_gates.p04_scan_profile > 1u ||
         event->producer_gates.p29_pending > 1u ||
         event->producer_gates.local_epoch_valid > 1u ||
         event->producer_gates.deadline_armed > 1u ||
         event->producer_gates.active > 1u ||
         event->producer_gates.due > 1u))
        return 0;
    if (event->producer_gates_valid) {
        const Dsp54RfRxBlockGateVector *g = &event->producer_gates;
        int expected_active = g->clock_enabled && g->rx_enabled &&
            g->rf_enabled && g->deadline_armed &&
            (g->local_epoch_valid || g->async_force);

        /* short_profile/P04/P29 are descriptive profile inputs. Keep active
         * identical to ctsi_rx_block_async_contract's existing gate. */
        if (g->active != (uint8_t)!!expected_active ||
            (g->due && (!g->active || !g->deadline_armed)))
            return 0;
    }
    if (event->fifo_valid &&
        event->reason != DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER &&
        event->reason != DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER)
        return 0;
    if (event->fifo_generation_valid && !event->fifo_valid)
        return 0;
    if (event->fifo_generation_valid &&
        event->reason != DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER &&
        event->reason != DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER)
        return 0;
    if (event->kind == DSP54_RF_SCHEDULE_EVENT_EDGE &&
        (event->reason == DSP54_RF_SCHEDULE_REASON_RESET ||
         event->reason == DSP54_RF_SCHEDULE_REASON_RESTORE ||
         !event->state_valid || !event->timestamp_valid))
        return 0;
    if (event->kind == DSP54_RF_SCHEDULE_EVENT_RESET &&
        event->reason != DSP54_RF_SCHEDULE_REASON_RESET)
        return 0;
    if (event->kind == DSP54_RF_SCHEDULE_EVENT_RESTORE &&
        event->reason != DSP54_RF_SCHEDULE_REASON_RESTORE)
        return 0;
    return 1;
}

static const char *schedule_kind_name(Dsp54RfScheduleEventKind kind)
{
    switch (kind) {
    case DSP54_RF_SCHEDULE_EVENT_EDGE: return "edge";
    case DSP54_RF_SCHEDULE_EVENT_RESET: return "reset";
    case DSP54_RF_SCHEDULE_EVENT_RESTORE: return "restore";
    case DSP54_RF_SCHEDULE_EVENT_BEGIN: return "begin";
    case DSP54_RF_SCHEDULE_EVENT_END: return "end";
    case DSP54_RF_SCHEDULE_EVENT_OVERFLOW: return "overflow";
    default: return "unknown";
    }
}

static const char *schedule_reason_name(Dsp54RfScheduleReason reason)
{
    switch (reason) {
    case DSP54_RF_SCHEDULE_REASON_FCCH_SEED: return "fcch-seed";
    case DSP54_RF_SCHEDULE_REASON_ASYNC_CATCHUP: return "async-catchup";
    case DSP54_RF_SCHEDULE_REASON_P03_RESET: return "p03-reset";
    case DSP54_RF_SCHEDULE_REASON_P03_RETAINED_RESTORE:
        return "p03-retained-restore";
    case DSP54_RF_SCHEDULE_REASON_P03_DEFAULT_ARM:
        return "p03-default-arm";
    case DSP54_RF_SCHEDULE_REASON_P03_ALIGN: return "p03-align";
    case DSP54_RF_SCHEDULE_REASON_P03_DISARM: return "p03-disarm";
    case DSP54_RF_SCHEDULE_REASON_BLOCK_ADVANCE: return "block-advance";
    case DSP54_RF_SCHEDULE_REASON_SHARED_FRAME_HANDOFF:
        return "shared-frame-handoff";
    case DSP54_RF_SCHEDULE_REASON_DEFERRED_P0F_START:
        return "deferred-p0f-start";
    case DSP54_RF_SCHEDULE_REASON_RETUNE_RESEED: return "retune-reseed";
    case DSP54_RF_SCHEDULE_REASON_P03_GENERATION_COMMIT:
        return "p03-generation-commit";
    case DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER: return "fifo-producer";
    case DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER: return "fifo-consumer";
    case DSP54_RF_SCHEDULE_REASON_RESET: return "reset";
    case DSP54_RF_SCHEDULE_REASON_RESTORE: return "restore";
    case DSP54_RF_SCHEDULE_REASON_P04_DEFERRED_ARM:
        return "p04-deferred-arm";
    case DSP54_RF_SCHEDULE_REASON_UNKNOWN:
    default: return "unknown";
    }
}

static const char *producer_trigger_name(Dsp54RfProducerTrigger trigger)
{
    switch (trigger) {
    case DSP54_RF_PRODUCER_TRIGGER_FRAME_EDGE: return "frame-edge";
    case DSP54_RF_PRODUCER_TRIGGER_P03_DEADLINE: return "p03-deadline";
    case DSP54_RF_PRODUCER_TRIGGER_PA09_COMPARE: return "pa09-compare";
    case DSP54_RF_PRODUCER_TRIGGER_UNKNOWN:
    default: return "unknown";
    }
}

static const char *producer_mode_name(Dsp54RfProducerMode mode)
{
    switch (mode) {
    case DSP54_RF_PRODUCER_MODE_SCAN: return "scan";
    case DSP54_RF_PRODUCER_MODE_TIMED_AIR: return "timed-air";
    case DSP54_RF_PRODUCER_MODE_UNKNOWN:
    default: return "unknown";
    }
}

static const char *producer_window_reason_name(Dsp54RfWindowReason reason)
{
    switch (reason) {
    case DSP54_RF_WINDOW_P04_SCAN: return "p04-scan";
    case DSP54_RF_WINDOW_SEARCH_SCAN_DWELL: return "search-scan-dwell";
    case DSP54_RF_WINDOW_SEARCH_AIR_DWELL: return "search-air-dwell";
    case DSP54_RF_WINDOW_TIMED_FRAME: return "timed-frame";
    case DSP54_RF_WINDOW_P03_BLOCK: return "p03-block";
    case DSP54_RF_WINDOW_PA09_COMPARE: return "pa09-compare";
    case DSP54_RF_WINDOW_UNKNOWN:
    default: return "unknown";
    }
}

static uint64_t next_sequence(int *valid)
{
    if (g_sequence == UINT64_MAX) {
        g_counter_wrap = 1;
        g_truncated = 1;
        *valid = 0;
        return 0u;
    }
    *valid = 1;
    return ++g_sequence;
}

static void trace_format(
    const Dsp54RfScheduleEvent *event, uint64_t sequence, int sequence_valid,
    uint64_t epoch, uint64_t emitted, uint64_t dropped,
    uint64_t range_after, uint64_t range_until, unsigned quota,
    int complete, int truncated, int counter_wrap, int generation_wrap,
    int generation_unknown, int state_unknown, int semantic_unknown,
    const char *end_reason)
{
    char sequence_text[32];

    if (!event)
        return;
    if (sequence_valid)
        snprintf(sequence_text, sizeof sequence_text, "%llu",
                 (unsigned long long)sequence);
    else
        strcpy(sequence_text, "unknown");

    if (event->kind == DSP54_RF_SCHEDULE_EVENT_BEGIN) {
        fprintf(stderr,
                "[dsp54] RF-SCHEDULE begin seq=%s epoch=%llu "
                "dsp_range=%llu..%llu quota=%u emitted=%llu dropped=%llu "
                "filter_site=%s filter_trigger=%s count_scope=selector_matches\n",
                sequence_text,
                (unsigned long long)epoch,
                (unsigned long long)range_after,
                (unsigned long long)range_until, quota,
                (unsigned long long)emitted,
                (unsigned long long)dropped,
                g_site_filter && *g_site_filter ? g_site_filter : "all",
                g_trigger_filter && *g_trigger_filter ? g_trigger_filter : "all");
    } else if (event->kind == DSP54_RF_SCHEDULE_EVENT_END) {
        fprintf(stderr,
                "[dsp54] RF-SCHEDULE end seq=%s epoch=%llu reason=%s "
                "emitted=%llu dropped=%llu complete=%u truncated=%u "
                "counter_wrap=%u generation_wrap=%u generation_unknown=%u "
                "state_unknown=%u semantic_unknown=%u "
                "filter_site=%s filter_trigger=%s count_scope=selector_matches\n",
                sequence_text,
                (unsigned long long)epoch,
                end_reason ? end_reason : "boundary",
                (unsigned long long)emitted,
                (unsigned long long)dropped, (unsigned)!!complete,
                (unsigned)!!truncated, (unsigned)!!counter_wrap,
                (unsigned)!!generation_wrap,
                (unsigned)!!generation_unknown, (unsigned)!!state_unknown,
                (unsigned)!!semantic_unknown,
                g_site_filter && *g_site_filter ? g_site_filter : "all",
                g_trigger_filter && *g_trigger_filter ? g_trigger_filter : "all");
    } else {
        fprintf(stderr,
                "[dsp54] RF-SCHEDULE %s seq=%s epoch=%llu site=%s "
                "timing_profile=%s",
                schedule_kind_name(event->kind),
                sequence_text,
                (unsigned long long)epoch,
                schedule_reason_name(event->reason),
                dsp54_rf_timing_profile_name(event->timing_profile));
        if (event->timestamp_valid) {
            fprintf(stderr, " host=%llu rtc=%llu dsp=%llu",
                    (unsigned long long)event->host_cycle,
                    (unsigned long long)event->rtc_mono,
                    (unsigned long long)event->dsp_steps);
        } else {
            fputs(" time=unavailable", stderr);
        }
        if (event->state_valid) {
            fprintf(stderr,
                    " active=%llu->%llu retained=%llu/%u->%llu/%u "
                    "rf_block_gen=%u->%u",
                    (unsigned long long)event->before.active_deadline,
                    (unsigned long long)event->after.active_deadline,
                    (unsigned long long)event->before.retained_deadline,
                    (unsigned)!!event->before.retained_valid,
                    (unsigned long long)event->after.retained_deadline,
                    (unsigned)!!event->after.retained_valid,
                    (unsigned)event->before.rf_block_generation,
                    (unsigned)event->after.rf_block_generation);
        } else {
            fputs(" state=unavailable rf_block_gen=unknown", stderr);
        }
        if (event->consumed_valid) {
            fprintf(stderr,
                    " consumed_deadline=%llu consumed_events=%llu",
                    (unsigned long long)event->consumed_deadline,
                    (unsigned long long)event->consumed_events);
        } else {
            fputs(" consumed=unavailable", stderr);
        }
        if (event->fifo_valid) {
            fprintf(stderr, " fifo=%u:%u->%u",
                    (unsigned)event->fifo_id,
                    (unsigned)event->fifo_count_before,
                    (unsigned)event->fifo_count_after);
            if (event->fifo_generation_valid) {
                fprintf(stderr, " fifo_gen=%u->%u",
                        (unsigned)event->fifo_generation_before,
                        (unsigned)event->fifo_generation_after);
            } else {
                fputs(" fifo_gen=unknown", stderr);
            }
        } else if (event->reason == DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER ||
                   event->reason == DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER) {
            fputs(" fifo=unavailable", stderr);
        }
        if (event->producer_valid) {
            fprintf(stderr,
                    " producer_trigger=%s producer_mode=%s "
                    "window_reason=%s",
                    producer_trigger_name(event->producer_trigger),
                    producer_mode_name(event->producer_mode),
                    producer_window_reason_name(
                        event->producer_window_reason));
            if (event->producer_gates_valid) {
                const Dsp54RfRxBlockGateVector *g =
                    &event->producer_gates;
                fprintf(stderr,
                        " rx_gate=clock:%u async_force:%u rx:%u rf:%u "
                        "short_profile:%u p04_scan:%u p29_pending:%u "
                        "local_epoch:%u deadline_armed:%u active:%u due:%u",
                        (unsigned)g->clock_enabled,
                        (unsigned)g->async_force,
                        (unsigned)g->rx_enabled,
                        (unsigned)g->rf_enabled,
                        (unsigned)g->short_profile,
                        (unsigned)g->p04_scan_profile,
                        (unsigned)g->p29_pending,
                        (unsigned)g->local_epoch_valid,
                        (unsigned)g->deadline_armed,
                        (unsigned)g->active,
                        (unsigned)g->due);
            }
        }
        if (event->kind == DSP54_RF_SCHEDULE_EVENT_OVERFLOW) {
            fprintf(stderr,
                    " emitted=%llu dropped=%llu first=1 complete=0",
                    (unsigned long long)emitted,
                    (unsigned long long)dropped);
        }
        fputc('\n', stderr);
    }
    fflush(stderr);
}

static void emit_formatted(const Dsp54RfScheduleEvent *event,
                           const char *end_reason, int complete)
{
    uint64_t sequence;
    int sequence_valid;

    sequence = next_sequence(&sequence_valid);
    if (event->kind == DSP54_RF_SCHEDULE_EVENT_END &&
        (g_counter_wrap || g_truncated || g_generation_wrap ||
         g_generation_unknown || g_state_unknown || g_semantic_unknown))
        complete = 0;
    trace_format(event, sequence, sequence_valid, g_epoch, g_emitted,
                 g_dropped, g_range_after, g_range_until, g_quota,
                 complete, g_truncated, g_counter_wrap, g_generation_wrap,
                 g_generation_unknown, g_state_unknown, g_semantic_unknown,
                 end_reason);
}

static int in_range(uint64_t dsp_steps)
{
    return dsp_steps >= g_range_after && dsp_steps <= g_range_until;
}

static void emit_marker(Dsp54RfScheduleEventKind kind, const char *reason,
                        int complete)
{
    Dsp54RfScheduleEvent marker;
    memset(&marker, 0, sizeof marker);
    marker.kind = kind;
    emit_formatted(&marker, reason, complete);
}

static void begin_epoch(uint64_t dsp_steps)
{
    if (g_epoch == UINT64_MAX) {
        g_counter_wrap = 1;
        g_truncated = 1;
    } else {
        ++g_epoch;
    }
    g_active = 1;
    g_have_last_dsp_steps = 1;
    g_last_dsp_steps = dsp_steps;
    emit_marker(DSP54_RF_SCHEDULE_EVENT_BEGIN, NULL, 0);
}

static void end_epoch(const char *reason, int range_complete)
{
    int complete;
    if (!g_active)
        return;
    complete = range_complete && !g_truncated && !g_counter_wrap &&
               !g_generation_wrap && !g_generation_unknown &&
               !g_state_unknown && !g_semantic_unknown;
    emit_marker(DSP54_RF_SCHEDULE_EVENT_END, reason, complete);
    g_active = 0;
    g_have_last_dsp_steps = 0;
    g_have_rf_block_generation = 0;
    g_have_fifo_generation = 0;
}

static void note_generation_state(const Dsp54RfScheduleEvent *event)
{
    int boundary = event->kind == DSP54_RF_SCHEDULE_EVENT_RESET ||
                   event->kind == DSP54_RF_SCHEDULE_EVENT_RESTORE;

    if (boundary) {
        g_have_rf_block_generation = 0;
        g_have_fifo_generation = 0;
        return;
    }

    if (!event->state_valid) {
        g_generation_unknown = 1;
    } else {
        if (event->kind == DSP54_RF_SCHEDULE_EVENT_EDGE &&
            (event->after.rf_block_generation <
                 event->before.rf_block_generation ||
             (g_have_rf_block_generation &&
              event->before.rf_block_generation <
                  g_last_rf_block_generation)))
            g_generation_wrap = 1;
        g_last_rf_block_generation = event->after.rf_block_generation;
        g_have_rf_block_generation = 1;
    }

    if (event->reason == DSP54_RF_SCHEDULE_REASON_FIFO_PRODUCER) {
        if (!event->fifo_generation_valid) {
            g_generation_unknown = 1;
        } else {
            if (event->fifo_generation_after <
                    event->fifo_generation_before ||
                (g_have_fifo_generation &&
                 event->fifo_generation_before < g_last_fifo_generation))
                g_generation_wrap = 1;
            g_last_fifo_generation = event->fifo_generation_after;
            g_have_fifo_generation = 1;
        }
    } else if (event->reason == DSP54_RF_SCHEDULE_REASON_FIFO_CONSUMER &&
               event->fifo_generation_valid) {
        if (event->fifo_generation_after <
                event->fifo_generation_before ||
            (g_have_fifo_generation &&
             event->fifo_generation_before < g_last_fifo_generation))
            g_generation_wrap = 1;
        g_last_fifo_generation = event->fifo_generation_after;
        g_have_fifo_generation = 1;
    }
}

static void emit_data(const Dsp54RfScheduleEvent *event)
{
    Dsp54RfScheduleEvent record = *event;
    Dsp54RfScheduleEvent overflow;
    int valid = event_well_formed(event);

    if (!site_known(event->reason) || !valid)
        g_semantic_unknown = 1;
    if (!event->state_valid &&
        event->kind == DSP54_RF_SCHEDULE_EVENT_EDGE)
        g_state_unknown = 1;
    note_generation_state(event);

    /* Reserved marker kinds belong to this gate; malformed caller values
     * cannot masquerade as uncapped BEGIN or END records. */
    if (record.kind != DSP54_RF_SCHEDULE_EVENT_EDGE &&
        record.kind != DSP54_RF_SCHEDULE_EVENT_RESET &&
        record.kind != DSP54_RF_SCHEDULE_EVENT_RESTORE) {
        record.kind = DSP54_RF_SCHEDULE_EVENT_EDGE;
        record.reason = DSP54_RF_SCHEDULE_REASON_UNKNOWN;
        record.state_valid = 0u;
    }

    /* Keep completeness accounting independent of these output filters. */
    if ((g_site_filter && *g_site_filter &&
         strcmp(schedule_reason_name(record.reason), g_site_filter) != 0) ||
        (g_trigger_filter && *g_trigger_filter &&
         (!record.producer_valid ||
          strcmp(producer_trigger_name(record.producer_trigger),
                 g_trigger_filter) != 0)))
        return;

    if (g_emitted < g_quota) {
        if (g_emitted == UINT64_MAX) {
            g_counter_wrap = 1;
            g_truncated = 1;
        } else {
            ++g_emitted;
        }
        emit_formatted(&record, NULL, 0);
        return;
    }

    if (g_dropped == UINT64_MAX) {
        g_counter_wrap = 1;
        g_truncated = 1;
    } else {
        ++g_dropped;
    }
    g_truncated = 1;
    if (g_overflow_reported)
        return;

    g_overflow_reported = 1;
    overflow = record;
    overflow.kind = DSP54_RF_SCHEDULE_EVENT_OVERFLOW;
    emit_formatted(&overflow, NULL, 0);
}

void dsp54_diag_rf_schedule_trace_observe(
    const Dsp54RfScheduleEvent *event)
{
    int boundary;
    int selected;
    const char *boundary_reason;

    if (!event)
        return;
    configure_once();
    if (!g_enabled)
        return;

    boundary = event->kind == DSP54_RF_SCHEDULE_EVENT_RESET ||
               event->kind == DSP54_RF_SCHEDULE_EVENT_RESTORE;
    boundary_reason = event->kind == DSP54_RF_SCHEDULE_EVENT_RESET
        ? "reset" : "restore";
    if (event->timestamp_valid != 1u) {
        if (!g_active)
            return;
        g_semantic_unknown = 1;
        emit_data(event);
        end_epoch(boundary ? boundary_reason : "timestamp-unavailable", 0);
        return;
    }
    selected = in_range(event->dsp_steps);

    if (g_active && !boundary && event->dsp_steps > g_range_until) {
        end_epoch("range", 1);
        return;
    }
    if (g_active && !boundary && g_have_last_dsp_steps &&
        event->dsp_steps < g_last_dsp_steps) {
        g_counter_wrap = 1;
        g_truncated = 1;
        end_epoch("dsp-step-wrap", 0);
    }

    if (!g_active && selected)
        begin_epoch(event->dsp_steps);
    if (!g_active)
        return;

    /* RESET/RESTORE are hard epoch boundaries even outside the selected
     * interval; their kind-only records never join measured schedule state. */
    if (boundary && !selected) {
        end_epoch(boundary_reason, 1);
        return;
    }

    emit_data(event);
    g_have_last_dsp_steps = 1;
    g_last_dsp_steps = event->dsp_steps;

    if (boundary)
        end_epoch(boundary_reason, 1);
}

static void trace_process_exit(void)
{
    /* If the selected range was not closed explicitly, say so without
     * claiming a complete capture. This also handles the default open range. */
    end_epoch("process-exit", 0);
}

/* Invalid observer filters are configuration errors, not RF scheduling policy. */
void dsp54_diag_pa09_probe_configuration_fault(const char *reason)
{
    fprintf(stderr, "[dsp54] PA09-COMPARE-TRACE error=%s\n",
            reason ? reason : "invalid-configuration");
    fflush(stderr);
    exit(EXIT_FAILURE);
}

Dsp54Pa09ProbeMode dsp54_diag_pa09_probe_mode(void)
{
    /* Kept for snapshot compatibility only. Scheduling mode belongs to the
     * topology-bound bridge state, never to a diagnostic environment knob. */
    return DSP54_PA09_PROBE_DISABLED;
}

int dsp54_diag_pa09_probe_context_enabled(void)
{
    static int initialized;
    static int enabled;
    if (!initialized) {
        const char *all = getenv("DSP54_PA09_TRACE_ALL");
        const char *target = getenv("DSP54_PA09_TRACE_TARGET");
        initialized = 1;
        enabled = (all && *all && atoi(all) != 0) ||
                  (target && *target) ? 1 : 0;
    }
    return enabled;
}

/* This selector is passive observer state only. A raw trace target cannot
 * arm, cancel, select samples, or change the functional probe mode. */
typedef struct Dsp54Pa09TraceSelection {
    uint64_t generation, omitted_events, omitted_misses;
    uint64_t after_host, until_host;
    uint64_t max_events;
    uint16_t target;
    unsigned emitted, successes;
    uint8_t configured, target_set, selected, retired, all_events;
    uint8_t until_host_set;
    uint8_t due_seen, failure_seen, reprogram_seen;
} Dsp54Pa09TraceSelection;

static int pa09_probe_trace_select(Dsp54Pa09TraceSelection *selection,
                                   const Dsp54Pa09ProbeEvent *event)
{
    int emit = 0;
    if (!selection->configured) {
        const char *target = getenv("DSP54_PA09_TRACE_TARGET");
        const char *all = getenv("DSP54_PA09_TRACE_ALL");
        const char *after = getenv("DSP54_PA09_TRACE_AFTER_HOST");
        const char *until = getenv("DSP54_PA09_TRACE_UNTIL_HOST");
        const char *maximum = getenv("DSP54_PA09_TRACE_MAX");
        uint64_t value;
        selection->configured = 1u;
        selection->all_events = all && *all && atoi(all) != 0;
        selection->max_events = 100000u;
        if (after && *after && !parse_u64(after, &selection->after_host))
            dsp54_diag_pa09_probe_configuration_fault("trace-after-host-invalid");
        if (until && *until) {
            if (!parse_u64(until, &selection->until_host))
                dsp54_diag_pa09_probe_configuration_fault("trace-until-host-invalid");
            selection->until_host_set = 1u;
        }
        if (maximum && *maximum) {
            if (!parse_u64(maximum, &selection->max_events) ||
                selection->max_events == 0u || selection->max_events > 1000000u)
                dsp54_diag_pa09_probe_configuration_fault("trace-max-invalid");
        }
        if (selection->until_host_set &&
            selection->after_host > selection->until_host)
            dsp54_diag_pa09_probe_configuration_fault("trace-host-range-invalid");
        if (target) {
            if (!parse_u64(target, &value) || value > UINT16_MAX)
                dsp54_diag_pa09_probe_configuration_fault("trace-target-must-be-uint16");
            selection->target = (uint16_t)value;
            selection->target_set = 1u;
        }
    }
    if (selection->all_events) {
        if (event->host_cycle < selection->after_host ||
            (selection->until_host_set &&
             event->host_cycle > selection->until_host) ||
            selection->emitted >= selection->max_events)
            return 0;
        return 1;
    }
    if (!selection->target_set)
        return 0;
    if (!selection->selected) {
        if (event->kind != DSP54_PA09_PROBE_ARM || event->target != selection->target)
            return 0;
        selection->generation = event->generation;
        selection->selected = 1u;
        return 1;
    }
    if (selection->retired || event->generation != selection->generation)
        return 0;
    switch (event->kind) {
    case DSP54_PA09_PROBE_DUE:
        emit = !selection->due_seen;
        selection->due_seen = 1u;
        break;
    case DSP54_PA09_PROBE_RESULT:
        if (event->result_status == DSP54_RF_PROBE_PRODUCED &&
            event->produced_words == 32u) {
            emit = selection->successes < 3u;
            if (emit)
                ++selection->successes;
        } else {
            emit = !selection->failure_seen;
            selection->failure_seen = 1u;
            if (!emit && selection->omitted_misses != UINT64_MAX)
                ++selection->omitted_misses;
        }
        if (event->mode == DSP54_PA09_PROBE_ONE_SHOT)
            selection->retired = 1u;
        break;
    case DSP54_PA09_PROBE_REPROGRAM:
        emit = !selection->reprogram_seen;
        selection->reprogram_seen = 1u;
        break;
    case DSP54_PA09_PROBE_REPLACE:
    case DSP54_PA09_PROBE_CANCEL:
    case DSP54_PA09_PROBE_REJECT:
        emit = 1;
        selection->retired = 1u;
        break;
    case DSP54_PA09_PROBE_ARM:
        /* Never follow a new reset epoch with a reused numeric generation. */
        selection->retired = 1u;
        break;
    }
    if (!emit && selection->omitted_events != UINT64_MAX)
        ++selection->omitted_events;
    /* Category limits reserve room for a terminal event: at most ARM + DUE
     * + first failure + three successes + first reprogram + terminal = 8. */
    return emit && selection->emitted < 8u;
}

void dsp54_diag_pa09_probe_observe(const Dsp54Pa09ProbeEvent *event)
{
    static Dsp54Pa09TraceSelection selection;
    static const char *const names[] = {
        "arm", "replace", "reprogram", "due", "cancel", "result", "reject"
    };
    static const char *const results[] = {
        "not-due", "produced", "rx-closed", "radio-off", "fifo-busy",
        "unavailable", "no-production"
    };
    static const char *const modes[] = { "disabled", "one-shot", "cadence" };
    static const char *const cancels[] = {
        "none", "explicit", "rx-closed", "reset", "destroy",
        "counter-invalid", "time-overflow"
    };
    if (!event ||
        (unsigned)event->kind >= sizeof names / sizeof names[0] ||
        !pa09_probe_trace_select(&selection, event))
        return;
    ++selection.emitted;
    fprintf(stderr, "[dsp54] PA09-COMPARE-TRACE event=%s "
            "target=%04x period=%u phase=%u phase_valid=%u counter_status=%u "
            "generation=%llu due=%llu actual=%llu host=%llu dsp=%llu "
            "mode=%s opportunity=%llu skipped=%llu cancel=%s "
            "omitted_events=%llu omitted_misses=%llu "
            "result=%s produced=%u fifo_generation=%u irq_requested=%u "
            "pc=%04x resident_mode=%04x desc=%04x air=%u/%u/%c rx=%u fifo_count=%u\n",
            names[event->kind], (unsigned)event->target, event->period,
            (unsigned)event->phase, (unsigned)event->phase_valid,
            (unsigned)event->counter_status,
            (unsigned long long)event->generation,
            (unsigned long long)event->deadline_rtc_mono,
            (unsigned long long)event->rtc_mono,
            (unsigned long long)event->host_cycle,
            (unsigned long long)event->dsp_steps,
            (unsigned)event->mode < sizeof modes / sizeof modes[0]
                ? modes[event->mode] : "invalid-mode",
            (unsigned long long)event->opportunity_index,
            (unsigned long long)event->skipped_opportunities,
            (unsigned)event->cancel_reason < sizeof cancels / sizeof cancels[0]
                ? cancels[event->cancel_reason] : "invalid-cancel",
            (unsigned long long)selection.omitted_events,
            (unsigned long long)selection.omitted_misses,
            (unsigned)event->result_status < sizeof results / sizeof results[0]
                ? results[event->result_status] : "invalid-result",
            event->produced_words,
            event->fifo_generation, (unsigned)event->irq_requested,
            event->writer_pc, event->resident_mode, event->resident_desc,
            event->air_fn, event->air_pos,
            event->air_burst ? event->air_burst : '-',
            (unsigned)event->rx_enabled, event->fifo_count);
}
