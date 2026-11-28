#include "dsp54_rf_signal_join.h"

#include <ctype.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static Dsp54RfSignalJoinResult join_result(
    const Dsp54RfSignalJoin *join, Dsp54RfSignalJoinInvalid invalid)
{
    Dsp54RfSignalJoinResult result;

    memset(&result, 0, sizeof result);
    result.invalid = invalid;
    result.valid = invalid == DSP54_RF_SIGNAL_JOIN_INVALID_NONE;
    if (join)
        result.projection = join->projection;
    return result;
}

static Dsp54RfSignalJoinResult join_sticky_result(
    const Dsp54RfSignalJoin *join)
{
    return join_result(join, join ? join->invalid_reason
                                  : DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);
}

static int lane_valid(char lane)
{
    return lane == 'I' || lane == 'Q';
}

static char lane_flip(char lane)
{
    return lane == 'I' ? 'Q' : lane == 'Q' ? 'I' : '-';
}

static int arfcn_compatible(uint16_t a, uint16_t b)
{
    /* 0xFFFF is the explicit unknown-channel sentinel.  Unknown read/source
     * provenance can be retained, but two known, different ARFCNs are never
     * a faithful join (notably the 8290 0x0201/0x024a observation). */
    return a == b || a == 0xFFFFu || b == 0xFFFFu;
}

static Dsp54RfSignalJoinInvalid key_invalid(
    uint64_t owner_epoch, uint32_t counter_epoch, uint32_t fifo_generation,
    const Dsp54RfSignalJoinRequest *request)
{
    if (!request || !request->owner_epoch || !request->counter_epoch ||
        !request->fifo_generation)
        return DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY;
    if (owner_epoch != request->owner_epoch)
        return DSP54_RF_SIGNAL_JOIN_INVALID_OWNER_EPOCH;
    if (counter_epoch != request->counter_epoch)
        return DSP54_RF_SIGNAL_JOIN_INVALID_COUNTER_EPOCH;
    if (fifo_generation != request->fifo_generation)
        return DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_GENERATION;
    return DSP54_RF_SIGNAL_JOIN_INVALID_NONE;
}

void dsp54_rf_signal_join_init(Dsp54RfSignalJoin *join)
{
    if (join)
        memset(join, 0, sizeof *join);
}

Dsp54RfSignalJoinResult dsp54_rf_signal_join_request(
    Dsp54RfSignalJoin *join, const Dsp54RfSignalJoinRequest *request)
{
    if (!join)
        return join_result(NULL, DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);
    memset(join, 0, sizeof *join);
    /* The native counter starts at epoch 1 and the FIFO source block is
     * pre-zeroed then pre-incremented, so zero is reserved for unavailable
     * provenance rather than a valid first join key. */
    if (!request || !request->owner_epoch || !request->counter_epoch ||
        !request->fifo_generation) {
        join->invalid = 1u;
        join->invalid_reason = DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY;
        return join_sticky_result(join);
    }
    join->request = *request;
    join->request_valid = 1u;
    join->projection.request = *request;
    return join_result(join, DSP54_RF_SIGNAL_JOIN_INVALID_NONE);
}

Dsp54RfSignalJoinResult dsp54_rf_signal_join_producer(
    Dsp54RfSignalJoin *join, const Dsp54RfSignalJoinProducer *producer)
{
    Dsp54RfSignalJoinInvalid invalid;

    if (!join || !producer)
        return join_result(join,
            DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);
    if (join->invalid)
        return join_sticky_result(join);
    if (!join->request_valid)
        return join_result(join,
            DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);
    invalid = key_invalid(producer->owner_epoch,
                          producer->counter_epoch,
                          producer->fifo_generation, &join->request);
    if (invalid != DSP54_RF_SIGNAL_JOIN_INVALID_NONE)
        goto fail;
    if (!producer->physical)
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_NONPHYSICAL;
    else if (producer->fifo_dropped || producer->fifo_underrun)
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_DROP;
    else if (!arfcn_compatible(join->request.requested_arfcn,
                               producer->read_arfcn) ||
             !arfcn_compatible(join->request.requested_arfcn,
                               producer->source_arfcn))
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_ARFCN;
    else if (producer->source_qs == UINT64_MAX)
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_SOURCE_QS;
    else if (!lane_valid(producer->lane))
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_LANE;
    else {
        join->producer = *producer;
        join->producer_valid = 1u;
        join->projection.producer = *producer;
        join->projection.source_arfcn = producer->source_arfcn;
        join->invalid = 0u;
        return join_result(join, DSP54_RF_SIGNAL_JOIN_INVALID_NONE);
    }
fail:
    join->producer = *producer;
    join->projection.producer = *producer;
    join->projection.source_arfcn = producer->source_arfcn;
    join->producer_valid = 0u;
    join->invalid = 1u;
    join->invalid_reason = invalid;
    return join_result(join, invalid);
}

Dsp54RfSignalJoinResult dsp54_rf_signal_join_sample(
    Dsp54RfSignalJoin *join, const Dsp54RfSignalJoinSample *sample)
{
    Dsp54RfSignalJoinInvalid invalid;
    Dsp54RfSignalJoinProjection *projection;

    if (!join || !sample)
        return join_result(join,
            DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);
    if (join->invalid)
        return join_sticky_result(join);
    if (!join->request_valid)
        return join_result(join,
            DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY);
    if (!join->producer_valid)
        return join_result(join,
            DSP54_RF_SIGNAL_JOIN_INVALID_PRODUCER_MISSING);
    if (!sample->physical)
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_NONPHYSICAL;
    else if (sample->fifo_dropped || sample->fifo_underrun)
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_DROP;
    else {
        invalid = key_invalid(sample->owner_epoch,
                              sample->counter_epoch,
                              sample->fifo_generation, &join->request);
        if (invalid == DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_GENERATION)
            invalid = DSP54_RF_SIGNAL_JOIN_INVALID_SAMPLE_KEY;
        if (invalid != DSP54_RF_SIGNAL_JOIN_INVALID_NONE)
            goto fail;
        if (!arfcn_compatible(sample->read_arfcn,
                              join->producer.read_arfcn) ||
            !arfcn_compatible(sample->source_arfcn,
                              join->producer.source_arfcn)) {
            join->projection.source_arfcn = sample->source_arfcn;
            invalid = DSP54_RF_SIGNAL_JOIN_INVALID_ARFCN;
        }
    }
    if (invalid == DSP54_RF_SIGNAL_JOIN_INVALID_NONE &&
        !lane_valid(sample->lane))
        invalid = DSP54_RF_SIGNAL_JOIN_INVALID_LANE;
    else if (invalid == DSP54_RF_SIGNAL_JOIN_INVALID_NONE) {
        projection = &join->projection;
        projection->source_arfcn = sample->source_arfcn;
        if (!projection->sample_count) {
            if (sample->source_qs != join->producer.source_qs ||
                sample->lane != join->producer.lane)
                invalid = sample->source_qs != join->producer.source_qs
                        ? DSP54_RF_SIGNAL_JOIN_INVALID_SOURCE_QS
                        : DSP54_RF_SIGNAL_JOIN_INVALID_LANE;
            else {
                projection->first_source_qs = sample->source_qs;
                projection->last_source_qs = sample->source_qs;
                projection->first_source_fn = sample->source_fn;
                projection->last_source_fn = sample->source_fn;
                projection->first_source_pos = sample->source_pos;
                projection->last_source_pos = sample->source_pos;
                projection->first_lane = sample->lane;
                projection->last_lane = sample->lane;
                projection->sample_count = 1u;
                return join_result(join,
                    DSP54_RF_SIGNAL_JOIN_INVALID_NONE);
            }
        } else if (sample->source_qs != projection->last_source_qs + 1u) {
            invalid = DSP54_RF_SIGNAL_JOIN_INVALID_SOURCE_QS;
        } else if (sample->lane != lane_flip(projection->last_lane)) {
            invalid = DSP54_RF_SIGNAL_JOIN_INVALID_LANE;
        } else {
            projection->last_source_qs = sample->source_qs;
            projection->last_source_fn = sample->source_fn;
            projection->last_source_pos = sample->source_pos;
            projection->last_lane = sample->lane;
            ++projection->sample_count;
            return join_result(join, DSP54_RF_SIGNAL_JOIN_INVALID_NONE);
        }
    }
fail:
    join->invalid = 1u;
    join->invalid_reason = invalid;
    return join_result(join, invalid);
}

int dsp54_rf_signal_join_trace_enabled(void)
{
    static int initialized;
    static int enabled;

    if (!initialized) {
        const char *value = getenv("DSP54_FCCH_REQUEST_JOIN");
        initialized = 1;
        enabled = value && *value && strcmp(value, "0") != 0;
    }
    return enabled;
}

static int parse_join_bound(const char *text, uint64_t *value)
{
    char *end;
    unsigned long long parsed;

    if (!text || !*text || text[0] == '+' || text[0] == '-' ||
        isspace((unsigned char)text[0]))
        return 0;
    errno = 0;
    end = NULL;
    parsed = strtoull(text, &end, 0);
    if (errno == ERANGE || end == text || !end || *end != '\0')
        return 0;
    *value = (uint64_t)parsed;
    return 1;
}

int dsp54_rf_signal_join_in_window(uint64_t request_host_cycle,
                                   const char *after_text,
                                   const char *until_text)
{
    uint64_t after = 0u;
    uint64_t until = UINT64_MAX;
    int have_after = after_text != NULL;
    int have_until = until_text != NULL;

    if ((have_after && !parse_join_bound(after_text, &after)) ||
        (have_until && !parse_join_bound(until_text, &until)) ||
        (have_after && have_until && after > until))
        return 0;
    return (!have_after || request_host_cycle >= after) &&
           (!have_until || request_host_cycle <= until);
}

int dsp54_rf_signal_join_admitted(uint64_t request_host_cycle)
{
    static int initialized;
    static int valid;
    static int have_after;
    static int have_until;
    static uint64_t after;
    static uint64_t until;
    const char *after_text;
    const char *until_text;

    if (!initialized) {
        after_text = getenv("DSP54_FCCH_REQUEST_JOIN_AFTER");
        until_text = getenv("DSP54_FCCH_REQUEST_JOIN_UNTIL");
        have_after = after_text != NULL;
        have_until = until_text != NULL;
        valid = (!have_after || parse_join_bound(after_text, &after)) &&
                (!have_until || parse_join_bound(until_text, &until)) &&
                (!have_after || !have_until || after <= until);
        initialized = 1;
    }
    if (!valid)
        return 0;
    return (!have_after || request_host_cycle >= after) &&
           (!have_until || request_host_cycle <= until);
}

void dsp54_rf_signal_join_trace(const Dsp54RfSignalJoin *join,
                                uint32_t source_block, const char *phase)
{
    static unsigned trace_count;
    const Dsp54RfSignalJoinProjection *projection;
    const Dsp54RfSignalJoinProducer *producer;

    if (!join || !dsp54_rf_signal_join_trace_enabled() ||
        trace_count >= 4096u)
        return;
    projection = &join->projection;
    producer = &join->producer;
    fprintf(stderr,
            "[dsp54] RF-SIGNAL-JOIN #%u phase=%s owner=%llu counter=%u "
            "gen=%u block=%u req_mono=%llu prod_mono=%llu "
            "host=%llu kind=%u req_arfcn=0x%04x read_arfcn=0x%04x src_arfcn=0x%04x "
            "qs=%llu..%llu fn=%u..%u pos=%u..%u lane=%c..%c "
            "samples=%u valid=%u invalid=%s\n",
            ++trace_count, phase ? phase : "-",
            (unsigned long long)join->request.owner_epoch,
            join->request.counter_epoch, join->request.fifo_generation,
            source_block,
            (unsigned long long)join->request.request_mono,
            (unsigned long long)producer->producer_mono,
            (unsigned long long)join->request.request_host_cycle,
            join->request.kind,
            join->request.requested_arfcn,
            producer->read_arfcn,
            projection->source_arfcn,
            (unsigned long long)projection->first_source_qs,
            (unsigned long long)projection->last_source_qs,
            projection->first_source_fn, projection->last_source_fn,
            projection->first_source_pos, projection->last_source_pos,
            projection->first_lane ? projection->first_lane : '-',
            projection->last_lane ? projection->last_lane : '-',
            projection->sample_count,
            (!join->invalid && join->request_valid &&
             join->producer_valid) ? 1u : 0u,
            dsp54_rf_signal_join_invalid_name(join->invalid_reason));
}

#define DSP54_FCCH_PHASE_TRACE_DEFAULT_MAX 256u
#define DSP54_FCCH_PHASE_TRACE_MAX_LIMIT 4096u

typedef struct Dsp54FcchPhaseTraceState {
    int configured;
    int enabled;
    int have_after;
    int have_until;
    uint64_t after;
    uint64_t until;
    unsigned max;
    uint32_t kind_mask;
    unsigned emitted;
    int have_last;
    Dsp54FcchPhaseTraceEvent last;
    char last_reason[64];
    char last_failure[64];
} Dsp54FcchPhaseTraceState;

static Dsp54FcchPhaseTraceState g_fcch_phase_trace;

static const char *fcch_phase_trace_kind_name(
    Dsp54FcchPhaseTraceKind kind);

static int fcch_phase_trace_parse_kinds(const char *text, uint32_t *mask)
{
    const char *cursor = text;
    uint32_t parsed = 0u;

    if (!cursor || !*cursor || !mask)
        return 0;
    while (*cursor) {
        const char *start = cursor;
        size_t length;
        unsigned kind;
        int matched = 0;

        while (*cursor && *cursor != ',')
            ++cursor;
        length = (size_t)(cursor - start);
        if (!length)
            return 0;
        for (kind = 0u; kind <= DSP54_FCCH_PHASE_TRACE_ORIGIN_LATCH; ++kind) {
            const char *name = fcch_phase_trace_kind_name(
                (Dsp54FcchPhaseTraceKind)kind);
            if (strlen(name) == length && memcmp(start, name, length) == 0) {
                parsed |= UINT32_C(1) << kind;
                matched = 1;
                break;
            }
        }
        if (!matched)
            return 0;
        if (*cursor == ',') {
            ++cursor;
            if (!*cursor)
                return 0;
        }
    }
    if (!parsed)
        return 0;
    *mask = parsed;
    return 1;
}

#if defined(DSP54_TEST_HOOKS)
void dsp54_rf_signal_join_fcch_phase_trace_test_reset(void)
{
    memset(&g_fcch_phase_trace, 0, sizeof g_fcch_phase_trace);
}
#endif

static int fcch_phase_trace_env_enabled(const char *text)
{
    uint64_t value;

    return parse_join_bound(text, &value) && value != 0u;
}

void dsp54_rf_signal_join_fcch_phase_trace_prepare(void)
{
    const char *private_obs;
    const char *trace;
    const char *after;
    const char *until;
    const char *maximum;
    const char *kinds;
    uint64_t value;

    if (g_fcch_phase_trace.configured)
        return;
    memset(&g_fcch_phase_trace, 0, sizeof g_fcch_phase_trace);
    g_fcch_phase_trace.configured = 1;
    g_fcch_phase_trace.max = DSP54_FCCH_PHASE_TRACE_DEFAULT_MAX;
    g_fcch_phase_trace.kind_mask = UINT32_MAX;
    private_obs = getenv("DSP54_PRIVATE_OBS");
    trace = getenv("DSP54_FCCH_PHASE_TRACE");
    g_fcch_phase_trace.enabled =
        fcch_phase_trace_env_enabled(private_obs) &&
        fcch_phase_trace_env_enabled(trace);
    if (!g_fcch_phase_trace.enabled)
        return;

    after = getenv("DSP54_FCCH_PHASE_TRACE_AFTER");
    until = getenv("DSP54_FCCH_PHASE_TRACE_UNTIL");
    maximum = getenv("DSP54_FCCH_PHASE_TRACE_MAX");
    kinds = getenv("DSP54_FCCH_PHASE_TRACE_KINDS");
    g_fcch_phase_trace.have_after = after != NULL;
    g_fcch_phase_trace.have_until = until != NULL;
    if ((g_fcch_phase_trace.have_after &&
         !parse_join_bound(after, &g_fcch_phase_trace.after)) ||
        (g_fcch_phase_trace.have_until &&
         !parse_join_bound(until, &g_fcch_phase_trace.until)) ||
        (g_fcch_phase_trace.have_after && g_fcch_phase_trace.have_until &&
         g_fcch_phase_trace.after > g_fcch_phase_trace.until)) {
        g_fcch_phase_trace.enabled = 0;
        return;
    }
    if (maximum != NULL) {
        if (!parse_join_bound(maximum, &value) || value == 0u) {
            g_fcch_phase_trace.enabled = 0;
            return;
        }
        g_fcch_phase_trace.max = value > DSP54_FCCH_PHASE_TRACE_MAX_LIMIT
            ? DSP54_FCCH_PHASE_TRACE_MAX_LIMIT : (unsigned)value;
    }
    if (kinds && !fcch_phase_trace_parse_kinds(
                     kinds, &g_fcch_phase_trace.kind_mask))
        g_fcch_phase_trace.enabled = 0;
}

int dsp54_rf_signal_join_fcch_phase_trace_enabled(void)
{
    dsp54_rf_signal_join_fcch_phase_trace_prepare();
    return g_fcch_phase_trace.enabled;
}

int dsp54_rf_signal_join_fcch_phase_trace_in_window(
    uint64_t host_cycle, const char *after_text, const char *until_text)
{
    return dsp54_rf_signal_join_in_window(host_cycle, after_text,
                                          until_text);
}

int dsp54_rf_signal_join_fcch_phase_trace_admitted(uint64_t host_cycle)
{
    dsp54_rf_signal_join_fcch_phase_trace_prepare();
    if (!g_fcch_phase_trace.enabled)
        return 0;
    return (!g_fcch_phase_trace.have_after ||
            host_cycle >= g_fcch_phase_trace.after) &&
           (!g_fcch_phase_trace.have_until ||
            host_cycle <= g_fcch_phase_trace.until);
}

static const char *fcch_phase_trace_kind_name(
    Dsp54FcchPhaseTraceKind kind)
{
    static const char *const names[] = {
        "detector-reset", "candidate", "anchor-published",
        "anchor-invalidated", "pa09-query", "defer-arm", "defer-roll",
        "defer-release", "defer-invalidate", "pa09-stage", "pa09-commit",
        "origin-latch"
    };

    return (unsigned)kind < sizeof names / sizeof names[0]
        ? names[kind] : "unknown";
}

static const char *fcch_phase_disposition_name(
    Dsp54FcchPhaseDisposition disposition)
{
    static const char *const names[] = {
        "none", "query-valid", "staged", "committed", "deferred",
        "fallback", "rejected", "pending", "invalidated", "rolled"
    };

    return (unsigned)disposition < sizeof names / sizeof names[0]
        ? names[disposition] : "unknown";
}

static int fcch_phase_trace_key_equal(
    const Dsp54FcchPhaseTraceEvent *event)
{
    const Dsp54FcchPhaseTraceEvent *last = &g_fcch_phase_trace.last;
    const char *reason = event->reason ? event->reason : "";
    const char *failure = event->failure_reason ? event->failure_reason : "";

    if (!g_fcch_phase_trace.have_last || last->kind != event->kind)
        return 0;

    /* Ignore incidental cadence timestamps, but retain phase coordinates
     * and delivery metadata so transaction transitions stay distinguishable. */
    if (event->kind == DSP54_FCCH_PHASE_TRACE_PA09_QUERY)
        return last->period_qs == event->period_qs &&
               last->residual_qs == event->residual_qs &&
               last->request_qs == event->request_qs &&
               last->origin_qs == event->origin_qs &&
               last->source_window_qs == event->source_window_qs &&
               last->projected_qs == event->projected_qs &&
               last->target_qs == event->target_qs &&
               last->fifo_first_qs == event->fifo_first_qs &&
               last->fifo_last_qs == event->fifo_last_qs &&
               last->fifo_generation == event->fifo_generation &&
               last->request_owner_epoch == event->request_owner_epoch &&
               last->request_counter_epoch == event->request_counter_epoch &&
               last->request_stream_epoch == event->request_stream_epoch &&
               last->request_arfcn == event->request_arfcn &&
               last->request_identity_valid == event->request_identity_valid &&
               last->origin_valid == event->origin_valid &&
               last->live_owner_epoch == event->live_owner_epoch &&
               last->live_counter_epoch == event->live_counter_epoch &&
               last->live_stream_epoch == event->live_stream_epoch &&
               last->live_arfcn == event->live_arfcn &&
               last->disposition == event->disposition &&
               last->owner_epoch == event->owner_epoch &&
               last->counter_epoch == event->counter_epoch &&
               last->stream_epoch == event->stream_epoch &&
               last->arfcn == event->arfcn &&
               last->status == event->status &&
               last->valid == event->valid &&
               last->physical == event->physical &&
               strcmp(g_fcch_phase_trace.last_reason, reason) == 0 &&
               strcmp(g_fcch_phase_trace.last_failure, failure) == 0;

    /* Run resets may observe a different accepted anchor coordinate while
     * retaining the same lifecycle state.  The anchor publication event is
     * the coordinate-bearing record; repeated reset reasons must not consume
     * the bounded diagnostic cap. */
    if (event->kind == DSP54_FCCH_PHASE_TRACE_DETECTOR_RESET)
        return last->owner_epoch == event->owner_epoch &&
               last->counter_epoch == event->counter_epoch &&
               last->stream_epoch == event->stream_epoch &&
               last->arfcn == event->arfcn &&
               last->status == event->status &&
               last->valid == event->valid &&
               last->physical == event->physical &&
               strcmp(g_fcch_phase_trace.last_reason, reason) == 0 &&
               strcmp(g_fcch_phase_trace.last_failure, failure) == 0;

    return last->qs == event->qs &&
           last->window_qs == event->window_qs &&
           last->request_qs == event->request_qs &&
           last->origin_qs == event->origin_qs &&
           last->source_window_qs == event->source_window_qs &&
           last->projected_qs == event->projected_qs &&
           last->target_qs == event->target_qs &&
           last->old_target_qs == event->old_target_qs &&
           last->fifo_first_qs == event->fifo_first_qs &&
           last->fifo_last_qs == event->fifo_last_qs &&
           last->fifo_generation == event->fifo_generation &&
           last->request_owner_epoch == event->request_owner_epoch &&
           last->request_counter_epoch == event->request_counter_epoch &&
           last->request_stream_epoch == event->request_stream_epoch &&
           last->request_arfcn == event->request_arfcn &&
           last->request_identity_valid == event->request_identity_valid &&
           last->origin_valid == event->origin_valid &&
           last->valid_until_qs == event->valid_until_qs &&
           last->period_qs == event->period_qs &&
           last->residual_qs == event->residual_qs &&
           last->delta_qs == event->delta_qs &&
           last->owner_epoch == event->owner_epoch &&
           last->counter_epoch == event->counter_epoch &&
           last->stream_epoch == event->stream_epoch &&
           last->arfcn == event->arfcn &&
           last->live_owner_epoch == event->live_owner_epoch &&
           last->live_counter_epoch == event->live_counter_epoch &&
           last->live_stream_epoch == event->live_stream_epoch &&
           last->live_arfcn == event->live_arfcn &&
           last->bts_clock_qs == event->bts_clock_qs &&
           last->bts_phase_qs == event->bts_phase_qs &&
           last->bts_emit_qs == event->bts_emit_qs &&
           last->source_current_qs == event->source_current_qs &&
           last->acquisition_generation == event->acquisition_generation &&
           last->detector_generation == event->detector_generation &&
           last->fifo_count_before == event->fifo_count_before &&
           last->fifo_count_after == event->fifo_count_after &&
           last->fifo_dropped_before == event->fifo_dropped_before &&
           last->fifo_dropped_after == event->fifo_dropped_after &&
           last->fifo_underruns_before == event->fifo_underruns_before &&
           last->fifo_underruns_after == event->fifo_underruns_after &&
           last->block_physical == event->block_physical &&
           last->block_capture == event->block_capture &&
           last->block_diagnostic == event->block_diagnostic &&
           last->block_source_type == event->block_source_type &&
           last->source_window_valid == event->source_window_valid &&
           last->phase_residual_q4 == event->phase_residual_q4 &&
           last->confidence == event->confidence &&
           last->status == event->status &&
           last->disposition == event->disposition &&
           last->valid == event->valid &&
           last->physical == event->physical &&
           strcmp(g_fcch_phase_trace.last_reason, reason) == 0 &&
           strcmp(g_fcch_phase_trace.last_failure, failure) == 0;
}

void dsp54_rf_signal_join_fcch_phase_trace_observe(
    const Dsp54FcchPhaseTraceEvent *event)
{
    const char *reason, *failure;

    /* Callers prepare this observer from setup/lifecycle seams.  Keeping the
     * function non-lazy is intentional: no getenv() or formatter runs on a
     * normal physical sample transition unless the observer was prepared. */
    if (!event || !g_fcch_phase_trace.configured ||
        !g_fcch_phase_trace.enabled ||
        !dsp54_rf_signal_join_fcch_phase_trace_admitted(event->host_cycle) ||
        (g_fcch_phase_trace.kind_mask != UINT32_MAX &&
         ((unsigned)event->kind >= 32u ||
          !(g_fcch_phase_trace.kind_mask &
            (UINT32_C(1) << (unsigned)event->kind)))) ||
        g_fcch_phase_trace.emitted >= g_fcch_phase_trace.max ||
        fcch_phase_trace_key_equal(event))
        return;
    g_fcch_phase_trace.last = *event;
    reason = event->reason ? event->reason : "-";
    failure = event->failure_reason ? event->failure_reason : "none";
    strncpy(g_fcch_phase_trace.last_reason, reason,
            sizeof g_fcch_phase_trace.last_reason - 1u);
    g_fcch_phase_trace.last_reason[
        sizeof g_fcch_phase_trace.last_reason - 1u] = '\0';
    strncpy(g_fcch_phase_trace.last_failure, failure,
            sizeof g_fcch_phase_trace.last_failure - 1u);
    g_fcch_phase_trace.last_failure[
        sizeof g_fcch_phase_trace.last_failure - 1u] = '\0';
    g_fcch_phase_trace.have_last = 1;
    ++g_fcch_phase_trace.emitted;
    fprintf(stderr,
            "[dsp54] FCCH-PHASE-TRACE #%u event=%s host=%llu "
            "mono=%llu dsp=%llu qs=%llu window=%llu valid_until=%llu "
            "request=%llu origin=%llu source_window=%llu projected=%llu "
            "target=%llu old_target=%llu fifo_qs=%llu..%llu fifo_gen=%u "
            "request_id_valid=%u request_id=%llu/%u/%u/%04x "
            "origin_valid=%u live_id=%llu/%u/%u/%04x "
            "bts_clock=%llu bts_phase=%llu bts_emit=%llu source_current=%llu "
            "acq_gen=%llu detector_gen=%llu "
            "block=%u/%u/%u/%u window_ok=%u fifo_count=%u..%u "
            "drop=%u..%u underrun=%u..%u "
            "residual=%lld period=%llu delta=%lld owner=%llu counter=%u "
            "stream=%u arfcn=%04x phase_q4=%d confidence=%u status=%d "
            "valid=%u physical=%u disposition=%s failure=%s reason=%s\n",
            g_fcch_phase_trace.emitted,
            fcch_phase_trace_kind_name(event->kind),
            (unsigned long long)event->host_cycle,
            (unsigned long long)event->mono_cycles,
            (unsigned long long)event->dsp_steps,
            (unsigned long long)event->qs,
            (unsigned long long)event->window_qs,
            (unsigned long long)event->valid_until_qs,
            (unsigned long long)event->request_qs,
            (unsigned long long)event->origin_qs,
            (unsigned long long)event->source_window_qs,
            (unsigned long long)event->projected_qs,
            (unsigned long long)event->target_qs,
            (unsigned long long)event->old_target_qs,
            (unsigned long long)event->fifo_first_qs,
            (unsigned long long)event->fifo_last_qs,
            event->fifo_generation,
            (unsigned)event->request_identity_valid,
            (unsigned long long)event->request_owner_epoch,
            event->request_counter_epoch, event->request_stream_epoch,
            event->request_arfcn,
            (unsigned)event->origin_valid,
            (unsigned long long)event->live_owner_epoch,
            event->live_counter_epoch, event->live_stream_epoch,
            event->live_arfcn,
            (unsigned long long)event->bts_clock_qs,
            (unsigned long long)event->bts_phase_qs,
            (unsigned long long)event->bts_emit_qs,
            (unsigned long long)event->source_current_qs,
            (unsigned long long)event->acquisition_generation,
            (unsigned long long)event->detector_generation,
            event->block_physical, event->block_capture,
            event->block_diagnostic, event->block_source_type,
            event->source_window_valid,
            event->fifo_count_before, event->fifo_count_after,
            event->fifo_dropped_before, event->fifo_dropped_after,
            event->fifo_underruns_before, event->fifo_underruns_after,
            (long long)event->residual_qs,
            (unsigned long long)event->period_qs,
            (long long)event->delta_qs,
            (unsigned long long)event->owner_epoch,
            event->counter_epoch, event->stream_epoch,
            event->arfcn, event->phase_residual_q4,
            event->confidence, event->status,
            (unsigned)event->valid, (unsigned)event->physical,
            fcch_phase_disposition_name(event->disposition), failure, reason);
}

const char *dsp54_rf_signal_join_invalid_name(
    Dsp54RfSignalJoinInvalid invalid)
{
    switch (invalid) {
    case DSP54_RF_SIGNAL_JOIN_INVALID_NONE: return "none";
    case DSP54_RF_SIGNAL_JOIN_INVALID_REQUEST_KEY: return "request-key";
    case DSP54_RF_SIGNAL_JOIN_INVALID_OWNER_EPOCH: return "owner-epoch";
    case DSP54_RF_SIGNAL_JOIN_INVALID_COUNTER_EPOCH: return "counter-epoch";
    case DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_GENERATION: return "fifo-generation";
    case DSP54_RF_SIGNAL_JOIN_INVALID_PRODUCER_MISSING: return "producer-missing";
    case DSP54_RF_SIGNAL_JOIN_INVALID_NONPHYSICAL: return "nonphysical";
    case DSP54_RF_SIGNAL_JOIN_INVALID_FIFO_DROP: return "fifo-drop";
    case DSP54_RF_SIGNAL_JOIN_INVALID_ARFCN: return "arfcn";
    case DSP54_RF_SIGNAL_JOIN_INVALID_SOURCE_QS: return "source-qs";
    case DSP54_RF_SIGNAL_JOIN_INVALID_LANE: return "lane";
    case DSP54_RF_SIGNAL_JOIN_INVALID_SAMPLE_KEY: return "sample-key";
    default: return "unknown";
    }
}

#define DSP54_FCCH_ELIGIBILITY_TRACE_DEFAULT_MAX 256u
#define DSP54_FCCH_ELIGIBILITY_TRACE_MAX_LIMIT 4096u

typedef struct Dsp54FcchEligibilityTraceState {
    int configured;
    int enabled;
    int have_after;
    int have_until;
    uint64_t after;
    uint64_t until;
    unsigned max;
    unsigned emitted;
    int have_last;
    Dsp54FcchEligibilityEvent last;
    char last_reason[64];
} Dsp54FcchEligibilityTraceState;

static Dsp54FcchEligibilityTraceState g_fcch_eligibility_trace;

static void dsp54_rf_signal_join_fcch_eligibility_prepare(void)
{
    const char *private_obs;
    const char *trace;
    const char *maximum;
    uint64_t value;

    if (g_fcch_eligibility_trace.configured)
        return;
    memset(&g_fcch_eligibility_trace, 0,
           sizeof g_fcch_eligibility_trace);
    g_fcch_eligibility_trace.configured = 1;
    g_fcch_eligibility_trace.max =
        DSP54_FCCH_ELIGIBILITY_TRACE_DEFAULT_MAX;
    private_obs = getenv("DSP54_PRIVATE_OBS");
    trace = getenv("DSP54_FCCH_ELIGIBILITY_TRACE");
    g_fcch_eligibility_trace.enabled =
        parse_join_bound(private_obs, &value) && value != 0u &&
        parse_join_bound(trace, &value) && value != 0u;
    if (!g_fcch_eligibility_trace.enabled)
        return;
    {
        const char *after = getenv("DSP54_FCCH_ELIGIBILITY_TRACE_AFTER");
        const char *until = getenv("DSP54_FCCH_ELIGIBILITY_TRACE_UNTIL");

        g_fcch_eligibility_trace.have_after = after != NULL;
        g_fcch_eligibility_trace.have_until = until != NULL;
        if ((g_fcch_eligibility_trace.have_after &&
             !parse_join_bound(after, &g_fcch_eligibility_trace.after)) ||
            (g_fcch_eligibility_trace.have_until &&
             !parse_join_bound(until, &g_fcch_eligibility_trace.until)) ||
            (g_fcch_eligibility_trace.have_after &&
             g_fcch_eligibility_trace.have_until &&
             g_fcch_eligibility_trace.after >
                 g_fcch_eligibility_trace.until)) {
            g_fcch_eligibility_trace.enabled = 0;
            return;
        }
    }
    maximum = getenv("DSP54_FCCH_ELIGIBILITY_TRACE_MAX");
    if (maximum &&
        (!parse_join_bound(maximum, &value) || value == 0u)) {
        g_fcch_eligibility_trace.enabled = 0;
        return;
    }
    if (maximum)
        g_fcch_eligibility_trace.max =
            value > DSP54_FCCH_ELIGIBILITY_TRACE_MAX_LIMIT
                ? DSP54_FCCH_ELIGIBILITY_TRACE_MAX_LIMIT
                : (unsigned)value;
}

int dsp54_rf_signal_join_fcch_eligibility_in_window(
    uint64_t host_cycle, const char *after_text, const char *until_text)
{
    return dsp54_rf_signal_join_in_window(host_cycle, after_text,
                                          until_text);
}

int dsp54_rf_signal_join_fcch_eligibility_trace_enabled(void)
{
    dsp54_rf_signal_join_fcch_eligibility_prepare();
    return g_fcch_eligibility_trace.enabled;
}

static int fcch_eligibility_trace_key_equal(
    const Dsp54FcchEligibilityEvent *event)
{
    const Dsp54FcchEligibilityEvent *last =
        &g_fcch_eligibility_trace.last;
    const char *reason = event->reason ? event->reason : "";

    if (!g_fcch_eligibility_trace.have_last ||
        strcmp(g_fcch_eligibility_trace.last_reason, reason) != 0)
        return 0;
    /* Do not key on source_qs: repeated invalid words from the same physical
     * state are one diagnostic condition, while a provenance/status/source
     * transition remains visible. */
    return last->owner_epoch == event->owner_epoch &&
           last->counter_epoch == event->counter_epoch &&
           last->capture_epoch == event->capture_epoch &&
           last->fifo_generation == event->fifo_generation &&
           last->fifo_dropped == event->fifo_dropped &&
           last->fifo_underruns == event->fifo_underruns &&
           last->arfcn == event->arfcn &&
           last->source_arfcn == event->source_arfcn &&
           last->status == event->status &&
           last->source == event->source &&
           last->burst == event->burst &&
           last->lane == event->lane;
}

void dsp54_rf_signal_join_fcch_eligibility_observe(
    const Dsp54FcchEligibilityEvent *event)
{
    const char *reason;

    if (!event ||
        !dsp54_rf_signal_join_fcch_eligibility_trace_enabled() ||
        (g_fcch_eligibility_trace.have_after &&
         event->host_cycle < g_fcch_eligibility_trace.after) ||
        (g_fcch_eligibility_trace.have_until &&
         event->host_cycle > g_fcch_eligibility_trace.until) ||
        g_fcch_eligibility_trace.emitted >=
            g_fcch_eligibility_trace.max ||
        fcch_eligibility_trace_key_equal(event))
        return;
    g_fcch_eligibility_trace.last = *event;
    reason = event->reason ? event->reason : "unknown";
    strncpy(g_fcch_eligibility_trace.last_reason, reason,
            sizeof g_fcch_eligibility_trace.last_reason - 1u);
    g_fcch_eligibility_trace.last_reason[
        sizeof g_fcch_eligibility_trace.last_reason - 1u] = '\0';
    g_fcch_eligibility_trace.have_last = 1;
    ++g_fcch_eligibility_trace.emitted;
    fprintf(stderr,
            "[dsp54] FCCH-ELIGIBILITY #%u host=%llu reason=%s owner=%llu "
            "counter=%u capture=%u fifo=%u drop=%u underrun=%u "
            "arfcn=%04x source_arfcn=%04x qs=%llu status=%04x "
            "source=%u burst=%c lane=%c\n",
            g_fcch_eligibility_trace.emitted,
            (unsigned long long)event->host_cycle, reason,
            (unsigned long long)event->owner_epoch,
            event->counter_epoch, event->capture_epoch,
            event->fifo_generation, event->fifo_dropped,
            event->fifo_underruns, event->arfcn, event->source_arfcn,
            (unsigned long long)event->source_qs, event->status,
            event->source, event->burst ? event->burst : '-',
            event->lane ? event->lane : '-');
}
