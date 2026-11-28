#include "dsp54_diag_edge_io.h"
#include "dsp/c54x/dsp54_bridge_diag.h"
#include "dsp/c54x/dct3_dsp54.h"
#include "dsp/mdi/mdi.h"
#include "harness/diagnostics/contract.h"

#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static Dsp54DiagEdgeConfig g_config;
static int g_config_initialized;

static int g_daramtrace_initialized;
static int g_daramtrace_on;
static int g_daramtrace_raw;
static Dsp54DaramTraceRange g_daramtrace_ranges[DSP54_DARAMTRACE_MAX_RANGES];
static unsigned g_daramtrace_range_count;
static uint64_t g_daramtrace_max;
static uint64_t g_daramtrace_emitted;
static int g_daramtrace_saturated;
static int g_daramtrace_after_0060;
static uint64_t g_daramtrace_after_n;
static int g_found2627_initialized;
static int g_found2627_on;
static unsigned g_found2627_max = 1u;
static uint64_t g_found2627_n;
static int g_found2627_saturated;
static int g_first_op80_producer_emitted;
static uint64_t g_cobba_producer_word_emitted;

/* The standalone edge-I/O test links this file without bridge_diag.c.  Use
 * the shared private policy whenever it is present, with an env-only fallback
 * for that intentionally narrow formatter/parser closure. */
extern int dsp54_diag_private_observation_enabled(void)
    __attribute__((weak));

static int edge_private_observation_enabled(void)
{
    const char *text;

    if (dsp54_diag_private_observation_enabled)
        return dsp54_diag_private_observation_enabled();
    text = getenv("DSP54_PRIVATE_OBS");
    return text && *text && strtol(text, NULL, 0) != 0;
}

static int parse_u64(const char *text, uint64_t *out)
{
    char *end = NULL;
    unsigned long long value;

    if (!text || !*text || *text == '+' || *text == '-' || *text <= ' ')
        return 0;
    errno = 0;
    value = strtoull(text, &end, 0);
    if (end == text || *end != '\0' || errno == ERANGE)
        return 0;
    if (out)
        *out = (uint64_t)value;
    return 1;
}

static int parse_u32(const char *text, const char **end, uint32_t *out)
{
    char *parsed_end = NULL;
    unsigned long long value;

    if (!text || !*text || *text == '+' || *text == '-' || *text <= ' ')
        return 0;
    errno = 0;
    value = strtoull(text, &parsed_end, 0);
    if (parsed_end == text || *parsed_end == '-' || errno == ERANGE ||
        value > UINT32_MAX)
        return 0;
    if (end)
        *end = parsed_end;
    if (out)
        *out = (uint32_t)value;
    return 1;
}

static int parse_pair(const char *text, uint32_t *lo, uint32_t *hi)
{
    const char *end;
    uint32_t first, second;

    if (!parse_u32(text, &end, &first) || *end != ',' ||
        !parse_u32(end + 1, &end, &second) || *end || first > second)
        return 0;
    *lo = first;
    *hi = second;
    return 1;
}

static int parse_u16_range_text(const char *text, const char **end,
                                uint32_t *out)
{
    char *parsed_end = NULL;
    unsigned long value;

    if (!text || !*text || *text == '+' || *text == '-')
        return 0;
    errno = 0;
    value = strtoul(text, &parsed_end, 0);
    if (parsed_end == text || errno == ERANGE || value > UINT16_MAX)
        return 0;
    if (end)
        *end = parsed_end;
    *out = (uint32_t)value;
    return 1;
}

static int parse_daramtrace_hyphen_list(const char *text,
                                       Dsp54DiagEdgeConfig *config)
{
    char copy[512];
    char *save = NULL;
    char *token;
    Dsp54DiagEdgeRange ranges[DSP54_DIAG_EDGE_MAX_RANGES];
    unsigned range_count = 0u;

    if (!text || !*text || strlen(text) >= sizeof copy)
        return 0;
    if (*text == ',' || *text == ';')
        return 0;
    size_t text_len = strlen(text);
    if (text[text_len - 1u] == ',' || text[text_len - 1u] == ';')
        return 0;
    for (size_t i = 1u; i < text_len; ++i)
        if ((text[i] == ',' || text[i] == ';') &&
            (text[i - 1u] == ',' || text[i - 1u] == ';'))
            return 0;
    memcpy(copy, text, strlen(text) + 1u);
    token = strtok_r(copy, ",;", &save);
    while (token) {
        char *dash = strchr(token, '-');
        const char *end;
        uint32_t lo, hi;

        while (*token && (*token == ' ' || *token == '\t'))
            ++token;
        if (!dash || dash == token)
            return 0;
        *dash++ = '\0';
        if (!parse_u16_range_text(token, &end, &lo) || *end != '\0' ||
            !parse_u16_range_text(dash, &end, &hi) || *end != '\0' ||
            lo > hi || range_count >= DSP54_DIAG_EDGE_MAX_RANGES)
            return 0;
        ranges[range_count++] = (Dsp54DiagEdgeRange){lo, hi};
        token = strtok_r(NULL, ",;", &save);
    }
    if (range_count == 0u)
        return 0;
    memcpy(config->daramtrace_ranges, ranges,
           range_count * sizeof ranges[0]);
    config->daramtrace_range_count = range_count;
    return 1;
}

static int parse_daramtrace_legacy(const char *text,
                                   Dsp54DiagEdgeConfig *config)
{
    const char *end;
    uint32_t lo, hi;

    if (!parse_u16_range_text(text, &end, &lo))
        return 0;
    hi = lo;
    if (*end == ',') {
        if (!parse_u16_range_text(end + 1, &end, &hi))
            return 0;
    }
    if (*end != '\0' || lo > hi)
        return 0;
    config->daramtrace_ranges[0] = (Dsp54DiagEdgeRange){lo, hi};
    config->daramtrace_range_count = 1u;
    return 1;
}

static void parse_gate(const char *after_name, const char *until_name,
                       Dsp54DiagEdgeGate *gate)
{
    const char *after = getenv(after_name);
    const char *until = getenv(until_name);

    gate->valid = 1;
    if (after) {
        gate->has_after = 1;
        if (!parse_u64(after, &gate->after))
            gate->valid = 0;
    }
    if (until) {
        gate->has_until = 1;
        if (!parse_u64(until, &gate->until))
            gate->valid = 0;
    }
    if (gate->valid && gate->has_after && gate->has_until &&
        gate->after > gate->until)
        gate->valid = 0;
}

static int edge_gate_admit(const Dsp54DiagEdgeGate *gate, uint64_t value)
{
    if (!gate->valid)
        return 0;
    if (gate->has_after && value < gate->after)
        return 0;
    if (gate->has_until && value > gate->until)
        return 0;
    return 1;
}

static void config_init(void)
{
    const char *text;
    const char *max_text;
    uint64_t number;
    unsigned long parsed_max;

    if (g_config_initialized)
        return;
    g_config_initialized = 1;
    memset(&g_config, 0, sizeof g_config);

    text = getenv("DSP54_DARAMREADTRACE");
    if (text && *text && parse_pair(text, &g_config.daramread_lo,
                                    &g_config.daramread_hi) &&
        g_config.daramread_hi <= UINT16_MAX) {
        g_config.daramread_max = 1024u;
        text = getenv("DSP54_DARAMREADTRACE_PC");
        if (text && *text) {
            if (!parse_pair(text, &g_config.daramread_pc_lo,
                            &g_config.daramread_pc_hi) ||
                g_config.daramread_pc_hi > UINT16_MAX)
                goto skip_daramread;
            g_config.daramread_pc_filter = 1;
        }
        max_text = getenv("DSP54_DARAMREADTRACE_MAX");
        if (max_text && *max_text) {
            if (!parse_u64(max_text, &number))
                goto skip_daramread;
            g_config.daramread_max = number;
        }
        g_config.daramread_on = 1;
    }
skip_daramread:
    parse_gate("DSP54_DARAMREADTRACE_AFTER", "DSP54_DARAMREADTRACE_UNTIL",
               &g_config.daramread_gate);

    text = getenv("DSP54_CTSI_ALIGNTRACE");
    g_config.alignment_on = text && *text && strtol(text, NULL, 0) != 0;
    g_config.alignment_max = 256u;
    text = getenv("DSP54_CTSI_ALIGNTRACE_MAX");
    if (text && *text) {
        unsigned long value = strtoul(text, NULL, 0);
        if (value >= 1u && value <= 4096u)
            g_config.alignment_max = (unsigned)value;
    }
    text = getenv("DSP54_CTSI_ALIGNTRACE_AFTER");
    if (text && *text) {
        g_config.alignment_has_after =
            parse_u64(text, &g_config.alignment_after);
    }
    text = getenv("DSP54_CTSI_ALIGNTRACE_UNTIL");
    if (text && *text) {
        g_config.alignment_has_until =
            parse_u64(text, &g_config.alignment_until);
    }
    if (g_config.alignment_has_after && g_config.alignment_has_until &&
        g_config.alignment_after > g_config.alignment_until)
        g_config.alignment_on = 0;

    text = getenv("DSP54_DARAMTRACE_RANGES");
    if (text && *text) {
        g_config.daramtrace_multi = 1;
        if (!parse_daramtrace_hyphen_list(text, &g_config))
            goto skip_daramtrace;
    } else {
        text = getenv("DSP54_DARAMTRACE");
        if (!text || !*text)
            goto skip_daramtrace;
        if (strchr(text, '-')) {
            g_config.daramtrace_multi = 1;
            if (!parse_daramtrace_hyphen_list(text, &g_config))
                goto skip_daramtrace;
        } else if (!parse_daramtrace_legacy(text, &g_config)) {
            goto skip_daramtrace;
        }
    }
    max_text = getenv("DSP54_DARAMTRACE_MAX");
    if (max_text && *max_text) {
        if (!parse_u64(max_text, &g_config.daramtrace_max))
            goto skip_daramtrace;
    } else {
        g_config.daramtrace_max = g_config.daramtrace_multi
            ? 131072u : UINT64_MAX;
    }
    text = getenv("DSP54_DARAMTRACE_RAW");
    g_config.daramtrace_raw = text && strtol(text, NULL, 0) != 0;
    g_config.daramtrace_on = 1;
skip_daramtrace:
    parse_gate("DSP54_DARAMTRACE_AFTER", "DSP54_DARAMTRACE_UNTIL",
               &g_config.daramtrace_gate);
    parse_gate("DSP54_P27SOURCE_AFTER", "DSP54_P27SOURCE_UNTIL",
               &g_config.p27source_gate);
    parse_gate("DSP54_P29TRACE_AFTER", "DSP54_P29TRACE_UNTIL",
               &g_config.p29trace_gate);

    text = getenv("DSP54_2627TRACE");
    g_config.found2627_on = text && *text && strtol(text, NULL, 0) != 0;
    g_config.found2627_max = 1u;
    max_text = getenv("DSP54_2627TRACE_MAX");
    if (max_text && *max_text) {
        if (!parse_u64(max_text, &number) || number == 0u)
            g_config.found2627_on = 0;
        else
            g_config.found2627_max = number;
    }

    g_config.write_rxdiff = getenv("DSP54_RXDIFFTRACE") != NULL &&
                            *getenv("DSP54_RXDIFFTRACE") != '\0';
    text = getenv("DSP54_DARAMTRACE");
    g_config.write_daramtrace = text && *text;
    text = getenv("DSP54_DARAMTRACE_RANGES");
    g_config.write_daramtrace |= text && *text;
    g_config.write_rf_window = getenv("DSP54_RF_WINDOWTRACE") != NULL ||
                               getenv("DSP54_RF_FIFOPROV_MODE2") != NULL ||
                               getenv("DSP54_RF_FIFOPROV_XCCH") != NULL;
    g_config.write_rf_mode2_prov =
        getenv("DSP54_RF_FIFOPROV_MODE2") != NULL;
    g_config.write_rf_xcch_prov = getenv("DSP54_RF_FIFOPROV_XCCH") != NULL;
    g_config.write_unknown_profile_halt =
        getenv("DSP54_UNKNOWN_PROFILE_HALT") != NULL;
    text = getenv("DSP54_195BTRACE");
    g_config.write_195b = text && *text;

    /* This is deliberately a private-observation-only admission.  It is a
     * producer-side diagnostic at the C54x data-store seam, not a mailbox
     * consumer or a functional ring read.  Accept a few historical spellings
     * while keeping one canonical knob for capture manifests. */
    text = getenv("DSP54_FIRST_OP80_PRODUCER");
    if (!text || !*text)
        text = getenv("DSP54_MDIRCV_OP80TRACE");
    if (!text || !*text)
        text = getenv("DSP54_OP80PRODUCER");
    g_config.first_op80_producer_on =
        text && *text && strtol(text, NULL, 0) != 0 &&
        edge_private_observation_enabled();

    g_config.pa09_origin_lifecycle_trace_max = 32u;
    text = getenv("DSP54_PA09_ORIGIN_LIFECYCLE_TRACE");
    g_config.pa09_origin_lifecycle_trace_on =
        text && *text && strtol(text, NULL, 0) != 0 &&
        edge_private_observation_enabled();
    max_text = getenv("DSP54_PA09_ORIGIN_LIFECYCLE_TRACE_MAX");
    if (max_text && *max_text) {
        parsed_max = strtoul(max_text, NULL, 0);
        if (!parsed_max)
            g_config.pa09_origin_lifecycle_trace_on = 0;
        else
            g_config.pa09_origin_lifecycle_trace_max =
                parsed_max > 128u ? 128u : (unsigned)parsed_max;
    }

    g_config.cobba_producer_trace_max = 128u;
    parse_gate("DSP54_COBBA_PRODUCER_TRACE_AFTER",
               "DSP54_COBBA_PRODUCER_TRACE_UNTIL",
               &g_config.cobba_producer_trace_gate);
    text = getenv("DSP54_COBBA_PRODUCER_TRACE");
    g_config.cobba_producer_trace_on =
        text && *text && strtol(text, NULL, 0) != 0 &&
        g_config.cobba_producer_trace_gate.valid &&
        g_config.cobba_producer_trace_gate.has_after &&
        g_config.cobba_producer_trace_gate.has_until;
    max_text = getenv("DSP54_COBBA_PRODUCER_TRACE_MAX");
    if (max_text && *max_text) {
        if (!parse_u64(max_text, &number) || number == 0u)
            g_config.cobba_producer_trace_on = 0;
        else
            g_config.cobba_producer_trace_max =
                number > 4096u ? 4096u : number;
    }
}

const Dsp54DiagEdgeConfig *dsp54_diag_edge_config(void)
{
    config_init();
    return &g_config;
}

int dsp54_diag_edge_p29trace_admit(uint64_t dsp_step)
{
    return edge_gate_admit(&dsp54_diag_edge_config()->p29trace_gate,
                           dsp_step);
}

void dsp54_diag_edge_config_reset(void)
{
    memset(&g_config, 0, sizeof g_config);
    g_config_initialized = 0;
    g_first_op80_producer_emitted = 0;
    g_cobba_producer_word_emitted = 0u;
}

void dsp54_diag_edge_cobba_producer_word(
    uint64_t source_qs, uint16_t word, char lane, char burst,
    uint16_t arfcn, uint32_t block, uint32_t capture_epoch,
    uint32_t capture_index, int from_capture, uint32_t fifo_count,
    uint32_t fifo_dropped)
{
    const Dsp54DiagEdgeConfig *config = dsp54_diag_edge_config();
    Dsp54DiagEdgeEvent event = {
        .kind = DSP54_DIAG_EDGE_COBBA_PRODUCER_WORD,
    };

    if (!config->cobba_producer_trace_on ||
        !edge_gate_admit(&config->cobba_producer_trace_gate, source_qs) ||
        g_cobba_producer_word_emitted >= config->cobba_producer_trace_max)
        return;
    event.data.cobba_producer_word.seq = ++g_cobba_producer_word_emitted;
    event.data.cobba_producer_word.source_qs = source_qs;
    event.data.cobba_producer_word.word = word;
    event.data.cobba_producer_word.lane = lane;
    event.data.cobba_producer_word.burst = burst;
    event.data.cobba_producer_word.arfcn = arfcn;
    event.data.cobba_producer_word.block = block;
    event.data.cobba_producer_word.capture_epoch = capture_epoch;
    event.data.cobba_producer_word.capture_index = capture_index;
    event.data.cobba_producer_word.from_capture = from_capture ? 1u : 0u;
    event.data.cobba_producer_word.fifo_count = fifo_count;
    event.data.cobba_producer_word.fifo_dropped = fifo_dropped;
    dsp54_diag_edge_emit(&event);
}

int dsp54_diag_edge_first_op80_producer_enabled(void)
{
    return dsp54_diag_edge_config()->first_op80_producer_on;
}

static int first_op80_cursor_valid(uint16_t cursor)
{
    return cursor >= MDI_D2M_FIRST_IDX && cursor <= MDI_D2M_LAST_IDX;
}

static uint16_t first_op80_ring_word(const struct Dsp54 *dsp,
                                     uint16_t cursor)
{
    unsigned rel = (unsigned)cursor - MDI_D2M_FIRST_IDX;
    return dsp54_diag_data_peek(dsp, (uint16_t)(0x0880u + rel));
}

void dsp54_diag_edge_first_op80_producer_write(struct Dsp54 *dsp,
                                               uint16_t old_tail,
                                               uint16_t new_tail)
{
    unsigned span;
    unsigned op_offset = 0u;
    uint16_t op_index = 0u;
    int found = 0;

    if (!dsp54_diag_edge_first_op80_producer_enabled() ||
        g_first_op80_producer_emitted || !dsp ||
        !first_op80_cursor_valid(old_tail) ||
        !first_op80_cursor_valid(new_tail) || old_tail == new_tail)
        return;
    /* Existing MDI semantics: the tail is a halfword index in a 100-slot
     * ring, and the committed span is [old_tail, new_tail). */
    span = mdi_ring_avail(new_tail, old_tail, MDI_RING_SLOTS);
    if (!span || span >= MDI_RING_SLOTS)
        return;
    {
        uint16_t cursor = old_tail;
        unsigned remaining = span;
        unsigned offset = 0u;
        while (remaining) {
            uint16_t word = first_op80_ring_word(dsp, cursor);
            unsigned record_words =
                1u + ((unsigned)mdi_frame_len(word) + 1u) / 2u;
            if (record_words > remaining || record_words >= MDI_RING_SLOTS)
                return;
            if (mdi_frame_opcode(word) == 0x80u) {
                op_offset = offset;
                op_index = cursor;
                found = 1;
                break;
            }
            for (unsigned i = 0u; i < record_words; ++i)
                cursor = mdi_d2m_index_next(cursor);
            remaining -= record_words;
            offset += record_words;
        }
    }
    if (!found)
        return;

    {
        Dsp54Status st = {0};
        uint16_t insn = 0xFFFFu;
        dsp54_diag_status(dsp, &st);
        if (st.pc >= 0x0080u && st.pc < 0x2800u)
            insn = dsp54_diag_data_peek(dsp, st.pc);
        g_first_op80_producer_emitted = 1;
        fprintf(stderr,
                "[dsp54] FIRST-OP80-PRODUCER span=%04x->%04x words=%u "
                "op_off=%u op_idx=%04x op=80 pc=%04x writer_op=%04x "
                "insn=%u "
                "ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x sp=%04x "
                "st0=%04x st1=%04x imr=%04x ifr=%04x pmst=%04x "
                "d2639=%04x d265a=%04x d0543=%04x\n",
                old_tail, new_tail, span, op_offset, op_index, st.pc, insn,
                dsp54_insn_count(dsp),
                st.ar[0], st.ar[1], st.ar[2], st.ar[3], st.ar[4], st.ar[5],
                st.ar[6], st.ar[7], st.sp, st.st0, st.st1, st.imr, st.ifr,
                st.pmst, dsp54_diag_data_peek(dsp, 0x2639u),
                dsp54_diag_data_peek(dsp, 0x265Au),
                dsp54_diag_data_peek(dsp, 0x0543u));
    }
}

static void emit_rf_state(const char *label, const Dsp54DiagEdgeRfState *s)
{
    fprintf(stderr,
            "%s{master=%llu emit=%llu phase=%u fn=%u pos=%u "
            "det=%u lastfcch=%u/%llu ref=%u/%llu "
            "detlocal=%llu detair=%llu bts=%u/%u rx=%u sch=%u}",
            label, (unsigned long long)s->master_qs,
            (unsigned long long)s->emitted_qs, s->bts_phase_qs,
            s->frame, s->pos, s->detector_synced, s->last_fcch_valid,
            (unsigned long long)s->last_fcch_qs,
            s->fcch_reference_valid,
            (unsigned long long)s->fcch_reference_qs,
            (unsigned long long)s->detector_local_qs,
            (unsigned long long)s->detector_air_qs,
            s->bts_timeline, s->bts_locked, s->rx_enabled,
            s->sch_capture_armed);
}

void dsp54_diag_edge_emit(const Dsp54DiagEdgeEvent *event)
{
    if (!event)
        return;
    switch (event->kind) {
    case DSP54_DIAG_EDGE_DARAMREAD:
        if (!dsp54_diag_daramread_insn_admit(event->data.daramread.insn))
            break;
        fprintf(stderr,
                "[dsp54] DARAMREADTRACE dsp_insn=%u host=%llu rtc=%llu "
                "pc=%04x addr=%04x value=%04x\n",
                event->data.daramread.insn,
                (unsigned long long)event->data.daramread.host,
                (unsigned long long)event->data.daramread.rtc,
                event->data.daramread.pc, event->data.daramread.addr,
                event->data.daramread.value);
        break;
    case DSP54_DIAG_EDGE_ALIGNMENT:
        fprintf(stderr,
                "[dsp54] CTSI-ALIGN #%llu edge=%s host=%llu dsp=%llu "
                "rtc=%llu p03=%04x->%04x p04=%04x p29=%04x "
                "local_qs=%llu origin_qs=%llu rx_origin=%u ",
                (unsigned long long)event->data.alignment.seq,
                event->data.alignment.edge ? event->data.alignment.edge :
                                             "unknown",
                (unsigned long long)event->data.alignment.host,
                (unsigned long long)event->data.alignment.dsp,
                (unsigned long long)event->data.alignment.rtc,
                event->data.alignment.p03_old,
                event->data.alignment.p03_new, event->data.alignment.p04,
                event->data.alignment.p29,
                (unsigned long long)event->data.alignment.local_qs,
                (unsigned long long)event->data.alignment.origin_qs,
                event->data.alignment.rx_origin_qs);
        if (event->data.alignment.before_valid)
            emit_rf_state("before", &event->data.alignment.before);
        else
            fputs("before=none", stderr);
        fputc(' ', stderr);
        if (event->data.alignment.after_valid)
            emit_rf_state("after", &event->data.alignment.after);
        else
            fputs("after=none", stderr);
        fputc('\n', stderr);
        break;
    case DSP54_DIAG_EDGE_DARAMTRACE_CAP:
        fprintf(stderr, "[dsp54] DARAMTRACE-CAP max=%llu ranges=%u\n",
                (unsigned long long)event->data.cap.max,
                event->data.cap.ranges);
        break;
    case DSP54_DIAG_EDGE_DARAMTRACE_RAW:
        fprintf(stderr,
                "[dsp54] DARAMTRACE-RAW step=%u host=%llu addr=%04x "
                "old=%04x new=%04x pc=%04x sp=%04x\n",
                event->data.daramtrace.insn,
                (unsigned long long)event->data.daramtrace.host,
                event->data.daramtrace.addr,
                event->data.daramtrace.old_value,
                event->data.daramtrace.new_value, event->data.daramtrace.pc,
                event->data.daramtrace.sp);
        break;
    case DSP54_DIAG_EDGE_DARAMTRACE_ROW:
        fprintf(stderr,
                "[dsp54] DARAMTRACE n=%llu host=%llu addr=%04x old=%04x "
                "new=%04x pc=%04x mode=%04x desc=%04x 195B=%04x "
                "air=%u/%u/%c\n",
                (unsigned long long)event->data.daramtrace.n,
                (unsigned long long)event->data.daramtrace.host,
                event->data.daramtrace.addr,
                event->data.daramtrace.old_value,
                event->data.daramtrace.new_value, event->data.daramtrace.pc,
                event->data.daramtrace.mode, event->data.daramtrace.desc,
                event->data.daramtrace.cell_195b,
                event->data.daramtrace.frame, event->data.daramtrace.pos,
                event->data.daramtrace.burst);
        break;
    case DSP54_DIAG_EDGE_FOUND2627_CAP:
        fprintf(stderr, "[dsp54] FOUND2627-CAP max=%llu\n",
                (unsigned long long)event->data.cap.max);
        break;
    case DSP54_DIAG_EDGE_FOUND2627_ROW:
        fprintf(stderr,
                "[dsp54] FOUND2627 #%llu step=%u host=%llu pc=%04x "
                "Alo=%08x B=unavailable st0=%04x st1=%04x old=%04x new=%04x "
                "d2476=%04x d2546=%04x d2547=%04x p03=%04x p04=%04x "
                "p27=%04x rx=%u rf=%u/%u/%c master=%llu emit=%llu "
                "phase=%u det=%u sch=%u src=%u/%llu/%u/%u/%c/%c/%u idx=%u\n",
                (unsigned long long)event->data.found2627.seq,
                event->data.found2627.insn,
                (unsigned long long)event->data.found2627.host,
                event->data.found2627.pc,
                (unsigned)event->data.found2627.acc_a,
                event->data.found2627.st0, event->data.found2627.st1,
                event->data.found2627.old_value,
                event->data.found2627.new_value,
                event->data.found2627.d2476,
                event->data.found2627.d2546,
                event->data.found2627.d2547, event->data.found2627.p03,
                event->data.found2627.p04, event->data.found2627.p27,
                event->data.found2627.rx_enabled,
                event->data.found2627.frame, event->data.found2627.pos,
                event->data.found2627.burst,
                (unsigned long long)event->data.found2627.master_qs,
                (unsigned long long)event->data.found2627.emitted_qs,
                event->data.found2627.bts_phase_qs,
                event->data.found2627.detector_synced,
                event->data.found2627.sch_armed,
                event->data.found2627.source_valid,
                (unsigned long long)event->data.found2627.source_qs,
                event->data.found2627.source_fn,
                event->data.found2627.source_pos,
                event->data.found2627.source_burst,
                event->data.found2627.source_lane,
                event->data.found2627.source_block,
                event->data.found2627.source_index);
        break;
    case DSP54_DIAG_EDGE_PA09_ORIGIN_LIFECYCLE:
        fprintf(stderr,
                "[dsp54] PA09-ORIGIN-LIFECYCLE #%llu reason=%s origin=%llu "
                "pending=%u valid=%u complete=%u invalid=%u words=%u "
                "acq_gen=%llu last_qs=%llu last_block_gen=%u live_edge=%u "
                "owner=%llu counter=%u stream=%u detector=%llu arfcn=%04x\n",
                (unsigned long long)event->data.pa09_origin_lifecycle.seq,
                event->data.pa09_origin_lifecycle.reason
                    ? event->data.pa09_origin_lifecycle.reason : "unknown",
                (unsigned long long)event->data.pa09_origin_lifecycle.origin_qs,
                event->data.pa09_origin_lifecycle.pending,
                event->data.pa09_origin_lifecycle.valid,
                event->data.pa09_origin_lifecycle.complete,
                event->data.pa09_origin_lifecycle.invalid,
                event->data.pa09_origin_lifecycle.words,
                (unsigned long long)event->data.pa09_origin_lifecycle
                    .acquisition_generation,
                (unsigned long long)event->data.pa09_origin_lifecycle.last_source_qs,
                event->data.pa09_origin_lifecycle.last_block_generation,
                event->data.pa09_origin_lifecycle.live_edge,
                (unsigned long long)event->data.pa09_origin_lifecycle.owner_epoch,
                event->data.pa09_origin_lifecycle.counter_epoch,
                event->data.pa09_origin_lifecycle.stream_epoch,
                (unsigned long long)event->data.pa09_origin_lifecycle
                    .detector_generation,
                event->data.pa09_origin_lifecycle.arfcn);
        break;
    case DSP54_DIAG_EDGE_PA09_ACQUISITION:
        fprintf(stderr,
                "[dsp54] PA09-ACQUISITION #%llu event=%s origin=%llu "
                "window=%llu..%llu count=%u classifier=%d offset=%u "
                "confidence=%u margin=%u orientation=%u phase=%u "
                "replay=%u/%u reject=0x%08x fifo=%u..%u "
                "owner=%llu counter=%u stream=%u detector=%llu "
                "last_block_gen=%u arfcn=%04x\n",
                (unsigned long long)event->data.pa09_acquisition.seq,
                event->data.pa09_acquisition.event
                    ? event->data.pa09_acquisition.event : "unknown",
                (unsigned long long)event->data.pa09_acquisition.origin_qs,
                (unsigned long long)event->data.pa09_acquisition.first_qs,
                (unsigned long long)event->data.pa09_acquisition.last_qs,
                event->data.pa09_acquisition.count,
                event->data.pa09_acquisition.classifier_result,
                event->data.pa09_acquisition.classifier_offset,
                event->data.pa09_acquisition.confidence_q15,
                event->data.pa09_acquisition.margin_q15,
                event->data.pa09_acquisition.orientation,
                event->data.pa09_acquisition.sample_phase,
                event->data.pa09_acquisition.replay_active,
                event->data.pa09_acquisition.replay_offset,
                event->data.pa09_acquisition.reject_mask,
                event->data.pa09_acquisition.fifo_before,
                event->data.pa09_acquisition.fifo_after,
                (unsigned long long)event->data.pa09_acquisition.owner_epoch,
                event->data.pa09_acquisition.counter_epoch,
                event->data.pa09_acquisition.stream_epoch,
                (unsigned long long)event->data.pa09_acquisition
                    .detector_generation,
                event->data.pa09_acquisition.last_block_generation,
                event->data.pa09_acquisition.arfcn);
        break;
    case DSP54_DIAG_EDGE_COBBA_PRODUCER_WORD:
        fprintf(stderr,
                "[rf] COBBA-PRODUCER-WORD #%llu qs=%llu word=%04x "
                "lane=%c burst=%c arfcn=%04x block=%u capture=%u/%u/%u "
                "fifo=%u dropped=%u\n",
                (unsigned long long)event->data.cobba_producer_word.seq,
                (unsigned long long)event->data.cobba_producer_word.source_qs,
                event->data.cobba_producer_word.word,
                event->data.cobba_producer_word.lane,
                event->data.cobba_producer_word.burst,
                event->data.cobba_producer_word.arfcn,
                event->data.cobba_producer_word.block,
                event->data.cobba_producer_word.capture_epoch,
                event->data.cobba_producer_word.capture_index,
                event->data.cobba_producer_word.from_capture,
                event->data.cobba_producer_word.fifo_count,
                event->data.cobba_producer_word.fifo_dropped);
        break;
    }
}

static void edge_daramtrace_init(void)
{
    const Dsp54DiagEdgeConfig *config;

    if (g_daramtrace_initialized)
        return;
    g_daramtrace_initialized = 1;
    config = dsp54_diag_edge_config();
    g_daramtrace_range_count = config->daramtrace_range_count;
    for (unsigned i = 0u; i < g_daramtrace_range_count; ++i) {
        g_daramtrace_ranges[i].lo = (uint16_t)config->daramtrace_ranges[i].lo;
        g_daramtrace_ranges[i].hi = (uint16_t)config->daramtrace_ranges[i].hi;
    }
    g_daramtrace_max = config->daramtrace_max;
    g_daramtrace_on = config->daramtrace_on;
    g_daramtrace_raw = config->daramtrace_raw;
}

static int edge_daramtrace_match(uint16_t addr)
{
    for (unsigned i = 0u; i < g_daramtrace_range_count; ++i)
        if (addr >= g_daramtrace_ranges[i].lo && addr <= g_daramtrace_ranges[i].hi)
            return 1;
    return 0;
}

unsigned dsp54_diag_daramtrace_range_count(Dsp54DaramTraceRange *out,
                                            unsigned capacity)
{
    const Dsp54DiagEdgeConfig *config = dsp54_diag_edge_config();
    if (out && capacity) {
        unsigned n = config->daramtrace_range_count < capacity
            ? config->daramtrace_range_count : capacity;
        for (unsigned i = 0u; i < n; ++i) {
            out[i].lo = (uint16_t)config->daramtrace_ranges[i].lo;
            out[i].hi = (uint16_t)config->daramtrace_ranges[i].hi;
        }
    }
    return config->daramtrace_range_count;
}

uint64_t dsp54_diag_daramtrace_emitted(void)
{
    edge_daramtrace_init();
    return g_daramtrace_emitted;
}

int dsp54_diag_daramtrace_saturated(void)
{
    edge_daramtrace_init();
    return g_daramtrace_saturated;
}

static int edge_host_step_gate_admit(const Dsp54DiagEdgeGate *gate,
                                     uint64_t host_cycle)
{
    return edge_gate_admit(gate, host_cycle);
}

int dsp54_diag_daramread_insn_admit(uint32_t insn)
{
    return edge_gate_admit(&dsp54_diag_edge_config()->daramread_gate, insn);
}

int dsp54_diag_daramtrace_host_admit(uint64_t host_cycle)
{
    return edge_host_step_gate_admit(&dsp54_diag_edge_config()->daramtrace_gate,
                                     host_cycle);
}

int dsp54_diag_p27source_host_admit(uint64_t host_cycle)
{
    return edge_host_step_gate_admit(&dsp54_diag_edge_config()->p27source_gate,
                                     host_cycle);
}

static void edge_found2627_init(void)
{
    const Dsp54DiagEdgeConfig *config;

    if (g_found2627_initialized)
        return;
    g_found2627_initialized = 1;
    config = dsp54_diag_edge_config();
    if (!config->found2627_on || !dsp54_diag_private_observation_enabled())
        return;
    g_found2627_max = config->found2627_max;
    g_found2627_on = 1;
}

static void edge_found2627_write(struct Dsp54 *dsp, uint16_t old_value,
                                 uint16_t new_value, uint64_t host_cycle,
                                 uint16_t port3, uint16_t port4,
                                 uint16_t p27, int rx_enabled)
{
    Dsp54Status st;
    CobbaRfContractState rf;
    uint64_t src_qs = 0u;
    uint32_t src_fn = 0u, src_pos = 0u, src_block = 0u;
    unsigned src_index = UINT_MAX;
    char src_burst = 0, src_lane = 0;
    int src_valid;

    edge_found2627_init();
    if (!g_found2627_on || !dsp || (old_value & 0x0080u) ||
        !(new_value & 0x0080u))
        return;
    if (g_found2627_n >= g_found2627_max) {
        if (!g_found2627_saturated) {
            Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_FOUND2627_CAP };
            event.data.cap.max = g_found2627_max;
            dsp54_diag_edge_emit(&event);
            g_found2627_saturated = 1;
        }
        return;
    }
    ++g_found2627_n;
    dsp54_diag_status(dsp, &st);
    memset(&rf, 0, sizeof rf);
    dsp54_diag_rf_contract_state(&rf);
    src_valid = dsp54_diag_rf_last_sample_provenance(
        &src_qs, &src_fn, &src_pos, &src_burst, &src_lane, &src_block,
        &src_index);
    /* Dsp54Status intentionally exposes only A's low 32 bits. */
    Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_FOUND2627_ROW };
    event.data.found2627.seq = g_found2627_n;
    event.data.found2627.insn = dsp54_insn_count(dsp);
    event.data.found2627.host = host_cycle;
    event.data.found2627.pc = st.pc;
    event.data.found2627.acc_a = st.acc_a;
    event.data.found2627.st0 = st.st0;
    event.data.found2627.st1 = st.st1;
    event.data.found2627.old_value = old_value;
    event.data.found2627.new_value = new_value;
    event.data.found2627.d2476 = dsp54_diag_data_peek(dsp, 0x2476u);
    event.data.found2627.d2546 = dsp54_diag_data_peek(dsp, 0x2546u);
    event.data.found2627.d2547 = dsp54_diag_data_peek(dsp, 0x2547u);
    event.data.found2627.p03 = port3;
    event.data.found2627.p04 = port4;
    event.data.found2627.p27 = p27;
    event.data.found2627.rx_enabled = rx_enabled ? 1u : 0u;
    event.data.found2627.frame = rf.frame;
    event.data.found2627.pos = rf.pos;
    event.data.found2627.burst = rf.burst ? rf.burst : '-';
    event.data.found2627.master_qs = rf.master_qs;
    event.data.found2627.emitted_qs = rf.emitted_qs;
    event.data.found2627.bts_phase_qs = rf.bts_phase_qs;
    event.data.found2627.detector_synced = rf.detector_synced;
    event.data.found2627.sch_armed = rf.sch_capture_armed;
    event.data.found2627.source_valid = src_valid ? 1u : 0u;
    event.data.found2627.source_qs = src_qs;
    event.data.found2627.source_fn = src_fn;
    event.data.found2627.source_pos = src_pos;
    event.data.found2627.source_burst = src_burst ? src_burst : '-';
    event.data.found2627.source_lane = src_lane ? src_lane : '-';
    event.data.found2627.source_block = src_block;
    event.data.found2627.source_index = src_index;
    dsp54_diag_edge_emit(&event);
}

uint64_t dsp54_diag_2627_trace_count(void)
{
    edge_found2627_init();
    return g_found2627_n;
}

int dsp54_diag_2627_trace_saturated(void)
{
    edge_found2627_init();
    return g_found2627_saturated;
}

#if defined(DSP54_TEST_HOOKS)
void dsp54_diag_daramtrace_test_reset(void)
{
    g_daramtrace_initialized = 0;
    g_daramtrace_on = 0;
    g_daramtrace_raw = 0;
    g_daramtrace_range_count = 0u;
    g_daramtrace_max = 0u;
    g_daramtrace_emitted = 0u;
    g_daramtrace_saturated = 0;
    g_daramtrace_after_0060 = 0;
    g_daramtrace_after_n = 0u;
    dsp54_diag_edge_config_reset();
}

void dsp54_diag_host_step_gates_test_reset(void)
{
    dsp54_diag_edge_config_reset();
}

void dsp54_diag_2627_trace_test_reset(void)
{
    g_found2627_initialized = 0;
    g_found2627_on = 0;
    g_found2627_max = 1u;
    g_found2627_n = 0u;
    g_found2627_saturated = 0;
    dsp54_diag_edge_config_reset();
}
#endif

static void edge_emit_daramtrace_cap(void)
{
    if (g_daramtrace_saturated)
        return;
    Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_DARAMTRACE_CAP };
    event.data.cap.max = g_daramtrace_max;
    event.data.cap.ranges = g_daramtrace_range_count;
    dsp54_diag_edge_emit(&event);
    g_daramtrace_saturated = 1;
}

void dsp54_diag_edge_daramtrace_write(struct Dsp54 *dsp, uint16_t addr,
                                      uint16_t old_value, uint16_t new_value,
                                      uint64_t host_cycle, uint16_t port3,
                                      uint16_t port4, uint16_t p27,
                                      int rx_enabled)
{
    uint16_t mode_write = 0u, desc_write = 0u;
    edge_daramtrace_init();
    if (!g_daramtrace_on || !dsp || !edge_daramtrace_match(addr) ||
        !dsp54_diag_daramtrace_host_admit(host_cycle))
        return;
    if (addr == 0x2627u)
        edge_found2627_write(dsp, old_value, new_value, host_cycle, port3,
                             port4, p27, rx_enabled);
    if (g_daramtrace_raw) {
        if (g_daramtrace_emitted >= g_daramtrace_max) {
            edge_emit_daramtrace_cap();
            return;
        }
        ++g_daramtrace_emitted;
        Dsp54Status st;
        dsp54_diag_status(dsp, &st);
        Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_DARAMTRACE_RAW };
        event.data.daramtrace.insn = dsp54_insn_count(dsp);
        event.data.daramtrace.host = host_cycle;
        event.data.daramtrace.addr = addr;
        event.data.daramtrace.old_value = old_value;
        event.data.daramtrace.new_value = new_value;
        event.data.daramtrace.pc = st.pc;
        event.data.daramtrace.sp = st.sp;
        dsp54_diag_edge_emit(&event);
        return;
    }
    if (!g_daramtrace_after_0060 &&
        dsp54_diag_rf_window_mode_desc_state(&mode_write, &desc_write) &&
        mode_write == 2u && desc_write == 0x0060u)
        g_daramtrace_after_0060 = 1;
    if (!g_daramtrace_after_0060)
        return;
    ++g_daramtrace_after_n;
    if (g_daramtrace_after_n < 10740u || g_daramtrace_after_n > 10850u)
        return;
    if (g_daramtrace_emitted >= g_daramtrace_max) {
        edge_emit_daramtrace_cap();
        return;
    }
    ++g_daramtrace_emitted;
    CobbaRfContractState rf;
    Dsp54Status st;
    dsp54_diag_rf_contract_state(&rf);
    dsp54_diag_status(dsp, &st);
    Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_DARAMTRACE_ROW };
    event.data.daramtrace.n = g_daramtrace_after_n;
    event.data.daramtrace.host = host_cycle;
    event.data.daramtrace.addr = addr;
    event.data.daramtrace.old_value = old_value;
    event.data.daramtrace.new_value = new_value;
    event.data.daramtrace.pc = st.pc;
    event.data.daramtrace.mode = dsp54_diag_data_peek(dsp, 0x00ACu);
    event.data.daramtrace.desc = dsp54_diag_data_peek(dsp, 0x194Cu);
    event.data.daramtrace.cell_195b = dsp54_diag_data_peek(dsp, 0x195Bu);
    event.data.daramtrace.frame = rf.frame;
    event.data.daramtrace.pos = rf.pos;
    event.data.daramtrace.burst = rf.burst ? rf.burst : '-';
    dsp54_diag_edge_emit(&event);
}
