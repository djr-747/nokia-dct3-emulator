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

static uint64_t g_daramtrace_emitted;
static int g_daramtrace_saturated;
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
    if (parsed_end == text || errno == ERANGE ||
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

/* A single word, a comma pair or a list of inclusive lo-hi ranges.
 * Publish only complete lists. Neither a bad suffix nor a bad cap may
 * install a partial store filter on the DSP. */
static void configure_store_trace(Dsp54DiagEdgeConfig *config)
{
    const char *text = getenv("DSP54_DARAMTRACE");
    if (!text || !*text || !config->daramtrace_gate.valid)
        return;
    const char *limit = getenv("DSP54_DARAMTRACE_MAX");
    uint64_t max = 131072u;
    if (limit && (!parse_u64(limit, &max) || !max))
        return;

    Dsp54DiagEdgeRange ranges[DSP54_DIAG_EDGE_MAX_RANGES];
    unsigned count = 0u;
    const int list = strchr(text, '-') != NULL;
    do {
        uint32_t lo, hi;
        if (count == DSP54_DIAG_EDGE_MAX_RANGES ||
            !parse_u32(text, &text, &lo) || lo > UINT16_MAX)
            return;
        hi = lo;
        if (list || *text == ',') {
            if (*text != (list ? '-' : ',') ||
                !parse_u32(text + 1, &text, &hi) || hi > UINT16_MAX || lo > hi)
                return;
        }
        ranges[count++] = (Dsp54DiagEdgeRange){lo, hi};
        if (!*text)
            break;
        if (!list || (*text != ',' && *text != ';'))
            return;
        ++text;
        while (*text == ' ' || *text == '\t')
            ++text;
    } while (1);

    memcpy(config->daramtrace_ranges, ranges, count * sizeof ranges[0]);
    config->daramtrace_range_count = count;
    config->daramtrace_max = max;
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

    parse_gate("DSP54_DARAMTRACE_AFTER", "DSP54_DARAMTRACE_UNTIL",
               &g_config.daramtrace_gate);
    configure_store_trace(&g_config);
    parse_gate("DSP54_P27SOURCE_AFTER", "DSP54_P27SOURCE_UNTIL",
               &g_config.p27source_gate);
    parse_gate("DSP54_P29TRACE_AFTER", "DSP54_P29TRACE_UNTIL",
               &g_config.p29trace_gate);

    g_config.write_rf_window = getenv("DSP54_RF_WINDOWTRACE") != NULL ||
                               getenv("DSP54_RF_FIFOPROV_MODE2") != NULL ||
                               getenv("DSP54_RF_FIFOPROV_XCCH") != NULL;
    g_config.write_unknown_profile_halt =
        getenv("DSP54_UNKNOWN_PROFILE_HALT") != NULL;

    /* Producer-side observation of the first OP80 write requires private
     * observation permission independently of generic address tracing. */
    text = getenv("DSP54_FIRST_OP80_PRODUCER");
    g_config.first_op80_producer_on =
        text && *text && strtol(text, NULL, 0) != 0 &&
        edge_private_observation_enabled();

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
    g_daramtrace_emitted = 0u;
    g_daramtrace_saturated = 0;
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

#if defined(DSP54_TEST_HOOKS)
uint64_t dsp54_diag_daramtrace_emitted(void)
{
    return g_daramtrace_emitted;
}

int dsp54_diag_daramtrace_saturated(void)
{
    return g_daramtrace_saturated;
}

#endif

int dsp54_diag_daramread_insn_admit(uint32_t insn)
{
    return edge_gate_admit(&dsp54_diag_edge_config()->daramread_gate, insn);
}

int dsp54_diag_p27source_host_admit(uint64_t host_cycle)
{
    return edge_gate_admit(&dsp54_diag_edge_config()->p27source_gate,
                           host_cycle);
}

static void edge_emit_daramtrace_cap(const Dsp54DiagEdgeConfig *config)
{
    if (g_daramtrace_saturated)
        return;
    Dsp54DiagEdgeEvent event = { .kind = DSP54_DIAG_EDGE_DARAMTRACE_CAP };
    event.data.cap.max = config->daramtrace_max;
    event.data.cap.ranges = config->daramtrace_range_count;
    dsp54_diag_edge_emit(&event);
    g_daramtrace_saturated = 1;
}

static int store_trace_matches(const Dsp54DiagEdgeConfig *config, uint16_t addr)
{
    for (unsigned i = 0; i < config->daramtrace_range_count; ++i) {
        const Dsp54DiagEdgeRange *range = &config->daramtrace_ranges[i];
        if (addr >= range->lo && addr <= range->hi)
            return 1;
    }
    return 0;
}

void dsp54_diag_edge_daramtrace_write(struct Dsp54 *dsp, uint16_t addr,
                                      uint16_t old_value, uint16_t new_value,
                                      uint64_t host_cycle)
{
    const Dsp54DiagEdgeConfig *config = dsp54_diag_edge_config();
    if (!dsp || !store_trace_matches(config, addr) ||
        !edge_gate_admit(&config->daramtrace_gate, host_cycle))
        return;
    if (g_daramtrace_emitted >= config->daramtrace_max) {
        edge_emit_daramtrace_cap(config);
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
}
