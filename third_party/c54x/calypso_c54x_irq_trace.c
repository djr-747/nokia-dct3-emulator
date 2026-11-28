/* SPDX-License-Identifier: GPL-2.0-or-later */

#include "calypso_c54x_irq_trace.h"

#if (defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD) || \
    defined(DSP54_TEST_HOOKS)

#include <stdio.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

extern const char *cdbg_env(const char *name);

static int g_c54x_irq_trace;
static int g_c54x_irq_trace_ctsi;
static uint32_t g_c54x_irq_trace_max = 128u;
static uint32_t g_c54x_irq_trace_n;
static uint64_t g_c54x_irq_trace_after;
static uint64_t g_c54x_irq_trace_before = UINT64_MAX;
static int g_c54x_irq_trace_vec = -1;

enum { C54X_IRQ_TRACE_STACK_MAX = 64 };
typedef struct {
    uint16_t return_pc;
    uint8_t selected;
} C54xIrqTraceToken;
static C54xIrqTraceToken g_c54x_irq_trace_stack[C54X_IRQ_TRACE_STACK_MAX];
static unsigned g_c54x_irq_trace_stack_n;
static unsigned g_c54x_irq_trace_stack_overflow;
static uint64_t g_c54x_irq_trace_dsp_steps;
static uint64_t g_c54x_irq_trace_ctsi_after;
static uint64_t g_c54x_irq_trace_ctsi_before = UINT64_MAX;
static int g_c54x_irq_path_active;
static uint16_t g_c54x_irq_path_return_pc;
static uint16_t g_c54x_irq_path_return_sp;
static unsigned g_c54x_irq_path_n;
enum { C54X_IRQ_TRANSFER_RING_MAX = 512u };
typedef struct {
    uint16_t pc, op, next_pc, sp, ifr, imr, st0, st1, tail, head;
    uint32_t insn;
} C54xIrqTransfer;
static C54xIrqTransfer g_c54x_irq_transfer_ring[C54X_IRQ_TRANSFER_RING_MAX];
static unsigned g_c54x_irq_transfer_n;
static unsigned g_c54x_irq_transfer_overflow;
static unsigned g_c54x_irq_transfer_next;
static int g_c54x_irq_transfer_active;
static C54xState *g_c54x_irq_transfer_state;
static int g_c54x_irq_queue_probe;
static int g_c54x_irq_queue_probe_done;
static unsigned g_c54x_irq_queue_store_n;
static unsigned g_c54x_irq_routine_n;
static unsigned g_c54x_irq_routine_last_insn;
static uint16_t g_c54x_irq_routine_last_pc;
static int g_c54x_irq_routine_last_valid;
static unsigned g_c54x_irq_routine_read_n;
static int g_c54x_irq_cmp_path_active;
static unsigned g_c54x_irq_cmp_path_n;
static unsigned g_c54x_irq_cmp_path_reads;
static unsigned g_c54x_irq_cmp_path_triggered;
static unsigned g_c54x_irq_cmp_store_n[6];
static int g_int2_ownership = -1;
static int g_int2_window = -1;
static unsigned g_int2_ownership_n;

typedef struct {
    int initialized;
    int enabled;
    uint32_t fn_lo;
    uint32_t fn_hi;
    unsigned lines;
} C54xIrqInt2BoundaryTrace;
static C54xIrqInt2BoundaryTrace g_int2_boundary;

extern int mad2_ctsi_int2_window_configured(void) __attribute__((weak));
extern int mad2_ctsi_int2_window_match(void) __attribute__((weak));
extern uint64_t mad2_ctsi_int2_window_generation(void) __attribute__((weak));
enum { C54X_IRQ_04FA_PREHISTORY_N = 512u, C54X_IRQ_04FA_READS_PER_INSN = 4u };
typedef struct {
    uint16_t pc, op, sp, st0, st1, ar[8];
    uint16_t read_addr[C54X_IRQ_04FA_READS_PER_INSN];
    uint16_t read_value[C54X_IRQ_04FA_READS_PER_INSN];
    uint8_t read_n;
    uint32_t insn;
    uint64_t a, b;
} C54xIrq04faHistory;
static C54xIrq04faHistory g_c54x_irq_04fa_history[C54X_IRQ_04FA_PREHISTORY_N];
static unsigned g_c54x_irq_04fa_history_n;
static unsigned g_c54x_irq_04fa_history_next;
static unsigned g_c54x_irq_04fa_history_current;
static unsigned g_c54x_irq_04fa_history_triggered;

static void c54x_irq_04fa_history_flush(void)
{
    unsigned first = (g_c54x_irq_04fa_history_n == C54X_IRQ_04FA_PREHISTORY_N)
        ? g_c54x_irq_04fa_history_next : 0u;

    fprintf(stderr, "[c54x] IRQ-04FA-HISTORY count=%u target=45b2\n",
            g_c54x_irq_04fa_history_n);
    for (unsigned i = 0; i < g_c54x_irq_04fa_history_n; ++i) {
        const C54xIrq04faHistory *e = &g_c54x_irq_04fa_history[
            (first + i) % C54X_IRQ_04FA_PREHISTORY_N];
        fprintf(stderr,
                "[c54x] IRQ-04FA-HIST n=%u insn=%u pc=%04x op=%04x sp=%04x "
                "a=%010llx b=%010llx st0=%04x st1=%04x "
                "ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x reads=%u",
                i, e->insn, e->pc, e->op, e->sp,
                (unsigned long long)(e->a & UINT64_C(0xffffffffff)),
                (unsigned long long)(e->b & UINT64_C(0xffffffffff)),
                e->st0, e->st1, e->ar[0], e->ar[1], e->ar[2], e->ar[3],
                e->ar[4], e->ar[5], e->ar[6], e->ar[7], e->read_n);
        for (unsigned r = 0; r < e->read_n; ++r)
            fprintf(stderr, " %04x:%04x", e->read_addr[r], e->read_value[r]);
        fputc('\n', stderr);
    }
}

static int c54x_irq_trace_u64(const char *text, uint64_t *value)
{
    char *end = NULL;
    unsigned long long parsed;

    if (!text || !*text)
        return 0;
    parsed = strtoull(text, &end, 0);
    if (end == text || *end != '\0')
        return 0;
    *value = (uint64_t)parsed;
    return 1;
}

static int c54x_irq_trace_vec(const char *text, int *value)
{
    char *end = NULL;
    long parsed;

    if (!text || !*text)
        return 0;
    parsed = strtol(text, &end, 0);
    if (end == text || *end != '\0' || parsed < 0 || parsed > 31)
        return 0;
    *value = (int)parsed;
    return 1;
}

static uint16_t c54x_irq_trace_cell(const C54xState *s, uint16_t address)
{
    if (!s)
        return 0u;
    if (address >= 0x0800u && address < 0x2800u && s->api_ram)
        return s->api_ram[address - 0x0800u];
    return s->data[address];
}

static void c54x_irq_trace_transfer_flush(const char *reason)
{
    C54xState *s = g_c54x_irq_transfer_state;
    unsigned first;

    if (!g_c54x_irq_transfer_n)
        return;
    fprintf(stderr,
            "[c54x] IRQ-QUEUE-PATH-END reason=%s n=%u overflow=%u tail=%04x head=%04x pc=%04x insn=%u\n",
            reason ? reason : "?", g_c54x_irq_transfer_n,
            g_c54x_irq_transfer_overflow,
            c54x_irq_trace_cell(s, 0x0852u),
            c54x_irq_trace_cell(s, 0x0853u),
            s ? (uint16_t)s->pc : 0u, s ? (unsigned)s->insn_count : 0u);
    first = g_c54x_irq_transfer_n == C54X_IRQ_TRANSFER_RING_MAX
        ? g_c54x_irq_transfer_next : 0u;
    for (unsigned i = 0; i < g_c54x_irq_transfer_n; ++i) {
        const C54xIrqTransfer *event =
            &g_c54x_irq_transfer_ring[(first + i) % C54X_IRQ_TRANSFER_RING_MAX];
        fprintf(stderr,
                "[c54x] IRQ-QUEUE-XFER #%u insn=%u pc=%04x op=%04x next=%04x sp=%04x ifr=%04x imr=%04x st0=%04x st1=%04x tail=%04x head=%04x\n",
                i + 1u, event->insn, event->pc, event->op, event->next_pc,
                event->sp, event->ifr, event->imr, event->st0, event->st1,
                event->tail, event->head);
    }
    g_c54x_irq_transfer_active = 0;
    g_c54x_irq_transfer_n = 0u;
    g_c54x_irq_transfer_overflow = 0u;
    g_c54x_irq_transfer_next = 0u;
}

static void c54x_irq_trace_exit_flush(void)
{
    if (g_c54x_irq_transfer_active)
        c54x_irq_trace_transfer_flush("aligned-run-end");
}

static int c54x_irq_trace_filter_active(void)
{
    return g_c54x_irq_trace_vec >= 0 ||
           g_c54x_irq_trace_after != 0 ||
           g_c54x_irq_trace_before != UINT64_MAX;
}

static int c54x_irq_trace_selected(const C54xState *s, int vec)
{
    uint64_t insn = s ? (uint64_t)s->insn_count : 0;

    if (g_c54x_irq_trace_ctsi &&
        (g_c54x_irq_trace_ctsi_after != 0 ||
         g_c54x_irq_trace_ctsi_before != UINT64_MAX))
        return vec == 18 &&
               g_c54x_irq_trace_dsp_steps >= g_c54x_irq_trace_ctsi_after &&
               g_c54x_irq_trace_dsp_steps <= g_c54x_irq_trace_ctsi_before;

    return (g_c54x_irq_trace_vec < 0 || vec == g_c54x_irq_trace_vec) &&
           insn >= g_c54x_irq_trace_after &&
           insn <= g_c54x_irq_trace_before;
}

void c54x_irq_trace_init(void)
{
    const char *e = cdbg_env("DSP54_IRQ_TRACE");
    const char *ctsi = cdbg_env("DSP54_CTSI_PORT0FTRACE");
    const char *ctsi_after = cdbg_env("DSP54_CTSI_PORT0FTRACE_AFTER");
    const char *ctsi_before = cdbg_env("DSP54_CTSI_PORT0FTRACE_BEFORE");
    const char *m = cdbg_env("DSP54_IRQ_TRACE_MAX");
    const char *a = cdbg_env("DSP54_IRQ_TRACE_AFTER_INSN");
    const char *b = cdbg_env("DSP54_IRQ_TRACE_BEFORE_INSN");
    const char *v = cdbg_env("DSP54_IRQ_TRACE_VEC");
    uint64_t parsed;

    g_c54x_irq_trace_ctsi = ctsi && *ctsi && strtol(ctsi, NULL, 0) != 0;
    g_c54x_irq_trace = (e && *e && strtol(e, NULL, 0) != 0) ||
                       g_c54x_irq_trace_ctsi;
    g_c54x_irq_trace_n = 0;
    g_c54x_irq_trace_max = g_c54x_irq_trace_ctsi ? 256u : 128u;
    g_c54x_irq_trace_after = 0;
    g_c54x_irq_trace_before = UINT64_MAX;
    g_c54x_irq_trace_vec = -1;
    if (g_c54x_irq_trace_ctsi)
        g_c54x_irq_trace_vec = 18;
    g_c54x_irq_trace_stack_n = 0;
    g_c54x_irq_trace_stack_overflow = 0;
    g_c54x_irq_trace_dsp_steps = 0;
    g_c54x_irq_trace_ctsi_after = 0;
    g_c54x_irq_trace_ctsi_before = UINT64_MAX;
    g_c54x_irq_path_active = 0;
    g_c54x_irq_path_return_pc = 0;
    g_c54x_irq_path_return_sp = 0;
    g_c54x_irq_path_n = 0;
    g_c54x_irq_transfer_active = 0;
    g_c54x_irq_transfer_n = 0u;
    g_c54x_irq_transfer_overflow = 0u;
    g_c54x_irq_transfer_next = 0u;
    g_c54x_irq_transfer_state = NULL;
    e = cdbg_env("DSP54_IRQ_QUEUE_PROBE");
    g_c54x_irq_queue_probe = e && *e && strtol(e, NULL, 0) != 0;
    g_c54x_irq_queue_probe_done = 0;
    g_c54x_irq_queue_store_n = 0u;
    g_c54x_irq_routine_n = 0u;
    g_c54x_irq_routine_last_insn = 0u;
    g_c54x_irq_routine_last_pc = 0u;
    g_c54x_irq_routine_last_valid = 0;
    g_c54x_irq_routine_read_n = 0u;
    g_c54x_irq_cmp_path_active = 0;
    g_c54x_irq_cmp_path_n = 0u;
    g_c54x_irq_cmp_path_reads = 0u;
    g_c54x_irq_cmp_path_triggered = 0u;
    memset(g_c54x_irq_cmp_store_n, 0, sizeof(g_c54x_irq_cmp_store_n));
    g_c54x_irq_04fa_history_n = 0u;
    g_c54x_irq_04fa_history_next = 0u;
    g_c54x_irq_04fa_history_current = 0u;
    g_c54x_irq_04fa_history_triggered = 0u;
    memset(g_c54x_irq_04fa_history, 0, sizeof(g_c54x_irq_04fa_history));
    if (c54x_irq_trace_u64(ctsi_after, &parsed))
        g_c54x_irq_trace_ctsi_after = parsed;
    if (c54x_irq_trace_u64(ctsi_before, &parsed))
        g_c54x_irq_trace_ctsi_before = parsed;
    if (c54x_irq_trace_u64(a, &parsed))
        g_c54x_irq_trace_after = parsed;
    if (c54x_irq_trace_u64(b, &parsed))
        g_c54x_irq_trace_before = parsed;
    c54x_irq_trace_vec(v, &g_c54x_irq_trace_vec);
    if (m && *m) {
        unsigned long max = strtoul(m, NULL, 0);
        if (max > 0ul && max <= 4096ul)
            g_c54x_irq_trace_max = (uint32_t)max;
    }
    if (g_c54x_irq_trace)
        fprintf(stderr,
                "[c54x] IRQ trace enabled max=%u after=%llu before=%llu vec=%d ctsi=%u ctsi_dsp=%llu..%llu\n",
                g_c54x_irq_trace_max,
                (unsigned long long)g_c54x_irq_trace_after,
                (unsigned long long)g_c54x_irq_trace_before,
                g_c54x_irq_trace_vec, (unsigned)g_c54x_irq_trace_ctsi,
                (unsigned long long)g_c54x_irq_trace_ctsi_after,
                (unsigned long long)g_c54x_irq_trace_ctsi_before);
    if (g_c54x_irq_trace_ctsi)
        (void)atexit(c54x_irq_trace_exit_flush);
}

void c54x_irq_trace_set_dsp_steps(uint64_t dsp_steps)
{
    g_c54x_irq_trace_dsp_steps = dsp_steps;
}

void c54x_irq_trace_evidence(C54xState *s, int vec, int imr_bit,
                             int evidence, const char *phase)
{
    if (!g_c54x_irq_trace_ctsi || !s || vec != 18 || imr_bit != 2 ||
        !c54x_irq_trace_selected(s, vec) ||
        g_c54x_irq_trace_n >= g_c54x_irq_trace_max)
        return;
    fprintf(stderr,
            "[c54x] IRQ-EVIDENCE dsp=%llu phase=%s vec=%d bit=%d evidence=%d "
            "pc=%04x sp=%04x ifr=%04x imr=%04x st1=%04x insn=%u\n",
            (unsigned long long)g_c54x_irq_trace_dsp_steps,
            phase ? phase : "?", vec, imr_bit, evidence,
            (uint16_t)s->pc, s->sp, s->ifr, s->imr, s->st1,
            (unsigned)s->insn_count);
    ++g_c54x_irq_trace_n;
}

void c54x_irq_trace_accept(C54xState *s, int vec, const char *path)
{
    uint16_t from_pc;
    uint16_t from_xpc;

    if (!g_c54x_irq_trace || !s)
        return;
    from_pc = s->no_xpc ? s->data[s->sp] : s->data[(uint16_t)(s->sp + 1u)];
    from_xpc = s->no_xpc ? 0u : s->data[s->sp];
    if (c54x_irq_trace_filter_active()) {
        if (g_c54x_irq_trace_stack_n < C54X_IRQ_TRACE_STACK_MAX) {
            C54xIrqTraceToken *token =
                &g_c54x_irq_trace_stack[g_c54x_irq_trace_stack_n++];
            token->return_pc = from_pc;
            token->selected = (uint8_t)c54x_irq_trace_selected(s, vec);
        } else if (g_c54x_irq_trace_stack_overflow != UINT_MAX)
            g_c54x_irq_trace_stack_overflow++;
        if (!c54x_irq_trace_selected(s, vec))
            return;
    }
    if (g_c54x_irq_trace_n >= g_c54x_irq_trace_max)
        return;
    fprintf(stderr,
            "[c54x] IRQ-ACCEPT #%u dsp=%llu path=%s vec=%d "
            "from=xpc%u:%04x to=xpc%u:%04x sp=%04x imr=%04x ifr=%04x ifr_known=%04x "
            "st1=%04x intm=%u insn=%u\n",
            ++g_c54x_irq_trace_n,
            (unsigned long long)g_c54x_irq_trace_dsp_steps,
            path, vec, from_xpc & 3u, from_pc,
            s->xpc & 3u, (uint16_t)s->pc, s->sp, s->imr, s->ifr, (uint16_t)~s->ifr_unknown,
            s->st1, (unsigned)!!(s->st1 & ST1_INTM), (unsigned)s->insn_count);
    if (g_c54x_irq_trace_ctsi && vec == 18 && s->pc == 0x07c8u &&
        g_c54x_irq_trace_dsp_steps >= g_c54x_irq_trace_ctsi_after &&
        g_c54x_irq_trace_dsp_steps <= g_c54x_irq_trace_ctsi_before) {
        g_c54x_irq_path_active = 1;
        g_c54x_irq_path_return_pc = from_pc;
        g_c54x_irq_path_return_sp =
            (uint16_t)(s->sp + (s->no_xpc ? 1u : 2u));
        g_c54x_irq_path_n = 0;
        fprintf(stderr,
                "[c54x] IRQ-PATH-START dsp=%llu vec=%d vector_pc=%04x return_pc=%04x entry_sp=%04x return_sp=%04x\n",
                (unsigned long long)g_c54x_irq_trace_dsp_steps, vec,
                (uint16_t)s->pc, from_pc, s->sp,
                g_c54x_irq_path_return_sp);
    }
}

void c54x_irq_trace_instruction(C54xState *s, uint16_t pc, uint16_t op)
{
    if (g_c54x_irq_queue_probe && s && pc == 0x45b2u &&
        !g_c54x_irq_04fa_history_triggered) {
        g_c54x_irq_04fa_history_triggered = 1u;
        c54x_irq_04fa_history_flush();
    }
    if (g_c54x_irq_queue_probe && s) {
        C54xIrq04faHistory *e =
            &g_c54x_irq_04fa_history[g_c54x_irq_04fa_history_next];
        e->pc = pc;
        e->op = op;
        e->sp = s->sp;
        e->st0 = s->st0;
        e->st1 = s->st1;
        memcpy(e->ar, s->ar, sizeof(e->ar));
        e->insn = (uint32_t)s->insn_count;
        e->a = (uint64_t)s->a;
        e->b = (uint64_t)s->b;
        e->read_n = 0u;
        g_c54x_irq_04fa_history_current = g_c54x_irq_04fa_history_next;
        g_c54x_irq_04fa_history_next =
            (g_c54x_irq_04fa_history_next + 1u) % C54X_IRQ_04FA_PREHISTORY_N;
        if (g_c54x_irq_04fa_history_n < C54X_IRQ_04FA_PREHISTORY_N)
            ++g_c54x_irq_04fa_history_n;
    }
    if (g_c54x_irq_queue_probe && s &&
        pc >= 0x45b2u && pc <= 0x45b9u) {
        static unsigned writer_pc_hits[8];
        unsigned slot = (unsigned)(pc - 0x45b2u);
        if (writer_pc_hits[slot] < 16u) {
            ++writer_pc_hits[slot];
            fprintf(stderr,
                    "[c54x] IRQ-04FA-WRITER pc=%04x hit=%u op=%04x insn=%u "
                    "sp=%04x stack=%04x,%04x,%04x "
                    "a=%010llx b=%010llx st0=%04x st1=%04x "
                    "ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x "
                    "04fa=%04x 2f07=%04x 2f0d=%04x b779=%04x\n",
                    pc, writer_pc_hits[slot], op, (unsigned)s->insn_count,
                    s->sp, s->data[s->sp],
                    s->data[(uint16_t)(s->sp - 1u)],
                    s->data[(uint16_t)(s->sp - 2u)],
                    (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
                    (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
                    s->st0, s->st1, s->ar[0], s->ar[1], s->ar[2], s->ar[3],
                    s->ar[4], s->ar[5], s->ar[6], s->ar[7], s->data[0x04fau],
                    s->data[0x2f07u], s->data[0x2f0du], s->data[0xb779u]);
        }
    }
    if (g_c54x_irq_cmp_path_active && s) {
        fprintf(stderr,
                "[c54x] IRQ-CMP-FETCH n=%u insn=%u pc=%04x op=%04x sp=%04x "
                "a=%010llx b=%010llx st0=%04x st1=%04x ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x\n",
                ++g_c54x_irq_cmp_path_n, (unsigned)s->insn_count, pc, op, s->sp,
                (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
                (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
                s->st0, s->st1, s->ar[0], s->ar[1], s->ar[2], s->ar[3],
                s->ar[4], s->ar[5], s->ar[6], s->ar[7]);
        if (pc == 0x2e35u || g_c54x_irq_cmp_path_n >= 4096u) {
            fprintf(stderr,
                    "[c54x] IRQ-CMP-PATH-END reason=%s n=%u insn=%u pc=%04x reads=%u\n",
                    pc == 0x2e35u ? "service" : "limit",
                    g_c54x_irq_cmp_path_n, (unsigned)s->insn_count, pc,
                    g_c54x_irq_cmp_path_reads);
            g_c54x_irq_cmp_path_active = 0;
        }
    }
    if (!g_c54x_irq_path_active || !s)
        goto queue_probe;
    if (pc == g_c54x_irq_path_return_pc &&
        s->sp >= g_c54x_irq_path_return_sp) {
        fprintf(stderr,
                "[c54x] IRQ-PATH-END reason=return n=%u dsp=%llu pc=%04x sp=%04x\n",
                g_c54x_irq_path_n,
                (unsigned long long)g_c54x_irq_trace_dsp_steps,
                pc, s->sp);
        g_c54x_irq_path_active = 0;
        g_c54x_irq_transfer_active = 1;
        g_c54x_irq_transfer_n = 0u;
        g_c54x_irq_transfer_overflow = 0u;
        g_c54x_irq_transfer_next = 0u;
        g_c54x_irq_transfer_state = s;
        return;
    }
    if (g_c54x_irq_path_n >= 1024u) {
        fprintf(stderr,
                "[c54x] IRQ-PATH-END reason=limit n=%u dsp=%llu pc=%04x sp=%04x\n",
                g_c54x_irq_path_n,
                (unsigned long long)g_c54x_irq_trace_dsp_steps,
                pc, s->sp);
        g_c54x_irq_path_active = 0;
        return;
    }
    fprintf(stderr,
            "[c54x] IRQ-PATH n=%u dsp=%llu insn=%u pc=%04x op=%04x sp=%04x ifr=%04x imr=%04x st0=%04x st1=%04x xpc=%u\n",
            ++g_c54x_irq_path_n,
            (unsigned long long)g_c54x_irq_trace_dsp_steps,
            (unsigned)s->insn_count, pc, op, s->sp, s->ifr, s->imr,
            s->st0, s->st1, s->xpc & 3u);
    return;

queue_probe:
    if (g_c54x_irq_queue_probe && s && g_c54x_irq_transfer_active &&
        ((pc >= 0x1a80u && pc <= 0x1b30u) ||
         (pc >= 0x1b9fu && pc <= 0x1bb5u)) &&
        g_c54x_irq_routine_n < 256u &&
        (!g_c54x_irq_routine_last_valid ||
         g_c54x_irq_routine_last_insn != (unsigned)s->insn_count ||
         g_c54x_irq_routine_last_pc != pc)) {
        g_c54x_irq_routine_last_insn = (unsigned)s->insn_count;
        g_c54x_irq_routine_last_pc = pc;
        g_c54x_irq_routine_last_valid = 1;
        fprintf(stderr,
                "[c54x] IRQ-QUEUE-ROUTINE #%u insn=%u pc=%04x op=%04x sp=%04x "
                "a=%010llx b=%010llx st0=%04x st1=%04x ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x "
                "q=%04x/%04x selector=%04x operand=%04x words=%04x,%04x\n",
                ++g_c54x_irq_routine_n, (unsigned)s->insn_count, pc, op, s->sp,
                (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
                (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
                s->st0, s->st1,
                s->ar[0], s->ar[1], s->ar[2], s->ar[3],
                s->ar[4], s->ar[5], s->ar[6], s->ar[7],
                c54x_irq_trace_cell(s, 0x0852u),
                c54x_irq_trace_cell(s, 0x0853u),
                c54x_irq_trace_cell(s, 0x0d29u),
                c54x_irq_trace_cell(s, 0x05b9u),
                s->prog[(uint16_t)(pc + 1u)],
                s->prog[(uint16_t)(pc + 2u)]);
    }
    if (g_c54x_irq_queue_probe && !g_c54x_irq_queue_probe_done &&
        g_c54x_irq_transfer_active && g_c54x_irq_transfer_n == 32u &&
        pc == 0x05b8u) {
        fprintf(stderr,
                "[c54x] IRQ-QUEUE-PROBE pc=%04x op=%04x insn=%u sp=%04x xpc=%u "
                "a=%010llx b=%010llx ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x "
                "stk=%04x,%04x,%04x,%04x,%04x,%04x words=%04x,%04x,%04x,%04x\n",
                pc, op, (unsigned)s->insn_count, s->sp, s->xpc & 3u,
                (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
                (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
                s->ar[0], s->ar[1], s->ar[2], s->ar[3],
                s->ar[4], s->ar[5], s->ar[6], s->ar[7],
                s->data[(uint16_t)(s->sp - 2u)],
                s->data[(uint16_t)(s->sp - 1u)], s->data[s->sp],
                s->data[(uint16_t)(s->sp + 1u)],
                s->data[(uint16_t)(s->sp + 2u)],
                s->data[(uint16_t)(s->sp + 3u)],
                s->prog[0x05b8u], s->prog[0x05b9u],
                s->prog[0x05bau], s->prog[0x05bbu]);
    }
}

void c54x_irq_trace_data_read(C54xState *s, uint16_t address, uint16_t value)
{
    uint16_t pc;

    if (g_c54x_irq_queue_probe && s && g_c54x_irq_04fa_history_n) {
        C54xIrq04faHistory *e =
            &g_c54x_irq_04fa_history[g_c54x_irq_04fa_history_current];
        if (e->read_n < C54X_IRQ_04FA_READS_PER_INSN) {
            e->read_addr[e->read_n] = address;
            e->read_value[e->read_n] = value;
            ++e->read_n;
        }
    }

    if (g_c54x_irq_queue_probe && !g_c54x_irq_cmp_path_active &&
        !g_c54x_irq_cmp_path_triggered && s &&
        g_c54x_irq_transfer_active && (uint16_t)s->pc == 0x1b06u &&
        address == 0x2605u && value == 0x4180u) {
        g_c54x_irq_cmp_path_triggered = 1u;
        g_c54x_irq_cmp_path_active = 1;
        g_c54x_irq_cmp_path_n = 0u;
        g_c54x_irq_cmp_path_reads = 0u;
        fprintf(stderr,
                "[c54x] IRQ-CMP-PATH-START insn=%u pc=%04x addr=%04x value=%04x "
                "sp=%04x a=%010llx b=%010llx st0=%04x st1=%04x ar3=%04x tail=%04x head=%04x\n",
                (unsigned)s->insn_count, (uint16_t)s->pc, address, value, s->sp,
                (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
                (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
                s->st0, s->st1, s->ar[3],
                c54x_irq_trace_cell(s, 0x0852u),
                c54x_irq_trace_cell(s, 0x0853u));
    }
    if (g_c54x_irq_cmp_path_active && s &&
        g_c54x_irq_cmp_path_reads < 4096u) {
        fprintf(stderr,
                "[c54x] IRQ-CMP-READ insn=%u pc=%04x addr=%04x value=%04x "
                "a=%010llx b=%010llx st0=%04x st1=%04x ar3=%04x\n",
                (unsigned)s->insn_count, (uint16_t)s->pc, address, value,
                (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
                (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
                s->st0, s->st1, s->ar[3]);
        ++g_c54x_irq_cmp_path_reads;
    }
    if (!g_c54x_irq_queue_probe || !g_c54x_irq_transfer_active || !s ||
        g_c54x_irq_routine_read_n >= 256u)
        return;
    pc = (uint16_t)s->pc;
    if (!((pc >= 0x1a80u && pc <= 0x1b30u) ||
          (pc >= 0x1b9fu && pc <= 0x1bb5u)))
        return;
    fprintf(stderr,
            "[c54x] IRQ-QUEUE-DREAD #%u pc=%04x op=%04x addr=%04x value=%04x "
            "a=%010llx b=%010llx st0=%04x st1=%04x ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x insn=%u\n",
            ++g_c54x_irq_routine_read_n, pc, s->prog[pc], address, value,
            (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
            (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
            s->st0, s->st1, s->ar[0], s->ar[1], s->ar[2], s->ar[3],
            s->ar[4], s->ar[5], s->ar[6], s->ar[7],
            (unsigned)s->insn_count);
}

void c54x_irq_trace_branch_operand(C54xState *s, uint16_t pc, uint16_t op,
                                  uint16_t operand)
{
    if (!g_c54x_irq_queue_probe || g_c54x_irq_queue_probe_done || !s ||
        !g_c54x_irq_transfer_active || g_c54x_irq_transfer_n != 32u ||
        pc != 0x05b8u || op != 0xf073u)
        return;
    g_c54x_irq_queue_probe_done = 1;
    fprintf(stderr,
            "[c54x] IRQ-QUEUE-BRANCH pc=%04x op=%04x fetched=%04x insn=%u "
            "src_prog=%04x src_data=%04x src_api=%04x target_prog=%04x target_data=%04x target_api=%04x\n",
            pc, op, operand, (unsigned)s->insn_count,
            s->prog[0x05b9u], s->data[0x05b9u],
            (s->api_ram && 0x05b9u >= 0x0800u && 0x05b9u < 0x2800u)
                ? s->api_ram[0x05b9u - 0x0800u] : 0u,
            s->prog[operand], s->data[operand],
            (s->api_ram && operand >= 0x0800u && operand < 0x2800u)
                ? s->api_ram[operand - 0x0800u] : 0u);
}

void c54x_irq_trace_data_store(C54xState *s, uint16_t address,
                               uint16_t old_value, uint16_t new_value,
                               uint16_t op, const char *space)
{
    static const uint16_t watched[] = {
        0x021eu, 0x20ffu, 0x2203u, 0x20fbu, 0x0852u, 0x0853u
    };
    unsigned index;

    if (!g_c54x_irq_queue_probe || !s)
        return;
    if (address != 0x05b9u) {
        for (index = 0; index < sizeof(watched) / sizeof(watched[0]); ++index)
            if (address == watched[index])
                break;
        if (index >= sizeof(watched) / sizeof(watched[0]) ||
            g_c54x_irq_cmp_store_n[index] >= 16u)
            return;
        fprintf(stderr,
                "[c54x] IRQ-CMP-STORE #%u space=%s addr=%04x old=%04x new=%04x pc=%04x op=%04x insn=%u sp=%04x\n",
                ++g_c54x_irq_cmp_store_n[index], space ? space : "?", address,
                old_value, new_value, (uint16_t)s->pc, op,
                (unsigned)s->insn_count, s->sp);
        return;
    }
    if (g_c54x_irq_queue_store_n >= 16u)
        return;
    fprintf(stderr,
            "[c54x] IRQ-QUEUE-STORE #%u space=%s addr=%04x old=%04x new=%04x pc=%04x op=%04x insn=%u sp=%04x\n",
            ++g_c54x_irq_queue_store_n, space ? space : "?", address,
            old_value, new_value,
            (uint16_t)s->pc, op, (unsigned)s->insn_count, s->sp);
}

void c54x_irq_trace_mvdpevent(C54xState *s, uint16_t pc, uint16_t op,
                              uint16_t source_addr, uint16_t source_value,
                              uint16_t dest_addr)
{
    if (!g_c54x_irq_queue_probe || !s || pc != 0x0f2fu || op != 0x7d92u ||
        dest_addr != 0x05b9u)
        return;
    fprintf(stderr,
            "[c54x] IRQ-QUEUE-MVDP pc=%04x op=%04x src=%04x:%04x dest=%04x insn=%u "
            "a=%010llx b=%010llx ar=%04x,%04x,%04x,%04x,%04x,%04x,%04x,%04x sp=%04x\n",
            pc, op, source_addr, source_value, dest_addr, (unsigned)s->insn_count,
            (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
            (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
            s->ar[0], s->ar[1], s->ar[2], s->ar[3], s->ar[4], s->ar[5],
            s->ar[6], s->ar[7], s->sp);
}

void c54x_irq_trace_transfer(C54xState *s, uint16_t pc, uint16_t op,
                             uint16_t next_pc, int control_transfer)
{
    C54xIrqTransfer *event;

    if (!g_c54x_irq_transfer_active || !s || !control_transfer)
        return;
    if (g_c54x_irq_cmp_path_active)
        fprintf(stderr,
                "[c54x] IRQ-CMP-XFER insn=%u pc=%04x op=%04x next=%04x "
                "sp=%04x a=%010llx b=%010llx st0=%04x st1=%04x ar3=%04x\n",
                (unsigned)s->insn_count, pc, op, next_pc, s->sp,
                (unsigned long long)((uint64_t)s->a & UINT64_C(0xffffffffff)),
                (unsigned long long)((uint64_t)s->b & UINT64_C(0xffffffffff)),
                s->st0, s->st1, s->ar[3]);
    g_c54x_irq_transfer_state = s;
    event = &g_c54x_irq_transfer_ring[g_c54x_irq_transfer_next];
    event->pc = pc;
    event->op = op;
    event->next_pc = next_pc;
    event->sp = s->sp;
    event->ifr = s->ifr;
    event->imr = s->imr;
    event->st0 = s->st0;
    event->st1 = s->st1;
    event->tail = c54x_irq_trace_cell(s, 0x0852u);
    event->head = c54x_irq_trace_cell(s, 0x0853u);
    event->insn = (uint32_t)s->insn_count;
    g_c54x_irq_transfer_next =
        (g_c54x_irq_transfer_next + 1u) % C54X_IRQ_TRANSFER_RING_MAX;
    if (g_c54x_irq_transfer_n < C54X_IRQ_TRANSFER_RING_MAX)
        ++g_c54x_irq_transfer_n;
    else if (g_c54x_irq_transfer_overflow != UINT_MAX)
        ++g_c54x_irq_transfer_overflow;
}

void c54x_irq_trace_queue_cursor_write(C54xState *s, uint16_t address,
                                       uint16_t value)
{
    if (!g_c54x_irq_transfer_active || !s || address != 0x0853u)
        return;
    g_c54x_irq_transfer_state = s;
    if (value == c54x_irq_trace_cell(s, 0x0852u))
        c54x_irq_trace_transfer_flush("head-caught-tail");
}

void c54x_irq_trace_return(C54xState *s, const char *kind, uint16_t next_pc)
{
    C54xIrqTraceToken token;

    if (!g_c54x_irq_trace || !s)
        return;
    /* FRETD is a far subroutine return: it does not clear INTM and therefore
     * cannot retire the interrupt frame.  The caller passes kind == NULL for
     * this deliberately suppressed event.  Leave the IRQ token on the stack
     * so a later RETE/RETED/FRETED still pairs with its accepted vector. */
    if (!kind)
        return;
    if (c54x_irq_trace_filter_active()) {
        if (g_c54x_irq_trace_stack_overflow) {
            g_c54x_irq_trace_stack_overflow--;
            return;
        }
        if (!g_c54x_irq_trace_stack_n)
            return;
        token = g_c54x_irq_trace_stack[--g_c54x_irq_trace_stack_n];
        if (!token.selected || token.return_pc != next_pc)
            return;
    }
    if (g_c54x_irq_trace_n >= g_c54x_irq_trace_max)
        return;
    fprintf(stderr,
            "[c54x] IRQ-RETURN #%u kind=%s pc=%04x next=%04x "
            "xpc=%u sp=%04x imr=%04x ifr=%04x ifr_known=%04x st1=%04x intm=%u insn=%u\n",
            ++g_c54x_irq_trace_n, kind, (uint16_t)s->pc, next_pc,
            s->xpc & 3u, s->sp, s->imr, s->ifr, (uint16_t)~s->ifr_unknown,
            s->st1, (unsigned)!!(s->st1 & ST1_INTM), (unsigned)s->insn_count);
}

/* Read-only INT2 ownership rows are configured here so their state and
 * formatting do not enlarge the interpreter translation unit. */
int c54x_irq_trace_int2_owner_match(C54xState *s, int vec,
                                    C54xIrqTraceDataRead read_cell)
{
    if (g_int2_ownership < 0)
        g_int2_ownership = getenv("DSP54_INT2OWNERSHIP") ? 1 : 0;
    if (g_int2_window < 0)
        g_int2_window = mad2_ctsi_int2_window_configured &&
                       mad2_ctsi_int2_window_configured();
    if (vec != 18 || !s)
        return 0;
    if (g_int2_window && mad2_ctsi_int2_window_match &&
        mad2_ctsi_int2_window_match())
        return 1;
    if (!g_int2_ownership || g_int2_ownership_n >= 96u || !read_cell)
        return 0;
    return read_cell(s, 0x00ACu) == 0x000Au &&
           read_cell(s, 0x194Cu) == 0x0050u &&
           s->insn_count >= 70000000u;
}

int c54x_irq_trace_int2_window_match(void)
{
    return g_int2_window && mad2_ctsi_int2_window_match &&
           mad2_ctsi_int2_window_match();
}

void c54x_irq_trace_int2_boundary(const char *stage, C54xState *s,
                                  uint16_t ifr_before, uint16_t ifr_after,
                                  C54xIrqTraceU32Read read_frame,
                                  C54xIrqTraceU32Read read_pos)
{
    uint32_t frame, pos;
    uint64_t generation = 0u;
    if (!g_int2_boundary.initialized) {
        const char *e = cdbg_env("DSP54_INT2BOUNDARY");
        char *end;
        unsigned long lo, hi;
        g_int2_boundary.initialized = 1;
        if (!e || !*e)
            return;
        lo = strtoul(e, &end, 0);
        if (end == e || *end != ',')
            return;
        hi = strtoul(end + 1, &end, 0);
        if (*end != '\0' || lo > UINT32_MAX || hi > UINT32_MAX || hi < lo)
            return;
        g_int2_boundary.fn_lo = (uint32_t)lo;
        g_int2_boundary.fn_hi = (uint32_t)hi;
        g_int2_boundary.enabled = 1;
    }
    if (!g_int2_boundary.enabled || !s || g_int2_boundary.lines >= 128u ||
        !mad2_ctsi_int2_window_match || !mad2_ctsi_int2_window_match())
        return;
    if (!stage || (strcmp(stage, "raise") != 0 &&
                   strcmp(stage, "service-run") != 0 &&
                   strcmp(stage, "service-idle") != 0 &&
                   strcmp(stage, "pending-replay") != 0))
        return;
    if (!read_frame || !read_pos)
        return;
    frame = read_frame();
    if (frame < g_int2_boundary.fn_lo || frame > g_int2_boundary.fn_hi)
        return;
    pos = read_pos();
    if (mad2_ctsi_int2_window_generation)
        generation = mad2_ctsi_int2_window_generation();
    fprintf(stderr,
            "[c54x] INT2BOUNDARY #%u stage=%s air=%u/%u gen=%llu "
            "deadline=ledger-by-gen pc=%04x b=%010llx ar3=%04x ar4=%04x "
            "brc=%04x rptb=%u rpt=%u rptarm=%u delay=%u intm=%u "
            "ifr=%04x->%04x imr=%04x idle=%u insn=%u cycles=%llu ifr_known_now=%04x\n",
            ++g_int2_boundary.lines, stage, frame, pos,
            (unsigned long long)generation, (uint16_t)s->pc,
            (unsigned long long)(s->b & 0xFFFFFFFFFFULL), s->ar[3], s->ar[4],
            s->brc, (unsigned)s->rptb_active, (unsigned)s->rpt_active,
            (unsigned)s->rpt_arming, (unsigned)s->delay_slots,
            (unsigned)!!(s->st1 & ST1_INTM), ifr_before, ifr_after, s->imr,
            (unsigned)s->idle, (unsigned)s->insn_count,
            (unsigned long long)s->cycles, (uint16_t)~s->ifr_unknown);
}

void c54x_irq_trace_int2_owner_log(const char *stage, C54xState *s,
                                  uint16_t ifr_before, uint16_t ifr_after,
                                  C54xIrqTraceDataRead read_cell)
{
    if (!g_int2_ownership || !s || g_int2_ownership_n >= 96u || !read_cell)
        return;
    fprintf(stderr,
            "[c54x] INT2OWN #%u stage=%s insn=%u pc=%04x "
            "ifr=%04x->%04x imr=%04x st1=%04x intm=%u idle=%u "
            "delay=%u xc=%u rpt=%u rptarm=%u sp=%04x "
            "mode=%04x desc=%04x idx=%04x limit=%04x state=%04x ifr_known_now=%04x\n",
            ++g_int2_ownership_n, stage, (unsigned)s->insn_count, s->pc,
            ifr_before, ifr_after, s->imr, s->st1,
            (unsigned)!!(s->st1 & ST1_INTM), (unsigned)s->idle,
            (unsigned)s->delay_slots, (unsigned)s->xc_guard,
            (unsigned)s->rpt_active, (unsigned)s->rpt_arming, s->sp,
            read_cell(s, 0x00ACu), read_cell(s, 0x194Cu),
            read_cell(s, 0x19FEu), read_cell(s, 0x19FFu),
            read_cell(s, 0x195Bu), (uint16_t)~s->ifr_unknown);
}

#endif
