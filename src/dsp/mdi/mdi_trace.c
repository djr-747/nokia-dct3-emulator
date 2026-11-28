// mdi_trace — see mdi_trace.h for why this replaces the per-engine ring logs.
#include "dsp/mdi/mdi_trace.h"
#include "dsp/host/dsp_mdi_trace.h"
#include "hw/mad2/mad2.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int mdi_trace_level(void) {
    static int lvl = -1;
    if (lvl < 0) { const char* e = getenv("MDILOG"); lvl = (e && *e) ? atoi(e) : 0; }
    return lvl;
}

static char g_origin_backend[8] = "?";
static char g_origin_model[16] = "?";
static char g_origin_rom[16] = "?";

static void copy_field(char *dst, size_t n, const char *src) {
    size_t i = 0;
    if (!src) src = "?";
    while (i + 1u < n && src[i] &&
           ((src[i] >= 'A' && src[i] <= 'Z') || (src[i] >= 'a' && src[i] <= 'z') ||
            (src[i] >= '0' && src[i] <= '9') || src[i] == '.' || src[i] == '_' ||
            src[i] == '-'))
        dst[i] = src[i], i++;
    dst[i] = '\0';
    if (!dst[0]) { dst[0] = '?'; dst[1] = '\0'; }
}

void mdi_trace_set_origin(const char *backend, const char *model, const char *rom) {
    if (backend) copy_field(g_origin_backend, sizeof g_origin_backend, backend);
    if (model) copy_field(g_origin_model, sizeof g_origin_model, model);
    if (rom) copy_field(g_origin_rom, sizeof g_origin_rom, rom);
}

void mdi_trace_origin_fields(char *out, size_t n) {
    snprintf(out, n, "backend=%s model=%s rom=%s",
             g_origin_backend, g_origin_model, g_origin_rom);
}

static void init_event(DspMdiTraceEvent *event, const char *tag,
                       uint64_t dsp_steps, uint64_t mcu_steps) {
    memset(event, 0, sizeof *event);
    copy_field(event->tag, sizeof event->tag, tag);
    mdi_trace_origin_fields(event->origin, sizeof event->origin);
    event->dsp_steps = dsp_steps;
    event->mcu_steps = mcu_steps;
}

uint8_t mdi_trace_peek_mem(const struct Mad2* m, void* ctx, uint32_t mcu_addr) {
    (void)ctx;
    if (!m->mem) return 0;
    return m->mem[mcu_addr & m->mem_mask];
}

// Cursors are stored big-endian in shared RAM, same as every other MAD2 mailbox word.
static uint16_t peek16(const struct Mad2* m, MdiPeekFn peek, void* ctx, uint32_t addr) {
    return (uint16_t)((peek(m, ctx, addr) << 8) | peek(m, ctx, addr + 1u));
}

int mdi_trace_sample(const struct Mad2* m, MdiCursorSnapshot* out,
                     MdiPeekFn peek, void* ctx) {
    if (!m || !out || !peek) return 0;
    const uint32_t snd_q = m->fw.mdisnd_q, snd_tp = m->fw.mdisnd_tail;
    const uint32_t rcv_q = m->fw.mdircv_q, rcv_tp = m->fw.mdircv_tail;
    if (!snd_q || !snd_tp || !rcv_q || !rcv_tp) return 0;
    /* The partner cursor sits one word above its tail in every DCT3 layout. */
    MdiCursorSnapshot next;
    memset(&next, 0, sizeof next);
    next.snd_tail = peek16(m, peek, ctx, snd_tp);
    next.snd_head = peek16(m, peek, ctx, snd_tp + 2u);
    next.rcv_tail = peek16(m, peek, ctx, rcv_tp);
    next.rcv_head = peek16(m, peek, ctx, rcv_tp + 2u);
    next.valid = 1u;
    *out = next;
    return 1;
}

// Decode and print the records occupying word range [from, to) of one ring.
//
// `from`/`to` are WORD indices; the range wraps. We walk record-by-record: word 0 of each is
// {len, op} and the payload is the next `len` bytes, so the next record starts `1 + (len+1)/2`
// words along. A malformed/zero-length walk would spin, so the step is floored at one word and
// the loop is bounded by the ring size.
static void dump_range(const struct Mad2* m, MdiPeekFn peek, void* ctx, const char* tag,
                       const char* dir, const char* ring_name,
                       uint32_t base, uint32_t ring_bytes, uint16_t from, uint16_t to,
                       MdiTraceProducerMask producer_mask) {
    if (!ring_bytes) return;
    const uint32_t ring_words = ring_bytes / 2u;
    if (!ring_words) return;
    /*
     * The hardware cursors are absolute HPI-window word indices, not offsets
     * relative to this ring.  MDISND starts at word 0x00, while MDIRCV starts
     * at word 0x80 (MCU 0x10100).  Treating an MDIRCV cursor such as 0x80 as
     * a relative offset made the observer read 0x10138, then wrap into cursor
     * range 0..99 and decode stale API/upload cells as hundreds of bogus
     * records.  Keep cursor arithmetic in the absolute domain and translate
     * to a ring-relative offset only for the memory access.
     */
    const uint16_t first_word = (uint16_t)((base & 0x0fffu) / 2u);
    uint16_t w = from;
    for (unsigned guard = 0; guard < ring_words && w != to; ++guard) {
        const uint32_t rel_word =
            ((uint32_t)w + ring_words - (uint32_t)first_word) % ring_words;
        const uint32_t off = rel_word * 2u;
        const uint8_t  len = peek(m, ctx, base + off);
        const uint8_t  op  = peek(m, ctx, base + off + 1u);
        // A {0,0} word is not a record — it is untouched ring. The cursors legitimately sweep
        // across zeroed ring at init and after a wrap, and reporting those as records buried the
        // real traffic under hundreds of empty lines. Skip them, but keep walking.
        if (!op && !len) { w = (uint16_t)((w + 1u) % ring_words); continue; }
        /* Copy the decoded values before handing the event to the harness.
         * The formatter owns stdout and its historical flush point; this
         * sampler must not expose ring pointers or defer a ring read. */
        DspMdiTraceEvent event;
        init_event(&event, tag, m->dsp_steps, m->mcu_steps);
        event.kind = DSP_MDI_TRACE_RECORD;
        event.direction = (dir[0] == 'm') ? DSP_MDI_TRACE_M2D
                                          : DSP_MDI_TRACE_D2M;
        event.ring = (ring_name[0] == 's') ? DSP_MDI_TRACE_SND
                                           : DSP_MDI_TRACE_RCV;
        event.op = op;
        event.length = len;
        event.word = w;
        event.data_len = len;
        for (unsigned i = 0; i < len; ++i)
            event.data[i] = peek(m, ctx, base + ((off + 2u + i) % ring_bytes));
        /* A masked producer is still decoded and advances the viewpoint's
         * cursor below.  Only duplicate payload emission is suppressed; the
         * caller may still observe this viewpoint's consumed head movement. */
        if (mdi_trace_level() &&
            (producer_mask & (event.direction == DSP_MDI_TRACE_M2D
                                  ? MDI_TRACE_PRODUCER_M2D
                                  : MDI_TRACE_PRODUCER_D2M)))
            dsp_mdi_trace_emit(&event);
        // Advance past word0 + the payload, rounded up to whole words (records are word-aligned).
        uint32_t step = 1u + ((uint32_t)len + 1u) / 2u;
        if (step < 1u) step = 1u;
        w = (uint16_t)(first_word +
            (((uint32_t)w - first_word + step) % ring_words));
    }
}

void mdi_trace_poll_snapshot_producer_mask(
    const struct Mad2* m, MdiTrace* t, const char* tag, MdiPeekFn peek,
    void* ctx, const MdiCursorSnapshot* sample,
    MdiTraceProducerMask producer_mask) {
    /* The TCH UL forward tap needs the poll to run (to decode M2D op-1B)
     * even when MDILOG printing is off; emission itself stays level-gated
     * in dump_range, so no log spam results. */
    if (!mdi_trace_level() || !m || !t ||
        !peek || !sample || !sample->valid) return;
    const uint32_t snd_q = m->fw.mdisnd_q, snd_tp = m->fw.mdisnd_tail;
    const uint32_t rcv_q = m->fw.mdircv_q, rcv_tp = m->fw.mdircv_tail;
    if (!snd_q || !snd_tp || !rcv_q || !rcv_tp) return;
    const uint32_t snd_bytes = snd_tp - snd_q, rcv_bytes = rcv_tp - rcv_q;

    const uint16_t snd_tail = sample->snd_tail, snd_head = sample->snd_head;
    const uint16_t rcv_tail = sample->rcv_tail, rcv_head = sample->rcv_head;

    if (!t->primed) {                       // latch only: never report the pre-existing state
        t->primed = 1;
        t->snd_tail = snd_tail; t->snd_head = snd_head;
        t->rcv_tail = rcv_tail; t->rcv_head = rcv_head;
        return;
    }
    const int lvl = mdi_trace_level();
    // Produce sides carry the payload — these are the lines that answer "did anyone reply?".
    if (snd_tail != t->snd_tail)
        dump_range(m, peek, ctx, tag, "m2d", "snd", snd_q, snd_bytes,
                   t->snd_tail, snd_tail, producer_mask);
    if (rcv_tail != t->rcv_tail)
        dump_range(m, peek, ctx, tag, "d2m", "rcv", rcv_q, rcv_bytes,
                   t->rcv_tail, rcv_tail, producer_mask);
    if (lvl >= 2) {                          // consume sides: cursor movement, no payload re-dump
        if (snd_head != t->snd_head) {
            DspMdiTraceEvent event;
            init_event(&event, tag, m->dsp_steps, m->mcu_steps);
            event.kind = DSP_MDI_TRACE_CONSUMED;
            event.direction = DSP_MDI_TRACE_M2D;
            event.ring = DSP_MDI_TRACE_SND;
            event.from = t->snd_head;
            event.to = snd_head;
            dsp_mdi_trace_emit(&event);
        }
        if (rcv_head != t->rcv_head) {
            DspMdiTraceEvent event;
            init_event(&event, tag, m->dsp_steps, m->mcu_steps);
            event.kind = DSP_MDI_TRACE_CONSUMED;
            event.direction = DSP_MDI_TRACE_D2M;
            event.ring = DSP_MDI_TRACE_RCV;
            event.from = t->rcv_head;
            event.to = rcv_head;
            dsp_mdi_trace_emit(&event);
        }
    }
    t->snd_tail = snd_tail; t->snd_head = snd_head;
    t->rcv_tail = rcv_tail; t->rcv_head = rcv_head;
}

void mdi_trace_poll_snapshot(const struct Mad2* m, MdiTrace* t,
                             const char* tag, MdiPeekFn peek, void* ctx,
                             const MdiCursorSnapshot* sample) {
    mdi_trace_poll_snapshot_producer_mask(m, t, tag, peek, ctx, sample,
                                           MDI_TRACE_PRODUCER_ALL);
}

void mdi_trace_poll_producer_mask(const struct Mad2* m, MdiTrace* t,
                                  const char* tag, MdiPeekFn peek, void* ctx,
                                  MdiTraceProducerMask producer_mask) {
    MdiCursorSnapshot sample;
    if (!mdi_trace_level() || !m ||
        !mdi_trace_sample(m, &sample, peek, ctx)) return;
    mdi_trace_poll_snapshot_producer_mask(m, t, tag, peek, ctx, &sample,
                                           producer_mask);
}

void mdi_trace_poll(const struct Mad2* m, MdiTrace* t, const char* tag,
                    MdiPeekFn peek, void* ctx) {
    mdi_trace_poll_producer_mask(m, t, tag, peek, ctx,
                                 MDI_TRACE_PRODUCER_ALL);
}
