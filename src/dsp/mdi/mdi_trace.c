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

/* The selected board, including an alternate ROM fitted to the same
 * model, is authoritative. Keep the explicit diagnostic reply override. */
static unsigned rom_digit(const struct Mad2 *m, bool cosim)
{
    const char *override = getenv("DSPROMVER");
    if (override && override[0] >= '1' && override[0] <= '9' && !override[1])
        return (unsigned)(override[0] - '0');
    switch (m->board_protocol) {
    case DSP54_RF_PROTOCOL_ROM3: return 3;
    case DSP54_RF_PROTOCOL_ROM4: return 4;
    case DSP54_RF_PROTOCOL_ROM5: return 5;
    case DSP54_RF_PROTOCOL_ROM6: return 6;
    default:
        if (!cosim && (m->fw.dsp_boot_ready == 4 || m->fw.dsp_boot_ready == 6))
            return m->fw.dsp_boot_ready;
        return 0;
    }
}

void mdi_trace_origin_fields(const struct Mad2 *m, bool cosim, char *out, size_t n)
{
    char model[16], rom[] = "rom?";
    const unsigned digit = rom_digit(m, cosim);
    copy_field(model, sizeof model, m->model ? m->model->name : NULL);
    if (digit)
        rom[3] = (char)('0' + digit);
    snprintf(out, n, "backend=%s model=%s rom=%s",
             cosim ? "cosim" : "hle", model, digit ? rom : "?");
}

static void init_event(DspMdiTraceEvent *event, const struct Mad2 *m,
                       MdiTraceView view, DspMdiTraceDirection direction)
{
    memset(event, 0, sizeof *event);
    strcpy(event->tag, view.source == MDI_VIEW_C54X_HPI ? "cosim" : "mcu");
    mdi_trace_origin_fields(m, view.source != MDI_VIEW_HLE_RAM, event->origin, sizeof event->origin);
    event->direction = direction;
    event->ring = direction == DSP_MDI_TRACE_M2D ? DSP_MDI_TRACE_SND : DSP_MDI_TRACE_RCV;
    const bool hpi = view.source == MDI_VIEW_C54X_HPI;
    event->dsp_steps = hpi ? m->dsp_steps : view.peer_step;
    event->mcu_steps = hpi ? view.peer_step : m->mcu_steps;
}

static uint8_t peek_mem(const struct Mad2* m, void* ctx, uint32_t mcu_addr) {
    (void)ctx;
    if (!m->mem) return 0;
    return m->mem[mcu_addr & m->mem_mask];
}

static int has_rings(const struct Mad2 *m)
{
    return m && m->fw.mdisnd_q && m->fw.mdisnd_tail &&
           m->fw.mdircv_q && m->fw.mdircv_tail;
}

static inline uint16_t peek16(const struct Mad2 *m, MdiPeekFn peek, void *ctx,
                              uint32_t addr)
{
    return (uint16_t)((peek(m, ctx, addr) << 8) | peek(m, ctx, addr + 1u));
}

/* The partner cursor is one big-endian word above its tail. Keep the
 * plain RAM reader visible here so the MCU path needs no callback. */
static inline MdiCursorSnapshot cursors(const struct Mad2 *m, MdiPeekFn peek, void *ctx)
{
    const uint32_t snd = m->fw.mdisnd_tail, rcv = m->fw.mdircv_tail;
    return (MdiCursorSnapshot){
        .snd_tail = peek16(m, peek, ctx, snd),
        .snd_head = peek16(m, peek, ctx, snd + 2u),
        .rcv_tail = peek16(m, peek, ctx, rcv),
        .rcv_head = peek16(m, peek, ctx, rcv + 2u),
        .valid = 1,
    };
}

/* Cursors are absolute HPI word indices. Walk the newly published interval
 * relative to this ring so gaps and records wrap at the same boundary. */
static void dump_range(const struct Mad2 *m, MdiPeekFn peek, void *ctx,
                       MdiTraceView view, DspMdiTraceDirection direction,
                       uint32_t base, uint32_t tail_addr, uint16_t from, uint16_t to)
{
    if (tail_addr <= base || ((tail_addr | base) & 1u))
        return;
    const uint32_t first = (base & 0xfffu) / 2u;
    const uint32_t bytes = tail_addr - base;
    const uint32_t words = bytes / 2u;
    uint32_t pos = from - first;
    const uint32_t end = to - first;
    if (words > UINT16_MAX + 1u - first || pos >= words || end >= words)
        return;

    uint32_t pending = (end + words - pos) % words;
    while (pending) {
        const uint32_t off = pos * 2u;
        const uint8_t len = peek(m, ctx, base + off);
        const uint8_t op = peek(m, ctx, base + off + 1u);
        const uint32_t step = 1u + (len + 1u) / 2u;
        if (step > pending)
            return;  /* Truncated record. Never read beyond the producer. */
        if (op || len) {
            DspMdiTraceEvent event;
            init_event(&event, m, view, direction);
            event.kind = DSP_MDI_TRACE_RECORD;
            event.op = op;
            event.length = len;
            event.word = (uint16_t)(first + pos);
            event.data_len = len;
            for (unsigned i = 0; i < len; ++i)
                event.data[i] = peek(m, ctx, base + ((off + 2u + i) % bytes));
            dsp_mdi_trace_emit(&event);
        }
        pos = (pos + step) % words;
        pending -= step;
    }
}

static void consumed(const struct Mad2 *m, MdiTraceView view, DspMdiTraceDirection dir,
                     uint16_t from, uint16_t to)
{
    if (from == to)
        return;
    DspMdiTraceEvent event;
    init_event(&event, m, view, dir);
    event.kind = DSP_MDI_TRACE_CONSUMED;
    event.from = from;
    event.to = to;
    dsp_mdi_trace_emit(&event);
}

void mdi_trace_poll_snapshot(const struct Mad2 *m, MdiTrace *last, MdiTraceView view,
                             MdiPeekFn peek, void *ctx, const MdiCursorSnapshot *sample)
{
    const int level = mdi_trace_level();
    if (!level || !last || !peek || !has_rings(m))
        return;
    MdiCursorSnapshot live;
    if (!sample) {
        live = cursors(m, peek, ctx);
        sample = &live;
    }
    if (!sample->valid)
        return;
    if (last->valid) {
        if (last->snd_tail != sample->snd_tail && view.source != MDI_VIEW_C54X_RAM)
            dump_range(m, peek, ctx, view, DSP_MDI_TRACE_M2D, m->fw.mdisnd_q,
                       m->fw.mdisnd_tail, last->snd_tail, sample->snd_tail);
        if (last->rcv_tail != sample->rcv_tail)
            dump_range(m, peek, ctx, view, DSP_MDI_TRACE_D2M, m->fw.mdircv_q,
                       m->fw.mdircv_tail, last->rcv_tail, sample->rcv_tail);
        if (level >= 2) {
            consumed(m, view, DSP_MDI_TRACE_M2D, last->snd_head, sample->snd_head);
            consumed(m, view, DSP_MDI_TRACE_D2M, last->rcv_head, sample->rcv_head);
        }
    }
    *last = *sample;
}

const MdiCursorSnapshot *mdi_trace_poll_mcu(const struct Mad2 *m, MdiTrace *last,
                                            MdiTraceView view)
{
    if (!last || !has_rings(m))
        return NULL;
    const MdiCursorSnapshot sample = cursors(m, peek_mem, NULL);
    if (!last->valid || last->snd_tail != sample.snd_tail ||
        last->snd_head != sample.snd_head || last->rcv_tail != sample.rcv_tail ||
        last->rcv_head != sample.rcv_head)
        mdi_trace_poll_snapshot(m, last, view, peek_mem, NULL, &sample);
    return last;
}
