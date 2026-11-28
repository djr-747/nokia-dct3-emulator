// mdi_queue — see mdi_queue.h. Extracted verbatim from the ROM-4/ROM-6 copies, which were
// line-for-line equivalent over byte-identical record types.

#include "dsp/mdi/mdi_queue.h"
#include "dsp/mdi/mdi.h"
#include "dsp/host/dsp_driver.h"
#include "hw/mad2/mad2.h"

#include <string.h>

static int mdi_queue_enqueue_impl(MdiQueue* q, uint64_t now,
                                   uint8_t op, const uint8_t* payload,
                                   uint8_t len, MdiPostCallback post_cb,
                                   void *post_opaque) {
    uint8_t nt = (uint8_t)((q->p_tail + 1u) % MDI_PENDING_N);
    if (nt == q->p_head) return 0;                  // FIFO full: drop (real overflow)
    MdiRec* rec = &q->pending[q->p_tail];
    memset(rec, 0, sizeof *rec);
    rec->op = op; rec->len = len;
    if (len > MDI_RCVMAX) len = MDI_RCVMAX, rec->len = len;
    for (uint8_t i = 0; i < len; ++i) rec->bytes[i] = payload ? payload[i] : 0u;
    rec->enq = now; rec->due = now;
    rec->post_cb = post_cb;
    rec->post_opaque = post_opaque;
    q->p_tail = nt;
    return 1;
}

int mdi_queue_enqueue(MdiQueue* q, uint64_t now,
                      uint8_t op, const uint8_t* payload, uint8_t len) {
    return mdi_queue_enqueue_impl(q, now, op, payload, len, NULL, NULL);
}

int mdi_queue_enqueue_with_post(MdiQueue* q, uint64_t now,
                                 uint8_t op, const uint8_t* payload,
                                 uint8_t len, MdiPostCallback post_cb,
                                 void *post_opaque) {
    return mdi_queue_enqueue_impl(q, now, op, payload, len,
                                   post_cb, post_opaque);
}

static int mdi_queue_enqueue_at_impl(MdiQueue* q, uint64_t now, uint64_t due,
                                      uint8_t op, const uint8_t* payload,
                                      uint8_t len, MdiPostCallback post_cb,
                                      void *post_opaque) {
    for (unsigned i = 0; i < MDI_DELAYED_N; ++i) {
        MdiRec* rec = &q->delayed[i];
        if (rec->used) continue;
        memset(rec, 0, sizeof *rec);
        rec->op = op; rec->len = (len > MDI_RCVMAX) ? MDI_RCVMAX : len;
        for (uint8_t k = 0; k < rec->len; ++k) rec->bytes[k] = payload ? payload[k] : 0u;
        rec->enq = now; rec->due = due; rec->used = 1;
        rec->post_cb = post_cb;
        rec->post_opaque = post_opaque;
        q->delayed_mask |= (UINT64_C(1) << i);
        return 1;
    }
    // delayed queue full: fall back to immediate (drop the delay rather than the record).
    return mdi_queue_enqueue_impl(q, now, op, payload, len,
                                  post_cb, post_opaque);
}

int mdi_queue_enqueue_at(MdiQueue* q, uint64_t now, uint64_t due,
                         uint8_t op, const uint8_t* payload, uint8_t len) {
    return mdi_queue_enqueue_at_impl(q, now, due, op, payload, len,
                                     NULL, NULL);
}

int mdi_queue_enqueue_at_with_post(MdiQueue* q, uint64_t now, uint64_t due,
                                    uint8_t op, const uint8_t* payload,
                                    uint8_t len, MdiPostCallback post_cb,
                                    void *post_opaque) {
    return mdi_queue_enqueue_at_impl(q, now, due, op, payload, len,
                                     post_cb, post_opaque);
}

void mdi_queue_pump_delayed(MdiQueue* q, uint64_t now) {
    for (unsigned i = 0; i < MDI_DELAYED_N; ++i) {
        MdiRec* rec = &q->delayed[i];
        if (rec->used && now >= rec->due) {
            // Do not silently lose a matured record when the ready FIFO is full. Keep the
            // delayed slot occupied and retry on the next pump; this also makes the enqueue
            // success contract meaningful for delayed protocol events.
            if (mdi_queue_enqueue_with_post(q, now, rec->op, rec->bytes,
                                             rec->len, rec->post_cb,
                                             rec->post_opaque)) {
                rec->used = 0;
                q->delayed_mask &= ~(UINT64_C(1) << i);
            }
        }
    }
}

void mdi_queue_expire_stale(MdiQueue* q, uint64_t now, uint64_t ttl) {
    while (q->p_head != q->p_tail) {
        MdiRec* rec = &q->pending[q->p_head];
        if (now - rec->enq <= ttl) break;           // FIFO is roughly time-ordered
        q->p_head = (uint8_t)((q->p_head + 1u) % MDI_PENDING_N);
    }
}

const MdiRec* mdi_queue_peek(const MdiQueue* q) {
    return (q->p_head == q->p_tail) ? 0 : &q->pending[q->p_head];
}

int mdi_queue_post(const DspHostServices* svc, MdiQueue* q, uint64_t ka_cyc, struct DspDriverState* drv) {
    if (q->p_head == q->p_tail) return 0;           // FIFO empty
    MdiRec* rec = &q->pending[q->p_head];

    // Ring posting: FAITHFUL producer semantics. We write at our own producer cursor and
    // advance only it; the MCU owns the consumer (0x1ca) and we never touch it. Several
    // records may be in flight, and a record may straddle the ring wrap — the MCU's drain
    // reads halfword-by-halfword and wraps MID-RECORD (3410 v5.46 0x34832A..0x348334).
    // See mdi_d2m_append for the full derivation.
    if (!mdi_d2m_append(svc->mem.base, svc->mem.mask, svc->fw.mdircv_q, svc->fw.mdircv_tail,
                        svc->fw.mdircv_head, rec->op, rec->bytes, rec->len)) return 0;

    svc->irq.raise_fiq(svc->irq.ctx, 0);
    q->p_head = (uint8_t)((q->p_head + 1u) % MDI_PENDING_N);
    if (rec->post_cb)
        rec->post_cb(rec, rec->post_opaque);
    // Real d2m traffic feeds the firmware's MDI-activity counter — re-pace the idle telemetry
    // heartbeat so it only ever fills genuine DSP silence.
    drv->hb_next_cyc = svc->clock.rtc_mono + ka_cyc;
    return 1;
}
