#include "dsp/mdi/mdi_queue.h"
#include "dsp/mdi/mdi.h"
#include "dsp/host/dsp_services.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    unsigned calls;
    uint8_t op;
    uint8_t len;
} PostProbe;

static void post_probe(const MdiRec* rec, void* opaque)
{
    PostProbe* probe = (PostProbe*)opaque;
    assert(probe != NULL);
    assert(rec != NULL);
    probe->calls++;
    probe->op = rec->op;
    probe->len = rec->len;
}

// Narrow-fixture: the queue posts through host services, not a device.
typedef struct {
    DspHostServices svc;
    DspDriverState drv;
    unsigned fiq_count;
} QueueFixture;

static void test_raise_fiq(void* tok, unsigned line)
{
    (void)line;
    (*(unsigned*)tok)++;
}

static void init_ring(QueueFixture* fix, uint8_t* mem, size_t mem_size)
{
    memset(fix, 0, sizeof *fix);
    memset(mem, 0, mem_size);
    fix->svc.mem.base = mem;
    fix->svc.mem.mask = (uint32_t)(mem_size - 1u);
    fix->svc.fw.mdircv_q = 0x10100u;
    fix->svc.fw.mdircv_head = 0x101CAu;
    fix->svc.fw.mdircv_tail = 0x101C8u;
    fix->svc.irq.raise_fiq = test_raise_fiq;
    fix->svc.irq.ctx = &fix->fiq_count;
    mdi_w16be(mem, fix->svc.mem.mask, fix->svc.fw.mdircv_head, MDI_D2M_FIRST_IDX);
    mdi_w16be(mem, fix->svc.mem.mask, fix->svc.fw.mdircv_tail, MDI_D2M_FIRST_IDX);
}

static void test_ready_fifo_result(void)
{
    MdiQueue q;
    uint8_t payload = 0xA5;

    memset(&q, 0, sizeof q);
    for (unsigned i = 0; i < MDI_PENDING_N - 1u; ++i)
        assert(mdi_queue_enqueue(&q, i, 0x80u, &payload, 1u) == 1);
    /* The ring reserves one slot to distinguish full from empty. */
    assert(mdi_queue_enqueue(&q, 99u, 0x81u, &payload, 1u) == 0);
    assert(q.p_tail == MDI_PENDING_N - 1u);
    assert(mdi_queue_peek(&q)->op == 0x80u);
}

static void test_delayed_fallback_and_retry(void)
{
    MdiQueue q;
    uint8_t payload = 0x5A;

    memset(&q, 0, sizeof q);
    for (unsigned i = 0; i < MDI_DELAYED_N; ++i)
        assert(mdi_queue_enqueue_at(&q, 0u, 100u + i, 0x90u,
                                    &payload, 1u) == 1);
    /* With delayed storage full, the API falls back to the ready FIFO. */
    assert(mdi_queue_enqueue_at(&q, 0u, 200u, 0x91u, &payload, 1u) == 1);
    assert(mdi_queue_peek(&q)->op == 0x91u);

    /* With both queues full, acceptance is reported to the caller. */
    for (unsigned i = 1; i < MDI_PENDING_N - 1u; ++i)
        assert(mdi_queue_enqueue(&q, i, 0x92u, &payload, 1u) == 1);
    assert(mdi_queue_enqueue_at(&q, 0u, 300u, 0x93u, &payload, 1u) == 0);
}

static void test_matured_delayed_record_is_not_lost(void)
{
    MdiQueue q;
    uint8_t payload = 0xC3;

    memset(&q, 0, sizeof q);
    for (unsigned i = 0; i < MDI_PENDING_N - 1u; ++i)
        assert(mdi_queue_enqueue(&q, i, 0xA0u, &payload, 1u) == 1);
    assert(mdi_queue_enqueue_at(&q, 0u, 7u, 0xA1u, &payload, 1u) == 1);
    mdi_queue_pump_delayed(&q, 7u);
    /* A matured event remains owned by the delayed slot until a FIFO slot
     * is actually available; this is the side-effect/queueing contract. */
    assert(q.delayed[0].used == 1u);
    q.p_head = (uint8_t)((q.p_head + 1u) % MDI_PENDING_N);
    mdi_queue_pump_delayed(&q, 7u);
    assert(q.delayed[0].used == 0u);
    assert(q.pending[(q.p_tail + MDI_PENDING_N - 1u) % MDI_PENDING_N].op == 0xA1u);
}

static void test_post_callback_is_delivery_only(void)
{
    static QueueFixture fix;
    static uint8_t mem[0x20000];
    MdiQueue q;
    PostProbe probe;
    uint8_t payload[2] = { 0x2D, 0x06 };

    init_ring(&fix, mem, sizeof mem);
    memset(&q, 0, sizeof q);
    memset(&probe, 0, sizeof probe);

    assert(mdi_queue_enqueue_at_with_post(&q, 0u, 100u, 0x80u,
                                          payload, sizeof payload,
                                          post_probe, &probe) == 1);
    mdi_queue_pump_delayed(&q, 99u);
    assert(q.p_head == q.p_tail && probe.calls == 0u);
    mdi_queue_pump_delayed(&q, 100u);
    assert(q.p_head != q.p_tail && probe.calls == 0u);
    assert(mdi_queue_post(&fix.svc, &q, 17u, &fix.drv) == 1);
    assert(probe.calls == 1u && probe.op == 0x80u && probe.len == 2u);
    assert(fix.fiq_count != 0u);
    assert(fix.drv.hb_next_cyc == 17u);

    /* Pending overflow is not delivery and must not activate an IA/other
     * side effect.  The delayed slot remains owned until a real post. */
    memset(&q, 0, sizeof q);
    memset(&probe, 0, sizeof probe);
    for (unsigned i = 0; i < MDI_PENDING_N - 1u; ++i)
        assert(mdi_queue_enqueue(&q, i, 0x90u, payload, sizeof payload) == 1);
    assert(mdi_queue_enqueue_at_with_post(&q, 0u, 0u, 0x80u,
                                          payload, sizeof payload,
                                          post_probe, &probe) == 1);
    mdi_queue_pump_delayed(&q, 0u);
    assert(q.delayed[0].used == 1u && probe.calls == 0u);
    mdi_queue_expire_stale(&q, 100u, 0u);
    assert(probe.calls == 0u);

    /* A record rejected at enqueue time is never a pending delivery. */
    for (unsigned i = 0; i < MDI_PENDING_N - 1u; ++i)
        assert(mdi_queue_enqueue(&q, 100u + i, 0x91u, payload,
                                 sizeof payload) == 1);
    assert(mdi_queue_enqueue_with_post(&q, 100u, 0x81u, payload,
                                        sizeof payload, post_probe,
                                        &probe) == 0);
    assert(probe.calls == 0u);
}

typedef struct {
    uint8_t ops[8];
    unsigned n;
} OrderProbe;

static void order_probe(const MdiRec* rec, void* opaque)
{
    OrderProbe* probe = (OrderProbe*)opaque;
    assert(probe != NULL && rec != NULL && probe->n < 8u);
    probe->ops[probe->n++] = rec->op;
}

static void test_post_callback_ordering(void)
{
    static QueueFixture fix;
    static uint8_t mem[0x20000];
    MdiQueue q;
    OrderProbe probe;
    uint8_t payload[1] = { 0x00 };

    /* FIFO order is preserved end to end: callbacks fire in post order. */
    init_ring(&fix, mem, sizeof mem);
    memset(&q, 0, sizeof q);
    memset(&probe, 0, sizeof probe);
    assert(mdi_queue_enqueue_at_with_post(&q, 0u, 0u, 0x80u, payload,
                                          sizeof payload, order_probe,
                                          &probe) == 1);
    assert(mdi_queue_enqueue_at_with_post(&q, 0u, 0u, 0x81u, payload,
                                          sizeof payload, order_probe,
                                          &probe) == 1);
    mdi_queue_pump_delayed(&q, 0u);            // due=0 matures immediately
    assert(mdi_queue_post(&fix.svc, &q, 0u, &fix.drv) == 1);
    assert(mdi_queue_post(&fix.svc, &q, 0u, &fix.drv) == 1);
    assert(probe.n == 2u && probe.ops[0] == 0x80u && probe.ops[1] == 0x81u);
    assert(fix.fiq_count != 0u);
    assert(mdi_queue_post(&fix.svc, &q, 0u, &fix.drv) == 0);   // drained FIFO: no-op
    assert(probe.n == 2u);
}

static void test_ring_full_backpressure(void)
{
    static QueueFixture fix;
    static uint8_t mem[0x20000];
    MdiQueue q;
    PostProbe probe;
    uint8_t payload[2] = { 0x2D, 0x06 };
    uint8_t filler = 0x55;
    unsigned fills = 0u;

    /* Fill the hardware ring directly, then a queued post must fail WITHOUT
     * invoking the callback or consuming the record (caller retries later). */
    init_ring(&fix, mem, sizeof mem);
    memset(&q, 0, sizeof q);
    memset(&probe, 0, sizeof probe);
    assert(mdi_queue_enqueue_at_with_post(&q, 0u, 0u, 0x80u,
                                          payload, sizeof payload,
                                          post_probe, &probe) == 1);
    mdi_queue_pump_delayed(&q, 0u);            // due=0 matures immediately
    while (mdi_d2m_append(mem, fix.svc.mem.mask, fix.svc.fw.mdircv_q,
                          fix.svc.fw.mdircv_tail, fix.svc.fw.mdircv_head,
                          0x90u, &filler, sizeof filler))
        assert(++fills < 1000u);
    assert(fills > 0u);                        // ring actually filled
    fix.fiq_count = 0u;
    assert(mdi_queue_post(&fix.svc, &q, 0u, &fix.drv) == 0);   // no room: refused
    assert(probe.calls == 0u);                 // ... callback silent ...
    assert(fix.fiq_count == 0u);                // ... no IRQ ...
    assert(mdi_queue_peek(&q) != NULL &&       // ... record retained ...
           mdi_queue_peek(&q)->op == 0x80u);   // ... at the head.

    /* Emulate the MCU draining one record, then the retry posts exactly it. */
    {
        uint16_t ccur = mdi_r16be(mem, fix.svc.mem.mask, fix.svc.fw.mdircv_head);
        mdi_w16be(mem, fix.svc.mem.mask, fix.svc.fw.mdircv_head,
                  mdi_d2m_index_next(ccur));
    }
    assert(mdi_queue_post(&fix.svc, &q, 0u, &fix.drv) == 1);
    assert(probe.calls == 1u && probe.op == 0x80u);
    assert(fix.fiq_count != 0u);
}

int main(void)
{
    test_ready_fifo_result();
    test_delayed_fallback_and_retry();
    test_matured_delayed_record_is_not_lost();
    test_post_callback_is_delivery_only();
    test_post_callback_ordering();
    test_ring_full_backpressure();
    puts("mdi_queue: acceptance/overflow/delayed/post-delivery/order/backpressure PASS");
    return 0;
}
