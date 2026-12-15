/* T3 transport contract tests: order, full/empty, wraparound, payload
 * integrity, and two-thread SPSC stress (the queue is the threading
 * foundation; a clean run here is necessary, not sufficient — guest
 * ordering is proven by the deterministic adapter comparisons). */
#include "machine/dsp_transport.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#ifndef __EMSCRIPTEN__
#include <pthread.h>
#endif

static DspTransportMsg msg(uint64_t epoch, uint64_t mono, uint32_t kind,
                           uint8_t seed)
{
    DspTransportMsg m;
    memset(&m, 0, sizeof m);
    m.epoch = epoch;
    m.rtc_mono = mono;
    m.kind = kind;
    m.len = 8;
    for (unsigned i = 0; i < m.len; ++i)
        m.payload[i] = (uint8_t)(seed + i);
    return m;
}

static void test_order_full_empty(void)
{
    DspTransport q;
    dsp_transport_init(&q);
    DspTransportMsg out;
    assert(dsp_transport_try_pop(&q, &out) == 0);
    for (unsigned i = 0; i < DSP_TRANSPORT_CAP; ++i) {
        DspTransportMsg m = msg(7, 100 + i, DSP_MSG_IRQ_EVENT, (uint8_t)i);
        assert(dsp_transport_try_push(&q, &m) == 1);
        assert(dsp_transport_count(&q) == i + 1);
    }
    DspTransportMsg extra = msg(7, 999, DSP_MSG_IRQ_EVENT, 0xEE);
    assert(dsp_transport_try_push(&q, &extra) == 0);   /* full: no drop, no overwrite */
    for (unsigned i = 0; i < DSP_TRANSPORT_CAP; ++i) {
        assert(dsp_transport_try_pop(&q, &out) == 1);
        assert(out.epoch == 7 && out.rtc_mono == 100 + i);
        assert(out.payload[0] == (uint8_t)i && out.payload[7] == (uint8_t)(i + 7));
    }
    assert(dsp_transport_try_pop(&q, &out) == 0);
    assert(dsp_transport_count(&q) == 0);
}

static void test_wrap_and_reject(void)
{
    DspTransport q;
    dsp_transport_init(&q);
    /* Drive counters far past CAP so slot reuse/wrap is exercised. */
    for (uint64_t round = 0; round < 10000; ++round) {
        DspTransportMsg m = msg(round, round * 3, DSP_MSG_BUS_TRANSACTION,
                                (uint8_t)round);
        DspTransportMsg out;
        assert(dsp_transport_try_push(&q, &m) == 1);
        assert(dsp_transport_try_pop(&q, &out) == 1);
        assert(out.epoch == round && out.rtc_mono == round * 3);
        assert(out.payload[3] == (uint8_t)(round + 3));
    }
    /* Oversize payload is rejected, never truncated into the channel. */
    DspTransportMsg big = msg(1, 1, DSP_MSG_DOMAIN_REQUEST, 0);
    big.len = DSP_TRANSPORT_PAYLOAD_MAX + 1;
    assert(dsp_transport_try_push(&q, &big) == 0);
    assert(dsp_transport_count(&q) == 0);
}

/* F2: peek exposes the head stamp without consuming, so consumers can
 * retain a future-stamped message instead of applying it early. The
 * stamp must be stable and repeatable while the message stays head. */
static void test_peek_head_stamp(void)
{
    DspTransport q;
    uint64_t rtc = 0;
    DspTransportMsg out;
    dsp_transport_init(&q);
    assert(dsp_transport_peek_head_stamp(&q, &rtc) == 0);
    assert(dsp_transport_peek_head_stamp(NULL, &rtc) == 0);
    assert(dsp_transport_peek_head_stamp(&q, NULL) == 0);
    {
        DspTransportMsg a = msg(3, 500, DSP_MSG_IRQ_EVENT, 1);
        DspTransportMsg b = msg(3, 900, DSP_MSG_IRQ_EVENT, 2);
        assert(dsp_transport_try_push(&q, &a) == 1);
        assert(dsp_transport_try_push(&q, &b) == 1);
    }
    assert(dsp_transport_peek_head_stamp(&q, &rtc) == 1 && rtc == 500);
    assert(dsp_transport_peek_head_stamp(&q, &rtc) == 1 && rtc == 500);
    assert(dsp_transport_count(&q) == 2);   /* peek consumed nothing */
    assert(dsp_transport_try_pop(&q, &out) == 1 && out.rtc_mono == 500);
    assert(dsp_transport_peek_head_stamp(&q, &rtc) == 1 && rtc == 900);
    assert(dsp_transport_try_pop(&q, &out) == 1 && out.rtc_mono == 900);
    assert(dsp_transport_peek_head_stamp(&q, &rtc) == 0);
}

static void test_grant_boundary(void)
{
    DspTransport q;
    DspTransportMsg out;
    dsp_transport_init(&q);
    for (unsigned i = 0; i < DSP_TRANSPORT_CAP; ++i) {
        /* Two writes may share a grant and RTC. FIFO order still names
         * the exact order of their original bus transactions. */
        DspTransportMsg input = msg(1, 100, DSP_MSG_BUS_TRANSACTION, (uint8_t)i);
        input.after_grant = 10 + i / 2;
        assert(dsp_transport_try_push(&q, &input));
    }
    DspTransportMsg extra = msg(1, 100, DSP_MSG_BUS_TRANSACTION, 0xFF);
    assert(!dsp_transport_try_push(&q, &extra));
    assert(!dsp_transport_try_pop_through(&q, 9, &out));
    for (unsigned i = 0; i < DSP_TRANSPORT_CAP; ++i) {
        assert(dsp_transport_try_pop_through(&q, 10 + i / 2, &out));
        assert(out.payload[0] == i && out.after_grant == 10 + i / 2);
        if (i % 2)
            assert(!dsp_transport_try_pop_through(&q, 10 + i / 2, &out));
    }
    assert(!dsp_transport_count(&q));
}

#ifndef __EMSCRIPTEN__
#define STRESS_N 200000u
static DspTransport stress_q;
static void *producer(void *arg)
{
    (void)arg;
    for (uint64_t i = 0; i < STRESS_N; ) {
        DspTransportMsg m = msg(i, i, DSP_MSG_STATUS, (uint8_t)i);
        m.len = 4;
        memcpy(m.payload, &i, 4);
        if (dsp_transport_try_push(&stress_q, &m)) ++i;
    }
    return NULL;
}
static void *consumer(void *arg)
{
    (void)arg;
    for (uint64_t i = 0; i < STRESS_N; ) {
        DspTransportMsg out;
        if (!dsp_transport_try_pop(&stress_q, &out)) continue;
        uint64_t v = 0;
        memcpy(&v, out.payload, 4);
        assert(v == i && out.epoch == i);   /* strict order, no tear/dup */
        ++i;
    }
    return NULL;
}
static void test_two_thread_spsc(void)
{
    pthread_t p, c;
    dsp_transport_init(&stress_q);
    assert(pthread_create(&c, NULL, consumer, NULL) == 0);
    assert(pthread_create(&p, NULL, producer, NULL) == 0);
    assert(pthread_join(p, NULL) == 0);
    assert(pthread_join(c, NULL) == 0);
    assert(dsp_transport_count(&stress_q) == 0);
}
#endif

int main(void)
{
    test_order_full_empty();
    test_wrap_and_reject();
    test_peek_head_stamp();
    test_grant_boundary();
#ifndef __EMSCRIPTEN__
    test_two_thread_spsc();
#endif
    puts("dsp_transport: order/full/empty/wrap/grant boundaries + SPSC stress PASS");
    return 0;
}
