/* T3 transport: bounded SPSC with release/acquire publication.
 * See dsp_transport.h for the contract. __atomic builtins are used
 * (not <stdatomic.h>) so the module compiles under both the gnu99 test
 * flags and the gnu11 native flags without a language-standard change.
 */

#include "machine/dsp_transport.h"

#include <string.h>

void dsp_transport_init(DspTransport *q)
{
    if (!q) return;
    memset(q, 0, sizeof *q);
}

int dsp_transport_try_push(DspTransport *q, const DspTransportMsg *msg)
{
    uint64_t tail, head;
    if (!q || !msg || msg->len > DSP_TRANSPORT_PAYLOAD_MAX) return 0;
    tail = __atomic_load_n(&q->tail, __ATOMIC_RELAXED);
    head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    if (tail - head >= DSP_TRANSPORT_CAP) return 0;   /* full: backpressure */
    q->slots[tail & (DSP_TRANSPORT_CAP - 1u)] = *msg;
    /* Publish only after the payload copy is complete. */
    __atomic_store_n(&q->tail, tail + 1u, __ATOMIC_RELEASE);
    return 1;
}

int dsp_transport_try_pop_through(DspTransport *q, uint64_t completed_grant,
                                  DspTransportMsg *out)
{
    uint64_t head, tail;
    if (!q || !out) return 0;
    head = __atomic_load_n(&q->head, __ATOMIC_RELAXED);
    tail = __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE);
    if (tail == head) return 0;                       /* empty */
    const DspTransportMsg *slot = &q->slots[head & (DSP_TRANSPORT_CAP - 1u)];
    if (slot->after_grant > completed_grant) return 0;
    *out = *slot;
    /* Release the slot only after the payload copy is complete. */
    __atomic_store_n(&q->head, head + 1u, __ATOMIC_RELEASE);
    return 1;
}

int dsp_transport_try_pop(DspTransport *q, DspTransportMsg *out)
{
    return dsp_transport_try_pop_through(q, UINT64_MAX, out);
}

int dsp_transport_peek_head_stamp(const DspTransport *q, uint64_t *rtc_out)
{
    uint64_t head, tail;
    if (!q || !rtc_out) return 0;
    head = __atomic_load_n(&q->head, __ATOMIC_RELAXED);
    tail = __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE);
    if (tail == head) return 0;                       /* empty */
    /* The head slot is producer-committed (tail acquire) and is not
     * reused until head advances, so its stamp is stable to read. */
    *rtc_out = q->slots[head & (DSP_TRANSPORT_CAP - 1u)].rtc_mono;
    return 1;
}

unsigned dsp_transport_count(const DspTransport *q)
{
    uint64_t head, tail;
    if (!q) return 0;
    tail = __atomic_load_n(&q->tail, __ATOMIC_ACQUIRE);
    head = __atomic_load_n(&q->head, __ATOMIC_ACQUIRE);
    return (unsigned)(tail - head);
}
