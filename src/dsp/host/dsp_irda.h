/* Decoded SIR characters at the edge of the optical transceiver. The
 * handset owns its protocol stack. A peer supplies its own framing,
 * escaping, FCS, device addresses and retransmission policy. */
#pragma once

#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

enum { IRDA_CAPACITY = 2048, IRDA_DISCOVERY_BAUD = 9600 };

/* One producer and one consumer per direction. The producer publishes
 * a whole burst at once. Times are earliest start on RX and completion
 * on TX, in the handset's monotonic MCU clock domain. */
typedef struct {
    atomic_uint in, out;
    uint64_t time[IRDA_CAPACITY];
    uint8_t data[IRDA_CAPACITY];
} IrdaQueue;

typedef struct DspIrda {
    IrdaQueue rx, tx;
    atomic_uint baud; /* zero when the emitter and receiver are off */
    atomic_bool overrun;
} DspIrda;

static inline void irda_init(DspIrda *wire)
{
    atomic_init(&wire->rx.in, 0);
    atomic_init(&wire->rx.out, 0);
    atomic_init(&wire->tx.in, 0);
    atomic_init(&wire->tx.out, 0);
    atomic_init(&wire->baud, 0);
    atomic_init(&wire->overrun, false);
}

static inline bool irda_queue_write(IrdaQueue *q, uint64_t time,
                                    const uint8_t *bytes, size_t n)
{
    const unsigned in = atomic_load_explicit(&q->in, memory_order_relaxed);
    const unsigned out = atomic_load_explicit(&q->out, memory_order_acquire);
    if (!bytes || !n || time == UINT64_MAX || n > IRDA_CAPACITY - (in - out))
        return false;
    for (unsigned i = 0; i < n; i++) {
        const unsigned slot = (in + i) % IRDA_CAPACITY;
        q->time[slot] = time;
        q->data[slot] = bytes[i];
    }
    atomic_store_explicit(&q->in, in + (unsigned)n, memory_order_release);
    return true;
}

static inline uint64_t irda_next(const IrdaQueue *q)
{
    const unsigned out = atomic_load_explicit(&q->out, memory_order_relaxed);
    return out == atomic_load_explicit(&q->in, memory_order_acquire)
        ? UINT64_MAX : q->time[out % IRDA_CAPACITY];
}

static inline int irda_pop(IrdaQueue *q, uint64_t now)
{
    const uint64_t due = irda_next(q);
    if (due == UINT64_MAX || due > now)
        return -1;
    const unsigned out = atomic_load_explicit(&q->out, memory_order_relaxed);
    const uint8_t ch = q->data[out % IRDA_CAPACITY];
    atomic_store_explicit(&q->out, out + 1u, memory_order_release);
    return ch;
}

static inline void irda_set_baud(DspIrda *wire, unsigned baud)
{
    if (wire && atomic_load(&wire->baud) != baud) {
        /* A dormant receiver cannot accumulate bytes for later delivery. */
        atomic_store(&wire->baud, 0);
        atomic_store(&wire->rx.out, atomic_load(&wire->rx.in));
        atomic_store(&wire->baud, baud);
    }
}

static inline bool irda_input(DspIrda *wire, uint64_t start, const uint8_t *bytes, size_t n)
{
    return wire && atomic_load(&wire->baud) && irda_queue_write(&wire->rx, start, bytes, n);
}

static inline void irda_output(DspIrda *wire, uint64_t end, uint8_t byte)
{
    if (wire && atomic_load(&wire->baud) && !irda_queue_write(&wire->tx, end, &byte, 1))
        atomic_store(&wire->overrun, true);
}

/* ROM6 AccIF bits 4..2, observed with a separate negotiation at each
 * SIR rate. Codes 5..7 are not data rates on the measured path. */
static inline unsigned irda_baud_from_control(uint16_t control)
{
    static const unsigned rates[8] = {115200, 57600, 38400, 19200, IRDA_DISCOVERY_BAUD};
    return rates[(control >> 2) & 7u];
}

static inline uint32_t irda_char_clocks(uint32_t hz, unsigned baud)
{
    return baud ? (uint32_t)((10ull * hz + baud - 1u) / baud) : 0;
}
