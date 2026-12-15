#ifndef DCT3_DSP_TRANSPORT_H
#define DCT3_DSP_TRANSPORT_H

/* T3 (threaded DSP/BTS plan §6): bounded single-producer/single-consumer
 * timed transport between the MCU/main side and the DSP domain worker.
 *
 * One queue per direction. Slots carry an explicit lifecycle epoch and
 * emulated timestamp (rtc_mono): a message from a stale incarnation is
 * the consumer's to reject, never silently applied. Payloads own their
 * bytes (bounded copy) — no borrowed pointers cross.
 *
 * Synchronization contract (the only lock-free discipline in the tree):
 * the producer writes the payload, then release-publishes the tail; the
 * consumer acquire-reads the tail before touching payload, then
 * release-publishes the head after reading. Cursors are monotonic
 * 64-bit counters; slot = counter & (CAP-1). No mutex, no per-word
 * handshake. This channel never carries the physical MDI ring payload
 * (plan §4: rings stay in their one canonical shared buffer).
 */

#include <stdint.h>

#define DSP_TRANSPORT_CAP 64u          /* power of two */
#define DSP_TRANSPORT_PAYLOAD_MAX 80u

typedef struct DspTransportMsg {
    uint64_t epoch;                    /* lifecycle/transport generation */
    uint64_t rtc_mono;                 /* emulated timestamp (13 MHz) */
    uint64_t after_grant;              /* bus boundary in the active worker epoch */
    uint32_t kind;                     /* DspTransportKind or domain code */
    uint32_t len;                      /* valid payload bytes */
    uint8_t payload[DSP_TRANSPORT_PAYLOAD_MAX];
} DspTransportMsg;

enum DspTransportKind {
    DSP_MSG_NONE = 0,
    DSP_MSG_BUS_TRANSACTION,           /* main -> worker: timed bus access */
    DSP_MSG_BUS_REPLY,                 /* worker -> main: read result */
    DSP_MSG_IRQ_EVENT,                 /* worker -> main: ordered IRQ/FIQ edge */
    DSP_MSG_DOMAIN_REQUEST,            /* main -> worker: external request */
    DSP_MSG_STATUS,                    /* worker -> main: committed frontier */
    DSP_MSG_LIFECYCLE                  /* both: hold/reset/mode control */
};

typedef struct DspTransport {
    DspTransportMsg slots[DSP_TRANSPORT_CAP];
    uint64_t head;                     /* consumer-owned (release-published) */
    uint64_t tail;                     /* producer-owned (release-published) */
} DspTransport;

void dsp_transport_init(DspTransport *q);
/* Producer side. Returns 1 on publish, 0 when full (caller applies
 * backpressure by not issuing more grants; guest time never advances
 * on a failed push). */
int dsp_transport_try_push(DspTransport *q, const DspTransportMsg *msg);
/* Consumer side. Returns 1 on consume, 0 when empty. */
int dsp_transport_try_pop(DspTransport *q, DspTransportMsg *out);
/* Peek at the head message's emulated timestamp without consuming.
 * Returns 1 and fills *rtc_out when the queue is non-empty. */
int dsp_transport_peek_head_stamp(const DspTransport *q, uint64_t *rtc_out);
/* Consumer side. Leaves transactions beyond the completed grant queued. */
int dsp_transport_try_pop_through(DspTransport *q, uint64_t completed_grant,
                                  DspTransportMsg *out);
/* Snapshot of queued count (diagnostic/tests; racy by nature live). */
unsigned dsp_transport_count(const DspTransport *q);

#endif
