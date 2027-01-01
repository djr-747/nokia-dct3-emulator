/* A service cable shares AccIF with on-board peripherals. The frontend
 * owns the descriptor. Two single-producer queues carry only wire data
 * across the MCU and DSP execution domains. */
#pragma once

#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

enum {
    FBUS_BAUD = 115200,
    RS232_BAUD = 19200,
    FBUS_HEADER = 6,
    FBUS_MAX_BODY = 491, /* ROM6 rejects 492 and above. */
    FBUS_WIRE_MAX = FBUS_HEADER + FBUS_MAX_BODY + 1 + 2,
    FBUS_RX_FRAMES = 16,
    FBUS_TX_WORDS = 2048
};

typedef struct {
    uint64_t start;
    unsigned size;
    uint8_t bytes[FBUS_WIRE_MAX];
} FbusInput;

typedef struct {
    uint64_t due;
    uint16_t word;
} FbusOutput;

typedef struct DspFbus {
    FbusInput rx[FBUS_RX_FRAMES];
    FbusOutput tx[FBUS_TX_WORDS];
    atomic_uint rx_in, rx_out, tx_in, tx_out;
    atomic_bool overflow, rx_enabled;
    /* The level shifter and service connector share the serial pins.
     * X80 uses arbitrary spans of bytes on RX and one octet per TX entry. */
    bool rs232;
    /* DSP owner only. A peer keeps the receive wire until its frame ends. */
    unsigned rx_offset;
    uint64_t rx_due, tx_due;
    /* Nonzero while the service peer owns a shared handset link. */
    uint64_t cable_activity;
} DspFbus;

static inline unsigned fbus_body_size(const uint8_t *frame)
{
    return (unsigned)frame[4] << 8 | frame[5];
}

static inline unsigned fbus_wire_size(unsigned body)
{
    return FBUS_HEADER + body + (body & 1u) + 2u;
}

static inline uint16_t fbus_word(const uint8_t *p)
{
    return (uint16_t)((unsigned)p[0] << 8 | p[1]);
}

static inline uint16_t fbus_input_checksum(const FbusInput *frame)
{
    uint16_t checksum = 0;
    for (unsigned i = 0; i < frame->size; i += 2u)
        checksum ^= fbus_word(frame->bytes + i);
    return checksum;
}

static inline const FbusInput *dsp_fbus_input(const DspFbus *bus)
{
    const unsigned out = atomic_load_explicit(&bus->rx_out, memory_order_relaxed);
    if (out == atomic_load_explicit(&bus->rx_in, memory_order_acquire))
        return NULL;
    return &bus->rx[out % FBUS_RX_FRAMES];
}

static inline void dsp_fbus_consume(DspFbus *bus, uint64_t peer_end)
{
    bus->rx_offset = 0;
    bus->rx_due = 0;
    const unsigned out = atomic_load_explicit(&bus->rx_out, memory_order_relaxed);
    const uint8_t *frame = bus->rx[out % FBUS_RX_FRAMES].bytes;
    if (peer_end && frame[1] == 0 && frame[2] != 0 && frame[2] != 0x28)
        bus->cable_activity = peer_end > bus->tx_due ? peer_end : bus->tx_due;
    atomic_store_explicit(&bus->rx_out, out + 1u, memory_order_release);
}

/* A reset discards words that arrived while the receiver was down.
 * Only the DSP owns the consumer cursor, even at reset. */
static inline void dsp_fbus_reset_rx(DspFbus *bus)
{
    if (bus) {
        atomic_store(&bus->rx_enabled, false);
        atomic_store(&bus->rx_out, atomic_load(&bus->rx_in));
        bus->rx_offset = 0;
        bus->rx_due = 0;
        bus->cable_activity = 0;
    }
}

static inline void dsp_fbus_output(DspFbus *bus, uint64_t due, uint16_t word)
{
    if (bus->cable_activity && due > bus->cable_activity)
        bus->cable_activity = due;
    const unsigned in = atomic_load_explicit(&bus->tx_in, memory_order_relaxed);
    if (in - atomic_load_explicit(&bus->tx_out, memory_order_acquire) >= FBUS_TX_WORDS) {
        atomic_store(&bus->overflow, true);
        return;
    }
    bus->tx[in % FBUS_TX_WORDS] = (FbusOutput){due, word};
    atomic_store_explicit(&bus->tx_in, in + 1u, memory_order_release);
}
