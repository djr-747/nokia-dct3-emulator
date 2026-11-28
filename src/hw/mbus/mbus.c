// MBUS UART peripheral (refactor Phase 10): receive FIFO, TX ring, and the
// 0x18/0x19/0x1A register logic, over an opaque MbusState.
//
// MADos drives MBUS RX over the SAME line as TX (mbus.c): the receive ISR is FIQ2
// (FIQ_MBUSRX); on a received byte the UART sets IO_MBUS_STATUS(0x19) bit5 RXDRDY
// (0x20) and the handler reads IO_MBUS_BYTE(0x1A). We model a deterministic empty RX
// ("no accessory connected") so the firmware's accessory/headset poll sees nothing
// and never hangs. These helpers also let a future model inject accessory bytes (a
// service command, a CarKit handshake) without changing the I/O dispatch: push bytes,
// call mbus_rx_signal, and FIQ2 drives the firmware's MBUS event ISR to read them.
//
// FIQ2 is raised/acked by setting/clearing bit 2 of the caller's pending byte —
// the same bit mad2_raise_fiq/mad2_ack_fiq drive on Mad2.fiq_pending.

#include "hw/mbus/mbus.h"
#include "hw/mad2/irq.h"

int mbus_rx_count(const MbusState *st) {
    return (int)((uint8_t)(st->rx_tail - st->rx_head));
}

uint8_t mbus_rx_pop(MbusState *st, uint8_t *fiq_pending) {
    if (st->rx_head == st->rx_tail) return 0xFF;   // empty: idle line reads 0xFF
    uint8_t b = st->rx[st->rx_head++ % sizeof(st->rx)];
    st->rx_bytes++;
    if (mbus_rx_count(st) == 0) {
        st->rxdrdy = 0;                                // FIFO drained -> RXDRDY clears
        if (!(st->txe && (st->ctrl & 0x20)))
            hw_ack_irq(fiq_pending, 2);
    }
    return b;
}

// Assert RXDRDY + FIQ2 while bytes wait (only meaningful in RECEIVE mode, ctrl bit6).
// Currently unused (no accessory talks); kept for accessory injection.
void mbus_rx_signal(MbusState *st, uint8_t *fiq_pending) {
    if (mbus_rx_count(st) > 0 && (st->ctrl & 0x40)) {   // RX-enable (ctrl bit6) set
        st->rxdrdy = 1;
        hw_raise_irq(fiq_pending, 2);             // FIQ2 = MBUS RX
    }
}

// --- Host serial-bridge plumbing (a real service tool over a host COM/PTY) --------------
// Push one received byte into the RX FIFO and pulse FIQ2, exactly as the boot_trace
// MBUSFRAME path does — used by the live bridge to feed bytes a tool sent over the wire.
// Returns 1 if accepted (FIFO had room), 0 if full (caller retries next drain).
int mbus_rx_push(MbusState *st, uint8_t *fiq_pending, uint8_t b) {
    if ((uint8_t)(st->rx_tail - st->rx_head) >= sizeof(st->rx)) return 0;  // full
    st->rx[st->rx_tail++ % sizeof(st->rx)] = b;
    mbus_rx_signal(st, fiq_pending);
    return 1;
}

// Drain one shifted-out TX byte (the phone's MBUS transmission) for the host to forward.
// Returns the byte (0..255), or -1 when the TX ring is empty.
int mbus_tx_out_pop(MbusState *st) {
    if (st->tx_out_head == st->tx_out_tail) return -1;
    return st->tx_out[st->tx_out_head++ % sizeof(st->tx_out)];
}

// 0x19 status byte: bit6 always set, bit4 = TX empty, bit5 = RXDRDY.
uint8_t mbus_status(const MbusState *st) {
    return 0x40u | (st->txe ? 0x10u : 0u) | (st->rxdrdy ? 0x20u : 0u);
}

// 0x18 control write: latch the shadow, then recompute level-triggered FIQ2
// (raise when a source is active, ack otherwise).
void mbus_ctrl_write(MbusState *st, uint8_t value, uint8_t *fiq_pending) {
    st->ctrl = (uint8_t)value & 0x7Fu;       // TX-en bit5, RX-en bit6
    if (mbus_fiq2_level(st))
        hw_raise_irq(fiq_pending, 2);
    else
        hw_ack_irq(fiq_pending, 2);
}

// 0x1A TX write: loading TX consumes the TX-empty level (ack FIQ2), latch the
// byte for the host bridge, arm the 64-cycle shift deadline (emit to the TX
// ring on completion).
void mbus_tx_latch(MbusState *st, uint8_t value, uint64_t rtc_mono, uint8_t *fiq_pending) {
    st->txe = 0;
    hw_ack_irq(fiq_pending, 2);    // loading TX consumes TX-empty level
    st->tx_byte = (uint8_t)value;   // latch for the host bridge (emit on shift-out)
    st->tx_pending = 1;
    st->tx_deadline_cyc = rtc_mono + 64u;
}

// Shift-completion: when the deadline expires the byte has "shifted out" —
// push it to the TX ring so a host bridge can forward it, set TX-empty, and
// while the transmitter is enabled raise FIQ2 (the MBUS event ISR), which
// loads the next byte. FIQ2 de-asserts when the firmware writes the next
// byte (clears txe) or disables TX (clears control bit5), so it fires
// exactly once per byte and not after the final byte (no storm).
void mbus_tx_tick(MbusState *st, uint64_t rtc_mono, uint8_t *fiq_pending) {
    if (st->tx_deadline_cyc && rtc_mono >= st->tx_deadline_cyc) {
        st->tx_deadline_cyc = 0;
        st->txe = 1;
        if (st->tx_pending) {       // the loaded byte finished shifting -> emit to the host ring
            st->tx_pending = 0;
            if ((uint8_t)(st->tx_out_tail - st->tx_out_head) < sizeof(st->tx_out)) {
                st->tx_out[st->tx_out_tail++ % sizeof(st->tx_out)] = st->tx_byte;
                st->tx_bytes++;
            }
        }
        if (st->ctrl & 0x20) hw_raise_irq(fiq_pending, 2);
    }
}

uint64_t mbus_tx_deadline(const MbusState *st) {
    return st->tx_deadline_cyc;
}

int mbus_rx_enabled(const MbusState *st) {
    return (st->ctrl & 0x40) != 0;
}

int mbus_tx_enabled(const MbusState *st) {
    return (st->ctrl & 0x20) != 0;
}

int mbus_fiq2_level(const MbusState *st) {
    return (st->txe && (st->ctrl & 0x20)) || (st->rxdrdy && (st->ctrl & 0x40));
}
