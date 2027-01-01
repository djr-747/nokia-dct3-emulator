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

#include <stddef.h>
#include <string.h>

// Nokia 6210 with CARK-91, https://docs.gammu.org/protocol/carkit.html.
// The HFU-2 is a peer on the one-wire UART. Its state shares the snapshot
// storage with other model-specific peers, selected by the handset wiring.
enum {
    HFU2_WAKE = 1, HFU2_WAIT_WAKE, HFU2_ENABLE, HFU2_WAIT_ENABLE,
    HFU2_VERSION, HFU2_WAIT_VERSION, HFU2_REPEAT_ENABLE, HFU2_ACTIVE,
    HFU2_TURN_RTC = 39000,
    HFU2_SETTLE_RTC = 650000,
    HFU2_WAKE_RETRY_RTC = 3250000,
    HFU2_ACK_RTC = 2600000,
    HFU2_STATUS_RETRIES = 3,
};

typedef struct {
    uint64_t due;
    uint8_t outgoing[26], incoming[16];
    uint8_t out_len, out_pos, in_len;
    uint8_t phase, wake_attempts;
    uint8_t ack_seq, pending_ack;
    uint8_t pending_confirm, confirmed, speaker_on;
    uint8_t inputs, sent_inputs, status_seq, status_attempts;
} Hfu2State;

_Static_assert(sizeof(Hfu2State) <= sizeof(((MbusState *)0)->peer_priv), "HFU-2 state overflow");

static uint8_t mbus_xor(const uint8_t *bytes, unsigned count)
{
    uint8_t sum = 0;
    for (unsigned i = 0; i < count; ++i)
        sum ^= bytes[i];
    return sum;
}

static void hfu2_reply(Hfu2State *kit, uint8_t byte)
{
    if (!kit->in_len && byte != 0x1Fu)
        return;
    uint8_t *packet = kit->incoming;
    packet[kit->in_len++] = byte;
    if (kit->in_len < 6)
        return;
    const unsigned size = packet[3] == 0x7Fu ? 6u : 8u + packet[4] * 256u + packet[5];
    if (size <= sizeof kit->incoming && kit->in_len < size)
        return;
    kit->in_len = 0;
    if (size > sizeof kit->incoming || packet[1] != 4u || packet[2] || mbus_xor(packet, size))
        return;

    const uint8_t seq = packet[size - 2u];
    switch (packet[3]) {
    case 0xd0:
        if (kit->phase == HFU2_WAIT_WAKE && size == 9u && packet[6] == 5u)
            kit->phase = HFU2_ENABLE;
        break;
    case 0x7f:
        if (kit->phase == HFU2_WAIT_ENABLE && seq == 1u)
            kit->phase = HFU2_VERSION;
        else if (kit->phase == HFU2_WAIT_VERSION && seq == 2u)
            kit->phase = HFU2_REPEAT_ENABLE;
        else if (kit->status_attempts && seq == kit->status_seq)
            kit->status_attempts = 0;
        break;
    case 0x78:
        if (size == 12u && packet[6] == 1u && packet[7] == 2u) {
            if (packet[8] == 0x0eu)
                kit->speaker_on = packet[9] != 0;
            if (packet[8] == 8u && packet[9] == 1u && !kit->confirmed) {
                kit->pending_confirm = true;
                kit->confirmed = true;
            }
        }
        // Fall through to the regular accessory-message acknowledgement.
    case 0xda:
        kit->ack_seq = seq;
        kit->pending_ack = true;
        break;
    default:
        break;
    }
}

static void hfu2_packet(Hfu2State *kit, uint8_t type, const uint8_t *payload,
                        uint8_t length, uint8_t seq)
{
    uint8_t *packet = kit->outgoing;
    const uint8_t header[] = {0x1fu, 0u, 4u, type, 0u, length};
    memcpy(packet, header, sizeof header);
    unsigned size = 4;
    if (type != 0x7fu) {
        memcpy(packet + sizeof header, payload, length);
        size = sizeof header + length;
    }
    packet[size++] = seq;
    packet[size] = mbus_xor(packet, size);
    kit->out_len = (uint8_t)(size + 1u);
    kit->out_pos = 0;
}

static bool hfu2_can_send(const Hfu2State *kit)
{
    return kit->pending_ack || kit->phase == HFU2_ENABLE || kit->phase == HFU2_VERSION ||
           kit->phase == HFU2_REPEAT_ENABLE || (kit->phase == HFU2_ACTIVE &&
           (kit->pending_confirm || (!kit->status_attempts && kit->inputs != kit->sent_inputs)));
}

static void hfu2_send_status(Hfu2State *kit)
{
    // 0x79 running state carries ignition and the inverted HSU-1 hook.
    const uint8_t payload[] = {2, 1, 1, 0x21u | (kit->sent_inputs ^ MBUS_HFU2_HANDSET_LIFTED), 0};
    hfu2_packet(kit, 0x79, payload, sizeof payload, kit->status_seq);
    ++kit->status_attempts;
}

static void hfu2_enable(Hfu2State *kit, uint8_t seq)
{
    // Advertise the current levels at startup. Reporting retained ignition
    // as a new running edge would ask a charging handset to reboot again.
    kit->sent_inputs = kit->inputs;
    const uint8_t payload[] = {2, 1, 1, 0x24u | (kit->inputs ^ MBUS_HFU2_HANDSET_LIFTED), 0};
    hfu2_packet(kit, 0x79, payload, sizeof payload, seq);
}

static void hfu2_next_packet(Hfu2State *kit)
{
    static const uint8_t wake[] = {4};
    static const uint8_t version[] = {2, 1, 2, 6, 0, 'V', ' ', '0', '7', '.', '0', '0',
                                      '\n', 'H', 'F', 'U', '2', 0};
    static const uint8_t confirm[] = {2, 1, 3};

    if (kit->pending_ack) {
        hfu2_packet(kit, 0x7f, NULL, 0, kit->ack_seq);
        kit->pending_ack = false;
    } else if (kit->phase == HFU2_WAKE || (kit->phase == HFU2_WAIT_WAKE && kit->wake_attempts < 4u)) {
        hfu2_packet(kit, 0xd0, wake, sizeof wake, 0);
        kit->phase = HFU2_WAIT_WAKE;
        ++kit->wake_attempts;
    } else if (kit->phase == HFU2_ENABLE) {
        hfu2_enable(kit, 1);
        kit->phase = HFU2_WAIT_ENABLE;
    } else if (kit->phase == HFU2_VERSION) {
        hfu2_packet(kit, 0x79, version, sizeof version, 2);
        kit->phase = HFU2_WAIT_VERSION;
    } else if (kit->phase == HFU2_REPEAT_ENABLE) {
        hfu2_enable(kit, 3);
        kit->phase = HFU2_ACTIVE;
    } else if (kit->phase == HFU2_ACTIVE && kit->pending_confirm) {
        hfu2_packet(kit, 0x78, confirm, sizeof confirm, 4);
        kit->pending_confirm = false;
    } else if (kit->phase == HFU2_ACTIVE) {
        if (kit->status_attempts >= 1u + HFU2_STATUS_RETRIES)
            kit->status_attempts = 0;
        if (kit->status_attempts) {
            hfu2_send_status(kit);
        } else if (kit->inputs != kit->sent_inputs) {
            if (++kit->status_seq < 5u)
                kit->status_seq = 5u;
            kit->sent_inputs = kit->inputs;
            hfu2_send_status(kit);
        }
    }
}

static bool mbus_hfu2_tick(MbusState *st, uint8_t *fiq_pending, uint64_t now, bool shifted)
{
    Hfu2State kit;
    memcpy(&kit, st->peer_priv, sizeof kit);
    if (!kit.phase)
        return false;
    const uint8_t rx_tail = st->rx_tail;
    if (shifted) {
        const bool waiting = kit.status_attempts != 0;
        hfu2_reply(&kit, st->tx_byte);
        if (kit.out_len || hfu2_can_send(&kit))
            kit.due = now + HFU2_TURN_RTC;
        else if (waiting && !kit.status_attempts)
            kit.due = 0;
    }
    if (kit.due && now >= kit.due) {
        kit.due = 0;
        if (!kit.out_len)
            hfu2_next_packet(&kit);
        if (kit.out_len) {
            kit.due = now + MBUS_CHAR_9600_RTC;
            if (mbus_rx_enabled(st) && !mbus_rx_count(st) &&
                mbus_rx_push(st, fiq_pending, kit.outgoing[kit.out_pos]) &&
                ++kit.out_pos == kit.out_len) {
                kit.out_len = 0;
                if (kit.phase == HFU2_WAIT_WAKE)
                    kit.due = now + HFU2_WAKE_RETRY_RTC;
                else if (hfu2_can_send(&kit))
                    kit.due = now + HFU2_TURN_RTC;
                else
                    kit.due = kit.status_attempts ? now + HFU2_ACK_RTC : 0;
            }
        }
    }
    st->deadline_cyc = kit.due;
    memcpy(st->peer_priv, &kit, sizeof kit);
    return rx_tail != st->rx_tail;
}

void mbus_hfu2_connect(MbusState *st, bool connected, uint64_t now)
{
    Hfu2State kit = {0};
    if (connected) {
        kit.phase = HFU2_WAKE;
        kit.due = now + HFU2_SETTLE_RTC;
    }
    if (!st->tx_pending)
        st->deadline_cyc = kit.due;
    memcpy(st->peer_priv, &kit, sizeof kit);
}

uint8_t mbus_hfu2_inputs(const MbusState *st)
{
    return st->peer_priv[offsetof(Hfu2State, inputs)];
}

void mbus_hfu2_set_inputs(MbusState *st, uint8_t inputs, uint64_t now)
{
    Hfu2State kit;
    memcpy(&kit, st->peer_priv, sizeof kit);
    if (!kit.phase)
        return;
    kit.inputs = inputs & (MBUS_HFU2_IGNITION | MBUS_HFU2_HANDSET_LIFTED);
    if (!kit.due && hfu2_can_send(&kit)) {
        kit.due = now + HFU2_TURN_RTC;
        if (!st->tx_pending)
            st->deadline_cyc = kit.due;
    }
    memcpy(st->peer_priv, &kit, sizeof kit);
}

bool mbus_hfu2_speaker_on(const MbusState *st)
{
    return st->peer_priv[offsetof(Hfu2State, speaker_on)] != 0;
}

bool mbus_hfu2_receiving(const MbusState *st)
{
    return st->peer_priv[offsetof(Hfu2State, out_len)] != 0 &&
           st->peer_priv[offsetof(Hfu2State, out_pos)] != 0;
}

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

int mbus_service_read(MbusServicePeer *peer, MbusState *st, uint64_t now)
{
    int byte = mbus_tx_out_pop(st);
    // The peer first sees the byte when the bridge drains the UART.
    // Allow a normal timer interval to release the line, then one
    // character for the peer's first byte to reach the phone's RX FIFO.
    if (byte >= 0)
        peer->send_after = now + MBUS_TIMER_RTC + MBUS_CHAR_9600_RTC;
    return byte;
}

bool mbus_service_write(const MbusServicePeer *peer, MbusState *st, uint64_t now,
                        uint8_t *fiq_pending, uint8_t byte)
{
#ifdef DCT3_NME3
    // The radio needs the idle gap after a handset reply even once the
    // last byte has left RX. A service request shares that same wire.
    if (st->handset.count || st->handset.used || now < st->handset.next)
        return false;
#endif
    // A queued handset byte can predate the next host poll. Never send
    // past it, even when the UART already advertises RX enable.
    if (st->tx_pending || st->tx_out_head != st->tx_out_tail || mbus_tx_enabled(st) ||
        now < peer->send_after || !mbus_rx_enabled(st) || mbus_rx_count(st))
        return false;
    return mbus_rx_push(st, fiq_pending, byte);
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
    st->deadline_cyc = rtc_mono + 64u;
}

// Shift-completion: when the deadline expires the byte has "shifted out" —
// push it to the TX ring so a host bridge can forward it, set TX-empty, and
// while the transmitter is enabled raise FIQ2 (the MBUS event ISR), which
// loads the next byte. FIQ2 de-asserts when the firmware writes the next
// byte (clears txe) or disables TX (clears control bit5), so it fires
// exactly once per byte and not after the final byte (no storm).
bool mbus_tick(MbusState *st, uint64_t rtc_mono, uint8_t *fiq_pending, bool hfu2_connector) {
    if (!st->deadline_cyc || rtc_mono < st->deadline_cyc)
        return false;
    st->deadline_cyc = 0;
    const bool shifted = st->tx_pending != 0;
    if (shifted) {
        st->txe = 1;
        st->tx_pending = 0;
        if ((uint8_t)(st->tx_out_tail - st->tx_out_head) < sizeof(st->tx_out)) {
            st->tx_out[st->tx_out_tail++ % sizeof(st->tx_out)] = st->tx_byte;
            st->tx_bytes++;
        }
        if (st->ctrl & 0x20) hw_raise_irq(fiq_pending, 2);
    }
    return hfu2_connector && mbus_hfu2_tick(st, fiq_pending, rtc_mono, shifted);
}

uint64_t mbus_next_wake(const MbusState *st) {
    return st->deadline_cyc;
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
