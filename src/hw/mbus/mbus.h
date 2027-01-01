/* MBUS UART peripheral (refactor Phase 10): opaque state + register logic.
 *
 * Owns the MBUS transmit engine (0x18 control / 0x19 status / 0x1A data) and
 * the receive FIFO. The machine holds one MbusState by value inside Mad2 and
 * passes it plus the live FIQ-pending byte; this package never names Mad2.
 * FIQ2 is the MBUS event line (RX in RECEIVE mode, per-byte TX completion).
 */
#ifndef HW_MBUS_MBUS_H
#define HW_MBUS_MBUS_H

#include <stdbool.h>
#include <stdint.h>
#ifdef DCT3_NME3
#include "hw/mbus/rte2hj.h"
#endif

typedef struct MbusState {
    uint8_t  ctrl;              // 0x18 shadow (bit5 = TX enable/start, bit6 = RX enable)
    uint8_t  txe;               // TX byte shifted out -> status bit4 (TX register empty)
    uint64_t deadline_cyc;      // TX shift or connected peer deadline (0 = inactive)
    uint8_t  tx_byte;           // 0x1A latched byte, shifting out
    uint8_t  tx_pending;        // a latched byte is mid-shift (emit on completion)
    uint8_t  tx_out[64];        // shifted-out TX byte ring (host bridge drains)
    uint8_t  tx_out_head, tx_out_tail;
    uint64_t tx_bytes;          // diagnostic: bytes the phone shifted out of MBUS TX
    uint8_t  rx[16];            // received-byte FIFO (empty = no accessory talking)
    uint8_t  rx_head, rx_tail;
    uint8_t  rxdrdy;            // status bit5 (RXDRDY): a received byte is waiting
    uint64_t rx_bytes;          // diagnostic: bytes the firmware read from MBUS RX
    // Opaque per-model MBUS-peer storage (e.g. the 5510 EXT-UI daughterboard,
    // src/hw/extui/extui.c). Owned + interpreted by the peer, never by
    // mbus.c; zero at reset, snapshot-transparent (MbusState is snapshotted
    // wholesale). Peers must fit + be zero-init valid (static-assert it).
    uint8_t  peer_priv[64];
#ifdef DCT3_NME3
    Rte2hjState handset;
#endif
} MbusState;

// --- Receive FIFO ----------------------------------------------------------
int     mbus_rx_count(const MbusState *st);
uint8_t mbus_rx_pop(MbusState *st, uint8_t *fiq_pending);
void    mbus_rx_signal(MbusState *st, uint8_t *fiq_pending);   // accessory injection
int     mbus_rx_push(MbusState *st, uint8_t *fiq_pending, uint8_t b);  // raw FIFO injection
int     mbus_tx_out_pop(MbusState *st);   // raw drain (-1 empty)

// Service cable on the single MBUS wire. Each host session starts with
// zeroed peer state. Reads are handset -> peer, writes are peer -> handset.
typedef struct {
    uint64_t send_after;
} MbusServicePeer;
int  mbus_service_read(MbusServicePeer *peer, MbusState *st, uint64_t now);
bool mbus_service_write(const MbusServicePeer *peer, MbusState *st, uint64_t now,
                        uint8_t *fiq_pending, uint8_t byte);

// --- Register/dispatch side (bus + timers until hw/mad2 + machine land) ----
uint8_t  mbus_status(const MbusState *st);   // 0x19 status byte
void     mbus_ctrl_write(MbusState *st, uint8_t value,
                         uint8_t *fiq_pending);   // 0x18 control write
void     mbus_tx_latch(MbusState *st, uint8_t value, uint64_t rtc_mono,
                       uint8_t *fiq_pending);  // 0x1A TX write
bool     mbus_tick(MbusState *st, uint64_t rtc_mono, uint8_t *fiq_pending,
                   bool hfu2_connector); // true when a peer byte arrived
uint64_t mbus_next_wake(const MbusState *st);
int      mbus_rx_enabled(const MbusState *st);    // control bit6 (RX enable)
int      mbus_tx_enabled(const MbusState *st);    // control bit5 (TX enable/start)
int      mbus_fiq2_level(const MbusState *st);    // level-triggered FIQ2 source predicate

void mbus_hfu2_connect(MbusState *st, bool connected, uint64_t rtc_mono);
typedef enum {
    MBUS_HFU2_IGNITION = 1u << 1,
    MBUS_HFU2_HANDSET_LIFTED = 1u << 6,
} MbusHfu2Input;
uint8_t mbus_hfu2_inputs(const MbusState *st);
void mbus_hfu2_set_inputs(MbusState *st, uint8_t inputs, uint64_t rtc_mono);
bool mbus_hfu2_speaker_on(const MbusState *st);
bool mbus_hfu2_receiving(const MbusState *st);

// The MBUS FIQ3 timer runs at 423.1 Hz on the 13 MHz MCU clock.
#define MBUS_TIMER_RTC 30725u
#define MBUS_CHAR_9600_RTC 14896u  // 9600 8-O-1 at 13 MHz

#endif // HW_MBUS_MBUS_H
