/* SIMI owns byte transport, clocking and card presence. The card owns
 * media, file selection, CHV, toolkit and outstanding command responses. */
#ifndef HW_SIM_SIM_H
#define HW_SIM_SIM_H

#include <stddef.h>
#include <stdint.h>
#include "lib/gsm_sim/gsm_sim.h"

typedef struct SimState {
    uint8_t  present;        // 1 = card inserted (controllable via the web UI)
    uint8_t  present_seen;   // last presence the firmware was told (FIQ7 edge)
    uint8_t  uart_int;       // 0x38 pending UART-int lines (bit6=RX-ready, bit5/4=TX, bit1/7=other)
    uint8_t  ctrl;           // 0x39 last write (bit0 warm-reset, bit7 activate/clock)
    uint8_t  clk_ctrl;       // 0x3A (bit0/1 enable; bits2-3 set = ISO inverse convention)
    uint8_t  txd_lwm;        // 0x3B TX low-water-mark (firmware writes 0x60/0x66)
    uint8_t  rxd_fl;         // 0x3D RX FIFO level config
    uint8_t  txd_fl;         // 0x3E TX FIFO flush/level (0x04 = sending, 0x00 = flush)
    // RX FIFO: bytes the card has emitted, waiting for the firmware to read via
    // SIMI_RXD (0x37); SIMI_RXD_QUE (0x3C) reports the count. Must hold a full
    // record response at once: EF_SMS 6F3C records are 176 bytes.
    uint8_t  rx[512];
    uint16_t rx_head, rx_tail;   // monotonic ring indices (count = tail-head)
    // Byte-paced RX: responses are STAGED here and drip-fed one byte per
    // ~1.042ms (960 char/s T=0) by the tick, so the firmware processes the SIM
    // response over successive FIQ6s (matching real hardware) instead of instantly.
    uint8_t  rx_stage[512];      // staging FIFO (full response awaiting per-byte release)
    uint16_t rx_stage_head, rx_stage_tail;
    uint64_t rx_release_next_cyc;  // cycle clock at which the next staged byte releases
    int32_t  rx_pace_cyc;          // 0=instant, >0=per-byte guest cycles
    // TX assembly: bytes the firmware writes to SIMI_TXD (0x36) accumulate here;
    // a flush (SIMI_TXD_FL -> 0) hands the buffer to the T=0 APDU engine.
    uint8_t  tx[280];
    uint16_t tx_len;
    // T=0 protocol engine state. The DCT3 SIM driver transmits a command in chunks
    // and after EACH chunk expects a TX-threshold/empty interrupt driving the
    // firmware's sim_advance to post SM "status 7" (ACK, send the next bytes).
    uint8_t  t0_state;      // case-3 data phase: 1 = the ACK procedure byte for the
                            // in-flight command has been emitted (once per command).
                            // 0 = idle; reset on card reset.
    uint8_t  apdu[280];     // running APDU assembly across TX chunks
    uint16_t apdu_len;      // bytes assembled so far
    // The reader observes the selected file on either transport.
    uint16_t reader_file;
    // Subscriber identity for the radio port, refreshed on EF reads.
    char     imsi[16];      // decimal IMSI, NUL terminated (up to 15 digits)
    uint8_t  mnc_digits;    // active EF_AD MNC length (2 or 3; defaults to 2)
    uint8_t  reset_count;   // diagnostic: number of card resets (ATR deliveries)
    uint8_t  atr_pending;   // ATR queued after activate; deliver on the RX poll
    uint64_t apdus;         // diagnostic: APDUs answered (exposed to the web UI)
    // WWT (Work Waiting Time, ISO-7816 T=0) periodic-timeout raise.
    uint64_t wwt_threshold_cyc;   // cycles between WWT fires (0 = disabled)
    uint64_t wwt_last_active_cyc; // cycle clock at last RX/TX activity
    uint64_t wwt_next_cyc;        // explicit WWT expiry deadline (0 = disarmed)
    uint64_t insert_cyc;          // pending live swap, 0 when idle
    SimCard card;                 // saved by the standalone card codec
    // Host connection and diagnostics are outside the serialised state.
    int reader;                   // 0 software, -1 pending, positive fd + 1
    uint8_t log;
} SimState;

void simi_init(SimState *st, int present, const char *pin, const char *puk,
               int pin_enabled, uint64_t wwt_threshold);
void simi_close(SimState *st);
int simi_transport_valid(const SimState *st);
void sim_warm_reset(SimState *st);

/* SIMI UART offsets within the 0x20000 window — shared by the SIM module and
 * the bus dispatcher (mad2_read/mad2_write address-decode). Absorbed from
 * mad2_internal.h on its retire (10.13). */
#define IO_SIM_TXD       0x36
#define IO_SIM_RXD       0x37
#define IO_SIM_UART_INT  0x38
#define IO_SIM_CTRL      0x39
#define IO_SIM_CLK_CTRL  0x3A
#define IO_SIM_TXD_LWM   0x3B
#define IO_SIM_RXD_QUE   0x3C
#define IO_SIM_RXD_FL    0x3D
#define IO_SIM_TXD_FL    0x3E
#define IO_SIM_TXD_QUE   0x3F

/* Mad2-based entry points (forward-declared owner; the aggregate stays in
 * mad2.h). Absorbed from mad2_internal.h on its retire (10.13). */
#ifndef MAD2_TYPEDEF
#define MAD2_TYPEDEF
typedef struct Mad2 Mad2;
#endif
/* A validated replacement starts with a fresh protocol session. When live,
 * separate removal and insertion by guest time so firmware sees both edges. */
int simi_mount(Mad2 *m, const SimCard *card, int live);
/* Read EF_IMSI and return the MNC length from EF_AD. */
uint8_t simi_card_identity(const SimCard *card, char out[16]);
uint32_t sim_read(Mad2* m, uint8_t off);
void     sim_write(Mad2* m, uint8_t off, uint8_t v);
uint64_t sim_next_wake(Mad2* m);
void simi_detect_ack(const SimState *st, uint64_t cycle);

static inline int sim_rx_release_pending(const SimState *s)
{
    return s->rx_stage_tail != s->rx_stage_head && s->rx_tail == s->rx_head && s->rx_pace_cyc > 0;
}

/* A SIMI edge is synchronous. Supply zero for a speculative CPU wait,
 * or the current RTC for the normal scheduler. The remaining deadlines
 * are absolute guest times and do not need per-instruction updates. */
static inline uint64_t sim_transport_deadline(const SimState *s, uint64_t now)
{
    if (s->atr_pending || s->present != s->present_seen)
        return now;
    if (s->insert_cyc)
        return s->insert_cyc;
    return sim_rx_release_pending(s) ? s->rx_release_next_cyc : UINT64_MAX;
}

/* Zero requests ordinary service. WWT is handled by sim_next_wake(). */
static inline uint64_t sim_clock_only_deadline(const SimState *s)
{
    return s->wwt_threshold_cyc ? 0 : sim_transport_deadline(s, 0);
}

void     sim_advance_to(Mad2* m, uint64_t cycles);

#endif // HW_SIM_SIM_H
