/* SIMI UART + T=0 SIM model (refactor Phase 10): owned state.
 *
 * A present card with a canned ISO-7816 ATR, a T=0 byte engine, and an
 * in-memory GSM 11.11 EF tree. The machine holds one SimState by value inside
 * Mad2 and seeds it via sim_init; the Phase-10 entry points take the struct
 * plus the cycle clock (never Mad2). EF image tables and the writable-EF
 * overlay stay file-local to sim.c (snapshot via the overlay seam).
 */
#ifndef HW_SIM_SIM_H
#define HW_SIM_SIM_H

#include <stddef.h>
#include <stdint.h>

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
    uint8_t  rx[256];
    uint16_t rx_head, rx_tail;   // monotonic ring indices (count = tail-head)
    // Byte-paced RX: responses are STAGED here and drip-fed one byte per
    // ~1.042ms (960 char/s T=0) by the tick, so the firmware processes the SIM
    // response over successive FIQ6s (matching real hardware) instead of instantly.
    uint8_t  rx_stage[256];      // staging FIFO (full response awaiting per-byte release)
    uint16_t rx_stage_head, rx_stage_tail;
    uint64_t rx_release_next_cyc;  // cycle clock at which the next staged byte releases
    int32_t  rx_pace_cyc;          // -1=uninit; 0=instant (legacy); >0=per-byte cadence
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
    // The currently SELECTed file: GSM is stateful (SELECT then READ/GET RESPONSE
    // operate on the selection). 0 = none/MF.
    uint16_t sel_file;      // last SELECTed EF/DF file id
    uint16_t sel_df;        // current DF (0x7F20 = GSM, 0x3F00 = MF)
    // Active subscriber identity. Seeded from the synthetic/default EF_IMSI at
    // reset, then replaced by the bytes actually returned by EF_IMSI READ BINARY.
    char     imsi[16];      // decimal IMSI, NUL terminated (up to 15 digits)
    uint8_t  mnc_digits;    // active EF_AD MNC length (2 or 3; defaults to 2)
    uint8_t  gr_buf[64];    // GET RESPONSE buffer (FCP / SELECT response)
    uint8_t  gr_len;        // bytes pending for a GET RESPONSE (0xC0)
    uint8_t  reset_count;   // diagnostic: number of card resets (ATR deliveries)
    uint8_t  atr_pending;   // ATR queued after activate; deliver on the RX poll
    uint64_t apdus;         // diagnostic: APDUs answered (exposed to the web UI)
    // WWT (Work Waiting Time, ISO-7816 T=0) periodic-timeout raise.
    uint64_t wwt_threshold_cyc;   // cycles between WWT fires (0 = disabled)
    uint64_t wwt_last_active_cyc; // cycle clock at last RX/TX activity
    uint64_t wwt_next_cyc;        // explicit WWT expiry deadline (0 = disarmed)
    // CHV1 (PIN) state (GSM 11.11 / TS 51.011 §9.2.x).
    uint8_t  pin[8];        // stored CHV1, ASCII digits + 0xFF padding (default "1234")
    uint8_t  puk[8];        // stored unblock code, default "12345678"
    uint8_t  pin_enabled;   // 1 = CHV1 required (advertised + enforced); 0 = disabled
    uint8_t  pin_verified;  // 1 = CHV1 already verified this session
    uint8_t  pin_tries;     // remaining CHV1 attempts (3 -> blocked at 0)
    uint8_t  puk_tries;     // remaining UNBLOCK attempts (10 -> permanently blocked)
} SimState;

// Seed presence/PIN/WWT from plain values (machine reads env). present_seen,
// identity, and protocol state zero with the machine (a boot delivers a fresh
// card-detect edge; the PLMN selector seeds the IMSI after).
//
// State rehome only (Phase 10h): the SIMI/T=0 entry points still take Mad2*
// (declared below). The opaque move with port narrowing — and the
// bridge/env/logging split — follows in a later slice.
void sim_init(SimState *st, int present, const char *pin, const char *puk,
              int pin_enabled, uint64_t wwt_threshold);
/* Reset SIM transport/protocol state at an MCU warm-reset boundary while
 * preserving inserted-card identity and PIN/WWT policy. File-local EF overlays
 * are intentionally untouched. */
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
uint32_t sim_read(Mad2* m, uint8_t off);
void     sim_write(Mad2* m, uint8_t off, uint8_t v);
uint64_t sim_next_wake(Mad2* m);
void     sim_advance_to(Mad2* m, uint64_t cycles);
/* Run the synthetic A3/A8 with the baked test Ki: RAND[16] -> SRES[4] + Kc[8]. */
void     sim_run_gsm_algorithm(const uint8_t* rand16, uint8_t* sres4, uint8_t* kc8);

#endif // HW_SIM_SIM_H
