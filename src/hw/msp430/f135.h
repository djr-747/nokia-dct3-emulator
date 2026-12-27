/* MSP430F135 peripheral model, SLAS272H and SLAU049F.
 * Time is measured in periods of the supplied nominal MCLK. */
#ifndef DCT3_MSP430_F135_H
#define DCT3_MSP430_F135_H

#include "lib/msp430/msp430.h"
#include <stddef.h>

enum {
    F135_PROGRAM_SIZE = 16384, F135_PROGRAM_BASE = 0xc000,
    F135_RAM_BASE = 0x200, F135_RAM_SIZE = 512,
    F135_TA = 0, F135_TB = 1
};

typedef struct Msp430F135 Msp430F135;

typedef struct {
    void *context;
    /* Ports are numbered 1..6. Inputs describe externally driven levels.
     * Writes are reported even when a bit stream repeats the same value. */
    uint8_t (*read_port)(void *, const Msp430F135 *, unsigned port, uint8_t inputs);
    void (*write_port)(void *, const Msp430F135 *, unsigned port, uint8_t previous);
    void (*transmit)(void *, const Msp430F135 *, uint8_t byte);
} F135Pins;

typedef struct {
    uint16_t ctl, cctl[3], counter, ccr[3];
    uint8_t prescale, unread;
    bool down;
} F135Timer;

typedef struct {
    uint8_t in, out, dir, sel, ifg, ies, ie;
} F135Port;

typedef struct {
    uint8_t ctl, tctl, rctl, mctl, rxbuf, txbuf, shift;
    uint16_t divisor;
    uint32_t remaining;
    bool buffered, unread;
} F135Uart;

struct Msp430F135 {
    Msp430 cpu;
    F135Pins pins;
    /* Caller-owned immutable 16 KiB program region. No host pointers
     * into this struct, so a state copy only needs to rebind external pins. */
    const uint8_t *program;
    uint32_t mclk_hz, crystal_hz;
    uint64_t now, boundary, last_sync, next_event, crystal_phase;
    uint64_t instructions, interrupts;
    uint32_t watchdog_count, resets;
    uint8_t smclk_phase, watchdog, ie1, ifg1, me1, dcoctl, bcsctl1, bcsctl2;
    bool reset_pending, irq_check;
    uint16_t clock_sr;
    F135Timer timer[2];
    F135Port port[6];
    F135Uart uart;
    uint8_t ram[F135_RAM_SIZE];
    Msp430Cache cache;
};

/* Initialize a fresh device with external clocks. Calibration changes are
 * recorded in DCOCTL/BCSCTL1. DCO frequency itself is a board parameter. */
bool f135_init(Msp430F135 *chip, const uint8_t *program, size_t length,
               uint32_t mclk_hz, uint32_t crystal_hz, F135Pins pins);
/* Issue at instruction boundaries up to, but never at, the given timestamp.
 * An in-flight instruction's remaining clocks carry into the next call. */
Msp430Result f135_run_until(Msp430F135 *chip, uint64_t deadline);
/* Deliver one completed serial character or a change in external pin levels.
 * A disabled receiver discards the character. Overruns are visible in RCTL. */
bool f135_receive(Msp430F135 *chip, uint8_t byte);
void f135_input(Msp430F135 *chip, unsigned port, uint8_t mask, uint8_t levels);

/* Actual bus access, including read-to-acknowledge registers. */
bool f135_transfer(void *context, Msp430Access access, uint16_t address, uint16_t *value);

#endif
