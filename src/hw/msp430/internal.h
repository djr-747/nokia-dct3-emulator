#ifndef DCT3_MSP430_F135_INTERNAL_H
#define DCT3_MSP430_F135_INTERNAL_H
#include "f135.h"

enum {
    F135_CCIFG = 1, F135_COV = 2, F135_CCIE = 0x10, F135_CAP = 0x100,
    F135_TIFG = 1, F135_TIE = 2, F135_TCLR = 4,
    F135_URX = 0x40, F135_UTX = 0x80, F135_SWRST = 1, F135_TXEPT = 1,
    F135_WDTIFG = 1, F135_WDTHOLD = 0x80, F135_WDTTMSEL = 0x10,
    F135_WDTCNTCL = 8, F135_WDTSSEL = 4,
    F135_TAIV = 0x12e, F135_TBIV = 0x11e,
    F135_TACTL = 0x160, F135_TBCTL = 0x180
};

/* Update lazy timer state before accessing it, then compute the next event
 * after a change to timing, control registers or interrupt enables. */
void f135_sync(Msp430F135 *chip);
void f135_schedule(Msp430F135 *chip);
bool f135_timer_io(Msp430F135 *chip, uint16_t at, bool write, uint16_t *value);
unsigned f135_timer_vector(F135Timer *timer, unsigned index, bool clear);
void f135_timer_tick(F135Timer *timer, unsigned index, unsigned smclk, unsigned aclk);
unsigned f135_timer_due(const F135Timer *timer);
void f135_uart_start(Msp430F135 *chip);

#endif
