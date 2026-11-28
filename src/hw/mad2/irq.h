/* CTSI interrupt fabric, byte-level half (refactor Phase 10).
 *
 * The machine-side sanctioned writers are the Mad2 inlines in mad2.h. Hardware
 * packages receive a projected pending byte and signal through THESE spellings
 * — never ad-hoc bit operations. Line meanings are the CTSI wiring (FIQ0 =
 * DSP/MDIRCV, FIQ2 = MBUS-RX, FIQ5 = Timer1, FIQ6 = SIM-UART, FIQ7 =
 * SIM-detect; IRQ0 = keypad, IRQ2 = CCONT cascade, IRQ4 = Timer0/DSP-mailbox).
 */
#ifndef HW_MAD2_IRQ_H
#define HW_MAD2_IRQ_H

#include <stdint.h>

static inline void hw_raise_irq(uint8_t *pending, int line) {
    *pending |= (uint8_t)(1u << line);
}
static inline void hw_ack_irq(uint8_t *pending, int line) {
    *pending &= (uint8_t)~(1u << line);
}

#endif // HW_MAD2_IRQ_H
