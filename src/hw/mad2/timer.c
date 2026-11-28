// MAD2 interrupt-controller poll (refactor Phase 10: src/hw/mad2/timer.c):
// the lowest-pending unmasked IRQ/FIQ reads. Pure observation over the
// device struct (const Mad2*); the edge-raising tick driver lives in
// src/machine/scheduler.c.

#include "hw/mad2/mad2.h"

#include <stdint.h>

int mad2_irq_poll(const Mad2* m) {
    int irq = -1;
    mad2_preempt_poll(m, NULL, &irq);
    return irq;
}

// Lowest unmasked pending FIQ (0..7), or -1. FIQ3 (MBUS TxD-ready) is asserted
// edge-style when the firmware unmasks it (see mad2_write IO_FIQ_MASK): we send
// instantly, so TxD-complete fires once; the TxD handler (0x2E35DC) then re-masks
// FIQ3 and finishes the transmit.
int mad2_fiq_poll(const Mad2* m) {
    int fiq = -1;
    mad2_preempt_poll(m, &fiq, NULL);
    return fiq;
}

/* Per-step interrupt-controller front door: computes the lowest pending
 * unmasked FIQ and IRQ in ONE pass so a host step pays a single scan + ctrl
 * load instead of two function calls sharing the same state.  Semantics are
 * identical to calling mad2_fiq_poll + mad2_irq_poll back-to-back; outputs
 * are -1 when nothing is pending for that fabric (master-disable honoured). */
void mad2_preempt_poll(const Mad2* m, int* fiq_out, int* irq_out) {
    int fiq = -1, irq = -1;
    if (m) {
        uint32_t ctrl = m->int_ctrl;
        // Master FIQ disable (0x2000C bit1): the firmware's DISABLE_IRQ /
        // heap-free critical sections write 0x2000C=0x0A to stop the interrupt
        // controller asserting FIQ. Honor it so FIQ8 (and any pending FIQ)
        // cannot preempt a guarded heap operation (faithful default;
        // INTCTRL_GATE=0 reverts).
        if (!(m->intctrl_gate && (ctrl & 0x02))) {
            uint8_t eff = (uint8_t)(m->fiq_pending & ~m->fiq_mask);
            if (eff)
                fiq = __builtin_ctz(eff);   // lowest set bit == the old scan
            // FIQ8 (ct_timer) is a 9th source NOT in the 0x20008 byte: pending
            // when its ctrl reg 0x20016 has ACT (bit1) set and MSK (bit2) clear.
            // The dispatch loop 0x2E6FBE services it (handler 0x2E6DD4) after
            // draining FIQ0-7. Callers only test result >= 0, sentinel 8 is fine.
            else if ((m->fiq8_ctrl & 0x02) && !(m->fiq8_ctrl & 0x04)) fiq = 8;
        }
        // Master IRQ disable (0x2000C bit3), same critical-section rule.
        if (!(m->intctrl_gate && (ctrl & 0x08))) {
            uint8_t eff = (uint8_t)(m->irq_pending & ~m->irq_mask);
            if (eff) irq = __builtin_ctz(eff);
        }
    }
    if (fiq_out) *fiq_out = fiq;
    if (irq_out) *irq_out = irq;
}
