/* C54x interrupt uncertainty and diagnostic contract. */
#include "calypso_c54x.h"

#include <stdio.h>
#include <stdlib.h>

void c54x_ifr_set_known(C54xState *s, uint16_t bits)
{
    s->ifr_unknown &= (uint16_t)~bits;
    s->ifr |= bits;
}

void c54x_ifr_clear_known(C54xState *s, uint16_t bits)
{
    s->ifr_unknown &= (uint16_t)~bits;
    s->ifr &= (uint16_t)~bits;
}

void c54x_set_irq_contract_fault_hook(C54xState *s,
                                      C54xIrqContractFaultHook hook,
                                      void *opaque)
{
    s->irq_contract_fault_hook = hook;
    s->irq_contract_fault_opaque = opaque;
}

void c54x_irq_contract_fail(const C54xState *s, uint16_t bits,
                            C54xIrqContractReason reason,
                            int irq_vector, int imr_bit)
{
    C54xIrqContractFault fault = {
        reason, s->pc, s->xpc, bits, s->imr, s->st1, irq_vector, imr_bit
    };
    fprintf(stderr, "[c54x] IRQ-CONTRACT-FAULT reason=%u pc=%04x "
            "xpc=%04x unknown=%04x imr=%04x st1=%04x vec=%d bit=%d\n",
            (unsigned)reason, (unsigned)s->pc, (unsigned)s->xpc,
            (unsigned)bits, (unsigned)s->imr, (unsigned)s->st1,
            irq_vector, imr_bit);
    if (s->irq_contract_fault_hook)
        s->irq_contract_fault_hook(s->irq_contract_fault_opaque, &fault);
    /* The optional sink is reporting, never permission to resume. */
    exit(EXIT_FAILURE);
}

void c54x_irq_require_known(const C54xState *s, uint16_t bits,
                            C54xIrqContractReason reason)
{
    uint16_t unknown = (uint16_t)(s->ifr_unknown & bits);
    if (unknown)
        c54x_irq_contract_fail(s, unknown, reason, -1, -1);
}

uint16_t c54x_ifr_diagnostic_value(const C54xState *s)
{
    c54x_irq_require_known(s, UINT16_MAX, C54X_IRQ_CONTRACT_DIAGNOSTIC);
    return s->ifr;
}
