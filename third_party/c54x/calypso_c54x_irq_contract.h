#ifndef CALYPSO_C54X_IRQ_CONTRACT_H
#define CALYPSO_C54X_IRQ_CONTRACT_H

#include <stdint.h>

/* Architectural uncertainty is independent of optional diagnostic builds. */
typedef enum C54xIrqEdgeEvidence {
    C54X_IRQ_EDGE_POSSIBLE,
    C54X_IRQ_EDGE_DEFINITE
} C54xIrqEdgeEvidence;
typedef enum C54xIrqContractReason {
    C54X_IRQ_CONTRACT_IFR_READ,
    C54X_IRQ_CONTRACT_ACCEPT,
    C54X_IRQ_CONTRACT_IDLE,
    C54X_IRQ_CONTRACT_DIAGNOSTIC
} C54xIrqContractReason;
typedef struct C54xIrqContractFault {
    C54xIrqContractReason reason;
    uint32_t pc;
    uint16_t xpc, unknown_bits, imr, st1;
    int irq_vector, imr_bit; /* -1 when not associated with an input edge */
} C54xIrqContractFault;
/* Notification only: returning from this hook never permits execution to
 * continue. The core terminates even with no hook or in test/lean builds. */
typedef void (*C54xIrqContractFaultHook)(void *opaque,
                                      const C54xIrqContractFault *fault);

struct C54xState;
void c54x_ifr_set_known(struct C54xState *s, uint16_t bits);
void c54x_ifr_clear_known(struct C54xState *s, uint16_t bits);
void c54x_irq_require_known(const struct C54xState *s, uint16_t bits,
                            C54xIrqContractReason reason);
void c54x_set_irq_contract_fault_hook(struct C54xState *s,
                                      C54xIrqContractFaultHook hook,
                                      void *opaque);
void c54x_interrupt_evidence(struct C54xState *s, int vec, int imr_bit,
                              C54xIrqEdgeEvidence evidence);
uint16_t c54x_ifr_diagnostic_value(const struct C54xState *s);
/* Interrupt request, timer-gate, and IDLE wake entry points. */
void c54x_interrupt_ex(struct C54xState *s, int vec, int imr_bit);
void c54x_set_timer_enabled(struct C54xState *s, int on);
void c54x_wake(struct C54xState *s);
void c54x_irq_contract_fail(const struct C54xState *s, uint16_t bits,
                            C54xIrqContractReason reason,
                            int irq_vector, int imr_bit)
    __attribute__((noreturn));

#endif
