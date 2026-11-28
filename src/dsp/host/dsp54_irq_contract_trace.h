#ifndef DSP54_IRQ_CONTRACT_TRACE_H
#define DSP54_IRQ_CONTRACT_TRACE_H

#include <stdint.h>

typedef struct Dsp54IrqContractFault {
    uint32_t pc;
    uint16_t xpc, unknown_bits, imr, st1;
    unsigned reason;
    int irq_vector, imr_bit;
} Dsp54IrqContractFault;

/* A copied core fault record; reporting cannot authorize continuation. */
void dsp54_diag_irq_contract_fault(const Dsp54IrqContractFault *fault);

typedef enum Dsp54IrqTapeExportFault {
    DSP54_IRQ_TAPE_UNKNOWN_IFR,
    DSP54_IRQ_TAPE_POSSIBLE_EDGE
} Dsp54IrqTapeExportFault;
void dsp54_diag_irq_tape_export_refused(Dsp54IrqTapeExportFault reason);
/* Terminal contract failure, including when a test reporting sink returns. */
void dsp54_diag_irq_contract_terminate(void) __attribute__((noreturn));

#endif
