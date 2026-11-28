/*
 * Bounded C54x interrupt edge observer.  The observer is compiled only for
 * diagnostic/test-hook builds; the normal interpreter has no trace state or
 * environment lookup on its execution path.
 */
#ifndef CALYPSO_C54X_IRQ_TRACE_H
#define CALYPSO_C54X_IRQ_TRACE_H

#include "calypso_c54x.h"

#if (defined(C54X_DIAGNOSTIC_BUILD) && C54X_DIAGNOSTIC_BUILD) || \
    defined(DSP54_TEST_HOOKS)
void c54x_irq_trace_init(void);
void c54x_irq_trace_set_dsp_steps(uint64_t dsp_steps);
void c54x_irq_trace_evidence(C54xState *s, int vec, int imr_bit,
                             int evidence, const char *phase);
void c54x_irq_trace_accept(C54xState *s, int vec, const char *path);
void c54x_irq_trace_instruction(C54xState *s, uint16_t pc, uint16_t op);
void c54x_irq_trace_data_read(C54xState *s, uint16_t address, uint16_t value);
void c54x_irq_trace_branch_operand(C54xState *s, uint16_t pc, uint16_t op,
                                  uint16_t operand);
void c54x_irq_trace_data_store(C54xState *s, uint16_t address,
                               uint16_t old_value, uint16_t new_value,
                               uint16_t op, const char *space);
void c54x_irq_trace_mvdpevent(C54xState *s, uint16_t pc, uint16_t op,
                              uint16_t source_addr, uint16_t source_value,
                              uint16_t dest_addr);
void c54x_irq_trace_transfer(C54xState *s, uint16_t pc, uint16_t op,
                             uint16_t next_pc, int control_transfer);
void c54x_irq_trace_queue_cursor_write(C54xState *s, uint16_t address,
                                       uint16_t value);
/* kind == NULL denotes FRETD: suppress it without consuming an IRQ token. */
void c54x_irq_trace_return(C54xState *s, const char *kind, uint16_t next_pc);
typedef uint16_t (*C54xIrqTraceDataRead)(C54xState *s, uint16_t address);
typedef uint32_t (*C54xIrqTraceU32Read)(void);
int c54x_irq_trace_int2_owner_match(C54xState *s, int vec,
                                    C54xIrqTraceDataRead read_cell);
void c54x_irq_trace_int2_boundary(const char *stage, C54xState *s,
                                  uint16_t ifr_before, uint16_t ifr_after,
                                  C54xIrqTraceU32Read read_frame,
                                  C54xIrqTraceU32Read read_pos);
int c54x_irq_trace_int2_window_match(void);
void c54x_irq_trace_int2_owner_log(const char *stage, C54xState *s,
                                   uint16_t ifr_before, uint16_t ifr_after,
                                   C54xIrqTraceDataRead read_cell);
#else
#define c54x_irq_trace_init() ((void)0)
#define c54x_irq_trace_set_dsp_steps(dsp_steps) ((void)0)
#define c54x_irq_trace_evidence(s, vec, imr_bit, evidence, phase) ((void)0)
#define c54x_irq_trace_accept(s, vec, path) ((void)0)
#define c54x_irq_trace_instruction(s, pc, op) ((void)0)
#define c54x_irq_trace_data_read(s, address, value) ((void)0)
#define c54x_irq_trace_branch_operand(s, pc, op, operand) ((void)0)
#define c54x_irq_trace_data_store(s, address, old_value, new_value, op, space) ((void)0)
#define c54x_irq_trace_mvdpevent(s, pc, op, source_addr, source_value, dest_addr) ((void)0)
#define c54x_irq_trace_transfer(s, pc, op, next_pc, control_transfer) ((void)0)
#define c54x_irq_trace_queue_cursor_write(s, address, value) ((void)0)
#define c54x_irq_trace_return(s, kind, next_pc) ((void)0)
#define c54x_irq_trace_int2_owner_match(s, vec, read_cell) 0
#define c54x_irq_trace_int2_boundary(stage, s, ifr_before, ifr_after, read_frame, read_pos) ((void)0)
#define c54x_irq_trace_int2_window_match() 0
#define c54x_irq_trace_int2_owner_log(stage, s, ifr_before, ifr_after, read_cell) ((void)0)
#endif

#endif
