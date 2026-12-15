#ifndef DCT3_DSP_TIMER_PORT_H
#define DCT3_DSP_TIMER_PORT_H

#include <stdbool.h>
#include "timer.h"
#include "lib/c54/c54.h"

enum { DSP_TINT = 1u << 3 };

typedef struct {
    uint64_t at;
    uint16_t value;
    uint8_t reg;
} DspTimerWrite;

typedef struct {
    DspTimer counter;
    uint64_t clock, write_ready, accept_at;
    /* One previous store and the two words of a new double store. */
    DspTimerWrite writes[3];
    uint8_t count, hold, pending;
} DspTimerPort;

void dsp_timer_port_reset(DspTimerPort *port, uint64_t clock);
uint16_t dsp_timer_port_read(DspTimerPort *port, C54 *cpu, unsigned reg);
void dsp_timer_port_write(DspTimerPort *port, C54 *cpu, unsigned reg, uint16_t value);
/* Update through an absolute DSP clock. Return the first TINT admission
 * clock, or zero. The chip supplies the IRQ line and acceptance policy. */
uint64_t dsp_timer_sync(DspTimerPort *port, uint64_t through, bool stopped);
uint64_t dsp_timer_deadline(const DspTimerPort *port, bool stopped);

#endif
