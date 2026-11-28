#ifndef DSP54_MACHINE_STAMP_H
#define DSP54_MACHINE_STAMP_H

#include <stdint.h>

/* Narrow machine-time value passed between C54x bridge layers.  The bridge
 * receives time through this stamp instead of reading whole-machine state
 * (Mad2::rtc_mono / dsp_steps) directly.  mono_cycles is the MCU-cycle
 * clock; dsp_steps is the DSP-step clock.  Conversion to GSM FN/timeslot and
 * quarter-symbols stays with the consumer. */
typedef struct Dsp54MachineStamp {
    uint64_t mono_cycles;
    uint64_t dsp_steps;
} Dsp54MachineStamp;

#endif /* DSP54_MACHINE_STAMP_H */
