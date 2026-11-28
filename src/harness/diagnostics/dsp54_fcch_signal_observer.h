#ifndef DSP54_FCCH_SIGNAL_OBSERVER_H
#define DSP54_FCCH_SIGNAL_OBSERVER_H

#include <stdint.h>

void dsp54_fcch_signal_trace_observe(uint64_t mono_cycles,
                                     uint64_t dsp_steps,
                                     const void *sample,
                                     uint64_t host_cycle);

#endif
