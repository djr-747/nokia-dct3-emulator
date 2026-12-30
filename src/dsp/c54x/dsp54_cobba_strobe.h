/* COBBA measurement strobe on the DSP I/O bus. */
#ifndef DSP54_COBBA_STROBE_H
#define DSP54_COBBA_STROBE_H

#include <stdbool.h>
#include <stdint.h>

/* ROM4 0x36F6 and 0x3706 and the 3210 NSE-8 uploaded handler all
 * post P31, P32, P04 with short gaps. ROM4 0x3702 repeats a NOP five
 * times for the dwell. The synth path ends with P0C and cannot arm it. */
#define COBBA_MEAS_ENGINE_DWELL_CLOCKS 5u
#define COBBA_MEAS_ENGINE_SEQ_GAP 16u

typedef struct {
    uint8_t  armed;            /* strobe seen, completion pending */
    uint8_t  stage;            /* strobe-prefix progress: 0 none, 1 seen 0x31,
                                   2 seen 0x31->0x32 */
    uint16_t seq_pa;           /* last tracked port-write address */
    uint32_t seq_clock;        /* low DSP clock bits at that write */
    uint32_t deadline_clock;  /* low DSP clock bits at measurement completion */
} Dsp54MeasEngine;

/* Every intervening write breaks the sequence. A fresh P31 restarts
 * the prefix. A second complete strobe replaces a pending deadline. */
static inline void cobba_meas_engine_on_write(Dsp54MeasEngine *eng, uint16_t pa,
                                              uint32_t clock)
{
    bool adjacent = clock - eng->seq_clock <= COBBA_MEAS_ENGINE_SEQ_GAP;
    if (pa == 0x31u)
        eng->stage = 1;
    else if (pa == 0x32u && adjacent && eng->stage == 1)
        eng->stage = 2;
    else {
        if (pa == 0x04u && adjacent && eng->stage == 2) {
            eng->armed = 1;
            eng->deadline_clock = clock + COBBA_MEAS_ENGINE_DWELL_CLOCKS;
        }
        eng->stage = 0;
    }
    eng->seq_pa = pa;
    eng->seq_clock = clock;
}

/* Both clocks are the low 32 bits of elapsed DSP cycles. */
static inline bool cobba_meas_take_completion(Dsp54MeasEngine *eng, uint32_t clock)
{
    if (!eng->armed || (int32_t)(clock - eng->deadline_clock) < 0)
        return false;
    eng->armed = 0;
    return true;
}
#endif
