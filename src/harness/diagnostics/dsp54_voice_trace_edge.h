#ifndef DSP54_VOICE_TRACE_EDGE_H
#define DSP54_VOICE_TRACE_EDGE_H

#include <stdint.h>

typedef struct Dsp54VoiceFrameSnapshot {
    /* RAM-labelled fields are historical 3310/ROM6 probes, not a portable
     * layout contract for other firmware uploads. MMR/core fields below
     * retain their architectural meaning across those uploads. */
    uint16_t fe, aa, drr, dxr, route, speech, ctrl, work, owner;
    uint16_t rxptr, txptr, count, ef;
    uint16_t pc, st1, ifr, ifr_known, imr, mode, desc;
    uint32_t rf_frame;
    uint16_t rf_pos;
    char rf_burst;
    uint16_t pmst, spc0, spc1, dxr1;
    uint16_t bspce0, axr0, bkx0, arr0, bkr0;
} Dsp54VoiceFrameSnapshot;

typedef struct Dsp54VoiceDacSnapshot {
    uint16_t pc, st1, ifr, ifr_known, imr;
    uint16_t fe, aa, mode, desc;
} Dsp54VoiceDacSnapshot;

int dsp54_diag_voice_trace_edge_frame_admit(uint64_t host_cycle);
void dsp54_diag_voice_trace_edge_frame(
    const Dsp54VoiceFrameSnapshot *snapshot, uint64_t host_cycle,
    uint64_t rtc_mono, uint64_t dsp_steps, unsigned long long deadline,
    unsigned long long frame_seq);
int dsp54_diag_voice_trace_edge_dac_admit(uint64_t host_cycle);
void dsp54_diag_voice_trace_edge_dac(const Dsp54VoiceDacSnapshot *snapshot,
                                     uint64_t host_cycle,
                                     uint64_t rtc_mono,
                                     uint64_t dsp_steps,
                                     uint16_t value);

#endif
