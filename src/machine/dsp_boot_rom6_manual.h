#ifndef DCT3_DSP_BOOT_ROM6_MANUAL_H
#define DCT3_DSP_BOOT_ROM6_MANUAL_H

#include "gsm/l1/gsm_pch.h"
#include "gsm/radio/clocks.h"
#include "machine/dsp_boot_radio.h"

static inline unsigned dsp_boot_rom6_manual_first_lane(uint32_t frame)
{
    const unsigned phase = frame % 51u;
    if (phase >= 2 && phase <= 5)
        return phase - 2u;
    for (unsigned i = 0; i < GSM_PCH_CCCH_BLOCKS; ++i) {
        const unsigned start = GSM_PCH_CCCH_BLOCK_STARTS[i];
        if (phase >= start && phase < start + 4u)
            return phase - start;
    }
    return 4;
}

static inline bool dsp_boot_rom6_manual_valid(const DspBootRadio *radio)
{
    const DspBootRom6Follow *follow = &radio->rom6_follow;
    return follow->manual_serving <= 1 && follow->manual_first_lane <= 4 &&
           follow->manual_report_frame < GSM_FN_MODULUS &&
           radio->rom6_candidates.completion_pending <= 1;
}

static inline void dsp_boot_rom6_end_candidates(DspBootRom6Candidates *scan)
{
    scan->deadline = 0;
    scan->completion_pending = scan->cursor != 0;
}

/* The resident clock omits two setup frames per candidate. Its short
 * serving receive starts at phase 15, fourteen frame counts after the
 * hunt's saved frame. The first normal burst follows the gate edge. */
static inline bool dsp_boot_rom6_manual_serving(DspBootRadio *radio, uint64_t candidate_rtc)
{
    enum { PERIOD = 102, PHASE = 15, GATE_DELTA = 14, BURST_DELTA = 17 };
    const DspBootRom6Candidates *scan = &radio->rom6_candidates;
    if ((scan->frame + GATE_DELTA) % PERIOD != PHASE)
        return false;

    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootRom6Serving *rssi = &follow->rssi;
    rssi->frame = (scan->frame + GATE_DELTA + 1u + 2u * scan->attempts) % GSM_FN_MODULUS;
    rssi->frame_rtc = candidate_rtc + BURST_DELTA * (uint64_t)GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE;
    follow->manual_serving = 1;
    follow->manual_first_lane = (uint8_t)dsp_boot_rom6_manual_first_lane(rssi->frame);
    follow->manual_report_frame = (scan->frame + GATE_DELTA + 4u) % GSM_FN_MODULUS;
    follow->bcch = (DspBootBcch){
        .frame = rssi->frame, .frame_rtc = rssi->frame_rtc,
        .bsic = follow->bcch.bsic, .tsc = follow->bcch.tsc, .logical = 0x60u,
    };
    return true;
}

#endif
