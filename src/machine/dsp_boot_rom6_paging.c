#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "machine/dsp_boot_radio_internal.h"
#include "gsm/l1/gsm_pch.h"

void dsp_boot_rom6_schedule_idle_page(DspBootRadio *radio)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootRom6Serving *rssi = &follow->rssi;
    follow->manual_serving = 0;
    if (radio->rom6_candidates.phase != ROM6_NEIGHBOUR_IDLE) {
        rssi->frame_rtc = 0;
        follow->bcch.pending = 0;
        dsp_boot_rom6_schedule_serving(radio);
        return;
    }
    const unsigned phase = GSM_PCH_CCCH_BLOCK_STARTS[radio->paging_block] +
                           radio->paging_phase * ROM6_BCCH_MULTIFRAME;
    const unsigned current = rssi->frame % ROM6_IDLE_PAGING_PERIOD;
    const unsigned shift = (phase + ROM6_IDLE_PAGING_PERIOD - current) % ROM6_IDLE_PAGING_PERIOD;
    rssi->frame = (rssi->frame + shift) % GSM_FN_MODULUS;
    rssi->frame_rtc += shift * (uint64_t)FRAME_RTC;
    follow->bcch = (DspBootBcch){
        .frame = rssi->frame, .frame_rtc = rssi->frame_rtc,
        .bsic = follow->bcch.bsic, .tsc = follow->bcch.tsc, .logical = 0x60u,
    };
    dsp_boot_rom6_schedule_serving(radio);
}
#endif
