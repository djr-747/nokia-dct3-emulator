#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "machine/dsp_boot_radio_internal.h"
#include "gsm/l1/gsm_pch.h"

void dsp_boot_rom6_schedule_ccch(DspBootRadio *radio, uint8_t bsic, uint8_t tsc)
{
    DspBootRom6Follow *follow = &radio->rom6_follow;
    DspBootRom6Serving *rssi = &follow->rssi;
    const unsigned phase = rssi->frame % ROM6_BCCH_MULTIFRAME;
    unsigned next = phase <= ROM6_BCCH_PHASE ? ROM6_BCCH_PHASE
        : ROM6_BCCH_MULTIFRAME + ROM6_BCCH_PHASE;
    for (unsigned i = 0; i < GSM_PCH_CCCH_BLOCKS; ++i) {
        const unsigned candidate = GSM_PCH_CCCH_BLOCK_STARTS[i];
        if (candidate >= phase && candidate < next) {
            next = candidate;
            break;
        }
    }
    const unsigned shift = next - phase;
    rssi->frame = (rssi->frame + shift) % GSM_FN_MODULUS;
    rssi->frame_rtc += shift * (uint64_t)FRAME_RTC;
    follow->bcch = (DspBootBcch){
        .frame = rssi->frame, .frame_rtc = rssi->frame_rtc, .bsic = bsic, .tsc = tsc,
        .logical = next % ROM6_BCCH_MULTIFRAME == ROM6_BCCH_PHASE ? 0x50 : 0x60,
    };
    dsp_boot_rom6_schedule_serving(radio);
}

/* TS 45.002 basic CBCH on SDCCH/8 subchannel 2. Only the first four
 * multiframes of the eight-multiframe cycle carry the basic channel.
 * Derive the receive times from the handset clock, independently of
 * the transmitter. A PCH block always wins if its four bursts overlap. */
static unsigned next_cbch(uint32_t frame)
{
    const unsigned mf = ROM6_BCCH_MULTIFRAME;
    const unsigned current = frame % (8u * mf);
    const unsigned block = (current + mf - 1u - 8u) / mf;
    return (block < 4u ? block : 8u) * mf + 8u - current;
}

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
    unsigned shift = (phase + ROM6_IDLE_PAGING_PERIOD - current) % ROM6_IDLE_PAGING_PERIOD;
    uint8_t logical = 0x60u;
    if (radio->rom6_cbch_arfcn && radio->rom6_cbch_arfcn == radio->rom6_hunt.channel) {
        const unsigned cbch = next_cbch(rssi->frame);
        if (cbch + GSM_UL_LANES <= shift) {
            shift = cbch;
            logical = ROM6_CBCH_LOGICAL;
        }
    }
    rssi->frame = (rssi->frame + shift) % GSM_FN_MODULUS;
    rssi->frame_rtc += shift * (uint64_t)FRAME_RTC;
    follow->bcch = (DspBootBcch){
        .frame = rssi->frame, .frame_rtc = rssi->frame_rtc,
        .bsic = follow->bcch.bsic, .tsc = follow->bcch.tsc, .logical = logical,
    };
    dsp_boot_rom6_schedule_serving(radio);
}
#endif
