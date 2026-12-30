#include "machine/dsp_boot_radio.h"

#if DCT3_HAS_C54X
#include "machine/dsp_boot_radio_internal.h"
#include <stdlib.h>
#include <string.h>

typedef struct Rom6SweepRank {
    int32_t level;
    uint16_t channel;
} Rom6SweepRank;

static int rom6_sweep_compare_rank(const void *left, const void *right)
{
    const Rom6SweepRank *a = left;
    const Rom6SweepRank *b = right;
    if (a->level != b->level)
        return a->level > b->level ? -1 : 1;
    return (int)a->channel - b->channel;
}

void dsp_boot_radio_rom6_sweep_page(DspBootRadio *radio, uint8_t operand, uint64_t now)
{
    DspBootRom6Sweep *sweep = &radio->rom6_sweep;
    if (dsp_boot_rom6_pcs_sweep(sweep->mode) || sweep->phase != ROM6_SWEEP_DONE ||
        !sweep->report_count ||
        (operand & 0x0fu) >= rom6_sweep_channel_count(sweep) / DSP_BOOT_SWEEP_REPORT_ENTRIES)
        return;

    /* The resident dispatcher answers short command 0x4b on the same frame
     * cadence as the initial sweep report. The MCU chooses each page. */
    const uint64_t close_tail = (ROM6_SWEEP_BLOCKS - 1u) * BLOCK_RTC + ROM6_SWEEP_CLOSE_TAIL;
    const bool serving_clock = rom6_sweep_uses_serving_clock(sweep->mode);
    const uint64_t first = serving_clock
        ? sweep->frame_rtc + close_tail + GSM_QS_PER_MCU_CYCLE + BLOCK_RTC +
          ROM6_MANUAL_REPORT_DELAY - (FRAME_RTC - ROM6_MANUAL_TO_LONG)
        : sweep->frame_rtc + close_tail + ROM6_SWEEP_COMPARE_OFFSET + ROM6_SWEEP_FIRST_REPORT_DELAY;
    const uint64_t due = now < first ? first : frame_after(first, now);
    sweep->phase = ROM6_SWEEP_REPORT;
    sweep->report_ready = 0;
    if (serving_clock)
        sweep->manual_deadline = due;
    else
        radio->rx_deadline = due;
}

bool dsp_boot_radio_rom6_sweep_report(const DspBootRadio *radio, uint16_t command,
                                     uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES])
{
    const DspBootRom6Sweep *sweep = &radio->rom6_sweep;
    if (!sweep->report_ready)
        return false;

    unsigned page = 0;
    unsigned mode = 0x30;
    switch (sweep->mode) {
    case BOOT_ROM6_SWEEP_GSM900: mode = 0x10; break;
    case BOOT_ROM6_SWEEP_PCS: mode = 0x40; break;
    case BOOT_ROM6_SWEEP_SERVING_GSM900:
    case BOOT_ROM6_SWEEP_SERVING_PCS:
    case BOOT_ROM6_SWEEP_SERVING:
    case BOOT_ROM6_SWEEP_MANUAL: mode = 0x80; break;
    }
    if (sweep->report_count) {
        page = (command >> 8) & 0x0fu;
        if ((uint8_t)command != DSP_BOOT_ROM6_SWEEP_PAGE_COMMAND ||
            page >= rom6_sweep_channel_count(sweep) / DSP_BOOT_SWEEP_REPORT_ENTRIES)
            return false;
        mode = (command >> 8) & 0xf0u;
        if (mode == 0x30 || mode == 0x50)
            mode = 0x80;
    }

    Rom6SweepRank ranking[DSP_BOOT_ROM6_SWEEP_CHANNELS];
    const unsigned count = rom6_sweep_channel_count(sweep);
    for (unsigned i = 0; i < count; ++i) {
        int32_t level = sweep->channel_level_sum[i];
        if (sweep->mode == BOOT_ROM6_SWEEP_GSM900) {
            const unsigned samples = ROM6_GSM900_SWEEP_FULL_PASSES +
                (i < ROM6_GSM900_SWEEP_FINAL_CHANNELS);
            level = level * (int32_t)rom6_sweep_pass_count(sweep) / (int32_t)samples;
        }
        ranking[i] = (Rom6SweepRank){ level, rom6_sweep_channel(sweep, i) };
    }
    qsort(ranking, count, sizeof ranking[0], rom6_sweep_compare_rank);

    report[0] = 0;
    report[1] = (uint8_t)(mode | page);
    const unsigned passes = rom6_sweep_pass_count(sweep);
    const unsigned start = page * DSP_BOOT_SWEEP_REPORT_ENTRIES;
    for (unsigned i = 0; i < DSP_BOOT_SWEEP_REPORT_ENTRIES; ++i) {
        const Rom6SweepRank *entry = &ranking[start + i];
        const uint16_t level = (uint16_t)floor_divide(entry->level / (int)passes, 8);
        const unsigned offset = 2 + i * 4;
        report[offset] = (uint8_t)(entry->channel >> 8);
        report[offset + 1] = (uint8_t)entry->channel;
        report[offset + 2] = (uint8_t)(level >> 8);
        report[offset + 3] = (uint8_t)level;
    }
    return true;
}

void dsp_boot_radio_rom6_sweep_report_posted(DspBootRadio *radio, unsigned page)
{
    DspBootRom6Sweep *sweep = &radio->rom6_sweep;
    sweep->report_ready = 0;
    sweep->report_count = (uint8_t)(page + 1u);
    sweep->phase = ROM6_SWEEP_DONE;
}

bool dsp_boot_radio_rom6_stop_exhausted_search(DspBootRadio *radio)
{
    if (radio->rom6_sweep.mode != BOOT_ROM6_SWEEP_GSM900 ||
        radio->rom6_sweep.phase != ROM6_SWEEP_DONE || radio->rom6_follow.started ||
        radio->rom6_hunt.report_pending || radio->open)
        return false;
    radio->rom6_sweep = (DspBootRom6Sweep){0};
    radio->rom6_hunt = (DspBootRom6Hunt){0};
    radio->rom6_window = ROM6_BOOT_WINDOW;
    radio->started = 0;
    radio->command = 0;
    radio->rx_deadline = UINT64_MAX;
    return true;
}

bool dsp_boot_radio_rom6_candidate_report(const DspBootRadio *radio, uint8_t report[10])
{
    const DspBootRom6Candidates *scan = &radio->rom6_candidates;
    if (scan->phase != ROM6_NEIGHBOUR_REPORT || scan->deadline)
        return false;
    const uint32_t fn = scan->frame;
    const uint16_t channel = scan->hunt.channel;
    const uint16_t offset = ROM6_CANDIDATE_OFFSET_BIAS;
    const uint8_t result[] = { 1, (uint8_t)(fn >> 16), (uint8_t)(fn >> 8), (uint8_t)fn,
        (uint8_t)(channel >> 8), (uint8_t)channel, (uint8_t)(offset >> 8), (uint8_t)offset, 0, 1 };
    memcpy(report, result, sizeof result);
    return true;
}

#ifdef DSP54_TEST_HOOKS
bool dsp_boot_rom6_serving_bands_contract_test(void)
{
    DspBootRadio radio = {0};
    radio.rom6_profile.high_base = DSP54_HAGAR_XD4;
    if (rom6_pcs_carrier(&radio, 586))
        return false;
    radio.rom6_profile.high_base = DSP54_HAGAR_PCS_BASE;
    if (rom6_pcs_carrier(&radio, 511) || !rom6_pcs_carrier(&radio, 512) ||
        !rom6_pcs_carrier(&radio, 810) || rom6_pcs_carrier(&radio, 811))
        return false;
    DspBootRom6Sweep *sweep = &radio.rom6_sweep;
    sweep->mode = BOOT_ROM6_SWEEP_SERVING_PCS;
    if (!rom6_sweep_uses_serving_clock(sweep->mode) || rom6_sweep_channel_count(sweep) != 299u ||
        rom6_sweep_channel(sweep, 0) != 512u || rom6_sweep_channel(sweep, 298) != 810u)
        return false;
    sweep->mode = BOOT_ROM6_SWEEP_SERVING_GSM900;
    if (!rom6_sweep_uses_serving_clock(sweep->mode) || rom6_sweep_channel_count(sweep) != 174u ||
        rom6_sweep_channel(sweep, 124) != 124u || rom6_sweep_channel(sweep, 125) != 975u ||
        rom6_sweep_channel(sweep, 173) != 1023u)
        return false;

    /* A 174-channel scan cannot supply a fifth 40-entry page. */
    sweep->phase = ROM6_SWEEP_DONE;
    sweep->report_count = 1;
    dsp_boot_radio_rom6_sweep_page(&radio, 4u, 1u);
    sweep->report_ready = 1;
    uint8_t report[DSP_BOOT_SWEEP_REPORT_BYTES];
    return sweep->phase == ROM6_SWEEP_DONE && !dsp_boot_radio_rom6_sweep_report(
        &radio, (4u << 8) | DSP_BOOT_ROM6_SWEEP_PAGE_COMMAND, report);
}
#endif

#endif
