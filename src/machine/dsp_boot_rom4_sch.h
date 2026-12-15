#ifndef DCT3_DSP_BOOT_ROM4_SCH_H
#define DCT3_DSP_BOOT_ROM4_SCH_H

#include "gsm/l1/gsm_ul.h"

#include <stdbool.h>
#include <stdint.h>

enum {
    DSP_BOOT_ROM4_SCH_TIMING_WORDS = 788,
    DSP_BOOT_ROM4_NEIGHBOUR_WORDS = 960,
    DSP_BOOT_ROM4_SCH_MATCHED_SYMBOLS = 142,
    DSP_BOOT_ROM4_SCH_CHANNEL_TERMS = 8,
};

/* Pass one trailing I/Q pair for the end of the filter window. */
void dsp_boot_rom4_derotate(const int16_t *filtered, int16_t dc_i, int16_t dc_q,
                            unsigned start, unsigned pairs, int16_t *iq);

typedef struct DspBootRom4SchTiming {
    int16_t correction;
    uint8_t alignment;
    bool measured;
} DspBootRom4SchTiming;

/* Interleaved PA27 words from the beginning of the receive window.
 * DC offsets are those in effect for the serving receiver. */
DspBootRom4SchTiming dsp_boot_rom4_sch_timing(
    const int16_t samples[DSP_BOOT_ROM4_SCH_TIMING_WORDS], int16_t dc_i, int16_t dc_q);

/* Run the ROM4 max-log equalizer continuously across the given symbols. */
void dsp_boot_rom4_equalize_symbols(const int16_t *filtered, unsigned count,
                                   const int16_t channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS],
                                   int16_t *soft);

/* Produce the two 39-word SCH data fields from matched-filter outputs
 * and the eight normalized channel terms used by the ROM4 equalizer. */
void dsp_boot_rom4_sch_equalize(
    const int16_t filtered[DSP_BOOT_ROM4_SCH_MATCHED_SYMBOLS],
    const int16_t channel[DSP_BOOT_ROM4_SCH_CHANNEL_TERMS], int16_t *coded);

typedef struct DspBootRom4SchDemod {
    DspBootRom4SchTiming timing;
    int16_t coded[GSM_SCH_CODED_BITS];
    bool equalized;
} DspBootRom4SchDemod;

DspBootRom4SchDemod dsp_boot_rom4_sch_demodulate(
    const int16_t samples[DSP_BOOT_ROM4_NEIGHBOUR_WORDS], int16_t dc_i, int16_t dc_q);

typedef enum DspBootRom4SchPhase {
    ROM4_NEIGHBOUR_SCH_IDLE,
    ROM4_NEIGHBOUR_SCH_OPEN,
    ROM4_NEIGHBOUR_SCH_RECEIVE,
    ROM4_NEIGHBOUR_SCH_CLOSE,
    ROM4_NEIGHBOUR_SCH_FINISH,
    ROM4_NEIGHBOUR_SCH_REPORT,
} DspBootRom4SchPhase;

typedef struct DspBootRom4NeighbourSch {
    uint64_t deadline;
    uint64_t frame_rtc;
    uint32_t frame;
    uint16_t arfcn;
    uint16_t timing;
    uint16_t saved_timing;
    uint16_t count;
    int16_t samples[DSP_BOOT_ROM4_NEIGHBOUR_WORDS];
    DspBootRom4SchTiming result;
    uint8_t phase;
    uint8_t incomplete;
    uint8_t remaining;
    uint8_t valid;
    uint8_t mdi_data[4];
} DspBootRom4NeighbourSch;

struct DspBootRadio;
struct DspBootRadioAction;
struct DspBootRom4NeighbourRequest;
bool dsp_boot_rom4_neighbour_sch_start(struct DspBootRadio *radio, uint64_t rtc,
                                      const struct DspBootRom4NeighbourRequest *request);
struct DspBootRadioAction dsp_boot_rom4_neighbour_sch_advance(struct DspBootRadio *radio,
                                                              uint64_t rtc);
void dsp_boot_rom4_neighbour_sch_samples(struct DspBootRadio *radio, const uint16_t *samples);
bool dsp_boot_rom4_neighbour_sch_valid(const struct DspBootRadio *radio, unsigned version);
bool dsp_boot_rom4_neighbour_sch_report(const struct DspBootRadio *radio, uint8_t report[14]);
void dsp_boot_rom4_neighbour_sch_posted(struct DspBootRadio *radio);

#endif
