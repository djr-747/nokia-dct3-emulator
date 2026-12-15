#ifndef DCT3_DSP_BOOT_ROM4_FCCH_H
#define DCT3_DSP_BOOT_ROM4_FCCH_H

#include <stdbool.h>
#include <stdint.h>

enum {
    DSP_BOOT_ROM4_FCCH_FILTERED_WORDS = 16,
    DSP_BOOT_FCCH_METRIC_BLOCKS = 17,
    DSP_BOOT_ROM4_FCCH_RX_BLOCKS = 36
};

typedef struct DspBootRom4FcchBlock {
    uint32_t power;
    int16_t i;
    int16_t q;
} DspBootRom4FcchBlock;

typedef struct DspBootRom4CandidateEstimator {
    DspBootRom4FcchBlock input[DSP_BOOT_ROM4_FCCH_RX_BLOCKS];
    DspBootRom4FcchBlock previous;
    uint32_t lag[DSP_BOOT_FCCH_METRIC_BLOCKS][2];
    uint32_t sum[2];
    uint32_t power;
    uint16_t block_index;
    uint16_t score;
    uint16_t peak_index;
    uint16_t peak_score;
    uint16_t above_threshold;
    uint8_t read;
    uint8_t write;
    uint8_t power_old;
    uint8_t lag_head;
    uint8_t primed;
    uint8_t quiet_remaining;
    uint8_t saw_signal;
} DspBootRom4CandidateEstimator;

DspBootRom4FcchBlock dsp_boot_rom4_fcch_measure(
    const int16_t filtered[DSP_BOOT_ROM4_FCCH_FILTERED_WORDS], int16_t dc_i, int16_t dc_q);
void dsp_boot_rom4_fcch_lag(DspBootRom4FcchBlock block, DspBootRom4FcchBlock previous,
                            uint32_t term[2]);
uint16_t dsp_boot_rom4_fcch_score(uint32_t real, uint32_t imaginary, uint32_t power);
void dsp_boot_rom4_candidate_push(DspBootRom4CandidateEstimator *estimator,
                                  DspBootRom4FcchBlock block);
/* A successful read advances the receiver-ring cursor. The first reads
 * prime the lag products and do not advance the scored block index. */
bool dsp_boot_rom4_candidate_consume(DspBootRom4CandidateEstimator *estimator);

#endif
