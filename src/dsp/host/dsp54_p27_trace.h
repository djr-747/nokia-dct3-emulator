/* A diagnostic run of contiguous P27 writes, separate from the 15-word
 * transmit buffer. No observation is a peripheral input. */
#ifndef DSP54_P27_TRACE_H
#define DSP54_P27_TRACE_H

#include <stdint.h>

#define DSP54_P27_TRACE_WORDS 64u
typedef struct {
    int active;
    unsigned words;
    unsigned stored;
    uint16_t values[DSP54_P27_TRACE_WORDS];
    uint32_t hash;
    uint16_t first_pc, last_pc;
    uint16_t first_mode, last_mode;
    uint16_t first_desc, last_desc;
    uint64_t first_host, last_host;
    uint64_t first_rtc, last_rtc;
    uint64_t first_dsp, last_dsp;
    uint32_t first_fn, last_fn;
    uint32_t first_pos, last_pos;
    uint16_t producer_ar2;
    uint16_t producer_words[12];
    unsigned producer_count;
    uint32_t producer_hash;
    uint16_t diag_rach_w1838;
    uint16_t diag_rach_ra;
    uint16_t diag_rach_delta;
    uint16_t diag_rach_base;
} Dsp54P27Write;

typedef struct {
    Dsp54P27Write transfer;
    uint16_t start_stage, req_valid;
} Dsp54P27Trace;

void dsp54_trace_p27_transfer(const Dsp54P27Trace *trace, unsigned sequence);

/* P27 readout history belongs to the observing handset. */
typedef struct {
    uint32_t capture_epoch, fcch_frame;
    unsigned captures, producers, fcch_starts;
} Dsp54P27History;

typedef struct {
    uint64_t host, dsp;
    uint16_t mode, descriptor, word32, word56, word88, fcch, sync;
    uint32_t frame, epoch;
    int burst32, burst56;
} Dsp54P27Capture;

typedef struct {
    uint64_t host, rtc, dsp, compare_generation, deadline, master_qs, source_qs;
    uint16_t pc, b1, mode, descriptor;
    uint32_t frame, pos, count, source_frame, source_pos, source_block;
    int valid;
    char burst, source_burst, source_lane;
} Dsp54P27Producer;

void dsp54_trace_p27_capture(Dsp54P27History *history, const Dsp54P27Capture *record);
void dsp54_trace_p27_producer(const Dsp54P27Producer *record, unsigned sequence);
void dsp54_trace_fcch_start(uint32_t frame, uint16_t block, uint16_t mode,
                            uint16_t pc, uint32_t time);

#endif
