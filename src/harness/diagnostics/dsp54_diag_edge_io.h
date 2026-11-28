#ifndef DSP54_DIAG_EDGE_IO_H
#define DSP54_DIAG_EDGE_IO_H

#include <stdint.h>

struct Dsp54;

#define DSP54_DIAG_EDGE_MAX_RANGES 8u

typedef struct Dsp54DiagEdgeRange {
    uint32_t lo;
    uint32_t hi;
} Dsp54DiagEdgeRange;

typedef struct Dsp54DiagEdgeGate {
    int valid;
    int has_after;
    int has_until;
    uint64_t after;
    uint64_t until;
} Dsp54DiagEdgeGate;

typedef struct Dsp54DiagEdgeConfig {
    int daramread_on;
    uint32_t daramread_lo, daramread_hi;
    int daramread_pc_filter;
    uint32_t daramread_pc_lo, daramread_pc_hi;
    uint64_t daramread_max;
    Dsp54DiagEdgeGate daramread_gate;

    int alignment_on;
    unsigned alignment_max;
    int alignment_has_after, alignment_has_until;
    uint64_t alignment_after, alignment_until;

    int daramtrace_on, daramtrace_raw, daramtrace_multi;
    Dsp54DiagEdgeRange daramtrace_ranges[DSP54_DIAG_EDGE_MAX_RANGES];
    unsigned daramtrace_range_count;
    uint64_t daramtrace_max;
    Dsp54DiagEdgeGate daramtrace_gate, p27source_gate;
    Dsp54DiagEdgeGate p29trace_gate;

    /* Physical producer-word observation requires an explicit inclusive
     * source-qS interval; absent/malformed bounds keep it disabled. */
    int cobba_producer_trace_on;
    Dsp54DiagEdgeGate cobba_producer_trace_gate;
    uint64_t cobba_producer_trace_max;

    int found2627_on;
    uint64_t found2627_max;

    int write_rxdiff, write_daramtrace, write_rf_window;
    int write_rf_mode2_prov, write_rf_xcch_prov;
    int write_unknown_profile_halt, write_195b;
    int first_op80_producer_on;

    int pa09_origin_lifecycle_trace_on;
    unsigned pa09_origin_lifecycle_trace_max;
} Dsp54DiagEdgeConfig;

typedef struct Dsp54DiagEdgeRfState {
    uint64_t master_qs, emitted_qs;
    uint64_t last_fcch_qs, fcch_reference_qs;
    uint64_t detector_local_qs, detector_air_qs;
    uint32_t frame, pos, bts_phase_qs;
    unsigned detector_synced, last_fcch_valid, fcch_reference_valid;
    unsigned bts_timeline, bts_locked, rx_enabled, sch_capture_armed;
    char burst;
} Dsp54DiagEdgeRfState;

typedef enum Dsp54DiagEdgeEventKind {
    DSP54_DIAG_EDGE_DARAMREAD,
    DSP54_DIAG_EDGE_ALIGNMENT,
    DSP54_DIAG_EDGE_DARAMTRACE_CAP,
    DSP54_DIAG_EDGE_DARAMTRACE_RAW,
    DSP54_DIAG_EDGE_DARAMTRACE_ROW,
    DSP54_DIAG_EDGE_FOUND2627_CAP,
    DSP54_DIAG_EDGE_FOUND2627_ROW,
    DSP54_DIAG_EDGE_PA09_ORIGIN_LIFECYCLE,
    DSP54_DIAG_EDGE_PA09_ACQUISITION,
    DSP54_DIAG_EDGE_COBBA_PRODUCER_WORD
} Dsp54DiagEdgeEventKind;

typedef struct Dsp54DiagEdgeEvent {
    Dsp54DiagEdgeEventKind kind;
    union {
        struct {
            uint32_t insn;
            uint64_t host, rtc;
            uint16_t pc, addr, value;
        } daramread;
        struct {
            uint64_t seq, host, dsp, rtc, local_qs, origin_qs;
            uint16_t p03_old, p03_new, p04, p29;
            uint32_t rx_origin_qs;
            const char *edge;
            unsigned before_valid, after_valid;
            Dsp54DiagEdgeRfState before, after;
        } alignment;
        struct {
            uint64_t max;
            unsigned ranges;
        } cap;
        struct {
            uint64_t n, host;
            uint32_t insn;
            uint16_t addr, old_value, new_value, pc, sp;
            uint16_t mode, desc, cell_195b;
            uint32_t frame, pos;
            char burst;
        } daramtrace;
        struct {
            uint64_t seq, host, source_qs;
            uint32_t insn, source_fn, source_pos, source_block;
            uint16_t pc, st0, st1, old_value, new_value;
            uint32_t acc_a;
            uint16_t d2476, d2546, d2547, p03, p04, p27;
            uint32_t frame, pos, bts_phase_qs;
            uint64_t master_qs, emitted_qs;
            unsigned rx_enabled, detector_synced, sch_armed;
            unsigned source_valid, source_index;
            char burst, source_burst, source_lane;
        } found2627;
        struct {
            uint64_t seq, origin_qs, acquisition_generation, last_source_qs;
            uint64_t owner_epoch, detector_generation;
            uint32_t last_block_generation, counter_epoch, stream_epoch;
            uint16_t arfcn;
            unsigned pending, valid, complete, invalid, words, live_edge;
            const char *reason;
        } pa09_origin_lifecycle;
        struct {
            uint64_t seq, origin_qs, first_qs, last_qs;
            uint64_t owner_epoch, detector_generation;
            uint32_t counter_epoch, stream_epoch, last_block_generation;
            uint32_t reject_mask, classifier_offset;
            uint16_t arfcn, count, confidence_q15, margin_q15;
            uint16_t fifo_before, fifo_after;
            uint8_t orientation, sample_phase;
            int32_t classifier_result;
            uint8_t replay_active;
            uint16_t replay_offset;
            const char *event;
        } pa09_acquisition;
        struct {
            uint64_t seq, source_qs;
            uint32_t block, capture_epoch, capture_index;
            uint32_t fifo_count, fifo_dropped;
            uint16_t word, arfcn;
            unsigned from_capture;
            char lane, burst;
        } cobba_producer_word;
    } data;
} Dsp54DiagEdgeEvent;

const Dsp54DiagEdgeConfig *dsp54_diag_edge_config(void);
void dsp54_diag_edge_daramtrace_write(struct Dsp54 *dsp, uint16_t addr,
                                      uint16_t old_value, uint16_t new_value,
                                      uint64_t host_cycle, uint16_t port3,
                                      uint16_t port4, uint16_t p27,
                                      int rx_enabled);
void dsp54_diag_edge_config_reset(void);
void dsp54_diag_edge_emit(const Dsp54DiagEdgeEvent *event);
int dsp54_diag_daramread_insn_admit(uint32_t insn);
int dsp54_diag_edge_p29trace_admit(uint64_t dsp_step);
/* Called with one complete producer value/provenance tuple before FIFO
 * enqueue. Admission is default-off, requires inclusive AFTER/UNTIL qS bounds,
 * and is capped before any formatting. */
void dsp54_diag_edge_cobba_producer_word(
    uint64_t source_qs, uint16_t word, char lane, char burst,
    uint16_t arfcn, uint32_t block, uint32_t capture_epoch,
    uint32_t capture_index, int from_capture, uint32_t fifo_count,
    uint32_t fifo_dropped);
int dsp54_diag_edge_first_op80_producer_enabled(void);
void dsp54_diag_edge_first_op80_producer_write(struct Dsp54 *dsp,
                                               uint16_t old_tail,
                                               uint16_t new_tail);

#endif
