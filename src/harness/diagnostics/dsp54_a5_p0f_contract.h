#ifndef DSP54_A5_P0F_CONTRACT_H
#define DSP54_A5_P0F_CONTRACT_H

#include <stdint.h>
#include <stdio.h>

#define DSP54_A5_P0F_CONTRACT_DEFAULT_WORD 0x0ED8u
#define DSP54_A5_P0F_CONTRACT_PROFILE_WORD 0x3A98u
#define DSP54_A5_P0F_CONTRACT_DEFAULT_MAX_EVENTS 48u
#define DSP54_A5_P0F_CONTRACT_MAX_EVENTS 256u
#define DSP54_A5_P0F_CONTRACT_DEFAULT_EXPIRY_MAX_EVENTS 256u

typedef struct Dsp54A5P0fObserver {
    uint16_t target_word;
    unsigned write_event_limit;
    unsigned write_event_count;
    unsigned expiry_event_limit;
    unsigned expiry_event_count;
    uint64_t target_expiry_count;
    uint64_t unclassified_expiry_count;
    uint64_t p04_3a98_count;
    uint64_t all_gates_count;
    uint64_t dropped_qualifying_rows;
    uint64_t dsp_step_min;
    uint64_t dsp_step_max;
    uint64_t mono_cycles_min;
    uint64_t mono_cycles_max;
    uint8_t enabled;
    uint8_t expiry_p04_3a98_only;
    uint8_t sample_clock_bounds_valid;
} Dsp54A5P0fObserver;

typedef struct Dsp54A5P0fWriteEvent {
    uintptr_t machine_token;
    uint64_t dsp_step;
    uint16_t port;
    uint16_t old_word;
    uint16_t new_word;
    uint16_t active_word_before;
    uint16_t active_word_after;
    uint64_t deadline_before;
    uint64_t deadline_after;
    uint64_t generation_before;
    uint64_t generation_after;
    uint16_t writer_pc;
    uint8_t protocol;
    uint8_t board_topology;
    uint8_t writer_pc_available;
} Dsp54A5P0fWriteEvent;

/* Copied host-side gate inputs at the deferred P0F handoff check. Deadlines
 * use mono_cycles, the same clock as the P0F compare; DSP steps are separate. */
typedef struct Dsp54A5P0fHandoffGates {
    uint64_t rf_deadline_mono_cycles;
    uint32_t rf_block_generation;
    uint16_t p03_latch;
    uint16_t p04_word;
    uint16_t active_p0f_word;
    uint8_t rx_block_clock_enabled;
    uint8_t rx_stream_enabled;
    uint8_t active_phasebank;
    uint8_t p29_pending;
    uint8_t full_handoff_conjunction_match;
    uint8_t valid;
} Dsp54A5P0fHandoffGates;

typedef struct Dsp54A5P0fExpiryEvent {
    uintptr_t machine_token;
    uint64_t mono_cycles;
    uint64_t dsp_step;
    uint16_t port;
    uint16_t active_word_before;
    uint16_t active_word_after;
    uint64_t deadline_before;
    uint64_t deadline_after;
    uint64_t generation_before;
    uint64_t generation_after;
    uint8_t protocol;
    uint8_t board_topology;
    const char *action;
    Dsp54A5P0fHandoffGates handoff_gates;
} Dsp54A5P0fExpiryEvent;

/* This stack-local token carries expiry samples across the existing handler;
 * it is diagnostic-only and never stored in machine or snapshot state. */
typedef struct Dsp54A5P0fExpiryToken {
    Dsp54A5P0fExpiryEvent event;
    uint8_t presch_held;
} Dsp54A5P0fExpiryToken;

/* The observer retains only opt-in configuration and its bounded quota. Event
 * inputs are immutable scalar samples and are never correlated in-process. */
void dsp54_a5_p0f_observer_configure(Dsp54A5P0fObserver *observer,
                                    int enabled, uint16_t target_word,
                                    unsigned max_write_events,
                                    unsigned max_expiry_events,
                                    int expiry_p04_3a98_only);
void dsp54_a5_p0f_observer_capture_begin(Dsp54A5P0fObserver *observer);
void dsp54_a5_p0f_observer_write(Dsp54A5P0fObserver *observer, FILE *out,
                                 const Dsp54A5P0fWriteEvent *event);
void dsp54_a5_p0f_observer_expiry(Dsp54A5P0fObserver *observer, FILE *out,
                                  const Dsp54A5P0fExpiryEvent *event);
void dsp54_a5_p0f_observer_capture_summary(
    const Dsp54A5P0fObserver *observer, FILE *out, int capture_complete);

/* Production facade: parses DSP54_A5_P0F_CONTRACT (default off),
 * DSP54_A5_P0F_CONTRACT_VALUE (default 0x0ED8), the bounded write quota
 * DSP54_A5_P0F_CONTRACT_MAX (default 48), and independent expiry quota
 * DSP54_A5_P0F_CONTRACT_EXPIRY_MAX (default 256) on first use. The optional
 * DSP54_A5_P0F_CONTRACT_EXPIRY_P04_3A98_ONLY selector requires P04=3A98
 * before consuming an expiry row quota. Set VALUE=0x3A98 to target 3A98. */
void dsp54_a5_p0f_contract_port_write(const Dsp54A5P0fWriteEvent *event);
/* Called once per boot_trace run. It resets only selected expiry capture
 * counters and quota; existing write-event quota behavior is preserved. */
void dsp54_a5_p0f_contract_capture_begin(void);
/* Emits selected-mode aggregates. `capture_complete` is supplied by the
 * harness only after it knows whether the normal step budget was exhausted. */
void dsp54_a5_p0f_contract_capture_summary(int capture_complete);
Dsp54A5P0fExpiryToken dsp54_a5_p0f_contract_expiry_begin(
    uintptr_t machine_token, uint64_t mono_cycles,
    uint16_t active_word_before,
    uint64_t deadline_before, uint64_t generation_before,
    uint8_t protocol, uint8_t board_topology);
void dsp54_a5_p0f_contract_expiry_set_handoff_gates(
    Dsp54A5P0fExpiryToken *token,
    const Dsp54A5P0fHandoffGates *gates);
void dsp54_a5_p0f_contract_expiry_mark_presch(
    Dsp54A5P0fExpiryToken *token);
void dsp54_a5_p0f_contract_expiry_complete(
    Dsp54A5P0fExpiryToken *token, uint64_t dsp_step,
    uint16_t active_word_after, uint64_t deadline_after,
    uint64_t generation_after, int hold_serving3800,
    int hold_terminal_service);
void dsp54_a5_p0f_contract_slottimer_log(uint64_t fires,
                                         uint64_t dsp_step,
                                         uint64_t rtc_mono);

#endif /* DSP54_A5_P0F_CONTRACT_H */
