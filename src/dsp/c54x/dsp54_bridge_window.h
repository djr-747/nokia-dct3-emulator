#ifndef DSP54_BRIDGE_WINDOW_H
#define DSP54_BRIDGE_WINDOW_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    unsigned reads, fifo_reads, empty_enabled, disabled_reads;
} RfWindowReads;

/* Track P03 admission, P27 reads and peripheral production separately.
 * A disabled read is not an underrun in a mode-2 capture. */
typedef struct {
    bool active, mode2_active;
    unsigned id;
    RfWindowReads all, mode2, valid;
    unsigned blocks, clock_events, words;
    unsigned mode2_blocks, mode2_clock_events, mode2_words;
    unsigned mode2_valid_blocks, mode2_valid_words;
    unsigned entry_fifo, mode2_entry_fifo, exit_fifo, mode2_exit_fifo;
    uint32_t entry_under, mode2_entry_under, exit_under, mode2_exit_under;
    uint32_t entry_drop, mode2_entry_drop, exit_drop, mode2_exit_drop;
} RfWindowLedger;

/* Live observer state. Cleared on device reset, omitted from snapshots.
 * The descriptor and counter come only from the DSP's own write stream. */
typedef struct {
    uint16_t mode, desc, count, b1;
    bool mode_seen, desc_seen, count_seen, armed;
    RfWindowLedger ledger;
} Dsp54WindowObservation;

#endif
