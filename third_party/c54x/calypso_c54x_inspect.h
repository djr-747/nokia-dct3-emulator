/* C54x diagnostic projections and test-only core access.
 * Runtime users include calypso_c54x.h; inspection consumers opt in here.
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef CALYPSO_C54X_INSPECT_H
#define CALYPSO_C54X_INSPECT_H

#include "calypso_c54x.h"

enum {
    /* Timing descriptor is a lower-bound classification, not a live clock.
     * Flags name the remaining work before a descriptor can drive pacing. */
    C54X_TIMING_ADDRESS_VARIANT = 1u << 0,
    C54X_TIMING_WAIT_UNKNOWN = 1u << 1,
    C54X_TIMING_BRANCH_VARIANT = 1u << 2,
    C54X_TIMING_REPEAT_VARIANT = 1u << 3,
    C54X_TIMING_UNRESOLVED = 1u << 4,
};

typedef struct {
    const char *class_name;
    unsigned min_cycles;
    unsigned program_words;
    unsigned flags;
} C54xTimingInfo;

/* Side-effect-free projection of a Smem operand for diagnostic provenance.
 * Long-immediate forms are reported as unknown unless ext_valid is set. */
enum {
    C54X_PROV_MODE_DIRECT_DP = 0,
    C54X_PROV_MODE_DIRECT_SP,
    C54X_PROV_MODE_INDIRECT,
    C54X_PROV_MODE_LONG,
    C54X_PROV_MODE_UNKNOWN
};
enum {
    C54X_PROV_REGION_UNKNOWN = 0,
    C54X_PROV_REGION_DARAM,
    C54X_PROV_REGION_MMR,
    C54X_PROV_REGION_EXTERNAL
};
typedef struct {
    unsigned mode;
    unsigned region;
    unsigned ea_known;
    unsigned mutation_required;
    unsigned ar_index;
    unsigned modifier;
    uint16_t ea;
} C54xProvenance;
#ifdef DSP54_TEST_HOOKS
int c54x_test_provenance(uint16_t op, uint16_t ext, int ext_valid,
                         uint16_t dp, uint16_t st1, const uint16_t ar[8],
                         uint16_t bk, uint16_t sp, C54xProvenance *out);

/* Test-only cycle-ledger seam.  Returns the diagnostic label and reports the
 * admitted lower bound plus the safe-min1 wait/address ambiguity bit. */
const char *c54x_test_cycle_label(uint16_t op, unsigned *min_cycles,
                                  unsigned *safe_ambiguity);
/* Pure test-only projection of the lower-bound classifier.  It has no
 * C54xState, timer, RF, or execution-budget side effects. */
int c54x_test_timing_info(uint16_t op, C54xTimingInfo *out);
/* Test-only boundary helper: execute one ordinary core data-store path so
 * the registered observer can be verified without a PC/opcode production
 * hook.  Never enabled in emulator builds. */
void c54x_test_data_store(C54xState *s, uint16_t addr, uint16_t val);
uint16_t c54x_test_data_load(C54xState *s, uint16_t addr);
#endif

#endif /* CALYPSO_C54X_INSPECT_H */
