/* dsp54_bridge_txlanes: P39 partial-transaction state machine and the
 * narrow test API for the TX-lane seam (dsp54 refactor Unit 4).
 *
 * Extracted verbatim from mad2_dsp_c54x.c: the common p3C/p39 block-code
 * contract (12 p39 writes carry 23 L2 bytes + pad; 0x4185 reads three words
 * back) plus the unit-transaction entry points used by the focused transport
 * test. The lane collector itself remains in cobba.c. Production retains the
 * address-level low-DARAM lane seam as the explicit unresolved-visibility
 * exception: no MAD2 documentation or hardware evidence proves that it is
 * inaccessible to the TX peripheral/HPI path. */
#ifndef DSP54_BRIDGE_TXLANES_H
#define DSP54_BRIDGE_TXLANES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    COBBA_P39_FIRE_NONE = 0,
    COBBA_P39_FIRE_BAD = 1, /* Internal tag. PA38 reports zero. */
    COBBA_P39_FIRE_CLEAN = 0x20,
    COBBA_P39_FIRE_CORRECTABLE = 0x40,
    COBBA_P39_FIRE_STATUS_MASK = 0x60,
};

typedef struct {
    uint16_t words[14];
    uint16_t readback[15];
    /* The FIRE fields occupy previously zeroed bridge snapshot padding. */
    uint16_t fire_error_mask;
    uint64_t cipher_read_cycle;
    unsigned write_count;
    unsigned read_index;
    uint8_t phase;
    uint8_t result_words;
    uint8_t fire_error_position;
    uint8_t fire_result;
    void (*block_commit_cb)(void *opaque);
    void *block_commit_opaque;
} CobbaP39State;

void cobba_p39_reset_state(CobbaP39State *state);
void cobba_p39_control_core(CobbaP39State *state, uint16_t val, int log);
void cobba_p39_write_core(CobbaP39State *state, uint16_t val);
int cobba_p39_read_core(CobbaP39State *state, uint16_t *value);
void cobba_p39_block_commit(void *opaque);

/* Assigned-channel capture-setup lifecycle predicates shared by the bridge
 * and the focused transport test. */
int rf_capture_setup32_resolve(void);
int rf_capture_setup32_trace_enabled(void);

int mad2_dsp_c54x_p39_unit_transaction(const uint16_t *words, unsigned count,
                                       uint16_t readback[3], uint8_t parity[5],
                                       int reset_before_read);
int mad2_dsp_c54x_p39_unit_transaction_with_cb(
    const uint16_t *words, unsigned count, uint16_t readback[3],
    uint8_t parity[5], int reset_before_read,
    void (*block_commit_cb)(void *opaque), void *block_commit_opaque);

#ifdef __cplusplus
}
#endif

#endif /* DSP54_BRIDGE_TXLANES_H */
