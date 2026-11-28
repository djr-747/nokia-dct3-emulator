/* Native DSP coded-xCCH output producer.
 *
 * The producer validates one finite descending DARAM transaction, decodes its
 * 456 coded bits plus 24 zero pad bits, and returns four 114-bit lanes.  It has
 * no image, model, version, environment, or mutation policy.
 */
#ifndef DSP54_CODED_XCCH_TX_H
#define DSP54_CODED_XCCH_TX_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DSP54_CODED_XCCH_TX_WORDS       30u
#define DSP54_CODED_XCCH_TX_CODED_BITS 456u
#define DSP54_CODED_XCCH_TX_PAD_BITS    24u
#define DSP54_CODED_XCCH_TX_LANES        4u
#define DSP54_CODED_XCCH_TX_LANE_BITS  114u
#define DSP54_CODED_XCCH_TX_FIRST_ADDR 0x0456u
#define DSP54_CODED_XCCH_TX_LAST_ADDR  0x0439u

typedef enum Dsp54CodedXcchTxStatus {
    DSP54_CODED_XCCH_TX_OFF = 0,
    DSP54_CODED_XCCH_TX_WAITING,
    DSP54_CODED_XCCH_TX_STARTED,
    DSP54_CODED_XCCH_TX_WORD,
    DSP54_CODED_XCCH_TX_READY,
    DSP54_CODED_XCCH_TX_CONSUMED,
    DSP54_CODED_XCCH_TX_REJECTED,
    DSP54_CODED_XCCH_TX_INVALID,
} Dsp54CodedXcchTxStatus;

/* Immutable host/local cursor captured at the first accepted DARAM word.
 * This is producer-owned provenance; it is deliberately independent of the
 * ordinary radio P39 collector stamp. */
typedef struct Dsp54CodedXcchTxStamp {
    uint64_t host_cycle;
    uint64_t local_qs;
    uint32_t local_frame;
    uint32_t local_pos;
    uint32_t air_origin_qs;
    uint8_t air_origin_valid;
    uint8_t valid;
} Dsp54CodedXcchTxStamp;

typedef struct Dsp54CodedXcchTxState {
    uint16_t words[DSP54_CODED_XCCH_TX_WORDS];
    uint32_t generation;
    uint16_t next_address;
    uint8_t word_count;
    uint8_t enabled;
    uint8_t collecting;
    uint8_t ready;
    uint8_t rejected;
    Dsp54CodedXcchTxStamp stamp;
} Dsp54CodedXcchTxState;

void dsp54_coded_xcch_tx_enable(Dsp54CodedXcchTxState *state);
Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_peek_lanes(
    const Dsp54CodedXcchTxState *state,
    uint8_t lanes[DSP54_CODED_XCCH_TX_LANES]
                 [DSP54_CODED_XCCH_TX_LANE_BITS],
    uint32_t *generation);
Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_commit_lanes(
    Dsp54CodedXcchTxState *state);
Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_data_write(
    Dsp54CodedXcchTxState *state, uint16_t address, uint16_t value);
Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_data_write_stamped(
    Dsp54CodedXcchTxState *state, uint16_t address, uint16_t value,
    const Dsp54CodedXcchTxStamp *stamp);
Dsp54CodedXcchTxStatus dsp54_coded_xcch_tx_take_lanes(
    Dsp54CodedXcchTxState *state,
    uint8_t lanes[DSP54_CODED_XCCH_TX_LANES]
                 [DSP54_CODED_XCCH_TX_LANE_BITS],
    uint32_t *generation);
void dsp54_coded_xcch_tx_reset(Dsp54CodedXcchTxState *state);
void dsp54_coded_xcch_tx_cancel_pending(Dsp54CodedXcchTxState *state);

#ifdef __cplusplus
}
#endif

#endif /* DSP54_CODED_XCCH_TX_H */
