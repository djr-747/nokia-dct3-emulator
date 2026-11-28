// GSM regular RACH bit codec (TS 05.02/05.03) — pure functions.
//
// This module deliberately stops at unpacked burst bits.  RF modulation,
// timing, and BTS scheduling belong to the consumer; keeping the codec pure
// makes its wire contract independently testable.
#ifndef MAD2_GSM_RACH_H
#define MAD2_GSM_RACH_H

#include <stdint.h>

#define GSM_RACH_BURST_BITS       148u
#define GSM_RACH_EXT_TAIL_BITS      8u
#define GSM_RACH_SYNC_BITS         41u
#define GSM_RACH_DATA_BITS          8u
#define GSM_RACH_CRC_BITS           6u
#define GSM_RACH_CONV_TAIL_BITS     4u
#define GSM_RACH_CODE_INPUT_BITS   (GSM_RACH_DATA_BITS + GSM_RACH_CRC_BITS + GSM_RACH_CONV_TAIL_BITS)
#define GSM_RACH_CODE_BITS         36u
#define GSM_RACH_TAIL_BITS          3u

#define GSM_RACH_SYNC_OFFSET       GSM_RACH_EXT_TAIL_BITS
#define GSM_RACH_CODE_OFFSET       (GSM_RACH_SYNC_OFFSET + GSM_RACH_SYNC_BITS)
#define GSM_RACH_TAIL_OFFSET       (GSM_RACH_CODE_OFFSET + GSM_RACH_CODE_BITS)
#define GSM_RACH_ACTIVE_BITS       (GSM_RACH_TAIL_OFFSET + GSM_RACH_TAIL_BITS)

/* osmo-bts' soft correlator accepts a score of at least one third of the
 * maximum.  For hard bits this is 28/41 matches, or at most 13 mismatches. */
#define GSM_RACH_SYNC_MIN_MATCHES  28u
#define GSM_RACH_SYNC_MAX_ERRORS   (GSM_RACH_SYNC_BITS - GSM_RACH_SYNC_MIN_MATCHES)

enum gsm_rach_decode_result {
    GSM_RACH_DECODE_OK = 0,
    GSM_RACH_DECODE_BAD_ARGUMENT = -1,
    GSM_RACH_DECODE_BAD_SYNC = -2,
    GSM_RACH_DECODE_BAD_CRC = -3,
};

/* TS 05.02 §5.2.7 TS0 synchronization sequence. */
extern const uint8_t gsm_rach_sync_sequence[GSM_RACH_SYNC_BITS];

/* Encode one regular (8-bit) RACH access burst.  Bits are unpacked 0/1.
 * out_bits[0..GSM_RACH_ACTIVE_BITS) contains the 8-tail/41-sync/36-code/3-tail
 * air portion; the remaining interface words are zero guard/reserved space. */
void gsm_rach_encode(uint8_t ra, uint8_t bsic,
                     uint8_t out_bits[GSM_RACH_BURST_BITS]);

/* Decode unpacked hard bits.  sync_errors and bit_errors may be NULL.  The
 * optional counters are populated even when CRC rejects the candidate. */
int gsm_rach_decode(const uint8_t burst[GSM_RACH_BURST_BITS], uint8_t bsic,
                    uint8_t *ra, unsigned *sync_errors, unsigned *bit_errors);

/* Decode signed soft bits using Osmocom's convention: positive = hard 0,
 * negative = hard 1, zero = erasure.  The same one-third sync-confidence
 * threshold is applied before Viterbi/CRC. */
int gsm_rach_decode_soft(const int8_t burst[GSM_RACH_BURST_BITS], uint8_t bsic,
                         uint8_t *ra, unsigned *sync_errors,
                         unsigned *bit_errors);

#endif
