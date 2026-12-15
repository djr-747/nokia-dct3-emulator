#ifndef GSM_RADIO_TX_WAVE_H
#define GSM_RADIO_TX_WAVE_H

#include <stdint.h>

#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/radio_tx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GSM_RADIO_TX_WAVE_ACTIVE_QS       592u
#define GSM_RADIO_TX_WAVE_SLOT_QS         625u
#define GSM_RADIO_TX_WAVE_GUARD_QS         33u
#define GSM_RADIO_TX_WAVE_SAMPLE_PERIOD_QS  2u
#define GSM_RADIO_TX_WAVE_MAX_BITS         148u
#define GSM_RADIO_TX_P27_STREAM_BITS (GSM_GMSK_NORMAL_BURST_BITS + 2u)
#define GSM_RADIO_TX_P27_WORDS 15u
#define GSM_RADIO_TX_WAVE_ACTIVE_SAMPLES \
    (GSM_RADIO_TX_WAVE_ACTIVE_QS / GSM_RADIO_TX_WAVE_SAMPLE_PERIOD_QS)

/* One timed, single-burst IQ block. IQ samples are indexed on the absolute
 * even-QS lattice. For odd absolute burst origins, the modem linearly
 * interpolates phase halfway between its canonical samples and the first IQ
 * point is one QS after the origin. This is the current discrete phase model,
 * not a new continuous-time pulse approximation. The fixed buffer fits one
 * 148-bit normal burst; builders of shorter bursts leave the remainder zero.
 *
 * This block models no amplitude ramp or cross-burst carrier continuity; the
 * per-burst phase reference is zero. The RF ramp remains an open model gap. */
typedef struct GsmRadioTxWave {
    uint64_t start_absolute_qs;
    int16_t iq[GSM_RADIO_TX_WAVE_ACTIVE_SAMPLES][2];
    uint8_t sample_offset_qs;
    uint8_t tsc;
    uint8_t steal_mask;
} GsmRadioTxWave;

enum GsmRadioTxIqSource {
    GSM_RADIO_TX_IQ_SOURCE_P27_RACH = 1,
    GSM_RADIO_TX_IQ_SOURCE_P39 = 2
};

/* Metadata for a borrowed, locally consumed TX IQ block.  The observer runs
 * synchronously before channel/L2 interpretation and must not retain wave. */
typedef struct GsmRadioTxIqBlock {
    uint64_t start_absolute_qs;
    uint64_t source_generation;
    uint32_t frame_fn;
    uint16_t arfcn;
    uint16_t active_qs;
    uint8_t timeslot;
    uint8_t source;
    uint8_t lane;
} GsmRadioTxIqBlock;

typedef void (*GsmRadioTxIqObserverFn)(
    void *context, const GsmRadioTxWave *wave,
    const GsmRadioTxIqBlock *block);

/* Caller-owned, optional borrowed-block tap. A NULL observer, or NULL
 * callback, disables the tap without walking or copying the IQ block. */
typedef struct GsmRadioTxIqObserver {
    GsmRadioTxIqObserverFn observe;
    void *context;
} GsmRadioTxIqObserver;

/* Unpack a completed 15-word P27 transfer, including the possible two bits
 * preceding the normal burst. Access bursts use a shorter part of the stream. */
void gsm_radio_tx_p27_unpack(const uint16_t words[GSM_RADIO_TX_P27_WORDS],
                            uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS]);
void gsm_radio_tx_p27_pack(const uint8_t bits[GSM_RADIO_TX_P27_STREAM_BITS],
                          uint16_t words[GSM_RADIO_TX_P27_WORDS]);

/* Modulate a hard-bit vector into a timed IQ block. Only bit_count symbols are
 * modulated; the rest of the IQ buffer remains zero. The caller owns all
 * buffers and bit_count must be 1..GSM_RADIO_TX_WAVE_MAX_BITS. */
int gsm_radio_tx_wave_build_bits(const uint8_t *bits, unsigned bit_count,
                                 uint64_t start_absolute_qs,
                                 GsmRadioTxWave *out);

/* Recover an arbitrary hard-bit vector from a timed IQ block without known
 * framing constraints. */
int gsm_radio_tx_wave_demodulate_bits(
    const GsmRadioTxWave *wave, unsigned bit_count, uint8_t *out_bits);

/* Frame the accepted lane's first 114 low-bit-first payload bits, its real
 * stealing flags, and BTS-owned TSC, then modulate one normal burst. A
 * successful build always contains 296 active IQ pairs over 592 QS. */
int gsm_radio_tx_wave_build(const CobbaRfTxLaneRecord *record, unsigned tsc,
                            uint64_t start_absolute_qs,
                            GsmRadioTxWave *out);

/* Recover all 148 burst bits from the IQ block. Only tails, stealing bits,
 * and the TSC are known to the detector; P39 payload bits are never used as
 * receive-side constraints. */
int gsm_radio_tx_wave_demodulate(const GsmRadioTxWave *wave,
                                 uint8_t out_bits[GSM_GMSK_NORMAL_BURST_BITS]);

/* Read one point on the absolute even-QS sample lattice. The function writes
 * zero outside the modulated samples, including any zero-filled burst tail,
 * the 33-QS slot guard, and idle time before or after the event. Odd absolute
 * QS values are between sample points and return -1. Returns 0 for a valid
 * sample time. */
int gsm_radio_tx_wave_sample_at(const GsmRadioTxWave *wave,
                                uint64_t absolute_qs, int16_t out_iq[2]);

#ifdef __cplusplus
}
#endif

#endif
