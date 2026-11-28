#ifndef GSM_L1_GSM_GMSK_H
#define GSM_L1_GSM_GMSK_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* A normal GSM burst contains 148 modulated symbols. The guard period is
 * scheduled separately and is deliberately outside this bit-domain API. */
#define GSM_GMSK_NORMAL_BURST_BITS 148u
#define GSM_GMSK_SAMPLES_PER_SYMBOL 2u
#define GSM_GMSK_MAX_BITS GSM_GMSK_NORMAL_BURST_BITS

enum gsm_gmsk_demod_result {
    GSM_GMSK_DEMOD_OK = 0,
    GSM_GMSK_DEMOD_BAD_ARGUMENT = -1,
    GSM_GMSK_DEMOD_LOW_SIGNAL = -2,
};

/* Minimum average I^2+Q^2 across int16 input samples. This is a dimensionless
 * sample-domain floor (complex RMS magnitude 16), not a dBm calibration. */
#define GSM_GMSK_MIN_AVERAGE_IQ_POWER 256u

/* Generate two complex samples per input bit. Bits use the GSM convention
 * already used by rf_gmsk_laurent_2sps(): bit 1 gives positive phase rotation
 * (I=cos, Q=sin), bit 0 gives negative rotation. The fixed, symmetric 9-tap
 * frequency pulse is a sampled BT=0.3 Gaussian approximation. Samples outside
 * the supplied bit span are treated as logical zero for pulse shaping.
 *
 * `envelope_q15` and `phase_offset_turns_q32`, when non-NULL, each contain
 * 2*bit_count entries. Envelope unity is 32768; phase is an unsigned turn
 * fraction where 0x40000000 is +90 degrees. NULL means unity envelope or zero
 * offset. `initial_phase_turns_q32` sets the carrier phase before sample 0.
 * Each call is an independent burst: no carrier or Gaussian-filter state
 * persists across calls, and pulse history outside the bit span is logical
 * zero. Callers must not infer phase continuity from one call to the next.
 * The caller owns all buffers. Returns 0 on success, -1 for invalid arguments.
 */
int gsm_gmsk_modulate_2sps(const uint8_t *bits, size_t bit_count,
                           uint32_t initial_phase_turns_q32,
                           const uint16_t *envelope_q15,
                           const uint32_t *phase_offset_turns_q32,
                           int16_t out_iq[][2]);

/* As above, with the sample lattice shifted by `half_sample_offset` half of
 * one 2sps interval. Zero is byte-identical to gsm_gmsk_modulate_2sps(); one
 * linearly interpolates phase between canonical Gaussian-CPM samples; it
 * does not add a separate continuous-time pulse model. The final half-step
 * uses the last known shaped-frequency increment, so an odd-aligned 148-bit
 * burst still has 296 samples through its terminal active sample. Only
 * offsets 0 and 1 are defined. */
int gsm_gmsk_modulate_2sps_offset(
    const uint8_t *bits, size_t bit_count, unsigned half_sample_offset,
    uint32_t initial_phase_turns_q32, const uint16_t *envelope_q15,
    const uint32_t *phase_offset_turns_q32, int16_t out_iq[][2]);

/* Select one serialized I/Q component from a 2sps wave at an absolute QS.
 * The pair lattice begins at start_absolute_qs + (start_absolute_qs & 1).
 * Even absolute QS selects I, odd QS selects Q. For odd origins, q=0 is the
 * leading zero and q=2*pair_count is the final Q component. Returns 1 when
 * the requested QS belongs to the serialized wave (including the owned
 * leading zero), 0 outside its interval, or -1 for invalid arguments. */
int gsm_gmsk_serial_sample_at_qs(
    const int16_t in_iq[][2], size_t pair_count,
    uint64_t start_absolute_qs, uint64_t absolute_qs,
    int16_t *out_sample);

/* Decode a burst from two complex signed-16-bit samples per bit. This is a
 * phase-differential, 16-state sequence detector for the same BT=0.3 pulse;
 * it is insensitive to constant carrier phase and supports optional known
 * training/tail constraints. If known_mask is non-NULL, a nonzero entry pins
 * the corresponding output bit to known_bits[]. If phase_offset_turns_q32 is
 * non-NULL, it contains 2*bit_count scheduled phase offsets and the detector
 * removes their adjacent-sample phase difference. The two-bit pulse-shaping
 * look-ahead is flushed with logical-zero bits, matching the modulator. A
 * burst below GSM_GMSK_MIN_AVERAGE_IQ_POWER returns LOW_SIGNAL before writing
 * out_bits; malformed arguments return BAD_ARGUMENT. No heap storage is used.
 */
int gsm_gmsk_demodulate_2sps(const int16_t in_iq[][2], size_t bit_count,
                             const uint8_t *known_bits,
                             const uint8_t *known_mask,
                             const uint32_t *phase_offset_turns_q32,
                             uint8_t *out_bits);

/* Demodulate samples produced with gsm_gmsk_modulate_2sps_offset(). A burst
 * below GSM_GMSK_MIN_AVERAGE_IQ_POWER returns LOW_SIGNAL before writing
 * out_bits; otherwise its return codes match gsm_gmsk_demodulate_2sps(). For
 * an odd half-sample offset, each observed phase step is scored against the
 * average of the adjacent Gaussian-CPM frequency samples. */
int gsm_gmsk_demodulate_2sps_offset(
    const int16_t in_iq[][2], size_t bit_count,
    const uint8_t *known_bits, const uint8_t *known_mask,
    const uint32_t *phase_offset_turns_q32, unsigned half_sample_offset,
    uint8_t *out_bits);

#ifdef __cplusplus
}
#endif

#endif
