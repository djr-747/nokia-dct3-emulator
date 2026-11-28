// GSM downlink C0/TS0 bit-level encoders (GSM 05.02/05.03) — pure functions, no
// emulator dependencies. Feed the handset RX model with real burst content so
// the 5110 DSP's own demodulator decodes SCH/BCCH organically. The I/Q sample synthesis
// (rate, scaling, GMSK pulse shape) lives with the consumer; this header is bits only.
#ifndef MAD2_GSM_DL_H
#define MAD2_GSM_DL_H

#include <stdint.h>

// SCH: 25 info bits (BSIC 6 + RFN T1 11 / T2 5 / T3' 3) + 10 parity + 4 tail ->
// rate-1/2 conv -> 78 coded bits. Output: the full 148-symbol SB burst bit pattern
// (3 tail, 39 data, 64 extended training seq, 39 data, 3 tail).
void gsm_sch_burst(uint32_t fn, unsigned bsic, uint8_t out_bits[148]);
void gsm_sch_uncoded(uint32_t fn, unsigned bsic, uint8_t out_bits[35]);

// BCCH (or any CCCH) block: 184 info bits -> FIRE(40) -> 4 tail -> conv 1/2 -> 456
// bits -> interleave over 4 bursts of 114. out_bits[4][114] in transmit order.
void gsm_bcch_encode(const uint8_t l2_23bytes[23], uint8_t out_bits[4][114]);

/* FACCH block: the same 184+FIRE+tail and rate-1/2 coding as an xCCH, but
 * diagonally interleaved over eight normal bursts.  Each burst carries one
 * 57-bit half of the coded block; the other half is deliberately cleared so
 * callers can place the corresponding TCH data independently. */
#define GSM_FACCH_BURSTS 8u
#define GSM_FACCH_BURST_BITS 114u
#define GSM_FACCH_CODED_BITS 456u
void gsm_facch_encode(const uint8_t l2_23bytes[23],
                      uint8_t out_bits[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS]);

/* Staged FACCH encoder for diagnostics/tests.  `interleaved` has the same
 * half-burst-zero contract as gsm_facch_encode(). */
void gsm_facch_encode_stages(const uint8_t l2_23bytes[23],
                             uint8_t info184[184], uint8_t uncoded228[228],
                             uint8_t coded456[456],
                             uint8_t interleaved[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS]);

/* GSM full-rate speech (TCH/FS), TS 45.003 section 3.1.  The input is one
 * 33-byte GSM 06.10/RTP codec frame (0xD signature nibble + 260 parameter
 * bits).  Output is one diagonally interleaved 456-bit radio block: each of
 * the eight rows owns 57 data positions and clears its complementary half so
 * adjacent speech frames can be combined on the same physical burst. */
#define GSM_TCH_FS_CODEC_BYTES 33u
#define GSM_TCH_FS_SPEECH_BITS 260u
#define GSM_TCH_FS_CLASS1_BITS 182u
#define GSM_TCH_FS_UNCODED_BITS 189u
#define GSM_TCH_FS_CODED_BITS 456u
#define GSM_TCH_FS_BURSTS 8u
#define GSM_TCH_FS_BURST_BITS 114u

typedef struct GsmTchFsDecodeStats {
    unsigned bit_errors;
    unsigned tail_errors;
    unsigned crc_errors;
} GsmTchFsDecodeStats;

enum gsm_tch_fs_decode_result {
    GSM_TCH_FS_DECODE_OK = 0,
    GSM_TCH_FS_DECODE_BAD_ARGUMENT = -1,
    GSM_TCH_FS_DECODE_BAD_VITERBI = -2,
    GSM_TCH_FS_DECODE_BAD_TAIL = -3,
    GSM_TCH_FS_DECODE_BAD_CRC = -4,
};

extern const uint8_t gsm_tch_fs_silence_frame[GSM_TCH_FS_CODEC_BYTES];
int gsm_tch_fs_encode(
    const uint8_t codec_frame[GSM_TCH_FS_CODEC_BYTES],
    uint8_t interleaved[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS]);
int gsm_tch_fs_encode_stages(
    const uint8_t codec_frame[GSM_TCH_FS_CODEC_BYTES],
    uint8_t reordered260[GSM_TCH_FS_SPEECH_BITS], uint8_t parity3[3],
    uint8_t uncoded189[GSM_TCH_FS_UNCODED_BITS],
    uint8_t coded456[GSM_TCH_FS_CODED_BITS],
    uint8_t interleaved[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS]);
/* Strict hard-bit inverse of gsm_tch_fs_encode().  The caller supplies the
 * eight diagonal rows belonging to one codec frame; complementary positions
 * may contain the adjacent speech frame because only the row-owned parity is
 * consumed. */
int gsm_tch_fs_decode(
    const uint8_t interleaved[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS],
    uint8_t codec_frame[GSM_TCH_FS_CODEC_BYTES],
    GsmTchFsDecodeStats *stats);

// Diagnostic/reference form of gsm_bcch_encode().  Exposes every TS 45.003 xCCH
// boundary so tests and RF tooling compare named stages instead of reimplementing
// the encoder.  All outputs are required and contain unpacked 0/1 bits.
void gsm_bcch_encode_stages(const uint8_t l2_23bytes[23],
                            uint8_t info184[184], uint8_t uncoded228[228],
                            uint8_t coded456[456], uint8_t interleaved[4][114]);

// Assemble a normal burst (NB): 3 tail, 57 data, 1 steal, 26 TSC, 1 steal, 57 data,
// 3 tail = 148 symbols. tsc = training sequence code 0..7 (BCC for CCCH).
void gsm_normal_burst(const uint8_t data114[114], unsigned tsc, uint8_t out_bits[148]);

/* Assemble a normal burst with explicit stealing flags.  hl/hu are the
 * stealing bits adjacent to the lower/upper 57-bit data halves and are
 * reduced to one bit. */
void gsm_normal_burst_steal(const uint8_t data114[114], unsigned tsc,
                            unsigned hl, unsigned hu, uint8_t out_bits[148]);

/* Descriptive alias retained for callers which prefer the GSM nomenclature. */
void gsm_normal_burst_with_stealing(const uint8_t data114[114], unsigned tsc,
                                    unsigned hl, unsigned hu,
                                    uint8_t out_bits[148]);

// FCCH burst: 148 zero bits (the pure +67.7 kHz tone after GMSK).
void gsm_fcch_burst(uint8_t out_bits[148]);

// Differential encode per GSM 05.04 (d[i] = a[i] XOR a[i-1]) then map to GMSK phase
// steps: out_qsteps[i] = +1/-1 quarter-turn rotation per symbol (MSK approximation of
// GMSK — adequate for a detector/demod built for real GMSK; refine if the DSP's
// matched filter rejects it). state carries a[-1] across calls.
void gsm_gmsk_phase_steps(const uint8_t bits[148], int8_t out_qsteps[148], uint8_t *state);

// 51-multiframe TS0 schedule for C0 downlink (GSM 05.02): returns the burst type for
// frame (fn mod 51): 'F' FCCH (0,10,20,30,40), 'S' SCH (1,11,21,31,41),
// 'B' BCCH (2-5), 'C' CCCH (6-9,12-19,22-29,32-39,42-49), 'I' idle (50).
char gsm_ts0_sched(uint32_t fn51);

#endif
