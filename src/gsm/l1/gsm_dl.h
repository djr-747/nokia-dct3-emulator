// GSM downlink C0/TS0 bit-level encoders (GSM 05.02/05.03) — pure functions, no
// emulator dependencies. Feed the handset RX model with real burst content so
// the 5110 DSP's own demodulator decodes SCH/BCCH organically. The I/Q sample synthesis
// (rate, scaling, GMSK pulse shape) lives with the consumer; this header is bits only.
#ifndef MAD2_GSM_DL_H
#define MAD2_GSM_DL_H

#include <stdint.h>

enum { GSM_SDCCH8_SACCH_PERIOD = 102 };

/* First uplink burst of SACCH/C8 in the two 51-frame multiframes. */
static inline unsigned gsm_sdcch8_sacch_ul_phase(unsigned subslot)
{
    return (47u + (subslot / 4u) * 51u + (subslot % 4u) * 4u) %
           GSM_SDCCH8_SACCH_PERIOD;
}

/* TCH/F9.6 (TS 45.003 §3.3). Each block starts four traffic bursts after
 * the last. The 240 information bits already include any link-layer FCS. */
#define GSM_TCH_F96_INFO_BITS 240u
#define GSM_TCH_F96_TRELLIS_BITS 244u
#define GSM_TCH_F96_CODED_BITS 456u
#define GSM_TCH_F96_BURSTS 22u
#define GSM_TCH_F96_BURST_BITS 114u
#define GSM_TCH_F96_GROUP_BURSTS 4u

typedef struct GsmTchF96Tx {
    uint8_t pending[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS];
} GsmTchF96Tx;

/* Write only this block's diagonal, leaving the other burst bits alone. */
void gsm_tch_f96_encode(const uint8_t bits[GSM_TCH_F96_INFO_BITS],
    uint8_t bursts[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS]);
/* Four repeating physical rows of a continuous RLP NULL stream. */
void gsm_tch_f96_idle_bursts(uint8_t bursts[4][GSM_TCH_F96_BURST_BITS]);
void gsm_tch_f96_idle_frame(uint8_t bits[GSM_TCH_F96_INFO_BITS]);

/* Queue one block on the next four-burst boundary and return that group's
 * composed physical bursts. For a continuous leg, prime with five preceding
 * idle blocks, then supply exactly one frame per air group. */
void gsm_tch_f96_tx_group(GsmTchF96Tx *tx,
    const uint8_t frame[GSM_TCH_F96_INFO_BITS],
    uint8_t bursts[GSM_TCH_F96_GROUP_BURSTS][GSM_TCH_F96_BURST_BITS]);

/* Compose a timed group, using RLP NULL for missing groups or a NULL frame.
 * A zero elapsed count begins a new history. */
void gsm_tch_f96_tx_air_group(GsmTchF96Tx *tx, uint64_t elapsed_groups,
    const uint8_t frame[GSM_TCH_F96_INFO_BITS],
    uint8_t bursts[GSM_TCH_F96_GROUP_BURSTS][GSM_TCH_F96_BURST_BITS]);

/* Soft values follow the xCCH convention. Zero marks erased symbols. */
void gsm_tch_f96_decode(
    const int8_t bursts[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS],
    uint8_t bits[GSM_TCH_F96_INFO_BITS]);

/* The diagonal advances only on traffic bursts. Use one-based absolute
 * ordinals so zero denotes a SACCH/idle hole or an unobserved row. */
static inline uint64_t gsm_tch_f96_traffic_ordinal(uint64_t air_frame)
{
    const unsigned phase = (unsigned)(air_frame % 26u);
    if (phase == 12u || phase == 25u)
        return 0;
    return air_frame / 26u * 24u + phase + (phase < 12u);
}

static inline unsigned gsm_tch_f96_burst_index(unsigned k)
{
    return k % 19u + k / 114u;
}

static inline unsigned gsm_tch_f96_symbol_index(unsigned k)
{
    return k % 19u + 19u * (k % 6u);
}

static inline int gsm_tch_f96_punctured(unsigned index)
{
    return index % 15u == 11u && index < 11u + 15u * 32u;
}

// SCH: 25 info bits (BSIC 6 + RFN T1 11 / T2 5 / T3' 3) + 10 parity + 4 tail ->
// rate-1/2 conv -> 78 coded bits. Output: the full 148-symbol SB burst bit pattern
// (3 tail, 39 data, 64 extended training seq, 39 data, 3 tail).
void gsm_sch_burst(uint32_t fn, unsigned bsic, uint8_t out_bits[148]);
enum { GSM_SCH_TRAINING_BITS = 64 };
extern const uint8_t gsm_sch_training[GSM_SCH_TRAINING_BITS];
void gsm_sch_uncoded(uint32_t fn, unsigned bsic, uint8_t out_bits[35]);
/* Validate SCH parity and unpack the reduced frame number and BSIC. */
int gsm_sch_decode_info(const uint8_t uncoded[35], uint32_t *fn, uint8_t *bsic);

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

/* Four traffic bursts advance the full-rate speech interleave by one
 * group. A 26-frame multiframe has six groups, skipping frames 12 and 25.
 * Callers choose the traffic burst that anchors their media timeline. */
static inline uint32_t gsm_tch_fs_group_for_fn(uint32_t fn)
{
    const uint32_t phase = fn % 26u;
    const uint32_t traffic = phase < 12u ? phase : phase - 1u;
    return (fn / 26u) * 6u + traffic / 4u;
}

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

typedef enum {
    GSM_A5_DOWNLINK,
    GSM_A5_UPLINK
} GsmA5Direction;

/* Keystream in radio bit order for one direction and a packed A5 COUNT. */
void gsm_a5_1_keystream(uint8_t stream[114], const uint8_t kc[8],
                       uint32_t count, GsmA5Direction direction);
void gsm_a5_1_frame_keystream(uint8_t stream[114], const uint8_t kc[8],
                             uint32_t fn, GsmA5Direction direction);

/* Produce both directions of the same packed COUNT in one pass. */
void gsm_a5_1_keystream_pair(uint8_t downlink[114], uint8_t uplink[114],
                            const uint8_t kc[8], uint32_t count);

/* Cipher or decipher a normal burst in place. fn is the GSM TDMA frame
 * number, not the packed A5 COUNT. Only the two 57-bit payload fields
 * are changed. */
void gsm_a5_1_normal_burst(uint8_t burst[148], const uint8_t kc[8],
                           uint32_t fn, GsmA5Direction direction);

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
