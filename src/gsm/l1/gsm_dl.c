// GSM 05.02/05.03 downlink bit-level encoders — see gsm_dl.h. Pure functions.
//
// Conventions: GSM control-channel octets enter the 05.03 information-bit stream
// LSB-first.  This is also the resident 5110 LEAD decoder's observed convention:
// feeding MSB-first octets produces an otherwise-valid op80 whose 23 L2 octets are
// individually bit-reversed (49 -> 92, 06 -> 60, ...).

#include "gsm/l1/gsm_dl.h"
#include <limits.h>
#include <string.h>

// --- convolutional encoder, GSM 05.03 rate 1/2, K=5: G0=1+D3+D4, G1=1+D+D3+D4 -------
static void conv_half(const uint8_t *u, unsigned n, uint8_t *c) {
    unsigned s = 0;
    for (unsigned k = 0; k < n; k++) {
        s = ((s << 1) | (u[k] & 1u)) & 0x1Fu;          // s holds u(k), u(k-1).. u(k-4)
        c[2*k]   = (uint8_t)(((s >> 4) ^ (s >> 3) ^ s) & 1u);            // G0: D0+D3+D4
        c[2*k+1] = (uint8_t)(((s >> 4) ^ (s >> 3) ^ (s >> 1) ^ s) & 1u); // G1: D0+D1+D3+D4
    }
}

void gsm_tch_f96_encode(const uint8_t bits[GSM_TCH_F96_INFO_BITS],
    uint8_t bursts[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS])
{
    uint8_t input[GSM_TCH_F96_TRELLIS_BITS] = {0};
    uint8_t coded[2u * GSM_TCH_F96_TRELLIS_BITS];
    unsigned k = 0u;

    memcpy(input, bits, GSM_TCH_F96_INFO_BITS);
    conv_half(input, GSM_TCH_F96_TRELLIS_BITS, coded);
    for (unsigned i = 0; i < sizeof coded; ++i) {
        if (gsm_tch_f96_punctured(i))
            continue;
        bursts[gsm_tch_f96_burst_index(k)][gsm_tch_f96_symbol_index(k)] = coded[i];
        ++k;
    }
}

void gsm_tch_f96_idle_frame(uint8_t bits[GSM_TCH_F96_INFO_BITS])
{
    /* TS 24.022 RLP NULL, header 3DF8, zero I field, wire FCS 64D9DE. */
    memset(bits, 0, GSM_TCH_F96_INFO_BITS);
    for (unsigned i = 0; i < 16u; ++i)
        bits[i] = (uint8_t)((0x3df8u >> i) & 1u);
    for (unsigned i = 0; i < 24u; ++i)
        bits[216u + i] = (uint8_t)((0x64d9deu >> (23u - i)) & 1u);
}

void gsm_tch_f96_idle_bursts(uint8_t bursts[4][GSM_TCH_F96_BURST_BITS])
{
    uint8_t bits[GSM_TCH_F96_INFO_BITS];
    uint8_t diagonal[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS] = {{0}};
    gsm_tch_f96_idle_frame(bits);
    gsm_tch_f96_encode(bits, diagonal);
    memset(bursts, 0, 4u * GSM_TCH_F96_BURST_BITS);
    for (unsigned row = 0; row < GSM_TCH_F96_BURSTS; ++row)
        for (unsigned bit = 0; bit < GSM_TCH_F96_BURST_BITS; ++bit)
            bursts[row % 4u][bit] |= diagonal[row][bit];
}

void gsm_tch_f96_tx_group(GsmTchF96Tx *tx,
    const uint8_t frame[GSM_TCH_F96_INFO_BITS],
    uint8_t bursts[GSM_TCH_F96_GROUP_BURSTS][GSM_TCH_F96_BURST_BITS])
{
    uint8_t diagonal[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS] = {{0}};
    const unsigned group = GSM_TCH_F96_GROUP_BURSTS;
    const unsigned remaining = GSM_TCH_F96_BURSTS - group;

    gsm_tch_f96_encode(frame, diagonal);
    for (unsigned row = 0; row < GSM_TCH_F96_BURSTS; ++row)
        for (unsigned bit = 0; bit < GSM_TCH_F96_BURST_BITS; ++bit)
            tx->pending[row][bit] |= diagonal[row][bit];
    memcpy(bursts, tx->pending, group * sizeof tx->pending[0]);
    memmove(tx->pending, tx->pending + group, remaining * sizeof tx->pending[0]);
    memset(tx->pending + remaining, 0, group * sizeof tx->pending[0]);
}

void gsm_tch_f96_tx_air_group(GsmTchF96Tx *tx, uint64_t elapsed_groups,
    const uint8_t frame[GSM_TCH_F96_INFO_BITS],
    uint8_t bursts[GSM_TCH_F96_GROUP_BURSTS][GSM_TCH_F96_BURST_BITS])
{
    const unsigned history_groups =
        (GSM_TCH_F96_BURSTS - 1u) / GSM_TCH_F96_GROUP_BURSTS;
    uint8_t idle[GSM_TCH_F96_INFO_BITS];
    gsm_tch_f96_idle_frame(idle);

    unsigned missing;
    if (!elapsed_groups || elapsed_groups > history_groups) {
        memset(tx, 0, sizeof *tx);
        missing = history_groups;
    } else {
        missing = (unsigned)(elapsed_groups - 1u);
    }

    for (unsigned i = 0; i < missing; ++i)
        gsm_tch_f96_tx_group(tx, idle, bursts);
    gsm_tch_f96_tx_group(tx, frame ? frame : idle, bursts);
}

// --- SCH ------------------------------------------------------------------------------
// 25 info bits use the TS 45.003 packed SB_INFO layout, expanded LSB-first:
// byte0 = BSIC[5:0]<<2 | T1[10:9], byte1 = T1[8:1],
// byte2 = T1[0]<<7 | T2[4:0]<<2 | T3'[2:1], byte3 bit0 = T3'[0].
// Parity = 10-bit CRC, g(D)=D10+D8+D6+D5+D4+D2+1, transmitted inverted.
// Then 4 zero tails, conv 1/2 -> 78.
static void sch_info_bits(uint32_t fn, unsigned bsic, uint8_t a[25]) {
    uint32_t t1 = (fn / 1326u) % 2048u;      // superframe count (51x26 frames)
    uint32_t t2 = fn % 26u;
    uint32_t t3 = fn % 51u;
    uint32_t t3p = t3 / 10u;                 // SCH frames: t3 in {1,11,21,31,41}
    uint8_t packed[4];
    packed[0] = (uint8_t)(((bsic & 0x3fu) << 2) | ((t1 & 0x600u) >> 9));
    packed[1] = (uint8_t)((t1 & 0x1feu) >> 1);
    packed[2] = (uint8_t)(((t1 & 1u) << 7) |
                          ((t2 & 0x1fu) << 2) |
                          ((t3p & 6u) >> 1));
    packed[3] = (uint8_t)(t3p & 1u);
    for (unsigned i = 0; i < 25; i++)
        a[i] = (uint8_t)((packed[i >> 3] >> (i & 7u)) & 1u);
}

static void sch_parity(const uint8_t a[25], uint8_t p[10]) {
    // LFSR division of a(0..24) * D^10 by g; remainder inverted.
    unsigned reg = 0;
    const unsigned g = 0x175u;               // D10+(D8+D6+D5+D4+D2+1) low bits: 1 0111 0101
    for (unsigned k = 0; k < 25; k++) {
        unsigned fb = ((reg >> 9) ^ a[k]) & 1u;
        reg = ((reg << 1) & 0x3FFu) ^ (fb ? g : 0u);
    }
    for (unsigned k = 0; k < 10; k++)
        p[k] = (uint8_t)(((reg >> (9 - k)) & 1u) ^ 1u);
}

// GSM 05.02 §5.2.5 extended training sequence (64 bits)
const uint8_t gsm_sch_training[GSM_SCH_TRAINING_BITS] = {
    1,0,1,1,1,0,0,1,0,1,1,0,0,0,1,0,0,0,0,0,0,1,0,0,0,0,0,0,1,1,1,1,
    0,0,1,0,1,1,0,1,0,1,0,0,0,1,0,1,0,1,1,1,0,1,1,0,0,0,0,1,1,0,1,1
};

void gsm_sch_uncoded(uint32_t fn, unsigned bsic, uint8_t out[35]) {
    sch_info_bits(fn, bsic, out);
    sch_parity(out, out + 25);
}

int gsm_sch_decode_info(const uint8_t uncoded[35], uint32_t *fn, uint8_t *bsic)
{
    if (!uncoded || !fn || !bsic)
        return 0;
    uint8_t parity[10], packed[4] = {0};
    sch_parity(uncoded, parity);
    if (memcmp(parity, uncoded + 25, sizeof parity) != 0)
        return 0;
    for (unsigned i = 0; i < 25u; ++i)
        packed[i >> 3] |= (uint8_t)((uncoded[i] & 1u) << (i & 7u));

    const unsigned t1 = ((packed[0] & 3u) << 9) | (packed[1] << 1) | (packed[2] >> 7);
    const unsigned t2 = (packed[2] >> 2) & 31u;
    const unsigned t3p = ((packed[2] & 3u) << 1) | (packed[3] & 1u);
    if (t2 >= 26u || t3p > 4u)
        return 0;
    const unsigned t3 = 10u * t3p + 1u;
    *fn = 1326u * t1 + 51u * ((26u + t3 - t2) % 26u) + t3;
    *bsic = packed[0] >> 2;
    return 1;
}

void gsm_sch_burst(uint32_t fn, unsigned bsic, uint8_t out[148]) {
    uint8_t u[39], c[78];
    gsm_sch_uncoded(fn, bsic, u);
    memset(u + 35, 0, 4);
    conv_half(u, 39, c);
    memset(out, 0, 3);                        // tail
    memcpy(out + 3, c, 39);                   // e(0..38)
    memcpy(out + 42, gsm_sch_training, sizeof gsm_sch_training);
    memcpy(out + 106, c + 39, 39);            // e(39..77)
    memset(out + 145, 0, 3);                  // tail
}

// --- BCCH -----------------------------------------------------------------------------
// FIRE code g(x) = (x23+1)(x17+x3+1) = x40+x26+x23+x17+x3+1; parity inverted.
// 40-bit LFSR as a masked uint64 (bit i = old reg[i]); verified bit-exact
// against the former 40-byte shift-register form.
#define FIRE_POLY40 ((1ull << 26) | (1ull << 23) | (1ull << 17) | \
                     (1ull << 3) | 1ull)
static void fire_parity(const uint8_t d[184], uint8_t p[40]) {
    uint64_t r = 0;
    for (unsigned k = 0; k < 184; k++) {
        uint64_t fb = ((r >> 39) & 1u) ^ (uint64_t)(d[k] & 1u);
        r = (r << 1) & 0xFFFFFFFFFFull;
        if (fb) r ^= FIRE_POLY40;
    }
    for (unsigned k = 0; k < 40; k++)
        p[k] = (uint8_t)(((r >> (39 - k)) & 1u) ^ 1u);
}

/* Shared 05.03 block-coder stage (unpack + FIRE parity + convolutional
 * code) for xCCH and FACCH; the encoders differ only in interleaving. */
static void xcch_codeword(const uint8_t l2[23], uint8_t d[184],
                          uint8_t u[228], uint8_t c[456]) {
    for (unsigned k = 0; k < 184; k++)
        d[k] = (uint8_t)((l2[k / 8] >> (k % 8)) & 1u);          // GSM LSB-first per octet
    memcpy(u, d, 184);
    fire_parity(d, u + 184);
    memset(u + 224, 0, 4);
    conv_half(u, 228, c);
}

void gsm_bcch_encode_stages(const uint8_t l2[23], uint8_t d[184],
                            uint8_t u[228], uint8_t c[456],
                            uint8_t out[4][114]) {
    xcch_codeword(l2, d, u, c);
    // interleave (05.03 §4.1.4): B = k mod 4, j = 2*((49k) mod 57) + ((k mod 8) div 4)
    memset(out, 0, 4u * 114u);
    for (unsigned k = 0; k < 456; k++)
        out[k % 4][2u * ((49u * k) % 57u) + ((k % 8u) / 4u)] = c[k];
}

void gsm_bcch_encode(const uint8_t l2[23], uint8_t out[4][114]) {
    uint8_t d[184], u[228], c[456];
    gsm_bcch_encode_stages(l2, d, u, c, out);
}

void gsm_facch_encode_stages(const uint8_t l2[23], uint8_t d[184],
                             uint8_t u[228], uint8_t c[456],
                             uint8_t out[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS]) {
    /* Shared 05.03 block coder; the only FACCH-specific operation is
     * the eight-burst diagonal placement below. */
    xcch_codeword(l2, d, u, c);
    memset(out, 0, GSM_FACCH_BURSTS * GSM_FACCH_BURST_BITS);
    for (unsigned k = 0; k < GSM_FACCH_CODED_BITS; k++) {
        unsigned burst = k % GSM_FACCH_BURSTS;
        unsigned index = 2u * ((49u * k) % 57u) + (burst / 4u);
        out[burst][index] = c[k];
    }
}

void gsm_facch_encode(const uint8_t l2[23],
                      uint8_t out[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS]) {
    uint8_t d[184], u[228], c[456];
    gsm_facch_encode_stages(l2, d, u, c, out);
}

// --- TCH/FS full-rate speech ----------------------------------------------------------
/* TS 45.003 table 2 / TS 46.010 table A.2.1a: serial codec parameter-bit
 * index for each channel-coder d(k), in decreasing subjective importance.
 * Cross-checked against libosmocore gsm610_bitorder (GPL-2.0+). */
static const uint16_t tch_fs_bitorder[GSM_TCH_FS_SPEECH_BITS] = {
    0,47,103,159,215,1,6,12,2,7,13,17,36,92,148,204,
    48,104,160,216,8,22,26,37,93,149,205,38,94,150,206,39,
    95,151,207,40,96,152,208,49,105,161,217,3,18,30,41,97,
    153,209,23,27,43,99,155,211,42,98,154,210,45,101,157,213,
    4,9,14,33,19,24,31,44,100,156,212,50,106,162,218,53,
    56,59,62,65,68,71,74,77,80,83,86,89,109,112,115,118,
    121,124,127,130,133,136,139,142,145,165,168,171,174,177,180,183,
    186,189,192,195,198,201,221,224,227,230,233,236,239,242,245,248,
    251,254,257,46,102,158,214,51,107,163,219,54,57,60,63,66,
    69,72,75,78,81,84,87,90,110,113,116,119,122,125,128,131,
    134,137,140,143,146,166,169,172,175,178,181,184,187,190,193,196,
    199,202,222,225,228,231,234,237,240,243,246,249,252,255,258,5,
    10,15,28,32,34,35,16,20,21,25,52,108,164,220,55,58,
    61,64,67,70,73,76,79,82,85,88,91,111,114,117,120,123,
    126,129,132,135,138,141,144,147,167,170,173,176,179,182,185,188,
    191,194,197,200,203,223,226,229,232,235,238,241,244,247,250,253,
    256,259,11,29,
};

/* GSM 06.11 table-1 silence parameters in the canonical 33-byte GSM-FR RTP
 * packing.  This is a speech frame, not the all-zero parity/BFI sentinel. */
const uint8_t gsm_tch_fs_silence_frame[GSM_TCH_FS_CODEC_BYTES] = {
    0xDA, 0xA7, 0xAA, 0xA5, 0x1A,
    0x50, 0x20, 0x38, 0xE4, 0x6D, 0xB9, 0x1B,
    0x50, 0x20, 0x38, 0xE4, 0x6D, 0xB9, 0x1B,
    0x50, 0x20, 0x38, 0xE4, 0x6D, 0xB9, 0x1B,
    0x50, 0x20, 0x38, 0xE4, 0x6D, 0xB9, 0x1B,
};

static void tch_fs_crc3(const uint8_t d[50], uint8_t p[3])
{
    unsigned crc = 0u;

    /* g(D)=D^3+D+1, systematic remainder 1+D+D^2.  This is the
     * TS 45.003 (53,50,2) code; all-zero d therefore produces p=111. */
    for (unsigned k = 0; k < 50u; ++k) {
        crc ^= (unsigned)(d[k] & 1u) << 2;
        crc = ((crc << 1) ^ ((crc & 4u) ? 3u : 0u)) & 7u;
    }
    crc ^= 7u;
    p[0] = (uint8_t)((crc >> 2) & 1u);
    p[1] = (uint8_t)((crc >> 1) & 1u);
    p[2] = (uint8_t)(crc & 1u);
}

int gsm_tch_fs_encode_stages(
    const uint8_t codec[GSM_TCH_FS_CODEC_BYTES],
    uint8_t d[GSM_TCH_FS_SPEECH_BITS], uint8_t p[3],
    uint8_t u[GSM_TCH_FS_UNCODED_BITS],
    uint8_t c[GSM_TCH_FS_CODED_BITS],
    uint8_t out[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS])
{
    uint8_t serial[GSM_TCH_FS_SPEECH_BITS];

    if (!codec || !d || !p || !u || !c || !out ||
        (codec[0] >> 4) != 0xDu)
        return 0;

    /* GSM-FR RTP packing: the signature occupies the first nibble; the 260
     * codec parameter bits follow MSB-first. */
    for (unsigned k = 0; k < GSM_TCH_FS_SPEECH_BITS; ++k) {
        unsigned bit = k + 4u;
        serial[k] = (uint8_t)((codec[bit >> 3] >>
                               (7u - (bit & 7u))) & 1u);
    }
    for (unsigned k = 0; k < GSM_TCH_FS_SPEECH_BITS; ++k)
        d[k] = serial[tch_fs_bitorder[k]];

    tch_fs_crc3(d, p);
    memset(u, 0, GSM_TCH_FS_UNCODED_BITS);
    for (unsigned k = 0; k <= 90u; ++k) {
        u[k] = d[2u * k];
        u[184u - k] = d[2u * k + 1u];
    }
    memcpy(u + 91u, p, 3u);

    conv_half(u, GSM_TCH_FS_UNCODED_BITS, c);
    memcpy(c + 378u, d + GSM_TCH_FS_CLASS1_BITS,
           GSM_TCH_FS_SPEECH_BITS - GSM_TCH_FS_CLASS1_BITS);

    memset(out, 0, GSM_TCH_FS_BURSTS * GSM_TCH_FS_BURST_BITS);
    for (unsigned k = 0; k < GSM_TCH_FS_CODED_BITS; ++k) {
        unsigned burst = k & 7u;
        unsigned j = 2u * ((49u * k) % 57u) + (burst >> 2);
        out[burst][j] = c[k];
    }
    return 1;
}

int gsm_tch_fs_encode(
    const uint8_t codec[GSM_TCH_FS_CODEC_BYTES],
    uint8_t out[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS])
{
    uint8_t d[GSM_TCH_FS_SPEECH_BITS], p[3];
    uint8_t u[GSM_TCH_FS_UNCODED_BITS], c[GSM_TCH_FS_CODED_BITS];

    return gsm_tch_fs_encode_stages(codec, d, p, u, c, out);
}

static int tch_fs_viterbi(const uint8_t c[378], uint8_t u[189],
                          unsigned *bit_errors)
{
    enum { STATES = 16, STEPS = GSM_TCH_FS_UNCODED_BITS };
    const unsigned inf = UINT_MAX / 4u;
    unsigned metric[STATES], next[STATES];
    uint8_t previous_state[STEPS][STATES];
    /* A5: precompute the 32 fixed transitions and the four per-step
     * received-pair costs; iteration order and strict < tie-breaking
     * unchanged. Input bit is the destination state's low bit. */
    uint8_t trans_next[STATES][2];
    uint8_t trans_pair[STATES][2];

    for (unsigned state = 0; state < STATES; ++state) {
        for (unsigned input = 0; input < 2u; ++input) {
            unsigned reg = (state << 1) | input;
            unsigned out0 = ((reg >> 4) ^ (reg >> 3) ^ reg) & 1u;
            unsigned out1 =
                ((reg >> 4) ^ (reg >> 3) ^ (reg >> 1) ^ reg) & 1u;
            trans_next[state][input] = (uint8_t)(reg & 0x0Fu);
            trans_pair[state][input] = (uint8_t)((out0 << 1) | out1);
        }
    }

    for (unsigned state = 0; state < STATES; ++state)
        metric[state] = state == 0u ? 0u : inf;
    for (unsigned step = 0; step < STEPS; ++step) {
        unsigned pair_cost[4];
        for (unsigned pair = 0; pair < 4u; ++pair)
            pair_cost[pair] = ((pair >> 1) != (c[2u * step] & 1u)) +
                              ((pair & 1u) != (c[2u * step + 1u] & 1u));
        for (unsigned state = 0; state < STATES; ++state)
            next[state] = inf;
        for (unsigned state = 0; state < STATES; ++state) {
            if (metric[state] == inf)
                continue;
            for (unsigned input = 0; input < 2u; ++input) {
                unsigned next_state = trans_next[state][input];
                unsigned candidate = metric[state] +
                                     pair_cost[trans_pair[state][input]];

                if (candidate < next[next_state]) {
                    next[next_state] = candidate;
                    previous_state[step][next_state] = (uint8_t)state;
                }
            }
        }
        memcpy(metric, next, sizeof metric);
    }
    if (metric[0] == inf)
        return 0;
    if (bit_errors)
        *bit_errors = metric[0];
    {
        unsigned state = 0u;
        for (unsigned step = STEPS; step-- > 0u;) {
            u[step] = (uint8_t)(state & 1u);   /* A5: input = low bit */
            state = previous_state[step][state];
        }
    }
    return 1;
}

int gsm_tch_fs_decode(
    const uint8_t in[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS],
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES], GsmTchFsDecodeStats *stats)
{
    uint8_t c[GSM_TCH_FS_CODED_BITS], u[GSM_TCH_FS_UNCODED_BITS];
    uint8_t d[GSM_TCH_FS_SPEECH_BITS], serial[GSM_TCH_FS_SPEECH_BITS];
    uint8_t expected_p[3];
    GsmTchFsDecodeStats local = { 0 };

    if (!in || !codec)
        return GSM_TCH_FS_DECODE_BAD_ARGUMENT;
    memset(codec, 0, GSM_TCH_FS_CODEC_BYTES);
    for (unsigned k = 0; k < GSM_TCH_FS_CODED_BITS; ++k) {
        unsigned burst = k & 7u;
        unsigned j = 2u * ((49u * k) % 57u) + (burst >> 2);
        c[k] = in[burst][j] & 1u;
    }
    if (!tch_fs_viterbi(c, u, &local.bit_errors)) {
        if (stats)
            *stats = local;
        return GSM_TCH_FS_DECODE_BAD_VITERBI;
    }
    for (unsigned k = 185u; k < GSM_TCH_FS_UNCODED_BITS; ++k)
        local.tail_errors += u[k] != 0u;
    for (unsigned k = 0; k <= 90u; ++k) {
        d[2u * k] = u[k];
        d[2u * k + 1u] = u[184u - k];
    }
    memcpy(d + GSM_TCH_FS_CLASS1_BITS, c + 378u,
           GSM_TCH_FS_SPEECH_BITS - GSM_TCH_FS_CLASS1_BITS);
    tch_fs_crc3(d, expected_p);
    for (unsigned k = 0; k < 3u; ++k)
        local.crc_errors += expected_p[k] != u[91u + k];
    if (stats)
        *stats = local;
    if (local.tail_errors)
        return GSM_TCH_FS_DECODE_BAD_TAIL;
    if (local.crc_errors)
        return GSM_TCH_FS_DECODE_BAD_CRC;

    for (unsigned k = 0; k < GSM_TCH_FS_SPEECH_BITS; ++k)
        serial[tch_fs_bitorder[k]] = d[k];
    codec[0] = 0xD0u;
    for (unsigned k = 0; k < GSM_TCH_FS_SPEECH_BITS; ++k) {
        unsigned bit = k + 4u;
        codec[bit >> 3] |= (uint8_t)(serial[k] << (7u - (bit & 7u)));
    }
    return GSM_TCH_FS_DECODE_OK;
}

// GSM 05.02 §5.2.3 training sequences (26 bits, TSC 0..7)
static const uint8_t tsc_tab[8][26] = {
    {0,0,1,0,0,1,0,1,1,1,0,0,0,0,1,0,0,0,1,0,0,1,0,1,1,1},
    {0,0,1,0,1,1,0,1,1,1,0,1,1,1,1,0,0,0,1,0,1,1,0,1,1,1},
    {0,1,0,0,0,0,1,1,1,0,1,1,1,0,1,0,0,1,0,0,0,0,1,1,1,0},
    {0,1,0,0,0,1,1,1,1,0,1,1,0,1,0,0,0,1,0,0,0,1,1,1,1,0},
    {0,0,0,1,1,0,1,0,1,1,1,0,0,1,0,0,0,0,0,1,1,0,1,0,1,1},
    {0,1,0,0,1,1,1,0,1,0,1,1,0,0,0,0,0,1,0,0,1,1,1,0,1,0},
    {1,0,1,0,0,1,1,1,1,1,0,1,1,0,0,0,1,0,1,0,0,1,1,1,1,1},
    {1,1,1,0,1,1,1,1,0,0,0,1,0,0,1,0,1,1,1,0,1,1,1,1,0,0}
};

void gsm_normal_burst_steal(const uint8_t e[114], unsigned tsc,
                            unsigned hl, unsigned hu, uint8_t out[148]) {
    memset(out, 0, 3);
    memcpy(out + 3, e, 57);
    out[60] = (uint8_t)(hl & 1u);
    memcpy(out + 61, tsc_tab[tsc & 7u], 26);
    out[87] = (uint8_t)(hu & 1u);
    memcpy(out + 88, e + 57, 57);
    memset(out + 145, 0, 3);
}

void gsm_normal_burst_with_stealing(const uint8_t e[114], unsigned tsc,
                                    unsigned hl, unsigned hu,
                                    uint8_t out[148]) {
    gsm_normal_burst_steal(e, tsc, hl, hu, out);
}

void gsm_normal_burst(const uint8_t e[114], unsigned tsc, uint8_t out[148]) {
    gsm_normal_burst_steal(e, tsc, 1u, 1u, out);
}

static void a5_1_clock(uint32_t reg[3], int regular, unsigned input)
{
    static const uint32_t taps[3] = {
        (1u << 18) | (1u << 17) | (1u << 16) | (1u << 13),
        (1u << 21) | (1u << 20),
        (1u << 22) | (1u << 21) | (1u << 20) | (1u << 7)
    };
    static const unsigned width[3] = { 19, 22, 23 };
    static const unsigned clock_bit[3] = { 8, 10, 10 };
    unsigned clocks[3];

    for (unsigned i = 0; i < 3; ++i)
        clocks[i] = (reg[i] >> clock_bit[i]) & 1u;
    unsigned majority = (clocks[0] + clocks[1] + clocks[2]) / 2u;
    for (unsigned i = 0; i < 3; ++i) {
        if (regular || clocks[i] == majority) {
            unsigned feedback = (unsigned)__builtin_parity(reg[i] & taps[i]);
            reg[i] = ((reg[i] << 1) & ((1u << width[i]) - 1u)) |
                     (feedback ^ input);
        }
    }
}

static void a5_1_start(uint32_t reg[3], const uint8_t kc[8], uint32_t count)
{
    for (unsigned bit = 0; bit < 64; ++bit)
        a5_1_clock(reg, 1, (kc[7u - bit / 8u] >> (bit % 8u)) & 1u);
    for (unsigned bit = 0; bit < 22; ++bit)
        a5_1_clock(reg, 1, (count >> bit) & 1u);
    for (unsigned i = 0; i < 100u; ++i)
        a5_1_clock(reg, 0, 0);
}

static void a5_1_read(uint32_t reg[3], uint8_t stream[114])
{
    for (unsigned bit = 0; bit < 114; ++bit) {
        a5_1_clock(reg, 0, 0);
        stream[bit] = (uint8_t)(((reg[0] >> 18) ^ (reg[1] >> 21) ^
                                (reg[2] >> 22)) & 1u);
    }
}

void gsm_a5_1_keystream(uint8_t stream[114], const uint8_t kc[8],
                       uint32_t count, GsmA5Direction direction)
{
    uint32_t reg[3] = {0};
    a5_1_start(reg, kc, count);
    if (direction == GSM_A5_UPLINK) {
        for (unsigned i = 0; i < 114u; ++i)
            a5_1_clock(reg, 0, 0);
    }
    a5_1_read(reg, stream);
}

void gsm_a5_1_keystream_pair(uint8_t downlink[114], uint8_t uplink[114],
                            const uint8_t kc[8], uint32_t count)
{
    uint32_t reg[3] = {0};
    a5_1_start(reg, kc, count);
    a5_1_read(reg, downlink);
    a5_1_read(reg, uplink);
}

void gsm_a5_1_frame_keystream(uint8_t stream[114], const uint8_t kc[8],
                             uint32_t fn, GsmA5Direction direction)
{
    /* COUNT packs T1, T3 and T2. T1 wraps every GSM hyperframe. */
    uint32_t count = ((fn / (26u * 51u) % 2048u) << 11) |
                     ((fn % 51u) << 5) | (fn % 26u);
    gsm_a5_1_keystream(stream, kc, count, direction);
}

void gsm_a5_1_normal_burst(uint8_t burst[148], const uint8_t kc[8],
                           uint32_t fn, GsmA5Direction direction)
{
    uint8_t stream[114];
    gsm_a5_1_frame_keystream(stream, kc, fn, direction);
    for (unsigned bit = 0; bit < 114; ++bit)
        burst[bit < 57u ? 3u + bit : 31u + bit] ^= stream[bit];
}

void gsm_fcch_burst(uint8_t out[148]) { memset(out, 0, 148); }

void gsm_gmsk_phase_steps(const uint8_t bits[148], int8_t out[148], uint8_t *state) {
    uint8_t prev = *state & 1u;
    for (unsigned k = 0; k < 148; k++) {
        uint8_t d = (uint8_t)(bits[k] ^ prev);
        prev = bits[k] & 1u;
        out[k] = d ? -1 : 1;                  // MSK: +90deg for d=0, -90deg for d=1
    }
    *state = prev;
}

char gsm_ts0_sched(uint32_t f) {
    f %= 51u;
    if (f == 50u) return 'I';
    if (f % 10u == 0u) return 'F';
    if (f % 10u == 1u) return 'S';
    if (f >= 2u && f <= 5u) return 'B';
    return 'C';
}
