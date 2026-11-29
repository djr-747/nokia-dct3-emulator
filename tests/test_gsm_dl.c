#include "gsm/l1/gsm_dl.h"
#include "fixtures/xcch_si3.h"

#include <stdio.h>
#include <string.h>

static int failures;

static uint32_t fnv1a_bits(const uint8_t *bits, size_t nbits)
{
    uint32_t hash = 2166136261u;

    for (size_t k = 0; k < nbits; k++) {
        hash ^= bits[k];
        hash *= 16777619u;
    }
    return hash;
}

static void dump_packed(const char *name, const uint8_t *bits, unsigned nbits)
{
    fprintf(stderr, "%s=", name);
    for (unsigned byte = 0; byte < (nbits + 7u) / 8u; byte++) {
        uint8_t value = 0;
        for (unsigned bit = 0; bit < 8u && byte * 8u + bit < nbits; bit++)
            value |= (uint8_t)((bits[byte * 8u + bit] & 1u) << bit);
        fprintf(stderr, "%02X", value);
    }
    fputc('\n', stderr);
}

static void expect_packed(const char *name, const uint8_t *actual,
                          const uint8_t *packed, unsigned nbits)
{
    for (unsigned k = 0; k < nbits; k++) {
        uint8_t expected = (uint8_t)((packed[k >> 3] >> (k & 7u)) & 1u);
        if (actual[k] != expected) {
            fprintf(stderr, "FAIL %s bit %u: got %u expected %u\n",
                    name, k, actual[k], expected);
            dump_packed(name, actual, nbits);
            failures++;
            return;
        }
    }
}

static void check_a5_1(void)
{
    /* Independent known answers from libosmocore tests/a5/a5_test.c. */
    static const uint8_t kc[8] = {0x01,0x23,0x45,0x67,0x89,0xab,0xcd,0xef};
    static const uint8_t streams[2][15] = {
        {0xcb,0xa2,0x55,0x76,0x17,0x5d,0x3b,0x1c,0x7b,0x2f,0x29,0xa8,0xc1,0xb6,0x00},
        {0xd9,0x03,0x5e,0x0f,0x2a,0xec,0x13,0x9a,0x05,0xd4,0xa8,0x7b,0xb1,0x64,0x80},
    };
    const uint8_t payload[114] = {0};
    uint8_t clear[148], expected[148], actual[148], wrong[148];
    gsm_normal_burst_steal(payload, 5, 0, 1, clear);

    for (unsigned dir = 0; dir < 2; ++dir) {
        memcpy(expected, clear, sizeof expected);
        for (unsigned bit = 0; bit < 114; ++bit)
            expected[bit < 57u ? 3u + bit : 31u + bit] =
                (streams[dir][bit / 8u] >> (7u - bit % 8u)) & 1u;
        memcpy(actual, clear, sizeof actual);
        gsm_a5_1_normal_burst(actual, kc, 123456u, dir);
        if (memcmp(expected, actual, sizeof actual) != 0) {
            fprintf(stderr, "FAIL A5/1 direction %u known answer or burst layout\n", dir);
            ++failures;
        }
        memcpy(wrong, actual, sizeof wrong);
        gsm_a5_1_normal_burst(wrong, kc, 123457u, dir);
        if (memcmp(wrong, clear, sizeof wrong) == 0) {
            fprintf(stderr, "FAIL A5/1 direction %u accepted wrong frame\n", dir);
            ++failures;
        }
        uint8_t wrong_kc[8];
        memcpy(wrong_kc, kc, sizeof wrong_kc);
        wrong_kc[3] ^= 1u;
        memcpy(wrong, actual, sizeof wrong);
        gsm_a5_1_normal_burst(wrong, wrong_kc, 123456u, dir);
        if (memcmp(wrong, clear, sizeof wrong) == 0) {
            fprintf(stderr, "FAIL A5/1 direction %u accepted wrong key\n", dir);
            ++failures;
        }
        /* An absolute frame from the next hyperframe has the same COUNT. */
        gsm_a5_1_normal_burst(actual, kc, 123456u + 2715648u, dir);
        if (memcmp(actual, clear, sizeof actual) != 0) {
            fprintf(stderr, "FAIL A5/1 direction %u round trip across hyperframe\n", dir);
            ++failures;
        }
    }
}

int main(void)
{
    uint8_t info[184], uncoded[228], coded[456], interleaved[4][114];
    uint8_t wrapper[4][114], burst[148];

    check_a5_1();
    gsm_bcch_encode_stages(xcch_si3_l2, info, uncoded, coded, interleaved);
    expect_packed("info184", info, xcch_si3_info184, 184);
    expect_packed("uncoded228", uncoded, xcch_si3_uncoded228, 228);
    expect_packed("coded456", coded, xcch_si3_coded456, 456);
    for (unsigned b = 0; b < 4; b++) {
        char name[32];
        snprintf(name, sizeof name, "interleaved[%u]", b);
        expect_packed(name, interleaved[b], xcch_si3_interleaved[b], 114);
    }

    /* Endianness contract: Nokia's ARM/bus is big-endian, while TS 45.003
     * pbit expansion is LSB-first within each already-addressed L2 octet. */
    static const uint8_t first_49_lsb[8] = {1,0,0,1,0,0,1,0};
    if (memcmp(info, first_49_lsb, sizeof first_49_lsb)) {
        fprintf(stderr, "FAIL L2 bit order: 0x49 was not expanded LSB-first\n");
        failures++;
    }
    for (unsigned k = 0; k < 184; k++) {
        uint8_t roundtrip = (uint8_t)((xcch_si3_l2[k >> 3] >> (k & 7u)) & 1u);
        if (info[k] != roundtrip) {
            fprintf(stderr, "FAIL L2 byte/bit boundary at bit %u\n", k);
            failures++;
            break;
        }
    }

    gsm_bcch_encode(xcch_si3_l2, wrapper);
    if (memcmp(wrapper, interleaved, sizeof wrapper)) {
        fprintf(stderr, "FAIL gsm_bcch_encode wrapper differs from staged encoder\n");
        failures++;
    }

    for (unsigned b = 0; b < 4; b++) {
        char name[32];
        gsm_normal_burst(interleaved[b], 5, burst);
        snprintf(name, sizeof name, "burst[%u]", b);
        expect_packed(name, burst, xcch_si3_bursts[b], 148);
        if (burst[60] != 1 || burst[87] != 1) {
            fprintf(stderr, "FAIL burst[%u] xCCH flags: hl=%u hu=%u\n",
                    b, burst[60], burst[87]);
            failures++;
        }
    }

    {
        uint8_t facch[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];
        uint8_t facch_info[184], facch_uncoded[228], facch_coded[456];
        uint8_t facch_staged[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];

        gsm_facch_encode(xcch_si3_l2, facch);
        gsm_facch_encode_stages(xcch_si3_l2, facch_info, facch_uncoded,
                                facch_coded, facch_staged);
        if (memcmp(facch, facch_staged, sizeof facch) != 0) {
            fprintf(stderr, "FAIL FACCH wrapper differs from staged encoder\n");
            failures++;
        }
        for (unsigned b = 0; b < GSM_FACCH_BURSTS; b++) {
            unsigned half = b / 4u;
            for (unsigned j = 0; j < 57u; j++) {
                unsigned selected = 2u * j + half;
                unsigned untouched = 2u * j + (half ^ 1u);
                if (facch[b][selected] > 1u || facch[b][untouched] != 0u) {
                    fprintf(stderr,
                            "FAIL FACCH burst[%u] half placement at j=%u\n",
                            b, j);
                    failures++;
                    b = GSM_FACCH_BURSTS;
                    break;
                }
            }
        }

        gsm_normal_burst_steal(facch[0], 5, 0u, 1u, burst);
        if (burst[60] != 0u || burst[87] != 1u ||
            memcmp(burst + 3u, facch[0], 57u) != 0 ||
            memcmp(burst + 88u, facch[0] + 57u, 57u) != 0) {
            fprintf(stderr, "FAIL explicit normal-burst stealing flags\n");
            failures++;
        }
        gsm_normal_burst_with_stealing(facch[0], 5, 1u, 0u, burst);
        if (burst[60] != 1u || burst[87] != 0u) {
            fprintf(stderr, "FAIL normal-burst stealing alias\n");
            failures++;
        }
    }

    {
        uint8_t d[GSM_TCH_FS_SPEECH_BITS], p[3];
        uint8_t u[GSM_TCH_FS_UNCODED_BITS];
        uint8_t c[GSM_TCH_FS_CODED_BITS];
        uint8_t tch[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
        uint8_t tch_wrapper[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
        uint8_t physical[GSM_TCH_FS_BURST_BITS];
        uint8_t bad_codec[GSM_TCH_FS_CODEC_BYTES];
        uint8_t decoded_codec[GSM_TCH_FS_CODEC_BYTES];
        GsmTchFsDecodeStats decode_stats;

        if (!gsm_tch_fs_encode_stages(gsm_tch_fs_silence_frame, d, p, u, c,
                                      tch) ||
            !gsm_tch_fs_encode(gsm_tch_fs_silence_frame, tch_wrapper)) {
            fprintf(stderr, "FAIL canonical GSM-FR silence frame rejected\n");
            failures++;
        } else if (memcmp(tch, tch_wrapper, sizeof tch) != 0) {
            fprintf(stderr, "FAIL TCH/FS wrapper differs from staged encoder\n");
            failures++;
        }

        memcpy(bad_codec, gsm_tch_fs_silence_frame, sizeof bad_codec);
        bad_codec[0] = 0;
        if (gsm_tch_fs_encode(bad_codec, tch_wrapper)) {
            fprintf(stderr, "FAIL invalid GSM-FR signature accepted\n");
            failures++;
        }

        /* Fixed stage hashes for the TS 46.011 table-1 silence frame.  These
         * make the codec-bit ordering, CRC, convolutional code, and diagonal
         * interleave independently visible rather than testing only a final
         * waveform. */
        static const uint32_t expected_hashes[5] = {
            0xCE6760A3u, 0x4AB0F7B7u, 0xA1B31C54u,
            0xF5E826E1u, 0xEC7CA767u,
        };
        const uint32_t hashes[5] = {
            fnv1a_bits(d, sizeof d),
            fnv1a_bits(p, sizeof p),
            fnv1a_bits(u, sizeof u),
            fnv1a_bits(c, sizeof c),
            fnv1a_bits(&tch[0][0], sizeof tch),
        };
        static const char *const stage_names[5] = {
            "d260", "p3", "u189", "c456", "i8x114"
        };
        for (unsigned k = 0; k < 5u; k++) {
            if (hashes[k] != expected_hashes[k]) {
                fprintf(stderr,
                        "FAIL TCH/FS %s FNV-1a: got %08X expected %08X\n",
                        stage_names[k], hashes[k], expected_hashes[k]);
                failures++;
            }
        }

        /* Independent CRC-3 spot vector.  Flipping RTP serial bit 0 flips
         * d(0); for g(D)=D^3+D+1, init=0 and final remainder 111, this
         * changes the silence frame's parity from 000 to 011.  This catches
         * a dead polynomial-feedback branch even if stage hashes are
         * accidentally regenerated from the implementation under test. */
        {
            uint8_t crc_codec[GSM_TCH_FS_CODEC_BYTES];

            memcpy(crc_codec, gsm_tch_fs_silence_frame, sizeof crc_codec);
            crc_codec[0] ^= 0x08u;
            if (!gsm_tch_fs_encode_stages(crc_codec, d, p, u, c, tch) ||
                p[0] != 0u || p[1] != 1u || p[2] != 1u) {
                fprintf(stderr,
                        "FAIL TCH/FS CRC-3 one-bit vector: got %u%u%u "
                        "expected 011\n", p[0], p[1], p[2]);
                failures++;
            }
            /* Restore the canonical fixture for the structural checks below. */
            if (!gsm_tch_fs_encode_stages(gsm_tch_fs_silence_frame,
                                           d, p, u, c, tch)) {
                fprintf(stderr, "FAIL canonical GSM-FR silence restore\n");
                failures++;
            }
        }

        for (unsigned k = 0; k <= 90u; k++) {
            if (u[k] != d[2u * k] || u[184u - k] != d[2u * k + 1u]) {
                fprintf(stderr, "FAIL TCH/FS class-I reorder at k=%u\n", k);
                failures++;
                break;
            }
        }
        if (memcmp(u + 91u, p, sizeof p) != 0 ||
            u[185] != 0u || u[186] != 0u || u[187] != 0u || u[188] != 0u) {
            fprintf(stderr, "FAIL TCH/FS parity/tail placement\n");
            failures++;
        }
        if (memcmp(c + 378u, d + GSM_TCH_FS_CLASS1_BITS,
                   GSM_TCH_FS_SPEECH_BITS - GSM_TCH_FS_CLASS1_BITS) != 0) {
            fprintf(stderr, "FAIL TCH/FS class-II placement\n");
            failures++;
        }

        for (unsigned k = 0; k < GSM_TCH_FS_CODED_BITS; k++) {
            unsigned b = k & 7u;
            unsigned j = 2u * ((49u * k) % 57u) + (b >> 2);
            if (tch[b][j] != c[k] || tch[b][j ^ 1u] != 0u) {
                fprintf(stderr,
                        "FAIL TCH/FS diagonal interleave k=%u b=%u j=%u\n",
                        k, b, j);
                failures++;
                break;
            }
        }

        /* One air burst carries the even half of frame n and odd half of
         * frame n-1.  Repeating the fixture lets us compose all four phases
         * without a startup special case. */
        for (unsigned phase = 0; phase < 4u; phase++) {
            for (unsigned j = 0; j < GSM_TCH_FS_BURST_BITS; j++)
                physical[j] = (uint8_t)(tch[phase][j] |
                                        tch[phase + 4u][j]);
            gsm_normal_burst_steal(physical, 5u, 0u, 0u, burst);
            if (burst[60] != 0u || burst[87] != 0u) {
                fprintf(stderr,
                        "FAIL TCH/FS speech stealing flags phase=%u\n", phase);
                failures++;
                break;
            }
        }

        memset(&decode_stats, 0xA5, sizeof decode_stats);
        if (gsm_tch_fs_decode(tch, decoded_codec, &decode_stats) !=
                GSM_TCH_FS_DECODE_OK ||
            memcmp(decoded_codec, gsm_tch_fs_silence_frame,
                   sizeof decoded_codec) != 0 ||
            decode_stats.bit_errors != 0u ||
            decode_stats.tail_errors != 0u ||
            decode_stats.crc_errors != 0u) {
            fprintf(stderr, "FAIL TCH/FS silence encode/decode round trip\n");
            failures++;
        }

        /* The decoder consumes only the parity owned by each diagonal row;
         * adjacent-frame bits in the complementary half must be ignored. */
        for (unsigned b = 0; b < GSM_TCH_FS_BURSTS; ++b)
            for (unsigned j = (b >> 2) ^ 1u;
                 j < GSM_TCH_FS_BURST_BITS; j += 2u)
                tch[b][j] = (uint8_t)((b + j) & 1u);
        if (gsm_tch_fs_decode(tch, decoded_codec, &decode_stats) !=
                GSM_TCH_FS_DECODE_OK ||
            memcmp(decoded_codec, gsm_tch_fs_silence_frame,
                   sizeof decoded_codec) != 0) {
            fprintf(stderr, "FAIL TCH/FS adjacent diagonal isolation\n");
            failures++;
        }
    }

    if (failures)
        return 1;
    puts("gsm_dl: SI3 xCCH + FACCH + TCH/FS reference stages PASS");
    return 0;
}
