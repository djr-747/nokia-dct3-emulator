#include "hw/cobba/cobba_rf_sch.h"
#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/l1/gsm_ul.h"

#include <assert.h>
#include <ctype.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WINDOW_QS 992u
#define BURST_SAMPLES (GSM_GMSK_NORMAL_BURST_BITS * 2u)

static void serialize_burst(const uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS],
                            uint32_t phase, unsigned orientation,
                            int16_t serialized[COBBA_RF_SCH_BURST_QS])
{
    static CobbaRadio radio = { .acquisition.sch_capture_armed = 1u };
    static CobbaHandset handset;
    int16_t wave[336][2];

    rf_gmsk_laurent_2sps_at_qs(&radio, &handset, bits, phase & 1u, wave);
    for (unsigned n = 0u; n < BURST_SAMPLES; ++n) {
        int16_t i = wave[n][0], q = wave[n][1];
        int16_t ri, rq;
        static const int16_t cosine[8] = {
            32767, 30274, 23170, 12540, 0, -12540, -23170, -30274
        };
        static const int16_t sine[8] = {
            0, 12540, 23170, 30274, 32767, 30274, 23170, 12540
        };
        switch (orientation & 7u) {
        case 0: serialized[2u * n] = i;  serialized[2u * n + 1u] = q;  break;
        case 1: serialized[2u * n] = (int16_t)-q; serialized[2u * n + 1u] = i; break;
        case 2: serialized[2u * n] = (int16_t)-i; serialized[2u * n + 1u] = (int16_t)-q; break;
        case 3: serialized[2u * n] = q;  serialized[2u * n + 1u] = (int16_t)-i; break;
        case 4: serialized[2u * n] = i;  serialized[2u * n + 1u] = (int16_t)-q; break;
        case 5: serialized[2u * n] = q;  serialized[2u * n + 1u] = i;  break;
        case 6: serialized[2u * n] = (int16_t)-i; serialized[2u * n + 1u] = q; break;
        default: serialized[2u * n] = (int16_t)-q; serialized[2u * n + 1u] = (int16_t)-i; break;
        }
        ri = serialized[2u * n];
        rq = serialized[2u * n + 1u];
        {
            unsigned rotation = (phase >> 4) & 7u;
            serialized[2u * n] = (int16_t)(((int32_t)ri * cosine[rotation] -
                                             (int32_t)rq * sine[rotation]) >> 15);
            serialized[2u * n + 1u] = (int16_t)(((int32_t)ri * sine[rotation] +
                                                 (int32_t)rq * cosine[rotation]) >> 15);
        }
    }
}

static void put_burst(int16_t *window, size_t window_qs, size_t offset,
                      const uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS],
                      uint32_t phase, unsigned orientation)
{
    int16_t serialized[COBBA_RF_SCH_BURST_QS];
    assert(offset + COBBA_RF_SCH_BURST_QS <= window_qs);
    serialize_burst(bits, phase, orientation, serialized);
    memcpy(window + offset, serialized, sizeof serialized);
}

static void test_generated_sch_offsets_and_orientations(void)
{
    static const size_t offsets[] = { 0u, 1u, 2u, 3u, 37u, 151u, 400u };
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];

    for (unsigned orientation = 0u; orientation < 8u; ++orientation) {
        int16_t window[WINDOW_QS] = { 0 };
        CobbaRfSchMatch match;
        uint8_t sliced[GSM_GMSK_NORMAL_BURST_BITS];
        const uint32_t expected_fn = 12343u + 51u * orientation;
        const uint8_t expected_bsic = (uint8_t)(17u + orientation);
        uint32_t fn;
        uint8_t bsic;
        size_t offset = offsets[orientation % (sizeof offsets / sizeof offsets[0])];
        gsm_sch_burst(expected_fn, expected_bsic, bits);
        put_burst(window, WINDOW_QS, offset, bits,
                  0x12345678u + orientation * 0x1020304u, orientation);
        assert(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
               COBBA_RF_SCH_MATCH);
        assert(match.burst_offset_qs + 3u >= offset &&
               offset + 3u >= match.burst_offset_qs);
        assert(match.confidence_q15 >= 22000u);
        assert(match.margin_q15 >= 2048u);
        cobba_rf_sch_slice(window + match.burst_offset_qs, &match, sliced);
        assert(gsm_sch_decode_burst(sliced, &fn, &bsic, NULL));
        assert(fn == expected_fn && bsic == expected_bsic);
    }
}

static void test_bad_sch_parity(void)
{
    uint8_t uncoded[35], bsic;
    uint32_t fn;
    gsm_sch_uncoded(878u, 5u, uncoded);
    assert(gsm_sch_decode_info(uncoded, &fn, &bsic));
    uncoded[25] ^= 1u;
    assert(!gsm_sch_decode_info(uncoded, &fn, &bsic));
}

static void test_non_sch_and_bad_windows(void)
{
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t window[WINDOW_QS] = { 0 };
    CobbaRfSchMatch match;

    gsm_fcch_burst(bits);
    put_burst(window, WINDOW_QS, 127u, bits, 0x76543210u, 0u);
    assert(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
           COBBA_RF_SCH_NO_MATCH);

    memset(window, 0, sizeof window);
    {
        uint8_t data[114] = { 0 };
        gsm_normal_burst(data, 5u, bits);
    }
    put_burst(window, WINDOW_QS, 127u, bits, 0x76543210u, 0u);
    assert(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
           COBBA_RF_SCH_NO_MATCH);

    memset(window, 0, sizeof window);
    assert(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
           COBBA_RF_SCH_NO_MATCH);
    gsm_sch_burst(99u, 4u, bits);
    put_burst(window, WINDOW_QS, 100u, bits, 0u, 0u);
    for (unsigned i = 0u; i < WINDOW_QS; ++i)
        window[i] = (int16_t)(window[i] / 2048);
    assert(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
           COBBA_RF_SCH_NO_MATCH);
    assert(cobba_rf_sch_classify_qs(window, COBBA_RF_SCH_BURST_QS - 1u,
                                   &match) == COBBA_RF_SCH_NO_MATCH);

    {
        uint32_t state = 0x6d2b79f5u;
        for (unsigned i = 0u; i < WINDOW_QS; ++i) {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            window[i] = (int16_t)(state >> 16);
        }
        assert(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
               COBBA_RF_SCH_NO_MATCH);
    }
}

static void test_ambiguous_equal_bursts(void)
{
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t window[1200u] = { 0 };
    CobbaRfSchMatch match;

    gsm_sch_burst(999u, 3u, bits);
    put_burst(window, 1200u, 0u, bits, 0x11223344u, 0u);
    put_burst(window, 1200u, 600u, bits, 0x11223344u, 0u);
    assert(cobba_rf_sch_classify_qs(window, 1200u, &match) ==
           COBBA_RF_SCH_NO_MATCH);
}

/* Exercise the same Laurent waveform and ADC seams as the BTS SCH branch. */
static void test_production_laurent_sch(void)
{
    enum { PLACE_QS = 56u };
    static CobbaRadio radio = { .acquisition.sch_capture_armed = 1u };
    static CobbaHandset handset = {
        .rx_gain_valid = 1u, .rx_gain_q15 = 32768u
    };
    uint8_t bits[GSM_GMSK_NORMAL_BURST_BITS];
    int16_t wave[336][2];
    int16_t window[WINDOW_QS] = { 0 };
    CobbaRfSchMatch match;

    gsm_sch_burst(12345u, 17u, bits);
    rf_gmsk_laurent_2sps(&radio, &handset, bits, wave);

    for (unsigned n = 0u; n < 336u; ++n) {
        int16_t iq[2] = { wave[n][0], wave[n][1] };
        for (unsigned component = 0u; component < 2u; ++component) {
            int32_t analog = ((int32_t)iq[component] * 16384) >> 15;
            window[PLACE_QS + 2u * n + component] =
                cobba_rf_adc_scale(&handset, analog);
        }
    }
    assert(cobba_rf_sch_classify_qs(window, WINDOW_QS, &match) ==
           COBBA_RF_SCH_MATCH);
    assert(match.confidence_q15 >= 22000u);
    assert(match.margin_q15 >= 2048u);
    assert(match.burst_offset_qs >= PLACE_QS - 3u &&
           match.burst_offset_qs <= PLACE_QS + 3u);
}

static int classify_tsv(FILE *input)
{
    int16_t window[4096u];
    char line[512];
    uint64_t previous_qs = 0u;
    unsigned count = 0u;
    int have_previous = 0;
    char expected_lane = 0;
    CobbaRfSchMatch match;

    while (fgets(line, sizeof line, input)) {
        char *field[4];
        char *cursor;
        unsigned long long qs;
        unsigned long word;
        unsigned fields = 0u;
        if (!isdigit((unsigned char)line[0]))
            continue;
        cursor = strtok(line, "\t\r\n");
        while (cursor && fields < 4u) {
            field[fields++] = cursor;
            cursor = strtok(NULL, "\t\r\n");
        }
        if (fields != 4u || count >= 4096u)
            return 2;
        qs = strtoull(field[1], NULL, 10);
        word = strtoul(field[2], NULL, 16);
        if ((strcmp(field[3], "I") != 0 && strcmp(field[3], "Q") != 0) ||
            (have_previous && (qs != previous_qs + 1u ||
                               field[3][0] != expected_lane)))
            return 2;
        window[count++] = (int16_t)(uint16_t)word;
        previous_qs = (uint64_t)qs;
        expected_lane = field[3][0] == 'I' ? 'Q' : 'I';
        have_previous = 1;
    }
    if (count != WINDOW_QS)
        return 2;
    CobbaRfSchResult result = cobba_rf_sch_classify_qs(window, count, &match);
    printf("result=%d start_qs=%zu confidence_q15=%u margin_q15=%u "
           "orientation=%u sample_phase=%u\n", result,
           match.burst_offset_qs, match.confidence_q15, match.margin_q15,
           match.orientation, match.sample_phase);
    return result == COBBA_RF_SCH_MATCH ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc == 2) {
        FILE *input = strcmp(argv[1], "-") == 0 ? stdin : fopen(argv[1], "r");
        int result;
        if (!input) return 2;
        result = classify_tsv(input);
        if (input != stdin) fclose(input);
        return result;
    }
    test_generated_sch_offsets_and_orientations();
    test_bad_sch_parity();
    test_non_sch_and_bad_windows();
    test_ambiguous_equal_bursts();
    test_production_laurent_sch();
    puts("cobba RF SCH classifier: OK");
    return 0;
}
