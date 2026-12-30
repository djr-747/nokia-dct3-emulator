/* Pure A2a RF route contract: selected image protocol chooses the command
 * grammar; board topology is consumed downstream and cannot mask ROM4/ROM6. */
#include <stdio.h>
#include <string.h>

#include "dsp54_rf_edge_contract.h"
#include "dsp54_rf_synth.h"

static int failures;
static int passes;

static void expect(const char *label, Dsp54RfSynthRoute got,
                   Dsp54RfSynthRoute want)
{
    if (got != want) {
        fprintf(stderr, "FAIL %s: got %d want %d\n", label, got, want);
        failures++;
    } else
        passes++;
}

static void expect_p04_result(const char *label, Dsp54RfProtocol protocol,
                              Dsp54RfP04Outcome want_outcome)
{
    Dsp54RfP04Result got = dsp54_rf_p04_result(protocol, 0x0032u);

    if (got.outcome != want_outcome || !got.tick_preflight) {
        fprintf(stderr, "FAIL %s: got %d/%u want %d/1\n", label,
                got.outcome, got.tick_preflight, want_outcome);
        failures++;
    } else
        passes++;
}

static void expect_action(const char *label, Dsp54RfSynthAction got,
                           Dsp54RfSynthActionKind want, uint16_t channel)
{
    if (got.kind != want || got.channel != channel) {
        fprintf(stderr, "FAIL %s: got %d/%u want %d/%u\n", label,
                got.kind, got.channel, want, channel);
        failures++;
    } else
        passes++;
}

static void expect_hagar_decode(const char *label, uint16_t lo,
                                int want_valid, uint16_t want_channel)
{
    uint16_t channel = 0xA55Au;
    int got_valid = dsp54_rf_synth_decode_hagar_rt(
        lo, DSP54_HAGAR_RT_TAG, DSP54_HAGAR_X7F, DSP54_HAGAR_XD4,
        &channel);

    if (got_valid != want_valid ||
        (want_valid && channel != want_channel) ||
        (!want_valid && channel != 0xA55Au)) {
        fprintf(stderr, "FAIL %s: got valid=%d channel=%04x want %d/%04x\n",
                label, got_valid, channel, want_valid, want_channel);
        failures++;
    } else
        passes++;
}

static void test_rom6_inverse_unique_only(void)
{
    /* Forward-constructed overlap words for GSM 0..24 / even DCS 836..884.
     * Every word has two valid arithmetic candidates and must stay opaque. */
    static const uint16_t ambiguous_p31[] = {
        0x48C6u, 0x48C8u, 0x48CAu, 0x48CCu, 0x48CEu,
        0x48D0u, 0x48D2u, 0x48D4u, 0x48D6u, 0x48D8u,
        0x48DAu, 0x48DCu, 0x48DEu, 0x48E0u, 0x48E2u,
        0x48E4u, 0x4926u, 0x4928u, 0x492Au, 0x492Cu,
        0x492Eu, 0x4930u, 0x4932u, 0x4934u, 0x4936u,
    };
    size_t i;

    for (i = 0; i < sizeof ambiguous_p31 / sizeof ambiguous_p31[0]; i++) {
        char label[48];
        snprintf(label, sizeof label, "ambiguous ROM6 P31=%04x",
                 ambiguous_p31[i]);
        expect_hagar_decode(label, ambiguous_p31[i], 0, 0u);
    }

    /* Independent pinned forward examples: GSM 25/38 and DCS 700 are each
     * unique under the current inverse candidates. */
    expect_hagar_decode("unique GSM ch25", 0x4938u, 1, 25u);
    expect_hagar_decode("unique GSM ch38", 0x4952u, 1, 38u);
    expect_hagar_decode("unique DCS ch700", 0x47BEu, 1, 700u);
    expect_hagar_decode("unique DCS ch885", 0x4937u, 1, 885u);
    /* The common 4400/config0208 PCS inverse is value-0x23B3, bounded to
     * the proven PCS raster 512..810. Include the exact 8290 ARFCN586 tuple. */
    expect_hagar_decode("unique PCS ch586", 0x4BBDu, 1, 586u);
    expect_hagar_decode("unique PCS ch752", 0x4CE3u, 1, 752u);
    expect_hagar_decode("unique PCS ch755", 0x4D26u, 1, 755u);
    expect_hagar_decode("unique PCS ch810", 0x4D5Du, 1, 810u);
    expect_hagar_decode("PCS past upper bound rejected", 0x4D5Eu, 0, 0u);
    for (uint16_t lo = 0x4D26u; lo <= 0x4D5Du; ++lo) {
        uint16_t channel = UINT16_MAX;
        if (!dsp54_rf_synth_decode_hagar_rt(
                lo, DSP54_HAGAR_RT_TAG, DSP54_HAGAR_X7F,
                DSP54_HAGAR_XD4, &channel) ||
            channel != (uint16_t)(755u + (lo - 0x4D26u))) {
            fprintf(stderr, "FAIL PCS monotonic tuple %04x -> %u\n",
                    lo, (unsigned)channel);
            failures++;
        } else
            passes++;
    }
}

static void test_rom4_actions(void)
{
    Dsp54RfSynthSelector selector = {
        .tx_offset = 5050u,
        .tx_channel = 1u,
        .tx_flags_a = 0u,
        .tx_flags_b = 0u,
        .rx_channel = 1u,
        .available = 1u,
        .rx_available = 1u,
    };
    Dsp54RfSynthSelector saved;

    memcpy(&saved, &selector, sizeof saved);
    expect_action("ROM4 legacy RX ch1",
        dsp54_rf_synth_rom4_action(RF_SYNTH_LEGACY, 0u, 0x2727u,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 1u);
    expect_action("ROM4 dual TX formula consumes",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
    expect_action("band reselect ignores TX selector",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_BAND_RESELECT,
            &selector), DSP54_RF_SYNTH_ACTION_RX_TUNE, 11u);
    if (memcmp(&selector, &saved, sizeof selector) != 0) {
        fprintf(stderr, "FAIL ROM4 action mutated selector\n");
        failures++;
    } else
        passes++;

    selector.rx_available = 0u;
    expect_action("TX formula does not need a receiver",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
    selector.tx_offset = 5040u;
    selector.tx_channel = 0u;
    selector.rx_channel = 0u;
    expect_action("absent receiver cannot establish camped TX",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF71_187, 0u, 0x27ACu,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_UNTUNE, 0u);
    selector = saved;

    /* The legacy 5110 formula ties on ch1, so RX wins even with TX flags. */
    selector.tx_offset = 5030u;
    expect_action("legacy RX/TX formula tie preserves RX",
        dsp54_rf_synth_rom4_action(RF_SYNTH_LEGACY, 0u, 0x2727u,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 1u);
    /* The 6110 camped RACH pair would otherwise RX-decode ch60. */
    expect_action("6110 camped TX preserves serving receiver",
        dsp54_rf_synth_rom4_action(RF_SYNTH_LEGACY, 0u, 0x27A2u,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_CAMPED_TX_CONSUME, 0u);
    selector.rx_channel = 2u;
    expect_action("off-camp legacy pair remains RX tune",
        dsp54_rf_synth_rom4_action(RF_SYNTH_LEGACY, 0u, 0x27A2u,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 60u);

    selector.rx_channel = 1u;
    selector.tx_offset = 5040u;
    /* 6150's UNKNOWN topology does not exclude its selected ROM4 grammar. */
    expect_action("6150 camped TX on DCS-side control remains consumed",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0u, 0x27ACu,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_CAMPED_TX_CONSUME, 0u);
    expect_action("invalid dual RX untunes without selector",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF71_187, 0x0010u,
            0x2727u, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, NULL),
        DSP54_RF_SYNTH_ACTION_RX_UNTUNE, 0u);
    expect_action("invalid dual band reselect untunes",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF71_187, 0x0010u,
            0x2727u, 0x0030u, DSP54_RF_SYNTH_COMMAND_BAND_RESELECT,
            &selector), DSP54_RF_SYNTH_ACTION_RX_UNTUNE, 0u);

    /* Each invalid selector must preserve the valid RX result. */
    selector = saved;
    selector.tx_flags_a = 0x0200u;
    expect_action("RX flag A rejects TX classification",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 11u);
    selector = saved;
    selector.tx_flags_b = 0x1000u;
    expect_action("RX flag B rejects TX classification",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 11u);
    selector = saved;
    selector.tx_channel = 512u;
    selector.rx_channel = 512u;
    expect_action("6150 DCS formatter TX pair leaves the receive tune",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0020u,
            0x260Cu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
    expect_action("6150 following DCS RX pair selects ARFCN 512",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0020u,
            0x4E07u, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 512u);
    selector.tx_flags_a = 0x0200u;
    expect_action("6150 RX selector does not accept DCS TX encoding",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0020u,
            0x260Cu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_UNTUNE, 0u);
    selector = saved;
    selector.tx_channel = 0u;
    selector.rx_channel = 512u;
    expect_action("6150 DCS acquisition consumes its preceding GSM runt",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0020u,
            0x273Au, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
    selector = saved;
    selector.tx_offset = 1u;
    expect_action("invalid TX offset preserves RX",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 11u);
    selector = saved;
    selector.tx_channel = 1024u;
    expect_action("invalid TX channel preserves RX",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 11u);
    selector = saved;
    selector.available = 0u;
    expect_action("absent selector preserves RX",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 11u);

    /* Captured NSK/NSB channel-zero runts are consumed, not receiver tunes. */
    selector = saved;
    selector.tx_offset = 6039u;
    selector.tx_channel = 0u;
    selector.rx_channel = 512u;
    expect_action("NSK N6039 TX runt consumes",
        dsp54_rf_synth_rom4_action(RF_SYNTH_NSK, 0u, 0x2F17u,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
    selector.tx_offset = 6739u;
    expect_action("NSB N6739 TX runt consumes",
        dsp54_rf_synth_rom4_action(RF_SYNTH_NSB, 0u, 0x3493u,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
    expect_action("non-channel NSB pair leaves receiver alone",
        dsp54_rf_synth_rom4_action(RF_SYNTH_NSB, 0u, 0x3320u,
            0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, &selector),
        DSP54_RF_SYNTH_ACTION_NONE, 0u);
}

static void expect_rom6_candidates(const char *label, uint16_t lo,
                                   uint8_t valid_mask, uint16_t gsm,
                                   uint16_t dcs)
{
    Dsp54Rom6PllCandidates got = dsp54_rf_synth_rom6_candidates(
        lo, DSP54_HAGAR_RT_TAG, DSP54_HAGAR_X7F, DSP54_HAGAR_XD4);

    if (got.valid_mask != valid_mask || got.gsm_channel != gsm ||
        got.dcs_channel != dcs) {
        fprintf(stderr,
                "FAIL %s: mask=%u GSM=%u DCS=%u want %u/%u/%u\n",
                label, got.valid_mask, got.gsm_channel, got.dcs_channel,
                valid_mask, gsm, dcs);
        failures++;
    } else
        passes++;
}

static void expect_rom6_result(const char *label, Dsp54Rom6SynthResult got,
                               Dsp54Rom6SynthStatus status,
                               Dsp54Rom6RxPath path, uint16_t channel)
{
    if (got.status != status || got.rx_path != path ||
        got.channel != channel) {
        fprintf(stderr,
                "FAIL %s: status=%d path=%d channel=%u want %d/%d/%u\n",
                label, got.status, got.rx_path, got.channel,
                status, path, channel);
        failures++;
    } else
        passes++;
}

static void test_rom6_candidate_space(void)
{
    unsigned collisions = 0u;
    unsigned gsm_base = 0u, gsm_egsm = 0u;
    unsigned dcs_base = 0u, dcs_egsm_alias = 0u;

    expect_rom6_candidates("GSM zero / DCS 836 collision", 0x48C6u,
        DSP54_ROM6_CANDIDATE_GSM | DSP54_ROM6_CANDIDATE_DCS, 0u, 836u);
    expect_rom6_candidates("GSM one / DCS 838 collision", 0x48C8u,
        DSP54_ROM6_CANDIDATE_GSM | DSP54_ROM6_CANDIDATE_DCS, 1u, 838u);
    expect_rom6_candidates("EGSM 975 / DCS 738 collision", 0x47E4u,
        DSP54_ROM6_CANDIDATE_GSM | DSP54_ROM6_CANDIDATE_DCS, 975u, 738u);

    /* Audit the entire representable low-word space so the signed EGSM range
     * and GSM-zero boundary cannot silently disappear from collision sets. */
    for (uint32_t low = 0u; low <= UINT16_MAX; ++low) {
        Dsp54Rom6PllCandidates c = dsp54_rf_synth_rom6_candidates(
            (uint16_t)low, DSP54_HAGAR_RT_TAG,
            DSP54_HAGAR_X7F, DSP54_HAGAR_XD4);
        if (c.valid_mask !=
            (DSP54_ROM6_CANDIDATE_GSM | DSP54_ROM6_CANDIDATE_DCS))
            continue;
        ++collisions;
        if (c.gsm_channel <= 24u && c.dcs_channel == 836u +
            2u * c.gsm_channel)
            ++gsm_base;
        else if (c.gsm_channel >= 975u && c.gsm_channel <= 1023u &&
                 c.dcs_channel == 738u + 2u * (c.gsm_channel - 975u))
            ++gsm_egsm;
        if (c.dcs_channel >= 836u && c.dcs_channel <= 884u &&
            !(c.dcs_channel & 1u))
            ++dcs_base;
        if (c.dcs_channel >= 738u && c.dcs_channel <= 834u &&
            !(c.dcs_channel & 1u))
            ++dcs_egsm_alias;
    }
    if (collisions != 74u || gsm_base != 25u || gsm_egsm != 49u ||
        dcs_base != 25u || dcs_egsm_alias != 49u) {
        fprintf(stderr,
                "FAIL complete ROM6 collision space: all=%u GSM=%u/%u "
                "DCS=%u/%u want 74/25/49/25/49\n",
                collisions, gsm_base, gsm_egsm, dcs_base, dcs_egsm_alias);
        failures++;
    } else
        passes++;
}

static void test_rom6_uploaded_profile(void)
{
    /* NPB-1BB and NAM-2 share the two path words but tune different bands. */
    uint16_t data[0x3f11] = {
        [0x3e7f] = 0x1243, [0x3ed4] = 0x23b3, [0x3f0f] = 0x0402, [0x3f10] = 0x0208,
    };
    const unsigned count = sizeof data / sizeof *data;
    const Dsp54Rom6RxProfile pcs = dsp54_rf_synth_rom6_profile(data, count);
    data[0x3ed4] = 0x2142;
    const Dsp54Rom6RxProfile dcs = dsp54_rf_synth_rom6_profile(data, count);
    if (pcs.high_base != DSP54_HAGAR_PCS_BASE || dcs.high_base != DSP54_HAGAR_XD4 ||
        pcs.gsm_path != 0x0402 || pcs.high_path != 0x0208 ||
        pcs.gsm_path != dcs.gsm_path || pcs.high_path != dcs.high_path ||
        dsp54_rf_synth_rom6_profile(data, count - 1).high_base) {
        fprintf(stderr, "FAIL ROM6 divider and switch profile\n");
        failures++;
    } else
        passes++;

    const unsigned offsets[] = {0x3e7f, 0x3ed4, 0x3f0f, 0x3f10};
    for (unsigned i = 0; i < sizeof offsets / sizeof *offsets; ++i) {
        const unsigned offset = offsets[i];
        const uint16_t saved = data[offset];
        data[offset] = i < 2 ? 0 : data[offsets[i == 2 ? 3 : 2]];
        const Dsp54Rom6RxProfile invalid = dsp54_rf_synth_rom6_profile(data, count);
        if (invalid.high_base || invalid.gsm_path || invalid.high_path) {
            fprintf(stderr, "FAIL invalid ROM6 profile field %u accepted\n", i);
            failures++;
        } else
            passes++;
        data[offset] = saved;
    }
}

static void test_rom6_delivered_configuration(void)
{
    static const uint16_t gsm_configs[] = {
        0x0002u, 0x0402u, 0x0422u, 0x0502u,
        0x0712u, 0x0C22u, 0x0C42u
    };
    static const uint16_t dcs_configs[] = {
        0x0008u, 0x0208u, 0x0218u, 0x0308u,
        0x2008u, 0x2018u, 0x2918u
    };
    static const uint16_t exact_gsm_no_match_configs[] = {
        0x0402u, 0x0502u, 0x0712u
    };
    static const struct {
        uint16_t pll_lo;
        uint16_t config;
        uint16_t channel;
        const char *label;
    } gsm_channel_cases[] = {
        { 0x48CEu, 0x0402u, 4u, "0402 selects GSM4" },
        { 0x48C6u, 0x0402u, 0u, "0402 selects GSM0" },
        { 0x48C6u, 0x0502u, 0u, "0502 selects GSM0" },
        { 0x492Cu, 0x0712u, 19u, "0712 selects GSM19" }
    };
    static const uint16_t near_miss_configs[] = {
        0x0212u, 0x0602u, 0x0812u, 0x0403u, 0x1422u,
        0x0F02u, 0x0C18u
    };
    Dsp54Rom6SynthState state = {0};
    Dsp54Rom6SynthState saved;
    Dsp54Rom6SynthResult result;
    char label[80];
    size_t i;

    if (!dsp54_rf_synth_rom6_deliver(&state, 0x48C8u,
                                     DSP54_HAGAR_RT_TAG, &result)) {
        fprintf(stderr, "FAIL ROM6 PLL command delivery not recognized\n");
        failures++;
    } else {
        expect_rom6_result("PLL first waits for receiver config", result,
            DSP54_ROM6_SYNTH_NO_CONFIG, DSP54_ROM6_RX_UNKNOWN, UINT16_MAX);
    }
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x0C22u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL ROM6 GSM config delivery not recognized\n");
        failures++;
    } else {
        expect_rom6_result("GSM config resolves committed overlap", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_GSM900, 1u);
    }
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x2018u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL ROM6 DCS config delivery not recognized\n");
        failures++;
    } else {
        expect_rom6_result("DCS config re-resolves committed overlap", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_DCS1800, 838u);
    }

    memset(&state, 0, sizeof state);
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x4D5Du,
                                     DSP54_HAGAR_RT_TAG, &result) ||
        !dsp54_rf_synth_rom6_deliver(&state, 0x0208u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL ROM6 PCS 4D5D/config0208 delivery\n");
        failures++;
    } else {
        expect_rom6_result("PCS config resolves 4D5D as 810", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_DCS1800, 810u);
    }

    memset(&state, 0, sizeof state);
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x46CCu,
                                     DSP54_HAGAR_RT_TAG, &result) ||
        !dsp54_rf_synth_rom6_deliver(&state, 0x0208u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL ROM6 DCS 46CC/config0208 delivery\n");
        failures++;
    } else {
        expect_rom6_result("DCS config keeps 46CC as 586", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_DCS1800, 586u);
    }

    memset(&state, 0, sizeof state);
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x0C22u, 0x4A80u, &result) ||
        result.status != DSP54_ROM6_SYNTH_NO_PLL) {
        fprintf(stderr, "FAIL ROM6 config before PLL remains untuned\n");
        failures++;
    } else
        passes++;
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x47E4u,
                                     DSP54_HAGAR_RT_TAG, &result)) {
        fprintf(stderr, "FAIL ROM6 EGSM PLL delivery not recognized\n");
        failures++;
    } else {
        expect_rom6_result("GSM config resolves EGSM975 collision", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_GSM900, 975u);
    }
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x2018u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL ROM6 reselect config not recognized\n");
        failures++;
    } else {
        expect_rom6_result("DCS config re-resolves EGSM PLL", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_DCS1800, 738u);
    }

    saved = state;
    if (dsp54_rf_synth_rom6_deliver(&state, 0x48C8u, 0x4480u, &result) ||
        memcmp(&state, &saved, sizeof state) != 0) {
        fprintf(stderr, "FAIL unknown ROM6 tag changed delivered synth state\n");
        failures++;
    } else
        passes++;
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x1422u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL unknown 4A80 configuration was not delivered\n");
        failures++;
    } else {
        expect_rom6_result("unknown config invalidates tune result", result,
            DSP54_ROM6_SYNTH_UNKNOWN_CONFIG, DSP54_ROM6_RX_UNKNOWN,
            UINT16_MAX);
    }

    memset(&state, 0, sizeof state);
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x48E8u,
                                     DSP54_HAGAR_RT_TAG, &result) ||
        !dsp54_rf_synth_rom6_deliver(&state, 0x0C22u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL invalid packed PLL delivery was not recorded\n");
        failures++;
    } else {
        expect_rom6_result("invalid PLL packing stays unresolved", result,
            DSP54_ROM6_SYNTH_INVALID_PLL, DSP54_ROM6_RX_GSM900, UINT16_MAX);
    }

    /* Exhaustively extracted ROM6 MCU-uploaded block02/profile literals:
     * GSM cell 3F0F, DCS cell 3F10. These tables resolve the common numeric
     * collision according to their observed path polarity. */
    for (i = 0u; i < sizeof gsm_configs / sizeof gsm_configs[0]; ++i) {
        memset(&state, 0, sizeof state);
        if (!dsp54_rf_synth_rom6_deliver(&state, 0x48C8u,
                                         DSP54_HAGAR_RT_TAG, &result) ||
            !dsp54_rf_synth_rom6_deliver(&state, gsm_configs[i],
                                         0x4A80u, &result)) {
            fprintf(stderr, "FAIL GSM profile literal %04x not delivered\n",
                    gsm_configs[i]);
            failures++;
            continue;
        }
        snprintf(label, sizeof label, "GSM profile literal %04x resolves 48C8",
                 gsm_configs[i]);
        expect_rom6_result(label, result, DSP54_ROM6_SYNTH_RESOLVED,
                           DSP54_ROM6_RX_GSM900, 1u);
    }
    for (i = 0u; i < sizeof dcs_configs / sizeof dcs_configs[0]; ++i) {
        memset(&state, 0, sizeof state);
        if (!dsp54_rf_synth_rom6_deliver(&state, 0x48C8u,
                                         DSP54_HAGAR_RT_TAG, &result) ||
            !dsp54_rf_synth_rom6_deliver(&state, dcs_configs[i],
                                         0x4A80u, &result)) {
            fprintf(stderr, "FAIL DCS profile literal %04x not delivered\n",
                    dcs_configs[i]);
            failures++;
            continue;
        }
        snprintf(label, sizeof label, "DCS profile literal %04x resolves 48C8",
                 dcs_configs[i]);
        expect_rom6_result(label, result, DSP54_ROM6_SYNTH_RESOLVED,
                           DSP54_ROM6_RX_DCS1800, 838u);
    }
    memset(&state, 0, sizeof state);
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x4642u, 0x4400u, &result) ||
        !dsp54_rf_synth_rom6_deliver(&state, 0x0208u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL captured DCS 512 config not delivered\n");
        failures++;
    } else {
        expect_rom6_result("captured DCS 512 config resolves exact channel",
                           result, DSP54_ROM6_SYNTH_RESOLVED,
                           DSP54_ROM6_RX_DCS1800, 512u);
    }
    memset(&state, 0, sizeof state);
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x4642u, 0x4400u, &result) ||
        !dsp54_rf_synth_rom6_deliver(&state, 0x0308u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL DCS 0308 channel-512 vector not delivered\n");
        failures++;
    } else {
        expect_rom6_result("DCS profile 0308 resolves captured channel 512",
                           result, DSP54_ROM6_SYNTH_RESOLVED,
                           DSP54_ROM6_RX_DCS1800, 512u);
    }
    for (i = 0u; i < sizeof gsm_channel_cases / sizeof gsm_channel_cases[0];
         ++i) {
        memset(&state, 0, sizeof state);
        if (!dsp54_rf_synth_rom6_deliver(&state, gsm_channel_cases[i].pll_lo,
                                         DSP54_HAGAR_RT_TAG, &result) ||
            !dsp54_rf_synth_rom6_deliver(&state,
                                         gsm_channel_cases[i].config,
                                         0x4A80u, &result)) {
            fprintf(stderr, "FAIL GSM literal %04x not delivered\n",
                    gsm_channel_cases[i].config);
            failures++;
            continue;
        }
        expect_rom6_result(gsm_channel_cases[i].label, result,
                           DSP54_ROM6_SYNTH_RESOLVED,
                           DSP54_ROM6_RX_GSM900,
                           gsm_channel_cases[i].channel);
    }

    for (i = 0u; i < sizeof exact_gsm_no_match_configs /
                        sizeof exact_gsm_no_match_configs[0]; ++i) {
        uint16_t config = exact_gsm_no_match_configs[i];
        memset(&state, 0, sizeof state);
        if (!dsp54_rf_synth_rom6_deliver(&state, 0x9044u,
                                         DSP54_HAGAR_RT_TAG, &result) ||
            !dsp54_rf_synth_rom6_deliver(&state, config, 0x4A80u, &result)) {
            fprintf(stderr, "FAIL GSM literal %04x with 9044 not delivered\n",
                    config);
            failures++;
            continue;
        }
        snprintf(label, sizeof label, "GSM literal %04x has no 9044 carrier",
                 config);
        expect_rom6_result(label, result, DSP54_ROM6_SYNTH_NO_MATCH,
                           DSP54_ROM6_RX_GSM900, UINT16_MAX);
    }
    for (i = 0u; i < sizeof near_miss_configs / sizeof near_miss_configs[0];
         ++i) {
        memset(&state, 0, sizeof state);
        if (!dsp54_rf_synth_rom6_deliver(&state, 0x48C8u,
                                         DSP54_HAGAR_RT_TAG, &result) ||
            !dsp54_rf_synth_rom6_deliver(&state, near_miss_configs[i],
                                         0x4A80u, &result)) {
            fprintf(stderr, "FAIL near-miss config %04x not delivered\n",
                    near_miss_configs[i]);
            failures++;
            continue;
        }
        snprintf(label, sizeof label, "near-miss %04x remains unknown",
                 near_miss_configs[i]);
        expect_rom6_result(label, result, DSP54_ROM6_SYNTH_UNKNOWN_CONFIG,
                           DSP54_ROM6_RX_UNKNOWN, UINT16_MAX);
    }

    /* A supported PLL mode and receiver path can be known even when the
     * arithmetic result is not a standard channel on that path. Keep that
     * state distinct from an unknown config/PLL: it is known-unmatched, not
     * an unresolved receiver contract. */
    {
        static const struct {
            uint16_t lo;
            uint16_t config;
            Dsp54Rom6RxPath path;
            uint8_t candidate_mask;
            uint32_t raw_count;
            const char *label;
        } no_match_cases[] = {
            { 0x9044u, 0x0C22u, DSP54_ROM6_RX_GSM900, 0u, 18500u,
              "captured PLL 9044 has no modeled carrier" },
            { 0x9046u, 0x0C22u, DSP54_ROM6_RX_GSM900, 0u, 18502u,
              "second supported PLL count outside standard plan" },
            { 0x47BEu, 0x0C22u, DSP54_ROM6_RX_GSM900,
              DSP54_ROM6_CANDIDATE_DCS, 0u,
              "DCS-only candidate under GSM receiver path" },
            { 0x4952u, 0x2018u, DSP54_ROM6_RX_DCS1800,
              DSP54_ROM6_CANDIDATE_GSM, 0u,
              "GSM-only candidate under DCS receiver path" },
            { 0x4D5Eu, 0x0208u, DSP54_ROM6_RX_DCS1800,
              0u, 9950u, "PCS value just past 810" },
        };

        for (i = 0u; i < sizeof no_match_cases / sizeof no_match_cases[0];
             ++i) {
            memset(&state, 0, sizeof state);
            if (!dsp54_rf_synth_rom6_deliver(&state,
                                              no_match_cases[i].lo,
                                              DSP54_HAGAR_RT_TAG, &result) ||
                !dsp54_rf_synth_rom6_deliver(&state,
                                              no_match_cases[i].config,
                                              0x4A80u, &result)) {
                fprintf(stderr, "FAIL known no-match input delivery: %s\n",
                        no_match_cases[i].label);
                failures++;
                continue;
            }
            if (result.status != DSP54_ROM6_SYNTH_NO_MATCH ||
                result.rx_path != no_match_cases[i].path ||
                result.channel != UINT16_MAX ||
                result.candidates.valid_mask !=
                    no_match_cases[i].candidate_mask ||
                (no_match_cases[i].raw_count != 0u &&
                 result.candidates.pll_value !=
                    no_match_cases[i].raw_count)) {
                fprintf(stderr,
                        "FAIL typed NO_MATCH %s status=%u path=%u chan=%u "
                        "mask=%u count=%u\n",
                        no_match_cases[i].label, (unsigned)result.status,
                        (unsigned)result.rx_path, (unsigned)result.channel,
                        (unsigned)result.candidates.valid_mask,
                        (unsigned)result.candidates.pll_value);
                failures++;
            } else
                passes++;
        }
    }

    memset(&state, 0, sizeof state);
    result = dsp54_rf_synth_rom6_resolve(&state);
    expect_rom6_result("zeroed reset state has no committed PLL", result,
        DSP54_ROM6_SYNTH_NO_PLL, DSP54_ROM6_RX_UNKNOWN, UINT16_MAX);
    /* ROM4 packed behavior is kept by the independent legacy vectors below. */
}

static void test_rom6_delivered_gain_words(void)
{
    static const uint16_t words[9] = {
        0x0224u, 0x0024u, 0x004Cu, 0x8224u, 0x8024u,
        0x804Cu, 0x80D8u, 0x8118u, 0x8018u
    };
    Dsp54Rom6SynthState state = {0};
    Dsp54Rom6SynthResult result;

    for (uint8_t i = 0u; i < 9u; ++i) {
        for (uint8_t odd = 0u; odd < 2u; ++odd) {
            uint16_t word = (uint16_t)(words[i] | odd);
            uint8_t decoded_index = UINT8_MAX;
            uint32_t gain_q15 = 0u;
            if (!dsp54_rf_synth_rom6_gain(word, &decoded_index, &gain_q15)) {
                fprintf(stderr, "FAIL ROM6 gain word %04x was not recognized\n",
                        word);
                failures++;
                continue;
            }
            if (decoded_index != i || gain_q15 != (2048u << i)) {
                fprintf(stderr,
                        "FAIL ROM6 gain word %04x -> index=%u q15=%u expected=%u/%u\n",
                        word, (unsigned)decoded_index, gain_q15,
                        (unsigned)i, 2048u << i);
                failures++;
            } else {
                passes++;
            }
            if (!dsp54_rf_synth_rom6_deliver(&state, word, 0x4680u,
                                             &result)) {
                fprintf(stderr,
                        "FAIL delivered ROM6 gain word %04x not recorded\n",
                        word);
                failures++;
                continue;
            }
            if (!state.gain_present || !state.gain_valid ||
                state.gain_word != word || state.gain_index != i ||
                state.gain_q15 != (2048u << i)) {
                fprintf(stderr, "FAIL delivered gain state for %04x\n", word);
                failures++;
            } else {
                passes++;
            }
        }
    }

    {
        uint8_t index = 0xA5u;
        uint32_t q15 = 0xDEADBEEFu;
        if (dsp54_rf_synth_rom6_gain(0x1234u, &index, &q15) ||
            index != 0xA5u || q15 != 0xDEADBEEFu ||
            dsp54_rf_synth_rom6_gain(0xFFFFu, &index, &q15) ||
            index != 0xA5u || q15 != 0xDEADBEEFu) {
            fprintf(stderr, "FAIL unknown gain word modified decode outputs\n");
            failures++;
        } else {
            passes++;
        }
    }

    {
        static const uint16_t controls[] = {0x001Eu, 0x801Eu, 0x003Cu};
        Dsp54Rom6SynthState held = {0};
        dsp54_rf_synth_rom6_deliver(&held, 0x0C22u, 0x4A80u, &result);
        dsp54_rf_synth_rom6_deliver(&held, 0x48C8u, 0x4400u, &result);
        for (unsigned programmed = 0u; programmed < 2u; ++programmed) {
            if (programmed)
                dsp54_rf_synth_rom6_deliver(&held, 0x004Cu, 0x4680u, &result);
            for (unsigned i = 0u; i < sizeof controls / sizeof controls[0]; ++i) {
                dsp54_rf_synth_rom6_deliver(&held, controls[i], 0x4680u, &result);
                if (held.gain_word != controls[i] || !held.gain_present ||
                    held.gain_valid != programmed ||
                    (programmed && (held.gain_index != 2u || held.gain_q15 != 8192u)) ||
                    (!programmed && held.gain_q15 != 0u) ||
                    result.status != DSP54_ROM6_SYNTH_RESOLVED ||
                    dsp54_rf_synth_rom6_gain_phase(&held) !=
                        (i == 2u ? DSP54_ROM6_GAIN_SETUP : DSP54_ROM6_GAIN_COMPANION)) {
                    fprintf(stderr, "FAIL gain control %04x changed held ordinal\n", controls[i]);
                    failures++;
                } else {
                    passes++;
                }
            }
        }
        dsp54_rf_synth_rom6_deliver(&held, 0x1234u, 0x4680u, &result);
        if (result.status != DSP54_ROM6_SYNTH_UNKNOWN_GAIN ||
            dsp54_rf_synth_rom6_gain_phase(&held) != DSP54_ROM6_GAIN_UNKNOWN) {
            fprintf(stderr, "FAIL prior ordinal concealed unknown gain control\n");
            failures++;
        } else {
            passes++;
        }
        dsp54_rf_synth_rom6_deliver(&held, 0x0025u, 0x4680u, &result);
        if (result.status != DSP54_ROM6_SYNTH_RESOLVED ||
            held.gain_index != 1u || held.gain_q15 != 4096u ||
            dsp54_rf_synth_rom6_gain_phase(&held) != DSP54_ROM6_GAIN_ORDINAL) {
            fprintf(stderr, "FAIL ordinal did not exit gain control phase\n");
            failures++;
        } else {
            passes++;
        }
    }
}

static void test_rom6_actions(void)
{
    Dsp54Rom6SynthState state = {0};
    Dsp54Rom6SynthResult result;
    Dsp54Rom6SynthState rx_state;

    test_rom6_candidate_space();
    test_rom6_uploaded_profile();
    test_rom6_delivered_configuration();
    test_rom6_delivered_gain_words();
    expect_rom6_candidates("unique RT GSM ch38", 0x4952u,
        DSP54_ROM6_CANDIDATE_GSM, 38u, 0u);
    expect_rom6_candidates("unique RT DCS ch700", 0x47BEu,
        DSP54_ROM6_CANDIDATE_DCS, 0u, 700u);
    expect_rom6_candidates("unsupported RT modulus", 0x48E8u, 0u, 0u, 0u);
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x62CEu, 0x6000u, &result)) {
        fprintf(stderr, "FAIL ROM6 dedicated 6000 command not consumed\n");
        failures++;
    } else {
        expect_rom6_result("6000 before RX leaves receiver unprogrammed", result,
            DSP54_ROM6_SYNTH_NO_PLL, DSP54_ROM6_RX_UNKNOWN,
            UINT16_MAX);
    }
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x48C8u, 0x4400u, &result) ||
        !dsp54_rf_synth_rom6_deliver(&state, 0x0422u, 0x4A80u, &result)) {
        fprintf(stderr, "FAIL ROM6 ARFCN-1 RX setup for 6000 hold\n");
        failures++;
    } else {
        expect_rom6_result("ARFCN-1 RX setup resolves", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_GSM900, 1u);
    }
    rx_state = state;
    if (!dsp54_rf_synth_rom6_deliver(&state, 0x62CEu, 0x6000u, &result)) {
        fprintf(stderr, "FAIL ROM6 ARFCN-1 6000 command not consumed\n");
        failures++;
    } else {
        expect_rom6_result("6000 mode preserves ARFCN-1 receiver", result,
            DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_GSM900, 1u);
        if (memcmp(&state, &rx_state, sizeof state) != 0) {
            fprintf(stderr, "FAIL 6000 mode changed retained RX state\n");
            failures++;
        } else
            passes++;
    }
    /* This trial is ROM6-only; the independent ROM4 packed route remains. */
    expect_action("ROM4 packed GSM decode remains unchanged",
        dsp54_rf_synth_rom4_action(RF_SYNTH_DUAL_IF73_193, 0x0010u,
            0x273Bu, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, NULL),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 11u);
}

static void test_first_acquisition_receiver_effects(void)
{
    Dsp54Rom6SynthState state = {0};
    Dsp54Rom6SynthResult result = {0};
    DspRadioRxEffect effect;

    expect_action("5110 setup pair leaves the receiver unchanged",
        dsp54_rf_synth_rom4_action(RF_SYNTH_LEGACY, 0x0020u,
            0x2a04u, 0x0006u, DSP54_RF_SYNTH_COMMAND_COMMIT, NULL),
        DSP54_RF_SYNTH_ACTION_NONE, 0u);
    expect_action("5110 first scan pair tunes ARFCN 1",
        dsp54_rf_synth_rom4_action(RF_SYNTH_LEGACY, 0x0020u,
            0x2727u, 0x0030u, DSP54_RF_SYNTH_COMMAND_COMMIT, NULL),
        DSP54_RF_SYNTH_ACTION_RX_TUNE, 1u);

    expect("3310 startup PLL is delivered",
        dsp54_rf_synth_rom6_deliver(&state, 0x9044u, 0x4400u, &result), 1);
    effect = dsp54_rf_synth_rom6_rx_effect(&state, 0x4400u, &result);
    expect("3310 startup PLL leaves the path unresolved",
        effect.kind, DSP_RADIO_RX_UNTUNE);
    expect("3310 first RX configuration is delivered",
        dsp54_rf_synth_rom6_deliver(&state, 0x0422u, 0x4a80u, &result), 1);
    effect = dsp54_rf_synth_rom6_rx_effect(&state, 0x4a80u, &result);
    expect("3310 first RX configuration has no carrier",
        effect.kind, DSP_RADIO_RX_NO_CARRIER);
    expect("3310 first RX gain is delivered",
        dsp54_rf_synth_rom6_deliver(&state, 0x0024u, 0x4680u, &result), 1);
    effect = dsp54_rf_synth_rom6_rx_effect(&state, 0x4680u, &result);
    expect("3310 gain write leaves carrier selection alone",
        effect.kind, DSP_RADIO_RX_GAIN);
    expect("3310 first gain Q15", effect.gain_q15, 4096u);
}

static void test_summa_timed_serial(void)
{
    Dsp54Rom6SynthState s = {0};
    Dsp54Rom6SynthResult r = {0};
    const uint16_t control = DSP54_SUMMA_SERIAL_23;
    expect("SUMMA rejects HAGAR transfer width",
           dsp54_rf_synth_summa_deliver(&s, 0x30, 0x100, 0x1c00, 0x609d, &r), 0);
    expect("SUMMA no PLL before a delivered word", s.pll_valid, 0);
    expect("SUMMA divider accepted",
           dsp54_rf_synth_summa_deliver(&s, 0x30, control, 0x1c00, 0x609d, &r), 1);
    expect_rom6_result("SUMMA missing reference", r,
                       DSP54_ROM6_SYNTH_NO_CONFIG, DSP54_ROM6_RX_UNKNOWN, UINT16_MAX);
    expect("SUMMA 23-bit divider", r.candidates.pll_value, 10062);
    expect("SUMMA reference accepted",
           dsp54_rf_synth_summa_deliver(&s, 0x30, control, 0x0400, 0x8001, &r), 1);
    expect_rom6_result("SUMMA GSM900", r, DSP54_ROM6_SYNTH_RESOLVED,
                       DSP54_ROM6_RX_GSM900, 1u);
    expect("SUMMA serial reference", s.rx_config, 0x82);
    expect("SUMMA GSM candidate", r.candidates.valid_mask, DSP54_ROM6_CANDIDATE_GSM);
    expect_rom6_result("SUMMA reselects the delivered PLL on band change",
                       dsp54_rf_synth_summa_resolve(&s, 0x20),
                       DSP54_ROM6_SYNTH_RESOLVED, DSP54_ROM6_RX_DCS1800, 613u);
    expect("SUMMA other commands preserve the divider",
           dsp54_rf_synth_summa_deliver(&s, 0x30, control, 0x1800, 0x0cc4, &r), 0);
    expect("SUMMA unknown word preserves receiver", s.channel, 1);
    expect("SUMMA unmatched PLL accepted",
           dsp54_rf_synth_summa_deliver(&s, 0x30, control, 0x0000, 0x6000, &r), 1);
    expect_rom6_result("SUMMA 6000 is not HAGAR hold", r, DSP54_ROM6_SYNTH_NO_MATCH,
                       DSP54_ROM6_RX_GSM900, UINT16_MAX);
    expect("SUMMA unmatched gives no carrier", dsp54_rf_synth_pll_effect(&r).kind,
           DSP_RADIO_RX_NO_CARRIER);
}

int main(void)
{
    Dsp54RfProtocol invalid_protocol = (Dsp54RfProtocol)99;
    Dsp54RfP04Result invalid_result;

    expect("ROM4 packed",
           dsp54_rf_synth_classify(DSP54_RF_PROTOCOL_ROM4),
           DSP54_RF_SYNTH_ROUTE_ROM4_PACKED);
    expect("ROM6 timed serial",
           dsp54_rf_synth_classify(DSP54_RF_PROTOCOL_ROM6),
           DSP54_RF_SYNTH_ROUTE_TIMED_SERIAL);
    expect("ROM3 unsupported",
           dsp54_rf_synth_classify(DSP54_RF_PROTOCOL_ROM3),
           DSP54_RF_SYNTH_ROUTE_UNSUPPORTED);
    expect("ROM5 timed serial",
           dsp54_rf_synth_classify(DSP54_RF_PROTOCOL_ROM5),
           DSP54_RF_SYNTH_ROUTE_TIMED_SERIAL);
    expect("unknown protocol unsupported",
           dsp54_rf_synth_classify(DSP54_RF_PROTOCOL_UNKNOWN),
           DSP54_RF_SYNTH_ROUTE_UNSUPPORTED);
    expect_p04_result("ROM4 observed outcome", DSP54_RF_PROTOCOL_ROM4,
                      DSP54_RF_P04_HANDLED);
    expect_p04_result("ROM6 separate timed output", DSP54_RF_PROTOCOL_ROM6,
                      DSP54_RF_P04_HANDLED);
    expect_p04_result("ROM3 strict preflight", DSP54_RF_PROTOCOL_ROM3,
                      DSP54_RF_P04_UNSUPPORTED);
    expect_p04_result("ROM5 separate timed output", DSP54_RF_PROTOCOL_ROM5,
                      DSP54_RF_P04_HANDLED);
    expect_p04_result("unknown strict preflight", DSP54_RF_PROTOCOL_UNKNOWN,
                      DSP54_RF_P04_UNKNOWN);
    invalid_result = dsp54_rf_p04_result(invalid_protocol, 0x0032u);
    if (invalid_protocol != (Dsp54RfProtocol)99 ||
        invalid_result.outcome != DSP54_RF_P04_UNKNOWN ||
        invalid_result.tick_preflight != 1u) {
        fprintf(stderr, "FAIL invalid protocol result maps without mutation\n");
        failures++;
    } else
        passes++;
    test_rom4_actions();
    test_rom6_inverse_unique_only();
    test_rom6_actions();
    test_first_acquisition_receiver_effects();
    test_summa_timed_serial();
    printf("dsp54 rf synth route/action: %d passed, %d failed\n",
           passes, failures);
    return failures != 0;
}
