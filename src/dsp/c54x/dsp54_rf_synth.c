#include "dsp54_rf_synth.h"

Dsp54RfSynthRoute dsp54_rf_synth_classify(Dsp54RfProtocol protocol)
{
    if (protocol == DSP54_RF_PROTOCOL_ROM4)
        return DSP54_RF_SYNTH_ROUTE_ROM4_PACKED;
    if (protocol == DSP54_RF_PROTOCOL_ROM5 || protocol == DSP54_RF_PROTOCOL_ROM6)
        return DSP54_RF_SYNTH_ROUTE_TIMED_SERIAL;
    return DSP54_RF_SYNTH_ROUTE_UNSUPPORTED;
}

int dsp54_rf_synth_profile_is_hagar(const ModelProfile *prof)
{
    return prof && prof->rf_topology == DSP54_RF_TOPOLOGY_HAGAR;
}

static Dsp54RfSynthAction synth_action(Dsp54RfSynthActionKind kind,
                                       uint16_t channel)
{
    Dsp54RfSynthAction action = { kind, channel };
    return action;
}

static int synth_model_is_dual(RfSynthModel model)
{
    return model == RF_SYNTH_DUAL_IF71_187 ||
           model == RF_SYNTH_DUAL_IF73_193;
}

/* Return the legacy TX-builder classification from a scalar selector view.
 * Negative values are private to this adapter: -2 is the measured camped-cell
 * TX case, while -1 means the selector is absent or fails its sanity gates. */
static int synth_selector_tx_kind(RfSynthModel model, uint16_t p0c,
                                  const Dsp54RfSynthSelector *selector,
                                  uint32_t n)
{
    uint32_t tx_channel;

    if (!selector || !selector->available ||
        selector->tx_offset < 4000u || selector->tx_offset > 12000u ||
        selector->tx_channel > 1023u ||
        (selector->tx_flags_a & 0x0200u) ||
        (selector->tx_flags_b & 0x1000u))
        return -1;

    /* The IF73/193 stock formatter complements the DCS transmit divider
     * with a half-step bit outside the packed divider word. The pair still
     * belongs to TX even when the current band latch has not switched. */
    const unsigned channel = selector->tx_channel;
    if (model == RF_SYNTH_DUAL_IF73_193 && channel >= 512u && channel <= 885u &&
        n == 4363u + (channel + 514u) / 2u)
        return (int)channel;

    if (n < selector->tx_offset)
        return -1;
    tx_channel = n - selector->tx_offset;
    const int gsm_runt = model == RF_SYNTH_DUAL_IF73_193 && channel == 0u;
    if ((model == RF_SYNTH_NSK || model == RF_SYNTH_NSB || gsm_runt ||
         model == RF_SYNTH_LEGACY || (p0c & 0x0010u) != 0u) &&
        tx_channel == channel)
        return (int)tx_channel;
    if (selector->rx_available &&
        selector->tx_channel == selector->rx_channel)
        return -2;
    return -1;
}

static int unpack_n(uint16_t lo, uint16_t hi, uint32_t *n)
{
    uint32_t packed;
    if (!n || hi != 0x0030u)
        return 0;
    /* 64/65-divider packing: N>>6 in bits 19:7,
     * N&63 in bits 5:0; bit 6 is the modulus gap. */
    packed = ((uint32_t)(hi & 0x000fu) << 16) | lo;
    *n = ((packed >> 7) << 6) | (packed & 0x003fu);
    return 1;
}

int dsp54_rf_synth_unpack(uint16_t lo, uint16_t hi, uint32_t *n)
{
    return unpack_n(lo, hi, n);
}

int dsp54_rf_synth_rom6_unpack(uint16_t lo, uint16_t hi, uint32_t *value)
{
    uint32_t t;
    if (!value || (hi != 0x4400u && hi != 0x6000u) || lo < 0x26u)
        return 0;
    t = (uint32_t)lo - 0x26u;
    if (t & 0x40u)
        return 0;
    *value = 64u * (t >> 7) + (t & 0x3fu) + 0x26u;
    return 1;
}

/* ROM6/PCS1900 uses the same 4400 divider packing as the retained DCS
 * vectors, but its runtime inverse is a separate offset. This constant is
 * the captured ROM6 source-transform literal, not a model selector. */
static int rom6_pcs_channel(uint32_t value, uint16_t *channel)
{
    uint32_t candidate;
    if (!channel || value < DSP54_HAGAR_PCS_BASE)
        return 0;
    candidate = value - DSP54_HAGAR_PCS_BASE;
    if (candidate < 512u || candidate > 810u)
        return 0;
    *channel = (uint16_t)candidate;
    return 1;
}

Dsp54Rom6PllCandidates dsp54_rf_synth_rom6_candidates(
    uint16_t lo, uint16_t hi, uint16_t x7f, uint16_t xd4)
{
    Dsp54Rom6PllCandidates out = { 0 };
    int32_t normalized;
    uint32_t dcs;
    if (!dsp54_rf_synth_rom6_unpack(lo, hi, &out.pll_value))
        return out;
    /* UNFAITHFULL legacy constructor reconstruction, not a board selector.
     * 391F normalizes extended GSM keys 975..1023 by subtracting 1024.
     * Omitting that signed range falsely makes 49 DCS aliases unique. */
    if ((out.pll_value & 1u) == 0u) {
        normalized = (int32_t)(out.pll_value >> 1) - (int32_t)x7f;
        if ((normalized >= 0 && normalized <= 124) ||
            (normalized >= -49 && normalized < 0)) {
            out.gsm_channel = (uint16_t)(normalized < 0
                ? normalized + 1024 : normalized);
            out.valid_mask |= DSP54_ROM6_CANDIDATE_GSM;
        }
    }
    if (out.pll_value >= xd4) {
        dcs = out.pll_value - xd4;
        if (dcs >= 512u && dcs <= 885u) {
            out.dcs_channel = (uint16_t)dcs;
            out.valid_mask |= DSP54_ROM6_CANDIDATE_DCS;
        }
    }
    return out;
}

int dsp54_rf_synth_decode_hagar_rt(uint16_t lo, uint16_t hi,
                                   uint16_t x7f, uint16_t xd4,
                                   uint16_t *channel)
{
    Dsp54Rom6PllCandidates c;
    uint16_t candidate = 0u;
    uint16_t pcs;
    unsigned count = 0u;
    if (!channel || hi != DSP54_HAGAR_RT_TAG)
        return 0;
    c = dsp54_rf_synth_rom6_candidates(lo, hi, x7f, xd4);
    if (c.valid_mask & DSP54_ROM6_CANDIDATE_GSM) {
        candidate = c.gsm_channel;
        count++;
    }
    if (c.valid_mask & DSP54_ROM6_CANDIDATE_DCS) {
        candidate = c.dcs_channel;
        count++;
    }
    if (rom6_pcs_channel(c.pll_value, &pcs)) {
        candidate = pcs;
        count++;
    }
    if (count != 1u)
        return 0;
    *channel = candidate;
    return 1;
}

int dsp54_rf_synth_rom6_gain(uint16_t word, uint8_t *index, uint32_t *gain_q15)
{
    static const uint16_t words[9] = {
        0x0224u, 0x0024u, 0x004cu, 0x8224u, 0x8024u,
        0x804cu, 0x80d8u, 0x8118u, 0x8018u,
    };
    unsigned i;
    if (!index || !gain_q15)
        return 0;
    for (i = 0u; i < 9u; ++i) {
        if (word == words[i] || word == (uint16_t)(words[i] | 1u)) {
            *index = (uint8_t)i;
            /* Native ordinal forms differ only in bit0. Equal physical
             * gain across those forms is an inferred response hypothesis;
             * the complete delivered word remains in chip state. */
            *gain_q15 = 2048u << i;
            return 1;
        }
    }
    return 0;
}

Dsp54Rom6GainPhase dsp54_rf_synth_rom6_gain_phase(
    const Dsp54Rom6SynthState *state)
{
    uint8_t index;
    uint32_t gain;
    if (!state || !state->gain_present)
        return DSP54_ROM6_GAIN_UNPROGRAMMED;
    if (dsp54_rf_synth_rom6_gain(state->gain_word, &index, &gain))
        return DSP54_ROM6_GAIN_ORDINAL;
    switch (state->gain_word) {
    case 0x001eu:
    case 0x801eu:
        return DSP54_ROM6_GAIN_COMPANION;
    case 0x003cu:
        return DSP54_ROM6_GAIN_SETUP;
    default:
        return DSP54_ROM6_GAIN_UNKNOWN;
    }
}

/* Exhaustively extracted ROM6 MCU-uploaded block02/profile literals:
 * GSM cell 3F0F, DCS cell 3F10. */
static Dsp54Rom6RxPath rom6_rx_path_from_config(uint16_t config)
{
    switch (config) {
    case 0x0002u:
    case 0x0422u:
    case 0x0c22u:
    case 0x0c42u:
    case 0x0402u:
    case 0x0502u:
    case 0x0712u:
        return DSP54_ROM6_RX_GSM900;
    case 0x0008u:
    case 0x0208u:
    case 0x0218u:
    case 0x0308u:
    case 0x2008u:
    case 0x2018u:
    case 0x2918u:
        return DSP54_ROM6_RX_DCS1800;
    default:
        return DSP54_ROM6_RX_UNKNOWN;
    }
}

int dsp54_rf_synth_rom6_profile_valid(Dsp54Rom6RxProfile profile)
{
    return (profile.high_base == DSP54_HAGAR_XD4 || profile.high_base == DSP54_HAGAR_PCS_BASE) &&
           rom6_rx_path_from_config(profile.gsm_path) == DSP54_ROM6_RX_GSM900 &&
           rom6_rx_path_from_config(profile.high_path) == DSP54_ROM6_RX_DCS1800;
}

Dsp54Rom6RxProfile dsp54_rf_synth_rom6_profile(const uint16_t *data, unsigned words)
{
    /* Resident block 2 signature in DSP data space. The 4A80 switch
     * settings alone cannot distinguish PCS from DCS. Check the two
     * divider bases and the direction of both receive paths together. */
    enum { GSM_BASE = 0x3e7f, HIGH_BASE = 0x3ed4, GSM_PATH = 0x3f0f, HIGH_PATH = 0x3f10 };
    if (!data || words <= HIGH_PATH || data[GSM_BASE] != DSP54_HAGAR_X7F)
        return (Dsp54Rom6RxProfile){0};

    const Dsp54Rom6RxProfile profile = {data[HIGH_BASE], data[GSM_PATH], data[HIGH_PATH]};
    return dsp54_rf_synth_rom6_profile_valid(profile) ? profile : (Dsp54Rom6RxProfile){0};
}

Dsp54Rom6SynthResult dsp54_rf_synth_rom6_resolve(
    const Dsp54Rom6SynthState *state)
{
    Dsp54Rom6SynthResult r = { 0 };
    Dsp54Rom6RxPath rx_path;
    uint32_t value;
    uint16_t pcs_channel;
    int pcs_valid;
    r.channel = UINT16_MAX;
    if (!state || !state->pll_valid)
        return r;
    rx_path = rom6_rx_path_from_config(state->rx_config);
    r.rx_path = rx_path;
    if (!dsp54_rf_synth_rom6_unpack(state->pll_lo, state->pll_hi, &value)) {
        r.status = DSP54_ROM6_SYNTH_INVALID_PLL;
        return r;
    }
    r.candidates = dsp54_rf_synth_rom6_candidates(state->pll_lo,
        state->pll_hi, DSP54_HAGAR_X7F, DSP54_HAGAR_XD4);
    /* Shared numeric packing is not proof of a receive action for 6000. */
    if (state->pll_hi != DSP54_HAGAR_RT_TAG) {
        r.status = DSP54_ROM6_SYNTH_UNMODELED_PLL_MODE;
        return r;
    }
    if (!state->config_valid) {
        r.status = DSP54_ROM6_SYNTH_NO_CONFIG;
        return r;
    }
    if (rx_path != DSP54_ROM6_RX_GSM900 &&
        rx_path != DSP54_ROM6_RX_DCS1800) {
        r.status = DSP54_ROM6_SYNTH_UNKNOWN_CONFIG;
        return r;
    }
    if (dsp54_rf_synth_rom6_gain_phase(state) == DSP54_ROM6_GAIN_UNKNOWN) {
        r.status = DSP54_ROM6_SYNTH_UNKNOWN_GAIN;
        return r;
    }
    pcs_valid = state->pll_hi == DSP54_HAGAR_RT_TAG &&
                rom6_pcs_channel(value, &pcs_channel);
    if (rx_path == DSP54_ROM6_RX_GSM900 &&
        (r.candidates.valid_mask & DSP54_ROM6_CANDIDATE_GSM))
        r.channel = r.candidates.gsm_channel;
    else if (rx_path == DSP54_ROM6_RX_DCS1800) {
        int dcs_valid = (r.candidates.valid_mask &
                         DSP54_ROM6_CANDIDATE_DCS) != 0u;
        if (dcs_valid == pcs_valid) {
            /* Both candidates or neither is fail-closed. The pinned ranges
             * are disjoint, but preserve ambiguity safety if that changes. */
            r.status = DSP54_ROM6_SYNTH_NO_MATCH;
            return r;
        }
        r.channel = dcs_valid ? r.candidates.dcs_channel : pcs_channel;
    }
    else {
        /* A valid oscillator count need not name a modeled channel. This
         * is known programming, distinct from an unknown mode or path. */
        r.status = DSP54_ROM6_SYNTH_NO_MATCH;
        return r;
    }
    r.status = DSP54_ROM6_SYNTH_RESOLVED;
    return r;
}

int dsp54_rf_synth_rom6_deliver(Dsp54Rom6SynthState *state,
    uint16_t lo, uint16_t hi, Dsp54Rom6SynthResult *result)
{
    Dsp54Rom6SynthResult r;
    if (!state)
        return 0;
    if (hi == 0x4400u) {
        state->pll_lo = lo;
        state->pll_hi = hi;
        state->pll_valid = 1u;
    } else if (hi == 0x6000u) {
        /* Dedicated-mode captures program 6000 words after the last 4400
         * ARFCN-1 tune and before every live receive opportunity.  Treating
         * their unknown register grammar as replacement RX state makes the
         * physical producer impossible, while retaining the 4400 selection
         * lets the organic receiver run.  The timed-output event retains the
         * complete raw tuple for observation.  Exact HAGAR register meaning
         * remains open; this is a logical RX hold, not a claimed TX decode. */
    } else if (hi == 0x4a80u) {
        state->rx_config = lo;
        state->config_valid = 1u;
        /* Exact profile literals select a receive path; candidate resolution
         * then decides whether that path has a modeled channel. */
        state->rx_path = rom6_rx_path_from_config(lo);
    } else if (hi == 0x4680u) {
        state->gain_word = lo;
        state->gain_present = 1u;
        /* Inferred physical response: explicit ordinal writes select gain;
         * known companion/setup phases retain it rather than aliasing to an
         * index. Unknown raw commands remain unresolved at active use even
         * when an earlier ordinal is retained. No reset gain is invented. */
        if (dsp54_rf_synth_rom6_gain(lo, &state->gain_index, &state->gain_q15))
            state->gain_valid = 1u;
    } else {
        return 0;
    }
    r = dsp54_rf_synth_rom6_resolve(state);
    state->status = r.status;
    state->channel = r.channel;
    if (result)
        *result = r;
    return 1;
}

DspRadioRxEffect dsp54_rf_synth_pll_effect(const Dsp54Rom6SynthResult *result)
{
    if (result->status == DSP54_ROM6_SYNTH_RESOLVED)
        return (DspRadioRxEffect){
            .kind = DSP_RADIO_RX_TUNE, .channel = result->channel,
        };
    if (result->status == DSP54_ROM6_SYNTH_NO_MATCH)
        return (DspRadioRxEffect){ .kind = DSP_RADIO_RX_NO_CARRIER };
    return (DspRadioRxEffect){ .kind = DSP_RADIO_RX_UNTUNE };
}

DspRadioRxEffect dsp54_rf_synth_rom6_rx_effect(
    const Dsp54Rom6SynthState *state, uint16_t hi,
    const Dsp54Rom6SynthResult *result)
{
    switch (hi) {
    case 0x4680u:
        if (dsp54_rf_synth_rom6_gain_phase(state) == DSP54_ROM6_GAIN_ORDINAL)
            return (DspRadioRxEffect){
                .kind = DSP_RADIO_RX_GAIN, .gain_q15 = state->gain_q15,
            };
        break;
    case 0x4400u:
    case 0x6000u:
    case 0x4a80u:
        return dsp54_rf_synth_pll_effect(result);
    }
    return (DspRadioRxEffect){0};
}

int dsp54_rf_synth_decode(RfSynthModel model, uint16_t p0c,
                          uint16_t lo, uint16_t hi, uint16_t *channel)
{
    uint32_t n, offset;
    if (!channel || !unpack_n(lo, hi, &n))
        return 0;
    if (model == RF_SYNTH_LEGACY) {
        if (n < 5030u || n - 5030u > 1023u)
            return 0;
        *channel = (uint16_t)(n - 5030u);
        return 1;
    }
    if (model == RF_SYNTH_NSK || model == RF_SYNTH_NSB) {
        /* Single-band 1800/1900 ROMs (verified: NSK DSP payload 6079/6039,
         * NSB 6704/6739; scan captures show DCS N=6591+ / PCS N=7216+ with
         * P0C bit4 clear and no bit4-set pair on any of the four builds).
         * The RX offset is the live [0x216B] word's family constant; the
         * [512,885]/[512,810] windows are its sanity bounds.  The P0C-set
         * side has no ROM evidence, so it keeps the historical blanket
         * decode, as does a DCS/PCS-side N outside the window. */
        if (!(p0c & 0x0010u)) {
            offset = model == RF_SYNTH_NSK ? 6079u : 6704u;
            if (n >= offset && n - offset >= 512u &&
                n - offset <= (model == RF_SYNTH_NSK ? 885u : 810u)) {
                *channel = (uint16_t)(n - offset);
                return 1;
            }
        }
        /* Historical blanket fallback (GSM side and out-of-window N). */
        if (n < 5030u || n - 5030u > 1023u)
            return 0;
        *channel = (uint16_t)(n - 5030u);
        return 1;
    }
    if (model != RF_SYNTH_DUAL_IF71_187 && model != RF_SYNTH_DUAL_IF73_193)
        return 0;
    if (p0c & 0x0010u) {
        /* P0C bit 4 selects BAND_SEL high (GSM900).  IF73/193's physical
         * divider exposes N = 5040 + ARFCN directly; its packed trace pairs
         * 2731 -> N=5041 -> ARFCN 1 and 282C -> N=5164 -> ARFCN 124.
         * IF71/187 retains the older even-N, divide-by-two path. */
        if (model == RF_SYNTH_DUAL_IF73_193) {
            if (n < 5041u || n - 5040u > 124u)
                return 0;
            *channel = (uint16_t)(n - 5040u);
            return 1;
        }
        if (n & 1u)
            return 0;
        offset = 5030u;
        n /= 2u;
        if (n < offset || n - offset > 124u)
            return 0;
        *channel = (uint16_t)(n - offset);
        return 1;
    }
    offset = model == RF_SYNTH_DUAL_IF71_187 ? 9449u : 9479u;
    if (n < offset || n - offset < 512u || n - offset > 885u)
        return 0;
    *channel = (uint16_t)(n - offset);
    return 1;
}

Dsp54Rom6SynthResult dsp54_rf_synth_summa_resolve(
    const Dsp54Rom6SynthState *state, uint16_t p0c)
{
    Dsp54Rom6SynthResult r = { .channel = UINT16_MAX };
    if (!state || !state->pll_valid)
        return r;
    if (!unpack_n(state->pll_lo, state->pll_hi, &r.candidates.pll_value)) {
        r.status = DSP54_ROM6_SYNTH_INVALID_PLL;
        return r;
    }
    if (!state->config_valid) {
        r.status = DSP54_ROM6_SYNTH_NO_CONFIG;
        return r;
    }
    r.rx_path = (p0c & 0x10u) ? DSP54_ROM6_RX_GSM900 : DSP54_ROM6_RX_DCS1800;
    if (!dsp54_rf_synth_decode(RF_SYNTH_DUAL_IF71_187, p0c,
                                state->pll_lo, state->pll_hi, &r.channel)) {
        r.status = DSP54_ROM6_SYNTH_NO_MATCH;
        return r;
    }
    r.status = DSP54_ROM6_SYNTH_RESOLVED;
    if (r.rx_path == DSP54_ROM6_RX_GSM900) {
        r.candidates.valid_mask = DSP54_ROM6_CANDIDATE_GSM;
        r.candidates.gsm_channel = r.channel;
    } else {
        r.candidates.valid_mask = DSP54_ROM6_CANDIDATE_DCS;
        r.candidates.dcs_channel = r.channel;
    }
    return r;
}

int dsp54_rf_synth_summa_deliver(Dsp54Rom6SynthState *state,
    uint16_t p0c, uint16_t p30, uint16_t lo, uint16_t hi,
    Dsp54Rom6SynthResult *result)
{
    if (!state || p30 != DSP54_SUMMA_SERIAL_23)
        return 0;
    /* NSE-8 v5.36/v6.00 use the same IF71/187 words as ROM4.
     * The serial shifter clocks the most significant 23 bits first. */
    const uint32_t word = (((uint32_t)hi << 16) | lo) >> 9;
    switch (word >> 16) {
    case 0x30:
        state->pll_hi = (uint16_t)(word >> 16);
        state->pll_lo = (uint16_t)word;
        state->pll_valid = 1u;
        break;
    case 0x40:
        state->rx_config = (uint16_t)word;
        state->config_valid = 1u;
        break;
    default:
        return 0;
    }
    Dsp54Rom6SynthResult r = dsp54_rf_synth_summa_resolve(state, p0c);
    state->status = r.status;
    state->channel = r.channel;
    state->rx_path = r.rx_path;
    if (result)
        *result = r;
    return 1;
}

Dsp54RfSynthAction dsp54_rf_synth_rom4_action(
    RfSynthModel model, uint16_t p0c, uint16_t lo, uint16_t hi,
    Dsp54RfSynthCommand command, const Dsp54RfSynthSelector *selector)
{
    uint16_t channel;
    uint32_t n;
    int valid;
    int tx_kind;

    valid = dsp54_rf_synth_decode(model, p0c, lo, hi, &channel);
    if (command == DSP54_RF_SYNTH_COMMAND_BAND_RESELECT) {
        if (valid)
            return synth_action(DSP54_RF_SYNTH_ACTION_RX_TUNE, channel);
        if (synth_model_is_dual(model))
            return synth_action(DSP54_RF_SYNTH_ACTION_RX_UNTUNE, 0u);
        return synth_action(DSP54_RF_SYNTH_ACTION_NONE, 0u);
    }

    if (dsp54_rf_synth_unpack(lo, hi, &n))
        tx_kind = synth_selector_tx_kind(model, p0c, selector, n);
    else
        tx_kind = -1;
    if (valid && tx_kind >= 0 && tx_kind != (int)channel)
        return synth_action(DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
    if (valid && model == RF_SYNTH_LEGACY && tx_kind == -2)
        return synth_action(DSP54_RF_SYNTH_ACTION_CAMPED_TX_CONSUME, 0u);
    if (valid)
        return synth_action(DSP54_RF_SYNTH_ACTION_RX_TUNE, channel);
    if (model == RF_SYNTH_NSK || model == RF_SYNTH_NSB) {
        if (tx_kind >= 0)
            return synth_action(DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
        return synth_action(DSP54_RF_SYNTH_ACTION_NONE, 0u);
    }
    if (model != RF_SYNTH_LEGACY) {
        if (tx_kind == -2)
            return synth_action(DSP54_RF_SYNTH_ACTION_CAMPED_TX_CONSUME, 0u);
        if (tx_kind >= 0)
            return synth_action(DSP54_RF_SYNTH_ACTION_TX_CONSUME, 0u);
        return synth_action(DSP54_RF_SYNTH_ACTION_RX_UNTUNE, 0u);
    }
    return synth_action(DSP54_RF_SYNTH_ACTION_NONE, 0u);
}
