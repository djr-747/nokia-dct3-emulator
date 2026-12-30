#ifndef DSP54_RF_SYNTH_H
#define DSP54_RF_SYNTH_H

#include <stdint.h>
#include "models/model.h"
#include "dsp/host/dsp_radio.h"

/* Image protocol chooses the transport. The board determines which chip
 * receives a timed serial word. */
typedef enum Dsp54RfSynthRoute {
    DSP54_RF_SYNTH_ROUTE_UNSUPPORTED = 0,
    DSP54_RF_SYNTH_ROUTE_ROM4_PACKED,
    DSP54_RF_SYNTH_ROUTE_TIMED_SERIAL,
} Dsp54RfSynthRoute;

Dsp54RfSynthRoute dsp54_rf_synth_classify(Dsp54RfProtocol protocol);

/* Default wiring only. A ROM6 upload alone does not imply HAGAR. */
int dsp54_rf_synth_profile_is_hagar(const ModelProfile *prof);

/* Value-only result of one completed protocol command.  The bridge owns the
 * persistent P31/P32/P0C latch; adapters return only the semantic action that
 * the existing board sink must apply. */
typedef enum Dsp54RfSynthActionKind {
    DSP54_RF_SYNTH_ACTION_NONE = 0,
    DSP54_RF_SYNTH_ACTION_RX_TUNE,
    DSP54_RF_SYNTH_ACTION_RX_UNTUNE,
    DSP54_RF_SYNTH_ACTION_TX_CONSUME,
    DSP54_RF_SYNTH_ACTION_CAMPED_TX_CONSUME,
    DSP54_RF_SYNTH_ACTION_OPAQUE,
} Dsp54RfSynthActionKind;

typedef struct Dsp54RfSynthAction {
    Dsp54RfSynthActionKind kind;
    uint16_t channel;
} Dsp54RfSynthAction;

typedef enum Dsp54RfSynthCommand {
    DSP54_RF_SYNTH_COMMAND_COMMIT = 0,
    DSP54_RF_SYNTH_COMMAND_BAND_RESELECT,
} Dsp54RfSynthCommand;

/* Read-only scalar view of the legacy ROM's selector words.  The bridge
 * gathers this sideband from the current core; the adapter only interprets
 * the values and never retains a DSP pointer. Selector availability and
 * serving-receiver availability are independent. */
typedef struct Dsp54RfSynthSelector {
    uint16_t tx_offset;
    uint16_t tx_channel;
    uint16_t tx_flags_a;
    uint16_t tx_flags_b;
    uint16_t rx_channel;
    uint8_t available;
    uint8_t rx_available;
} Dsp54RfSynthSelector;

/* ROM4 packed-command adapter.  COMMIT applies the pair-time selector
 * contract; BAND_RESELECT models the existing P0C edge, which intentionally
 * does not re-run TX classification. */
Dsp54RfSynthAction dsp54_rf_synth_rom4_action(
    RfSynthModel model, uint16_t p0c, uint16_t lo, uint16_t hi,
    Dsp54RfSynthCommand command, const Dsp54RfSynthSelector *selector);

/* Pure ROM6 PLL interpretation. Candidate arithmetic is a pinned legacy
 * reconstruction (UNFAITHFULL), independent of physical receive-path control. */
enum {
    DSP54_ROM6_CANDIDATE_GSM = 1u,
    DSP54_ROM6_CANDIDATE_DCS = 2u,
};
typedef struct Dsp54Rom6PllCandidates {
    uint32_t pll_value;
    uint16_t gsm_channel;
    uint16_t dcs_channel;
    uint8_t valid_mask;
} Dsp54Rom6PllCandidates;

typedef enum Dsp54Rom6RxPath {
    DSP54_ROM6_RX_UNKNOWN = 0,
    DSP54_ROM6_RX_GSM900,
    DSP54_ROM6_RX_DCS1800,
} Dsp54Rom6RxPath;

typedef enum Dsp54Rom6SynthStatus {
    DSP54_ROM6_SYNTH_NO_PLL = 0,
    DSP54_ROM6_SYNTH_NO_CONFIG,
    DSP54_ROM6_SYNTH_UNKNOWN_CONFIG,
    DSP54_ROM6_SYNTH_INVALID_PLL,
    DSP54_ROM6_SYNTH_UNMODELED_PLL_MODE,
    /* Value 5 was the retired path-mismatch failure. */
    DSP54_ROM6_SYNTH_RESOLVED = 6,
    /* Valid programmed count/path, but no channel in the modeled raster.
     * channel remains UINT16_MAX; candidates retain the numeric count. */
    DSP54_ROM6_SYNTH_NO_MATCH = 7,
    DSP54_ROM6_SYNTH_UNKNOWN_GAIN = 8,
} Dsp54Rom6SynthStatus;

typedef enum Dsp54Rom6GainPhase {
    DSP54_ROM6_GAIN_UNPROGRAMMED = 0,
    DSP54_ROM6_GAIN_ORDINAL,
    DSP54_ROM6_GAIN_COMPANION,
    DSP54_ROM6_GAIN_SETUP,
    DSP54_ROM6_GAIN_UNKNOWN,
} Dsp54Rom6GainPhase;

/* One chip owner, updated ONLY by delivered commands. Zero initialization is
 * valid: neither a PLL nor receive-path configuration is known. */
typedef struct Dsp54Rom6SynthState {
    uint16_t pll_lo;
    uint16_t pll_hi;
    uint16_t rx_config;
    uint16_t channel;
    uint8_t pll_valid;
    uint8_t config_valid;
    Dsp54Rom6RxPath rx_path;
    Dsp54Rom6SynthStatus status;
    uint16_t gain_word; /* Last raw register command, including control phases. */
    uint8_t gain_index;
    uint8_t gain_present;
    uint8_t gain_valid; /* Last selected ordinal exists; raw phase is separate. */
    uint32_t gain_q15;
} Dsp54Rom6SynthState;

typedef struct Dsp54Rom6SynthResult {
    Dsp54Rom6SynthStatus status;
    Dsp54Rom6RxPath rx_path;
    Dsp54Rom6PllCandidates candidates;
    uint16_t channel;
} Dsp54Rom6SynthResult;

/* Both exact tags share visible packing. 4400 selects receiver state; live
 * dedicated-mode 6000 tuples preserve the last delivered 4400 selection.
 * Their exact HAGAR register meaning remains open. A successful raw numeric
 * decode may still have zero or two channel candidates. */
int dsp54_rf_synth_rom6_unpack(uint16_t lo, uint16_t hi, uint32_t *value);
Dsp54Rom6PllCandidates dsp54_rf_synth_rom6_candidates(
    uint16_t lo, uint16_t hi, uint16_t x7f, uint16_t xd4);
/* Inferred receive-gain hypothesis: nine explicit native table pairs
 * (each known even word and its odd form) map to indices 0..8 and relative
 * amplitude 1/16..16. Equal gain across bit0 forms is provisional; raw words
 * remain retained. No arbitrary mask matches or calibrated dB curve.
 * Returns 0 without changing outputs for unknown words or null outputs. */
int dsp54_rf_synth_rom6_gain(uint16_t word, uint8_t *index, uint32_t *gain_q15);
/* Derived from retained raw state, not a second serialized state machine.
 * Companion 001E/801E and setup 003C provisionally hold the last ordinal;
 * before any ordinal they leave the neutral receiver at unprogrammed unity. */
Dsp54Rom6GainPhase dsp54_rf_synth_rom6_gain_phase(
    const Dsp54Rom6SynthState *state);
Dsp54Rom6SynthResult dsp54_rf_synth_rom6_resolve(
    const Dsp54Rom6SynthState *state);
/* Returns 1 for a delivered PLL/config/gain/dedicated-mode command, 0 for
 * unrelated words. A 6000 command is consumed without replacing RX PLL state.
 * 4A80 recognizes the complete known GSM/DCS word families from the pinned
 * native writer. Unknown payloads invalidate path knowledge; no masking/default. */
int dsp54_rf_synth_rom6_deliver(Dsp54Rom6SynthState *state,
    uint16_t lo, uint16_t hi, Dsp54Rom6SynthResult *result);
/* Project a delivered command onto the receiver. The caller owns the
 * hardware sink and later acquisition timing. */
DspRadioRxEffect dsp54_rf_synth_rom6_rx_effect(
    const Dsp54Rom6SynthState *state, uint16_t hi,
    const Dsp54Rom6SynthResult *result);

/* NSE-8 SUMMA. P30 selects a left-aligned 23-bit serial command. The
 * PLL and reference registers survive changes to the external band pin. */
#define DSP54_SUMMA_SERIAL_23 0x00B8u
Dsp54Rom6SynthResult dsp54_rf_synth_summa_resolve(
    const Dsp54Rom6SynthState *state, uint16_t p0c);
int dsp54_rf_synth_summa_deliver(Dsp54Rom6SynthState *state,
    uint16_t p0c, uint16_t p30, uint16_t lo, uint16_t hi,
    Dsp54Rom6SynthResult *result);
DspRadioRxEffect dsp54_rf_synth_pll_effect(const Dsp54Rom6SynthResult *result);

/* Pinned ROM6 receive-PLL candidate constants. 4400 is the observed RX
 * grammar; 6000 shares numerical packing but has unresolved register meaning.
 * Delivered 4A80 configuration is interpreted separately. The legacy
 * arithmetic reconstruction remains UNFAITHFULL; exact receive-path word
 * interpretation is an explicitly inferred port contract. Pinned program:
 * firmware/dsp/rom6/program.be16 SHA256
 * b450413a3b29a83f691533584f5c923f475e0a720c85acc1ec50097c63eee4cf. */
#define DSP54_HAGAR_RT_TAG 0x4400u
#define DSP54_HAGAR_X7F    0x1243u
#define DSP54_HAGAR_XD4    0x2142u
#define DSP54_HAGAR_PCS_BASE 0x23b3u

/* ROM6 resident block 2 supplies the board-specific tuning constants.
 * A zero profile means the upload was absent or unrecognised. */
typedef struct Dsp54Rom6RxProfile {
    uint16_t high_base;
    uint16_t gsm_path;
    uint16_t high_path;
} Dsp54Rom6RxProfile;

Dsp54Rom6RxProfile dsp54_rf_synth_rom6_profile(const uint16_t *data, unsigned words);
int dsp54_rf_synth_rom6_profile_valid(Dsp54Rom6RxProfile profile);

/* Arithmetic-only compatibility query: success requires exactly one valid
 * candidate across GSM0..124, EGSM975..1023 and DCS512..885. No physical
 * receiver-path choice is made, and output remains untouched on failure. */
int dsp54_rf_synth_decode_hagar_rt(uint16_t lo, uint16_t hi,
                                   uint16_t x7f, uint16_t xd4,
                                   uint16_t *channel);

/* P0C interpretation follows the ROM table/IF branches captured for the
 * dual-band profiles; this function has no bridge or private-RAM state.
 * Accepts a right-aligned divider from ROM4 or the SUMMA serial decoder. */
int dsp54_rf_synth_decode(RfSynthModel model, uint16_t p0c,
                          uint16_t lo, uint16_t hi, uint16_t *channel);

/* Raw packing-2 divider field (64/65-divider: N>>6 in bits 19:7, N&63 in
 * bits 5:0) without any model/offset interpretation. Lets the bridge test
 * TX-builder arithmetic (N == [0x1931] + [0x216C]) on the same N the decode
 * consumes. Returns 0 unless hi carries the 0x0030 PLL tag.
 * This packing does not apply to HAGAR commands. */
int dsp54_rf_synth_unpack(uint16_t lo, uint16_t hi, uint32_t *n);

#endif
