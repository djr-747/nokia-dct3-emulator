#ifndef DSP54_RF_EDGE_CONTRACT_H
#define DSP54_RF_EDGE_CONTRACT_H

#include "models/dsp54_model_contract.h"
#include "gsm/radio/clocks.h"

/* Pure result for a raw P04 write under the selected DSP image.  The allow
 * lists below combine distinct evidence classes: ROM4's 50M census yielded
 * 0032, 0299, 03E8, 0834, 0884, and 3A98.  The 80M keyed scenario observed
 * four resident table words: 0834, 0884, 08D4, and 0924.  Its table also
 * contains 0974 at 0xA275-0xA279 in re/dsp-5110/resident_2800-e000.asm; that
 * row is copied into the P04 payload buffer at 0xA1A6-0xA1B3 and written by
 * 0xA242/0x3715.  This provenance establishes neither key causality nor word
 * meaning.  See .evidence/a3-p04/keyed-census/manifest.md for the run census.
 * ROM5 on NSM-3 v5.11 issues 3A98 at startup and 0032, 0252 and 03E8
 * during acquisition. Record these common edges for preflight. The bound
 * timer accepts the full range of PA04 compare values on both ROM5 and ROM6.
 * ROM6's 50M census yielded 012C, 0174, 017C, 0180, 03E8, 10FE, 1288, 12B0,
 * and 3A98, while its 0032 is retained from the earlier 9,525-write
 * search-window evidence. Positive ROM6 traces logged P04 words 0252 and
 * 00EE. The 00EE capture stopped at strict preflight; pass-through is a
 * narrow exact-value modeled hypothesis, not an observed dispatch outcome.
 * ROM6 traces also recorded P04=00EB at dynamic writer PC 1AFB
 * (`PORTW *AR2,P04`) at DSP steps 26952559 and 27097371. This establishes the
 * written value and instruction only; the source word, producer, range and
 * hardware semantics are unresolved, so admit this exact value only.
 * 0000 is a neutral modeled clear used by fixtures, not a 50M census
 * observation.
 * HANDLED is reserved for the protocol-specific 0032 edge. ROM6 observed
 * values are recognized for the strict-boundary inventory only; its former
 * 0032/0174/3A98 32-qs timing actions were emulator hypotheses and are
 * intentionally removed by the independent P04 timed-output experiment. */
typedef enum Dsp54RfP04Outcome {
    DSP54_RF_P04_HANDLED = 0,
    DSP54_RF_P04_MODELED_PASS_THROUGH,
    DSP54_RF_P04_UNSUPPORTED,
    DSP54_RF_P04_UNKNOWN,
} Dsp54RfP04Outcome;

/* The edge preflight consumes outcome. Capture geometry describes a finite
 * receive transfer; it never advances or rephases the independent air clock. */
typedef struct Dsp54RfP04Result {
    Dsp54RfP04Outcome outcome;
    uint8_t tick_preflight;
    GsmRadioCaptureGeometry capture_geometry;
} Dsp54RfP04Result;

typedef enum Dsp54RfRachTxOriginKind {
    DSP54_RF_RACH_TX_ORIGIN_UNMODELED = 0,
    DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE
} Dsp54RfRachTxOriginKind;

/* RA_INFO/op84 reports one immutable frame identity, while the physical
 * burst still has its own air/release edge.  Keep that choice typed at the
 * bridge boundary; downstream RACH code must consume the resulting value,
 * never infer it from a ROM or model name. */
typedef enum Dsp54RfRachReportEdge {
    DSP54_RF_RACH_REPORT_UNMODELED = 0,
    DSP54_RF_RACH_REPORT_REQUEST_EDGE,
    DSP54_RF_RACH_REPORT_AIR_EDGE
} Dsp54RfRachReportEdge;

typedef struct Dsp54RfRachTxOrigin {
    Dsp54RfRachTxOriginKind kind;
    Dsp54RfRachReportEdge report_edge;
    uint64_t air_start_cycle;
} Dsp54RfRachTxOrigin;

/* P0F release starts transmission. PLUSSA and the early SUMMA boards
 * report the request. HAGAR and later SUMMA report the air edge.
 * P09 receive timing has no bearing on which timestamp is reported. */
static inline Dsp54RfRachTxOrigin dsp54_rf_rach_tx_origin(
    Dsp54RfProtocol protocol, int protocol_valid,
    Dsp54RfTopology topology, uint64_t request_cycle,
    uint64_t release_cycle)
{
    Dsp54RfRachTxOrigin origin = {
        DSP54_RF_RACH_TX_ORIGIN_UNMODELED,
        DSP54_RF_RACH_REPORT_UNMODELED,
        0u
    };
    const int early = topology == DSP54_RF_TOPOLOGY_UNKNOWN ||
                      topology == DSP54_RF_TOPOLOGY_SUMMA_ROM4;
    const int plussa = topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU;
    const int hagar = topology == DSP54_RF_TOPOLOGY_HAGAR;
    if (!protocol_valid)
        return origin;
    switch (protocol) {
    case DSP54_RF_PROTOCOL_ROM4:
        if (!early && !plussa && !hagar)
            return origin;
        break;
    case DSP54_RF_PROTOCOL_ROM5:
        if (!hagar)
            return origin;
        break;
    case DSP54_RF_PROTOCOL_ROM6:
        if (!plussa && !hagar && topology != DSP54_RF_TOPOLOGY_SUMMA_CRFU3)
            return origin;
        break;
    default:
        return origin;
    }
    (void)request_cycle;
    origin.kind = DSP54_RF_RACH_TX_ORIGIN_RELEASE_EDGE;
    origin.report_edge = early || plussa ? DSP54_RF_RACH_REPORT_REQUEST_EDGE
                                         : DSP54_RF_RACH_REPORT_AIR_EDGE;
    origin.air_start_cycle = release_cycle;
    return origin;
}

enum {
    DSP54_PLUSSA_P04_MEASURE = 0x09ECu,
    DSP54_PLUSSA_P04_RETURN = 0x0FB4u
};

static inline int dsp54_rf_p04_rom4_observed(uint16_t value)
{
    switch (value) {
    case 0x0000u:
    case 0x0032u:
    case 0x0299u:
    case 0x03E8u:
    case 0x0834u:
    case 0x0884u:
    case 0x08D4u:
    case 0x0924u:
    case 0x0974u:
    case DSP54_PLUSSA_P04_MEASURE:
    case DSP54_PLUSSA_P04_RETURN:
    case 0x3A98u:
        return 1;
    default:
        return 0;
    }
}

static inline int dsp54_rf_p04_rom6_observed(uint16_t value)
{
    switch (value) {
    case 0x0000u:
    case 0x0032u:
    case 0x00EBu:
    case 0x00EEu:
    case 0x012Cu:
    case 0x0174u:
    case 0x017Cu:
    case 0x0180u:
    case 0x0252u:
    case 0x03E8u:
    case 0x10FEu:
    case 0x1288u:
    case 0x12B0u:
    case 0x3A98u:
        return 1;
    default:
        return 0;
    }
}

static inline Dsp54RfP04Result
dsp54_rf_p04_result_for_topology(Dsp54RfProtocol protocol, uint16_t value,
                                 Dsp54RfTopology topology)
{
    uint8_t is_0032 = (uint8_t)(value == 0x0032u);
    Dsp54RfP04Result result = {
        DSP54_RF_P04_UNKNOWN, is_0032, { 0u, 0u, 0u }
    };

    switch (protocol) {
    case DSP54_RF_PROTOCOL_ROM4:
        if (!dsp54_rf_p04_rom4_observed(value))
            break;
        /* Capture lead is a front-end topology property: PLUSSA uses the
         * historical S-8 window; HAGAR and unknown topology retain the
         * established 64 qs lead. */
        result.capture_geometry.ordinary_lead_qs =
            topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU ? 8u : 64u;
        result.capture_geometry.assigned_lead_qs =
            topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU ? 8u : 64u;
        /* PLUSSA's S-8 coordinate is exact, including odd-TN starts. HAGAR
         * retains the provisional two-QS receive lattice inferred from the
         * native odd-TN probe. This constrains capture coordinates only. */
        result.capture_geometry.start_alignment_qs =
            topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU ? 0u : 2u;
        result.outcome = is_0032
                       ? DSP54_RF_P04_HANDLED
                       : DSP54_RF_P04_MODELED_PASS_THROUGH;
        break;
    case DSP54_RF_PROTOCOL_ROM5:
        if (value != 0u && !is_0032 && value != 0x0252u &&
            value != 0x03E8u && value != 0x3A98u)
            break;
        result.outcome = is_0032
                       ? DSP54_RF_P04_HANDLED
                       : DSP54_RF_P04_MODELED_PASS_THROUGH;
        break;
    case DSP54_RF_PROTOCOL_ROM6:
        if (!dsp54_rf_p04_rom6_observed(value))
            break;
        result.outcome = is_0032
                       ? DSP54_RF_P04_HANDLED
                       : DSP54_RF_P04_MODELED_PASS_THROUGH;
        break;
    case DSP54_RF_PROTOCOL_ROM3:
        result.outcome = DSP54_RF_P04_UNSUPPORTED;
        break;
    case DSP54_RF_PROTOCOL_UNKNOWN:
    default:
        break;
    }
    return result;
}

/* Once locked, the TS0 bank on PLUSSA starts on the serving frame.
 * Retaining the eight-quarter-symbol acquisition prefix here makes
 * ROM4 see the same late training sequence at every paging interval.
 * It then lengthens its frame repeatedly even on an ideal clock.
 * The assigned slot still uses its own lead, including on odd slots. */
static inline GsmRadioCaptureGeometry
dsp54_rf_p04_geometry(Dsp54RfProtocol protocol, uint16_t value,
                      Dsp54RfTopology topology, int locked)
{
    GsmRadioCaptureGeometry geometry =
        dsp54_rf_p04_result_for_topology(protocol, value, topology).capture_geometry;
    if (locked && protocol == DSP54_RF_PROTOCOL_ROM4 &&
        topology == DSP54_RF_TOPOLOGY_PLUSSA_CRFU)
        geometry.ordinary_lead_qs = 0u;
    return geometry;
}

static inline Dsp54RfP04Result
dsp54_rf_p04_result(Dsp54RfProtocol protocol, uint16_t value)
{
    return dsp54_rf_p04_result_for_topology(
        protocol, value, DSP54_RF_TOPOLOGY_UNKNOWN);
}

/* Keep the edge preflight's established scalar interface while making its
 * classification come from the same combined result consumed by the tick. */
static inline Dsp54RfP04Outcome
dsp54_rf_p04_outcome(Dsp54RfProtocol protocol, uint16_t value)
{
    return dsp54_rf_p04_result(protocol, value).outcome;
}

#endif /* DSP54_RF_EDGE_CONTRACT_H */
