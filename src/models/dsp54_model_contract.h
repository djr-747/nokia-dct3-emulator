/* Value-only DSP54 image and RF contract shared by model selection and
 * backend composition.  This header deliberately carries no ModelProfile
 * layout or host/file-system concerns. */
#ifndef DCT3_DSP54_MODEL_CONTRACT_H
#define DCT3_DSP54_MODEL_CONTRACT_H

#include <stdint.h>

typedef enum RfSynthModel {
    RF_SYNTH_LEGACY = 0,
    RF_SYNTH_DUAL_IF71_187,
    RF_SYNTH_DUAL_IF73_193,
    RF_SYNTH_NSK,   /* NSK-1/NSK-3 single-band DCS1800 (5130/6130): DCS leg
                     * N-6079 over [512,885] on P0C bit4 clear, historical
                     * blanket decode elsewhere (no GSM900 ROM evidence). */
    RF_SYNTH_NSB,   /* NSB-1/NSB-3 single-band PCS1900 (5190/6190): PCS leg
                     * N-6704 over [512,810] on P0C bit4 clear, historical
                     * blanket decode elsewhere (no GSM900 ROM evidence). */
} RfSynthModel;

/* DSP RF-port protocol belongs to the selected DSP image; board wiring belongs
 * to the handset profile. Keep them explicit instead of inferring either from
 * a DspOps pointer or backend display name. Image selection does not imply
 * support for all RF ports of a given revision. */
typedef enum Dsp54RfProtocol {
    DSP54_RF_PROTOCOL_UNKNOWN = 0,
    DSP54_RF_PROTOCOL_ROM3,
    DSP54_RF_PROTOCOL_ROM4,
    DSP54_RF_PROTOCOL_ROM5,
    DSP54_RF_PROTOCOL_ROM6,
} Dsp54RfProtocol;

typedef uint32_t Dsp54RfProtocolMask;

#define DSP54_RF_PROTOCOL_MASK(protocol) \
    (UINT32_C(1) << (unsigned)(protocol))

/* Stable catalog identity for the program selected by a ModelProfile. The
 * image catalog owns status, paths and geometry; the profile owns its default
 * image and the protocols/topology it is verified to accept. */
typedef enum Dsp54ImageId {
    DSP54_IMAGE_UNKNOWN = 0,
    DSP54_IMAGE_ROM3_UNSUPPORTED,
    DSP54_IMAGE_ROM4_PROGRAM,
    DSP54_IMAGE_ROM5_PROGRAM,
    /* Retain the old numeric slot as a rejected source-id for snapshot/API
     * compatibility; it has no runtime path or catalog-selectable bytes. */
    DSP54_IMAGE_ROM6_SOURCE_LEGACY,
    DSP54_IMAGE_ROM6_PROGRAM,
    DSP54_IMAGE_COUNT,
} Dsp54ImageId;

typedef enum Dsp54RfTopology {
    DSP54_RF_TOPOLOGY_UNKNOWN = 0,
    DSP54_RF_TOPOLOGY_PLUSSA_CRFU,
    DSP54_RF_TOPOLOGY_HAGAR,
    DSP54_RF_TOPOLOGY_SUMMA_CRFU3,
    DSP54_RF_TOPOLOGY_SUMMA_ROM4,  /* SUMMA without the late PA09 comparator */
} Dsp54RfTopology;

/* DSP-facing hardware on a receiving board revision. */
typedef struct ModelDspBoard {
    Dsp54RfProtocol protocol;
    Dsp54RfTopology rf_topology;
    uint8_t asic_version;
    uint8_t external_identity_format;
} ModelDspBoard;

/* P09 and COBBA reset wiring belong to the RF board. NSE-3 showed
 * a flag at +110 even when P03 closed at that count. Both measured
 * 8210 assemblies polled at +113. SUMMA timing remains unmeasured. */
typedef struct Dsp54RfReceiveClock {
    uint8_t p09;
    uint8_t first_block_qs;
    uint16_t reset_release_mask;
} Dsp54RfReceiveClock;

static inline Dsp54RfReceiveClock dsp54_rf_receive_clock(Dsp54RfTopology topology)
{
    switch (topology) {
    case DSP54_RF_TOPOLOGY_PLUSSA_CRFU: return (Dsp54RfReceiveClock){ 1, 110, 0x0020 };
    case DSP54_RF_TOPOLOGY_HAGAR:       return (Dsp54RfReceiveClock){ 1, 113, 0x0010 };
    case DSP54_RF_TOPOLOGY_SUMMA_CRFU3: return (Dsp54RfReceiveClock){ 1,   0, 0 };
    default:                            return (Dsp54RfReceiveClock){ 0,   0, 0 };
    }
}

static inline int dsp54_rf_topology_has_pa09(Dsp54RfTopology topology)
{
    return dsp54_rf_receive_clock(topology).p09;
}

#endif /* DCT3_DSP54_MODEL_CONTRACT_H */
