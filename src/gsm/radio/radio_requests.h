/* Downlink-request record types (refactor Phase 9B-13): the FACCH/SACCH/
 * SDCCH downlink request records exchanged on narrowed call tuples.
 * Extracted verbatim from gsm/radio/radio.h; the umbrella still includes
 * this header, so no consumer changes in this slice. */
#ifndef GSM_RADIO_REQUESTS_H
#define GSM_RADIO_REQUESTS_H

#include <stdint.h>
#include "gsm/l1/gsm_ul.h"

#define COBBA_RF_FACCH_DL_BURSTS 8u
#define COBBA_RF_FACCH_DL_L2_BYTES 23u
#define COBBA_RF_FACCH_DL_BURST_BITS 148u
enum CobbaRfFacchDlSource {
    COBBA_RF_FACCH_DL_SOURCE_NONE = 0,
    COBBA_RF_FACCH_DL_SOURCE_UA = 1,
    COBBA_RF_FACCH_DL_SOURCE_CALL = 2,
};
typedef struct CobbaRfFacchDlRequest {
    uint8_t l2[COBBA_RF_FACCH_DL_L2_BYTES];
    GsmUlBlockMeta meta;
    uint32_t assignment_generation;
    uint32_t native_config_epoch;
    uint32_t block_fn;
    uint8_t source;
    uint8_t provenance;
    uint8_t externally_validated;
    uint8_t reserved;
} CobbaRfFacchDlRequest;


#define COBBA_RF_SACCH_DL_BURSTS 4u
#define COBBA_RF_SACCH_DL_L2_BYTES 23u
typedef struct CobbaRfSacchDlRequest {
    uint8_t l2[COBBA_RF_SACCH_DL_L2_BYTES];
    /* Identity of the decoded uplink block this serving block follows. */
    uint64_t source_seq;
    uint32_t uplink_block_fn;
    uint32_t cfg_epoch;         /* native epoch carried by UL metadata */
    uint32_t assignment_generation;
    uint32_t native_config_epoch;
    uint16_t arfcn;
    uint8_t bsic, tn, subslot, tsc;
    uint8_t source;
    uint8_t provenance;
    uint8_t externally_validated;
} CobbaRfSacchDlRequest;


#define COBBA_RF_SDCCH_DL_L2_BYTES 23u
typedef struct CobbaRfSdcchDlRequest {
    uint8_t l2[COBBA_RF_SDCCH_DL_L2_BYTES];
    GsmUlBlockMeta meta;
    uint32_t assignment_generation;
    uint32_t native_config_epoch;
    uint8_t source;
    uint8_t provenance;
    uint8_t externally_validated;
    uint8_t reserved;
    uint32_t block_fn;
} CobbaRfSdcchDlRequest;

#endif
