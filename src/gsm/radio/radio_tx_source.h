#ifndef GSM_RADIO_TX_SOURCE_H
#define GSM_RADIO_TX_SOURCE_H

#include <stdbool.h>
#include <stdint.h>

#define COBBA_RF_TX_SOURCE_CODED_XCCH 0xD1u
#define COBBA_RF_TX_SOURCE_CSD_PHYSICAL 0xD2u
#define COBBA_RF_TX_SOURCE_CODED_TCH 0xD3u
#define COBBA_RF_TX_SOURCE_CODED_F96 0xD4u
/* Compatibility spelling for older observer fixtures. */
#define COBBA_RF_TX_SOURCE_DIAGNOSTIC_CODED_XCCH COBBA_RF_TX_SOURCE_CODED_XCCH

/* Typed coded lanes require an explicit air origin. */
static inline bool cobba_rf_tx_source_is_coded(uint8_t source)
{
    return source == COBBA_RF_TX_SOURCE_CODED_XCCH ||
           source == COBBA_RF_TX_SOURCE_CODED_TCH ||
           source == COBBA_RF_TX_SOURCE_CODED_F96;
}

#endif
