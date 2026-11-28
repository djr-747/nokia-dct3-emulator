#ifndef COBBA_RF_SCH_H
#define COBBA_RF_SCH_H

#include "gsm/radio/radio_acquisition.h"

#ifdef __cplusplus
extern "C" {
#endif

#define COBBA_RF_SCH_BURST_QS 592u
#define COBBA_RF_SCH_TRAINING_BITS 64u

/* Search a serialized, alternating I/Q physical sample window. Input values
 * are signed 16-bit components in consecutive qS order. This is deliberately
 * only a waveform classifier: it does not inspect or return FN, ARFCN, model,
 * or schedule state. */

#ifdef __cplusplus
}
#endif

#endif
