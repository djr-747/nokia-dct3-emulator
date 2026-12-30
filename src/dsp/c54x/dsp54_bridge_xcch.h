#ifndef DSP54_BRIDGE_XCCH_H
#define DSP54_BRIDGE_XCCH_H

#include "dsp54_coded_xcch_tx.h"
#include <stdbool.h>

struct CobbaRfOwner;

/* The bridge supplies only a store and the current radio connection. */
void dsp54_xcch_store(Dsp54CodedXcchTxState *tx, struct CobbaRfOwner *owner,
                      uint16_t addr, uint16_t word, bool defer_to_burst);

#endif
