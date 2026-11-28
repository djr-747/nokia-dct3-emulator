#include "rom.h"

// Regression probe: a new HLE consumer of the raw RF escape hatch.
// Rule hle-raw-rf-quarantine must reject the rf-> dereference.
typedef struct CobbaRfState CobbaRfState;
void hle_evil_consumer(void) {
    CobbaRfState *rf = 0;
    rf->bts_on = 1;
    rf->bts_phase_qs = 0;
}
