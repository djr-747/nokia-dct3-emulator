#include "rom.h"
#include "cobba_priv.h"

// The private include alone must fail. Text in a comment or string
// cannot trigger the separate raw radio rule.
void hle_fn(void) {
    (void)"CobbaRfState *rf = radio.rf";
}
