#include "rom.h"
#include "cobba_priv.h"

// Regression probe: HLE reaching for the raw COBBA/RF state through an
// include, not through member access. Rule include-exports must reject the
// cross-component include of a non-export header. The single rf->
// dereference below keeps the hle-raw-rf-quarantine debt at its baseline
// of 1 so the quarantine passes silently and this fixture isolates the
// include path (contrast hle-cobba-consumer, which probes member access).
typedef struct { int bts_on; } LocalRf;
void hle_fn(void) {
    LocalRf *rf = 0;
    rf->bts_on = 1;
}
