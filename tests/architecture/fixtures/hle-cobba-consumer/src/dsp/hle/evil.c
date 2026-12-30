#include "rom.h"

// A forward declaration, access through a port alias and a local
// pointer dereference must each fail independently.
struct CobbaRfState;
void hle_evil_consumer(void) {
    struct { void *rf; } port = {0};
    void *ptr = port. /* port alias */
        rf;
    struct { int bts_on; } *rf = ptr;
    rf->bts_on = 1;
}
