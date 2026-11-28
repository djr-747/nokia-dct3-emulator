#include "bridge.h"

// Regression probe: C54x owner recovery reintroduced in a clean TU.
// Rule c54x-owner-backreference must reject the Mad2/Dct3Machine reachability.
struct Mad2;
struct Dct3Machine;
struct Dct3Machine *machine_from_mad2(struct Mad2 *m);
void bridge_attach(void *ctx) {
    struct Mad2 *m = (struct Mad2 *)ctx;
    struct Dct3Machine *mach = machine_from_mad2(m);
    (void)mach;
}
