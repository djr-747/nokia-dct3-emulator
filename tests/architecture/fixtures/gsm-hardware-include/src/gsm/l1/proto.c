#include "cobba.h"

// Regression probe: protocol-layer TU reaching for a hardware header.
// Rule gsm-protocol-purity must reject the cobba reachability.
void proto_tick(void) {}
