#include "bridge.h"

// Neutral owner line: keeps the sample DEBT-DSP-002 at baseline 1 so the
// only failure in this fixture is the composition violation below.
struct Mad2 *bridge_owner;
void bridge_tick(void) {}
