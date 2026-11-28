#include "pub.h"

// Regression probe: a debt record naming a rule with no executable check
// (here a typo of hle-raw-rf-quarantine). Rule debt-rule-unimplemented
// must fail closed instead of silently blessing an unratcheted exception.
int f(void) { return 0; }
