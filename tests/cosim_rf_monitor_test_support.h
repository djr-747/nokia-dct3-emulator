#ifndef COSIM_RF_MONITOR_TEST_SUPPORT_H
#define COSIM_RF_MONITOR_TEST_SUPPORT_H

#include "cosim_console.h"
#include "machine/machine.h"

void setup_direct_rf(CobbaRfState *rf, unsigned phase);
int test_cosim_rf_rx_gaps(void);

#endif
