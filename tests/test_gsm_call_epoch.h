#ifndef TEST_GSM_CALL_EPOCH_H
#define TEST_GSM_CALL_EPOCH_H

/* Both release timers start with a current serving assignment. Vary the
 * cell and receiver separately, including a retired receiver with stale
 * fields. A lost owner may finish its logical release only. */
static const struct CallEpochCase {
    unsigned bts_epoch, bts_generation;
    unsigned rx_valid, rx_epoch, rx_generation;
    int may_restart;
} call_epochs[] = {
    { 0, 0, 1, 0, 0, 1 },  // current receiver
    { 0, 0, 0, 1, 1, 1 },  // receiver already retired
    { 1, 0, 1, 0, 0, 0 },  // BTS epoch alone changed
    { 0, 1, 1, 0, 0, 0 },  // BTS generation alone changed
    { 0, 0, 1, 1, 0, 0 },  // receiver epoch alone changed
    { 0, 0, 1, 0, 1, 0 },  // receiver generation alone changed
    { 1, 0, 1, 1, 0, 0 },  // cell reconfigured
    { 0, 1, 1, 0, 1, 0 },  // channel reassigned
    { 1, 0, 0, 0, 0, 0 },  // no receiver on a different cell
    { 0, 1, 0, 0, 0, 0 }   // no receiver for a different generation
};

static void vary_call_epoch(CobbaRfState *rf, const struct CallEpochCase *test)
{
    GsmBtsRxAssignment *rx = &rf->radio.rx_assignment;
    rf->bts.epoch += test->bts_epoch;
    rf->bts.assignment_generation += test->bts_generation;
    rx->valid = test->rx_valid;
    rx->config_epoch += test->rx_epoch;
    rx->generation += test->rx_generation;
}

#endif
