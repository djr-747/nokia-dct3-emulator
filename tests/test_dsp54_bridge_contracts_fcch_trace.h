#ifndef TEST_DSP54_BRIDGE_CONTRACTS_FCCH_TRACE_H
#define TEST_DSP54_BRIDGE_CONTRACTS_FCCH_TRACE_H

static void test_cobba_producer_trace_is_passive(void)
{
    CobbaRfState *off = calloc(1u, sizeof *off);
    CobbaRfState *on = calloc(1u, sizeof *on);
    size_t size = cobba_rf_snapshot_size();
    uint8_t *off_bytes = malloc(size);
    uint8_t *on_bytes = malloc(size);
    CobbaRfOwner owner;

    CHECK(off && on && off_bytes && on_bytes);
    if (!off || !on || !off_bytes || !on_bytes)
        goto done;
    cobba_rf_state_init(off);
    cobba_rf_state_init(on);
    off->bts_on = on->bts_on = 1;
    off->bts.frozen = on->bts.frozen = 1u;
    off->bts.cfg.arfcn = on->bts.cfg.arfcn = 1u;
    off->bts.clock.qs = on->bts.clock.qs = 10000u;
    off->radio.on = on->radio.on = 1u;
    off->radio.acquisition.rpf = on->radio.acquisition.rpf = 5000;
    off->handset.synth_arfcn = on->handset.synth_arfcn = 1u;
    off->handset.chforce = on->handset.chforce = -1;

    setenv("DSP54_COBBA_PRODUCER_TRACE", "0", 1);
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_AFTER");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_UNTIL");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_MAX");
    dsp54_diag_edge_config_reset();
    owner = cobba_rf_owner_from_state(off);
    cobba_rf_clock_block(&owner, 1u, 32u);
    CHECK(cobba_rf_snapshot_save(off, off_bytes, size) == (int)size);

    setenv("DSP54_COBBA_PRODUCER_TRACE", "1", 1);
    setenv("DSP54_COBBA_PRODUCER_TRACE_AFTER", "0", 1);
    setenv("DSP54_COBBA_PRODUCER_TRACE_UNTIL", "20000", 1);
    setenv("DSP54_COBBA_PRODUCER_TRACE_MAX", "1", 1);
    dsp54_diag_edge_config_reset();
    owner = cobba_rf_owner_from_state(on);
    cobba_rf_clock_block(&owner, 1u, 32u);
    CHECK(cobba_rf_snapshot_save(on, on_bytes, size) == (int)size);
    CHECK(memcmp(off_bytes, on_bytes, size) == 0);

done:
    unsetenv("DSP54_COBBA_PRODUCER_TRACE");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_AFTER");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_UNTIL");
    unsetenv("DSP54_COBBA_PRODUCER_TRACE_MAX");
    dsp54_diag_edge_config_reset();
    free(off_bytes);
    free(on_bytes);
    free(off);
    free(on);
}

#endif /* TEST_DSP54_BRIDGE_CONTRACTS_FCCH_TRACE_H */
