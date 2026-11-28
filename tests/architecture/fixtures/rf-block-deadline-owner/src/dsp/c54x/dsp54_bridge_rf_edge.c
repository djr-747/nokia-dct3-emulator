void dsp54_bridge_rf_block_deadline_set(struct Dsp54BridgeCtx *bc,
                                        unsigned long long deadline)
{
    bc->rf_block_next = deadline;
}
