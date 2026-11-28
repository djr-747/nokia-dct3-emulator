void dsp54_bridge_rf_block_deadline_set(struct Dsp54BridgeCtx *bridge,
                                        unsigned long long deadline)
{
    bridge->rf_block_next = deadline;
}
