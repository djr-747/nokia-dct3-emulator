struct Mad2;  /* Accounted for by the independent owner rule. */
/* Snapshot scrubbing does not permit arbitrary access in the same file. */
void read_endpoint(void)
{
    CLEAR_HOST(tick_svc.radio.rf_endpoint);
    struct DspRadioEndpoint *leaked = bridge->tick_svc.radio.rf_endpoint;
    (void)leaked;
}
