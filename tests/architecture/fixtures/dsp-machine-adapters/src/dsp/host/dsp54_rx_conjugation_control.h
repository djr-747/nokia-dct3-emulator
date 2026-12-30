struct Mad2;
Dsp54RxConjugationRequestStatus dsp54_diag_rx_conjugation_request(
    struct Mad2 *mad2, unsigned long now, unsigned long after, unsigned long until);
/* The same file also needs to reject an unrelated declaration. */
void attach(struct Mad2 *machine);
