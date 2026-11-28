#include "gsm/l3/gsm_mm.h"

/* NITZ swapped BCD per 04.08 10.5.3.9: units in the high nibble, tens low. */
static uint8_t gsm_mm_nitz_bcd(unsigned value) {
    return (uint8_t)(((value % 10u) << 4) | ((value / 10u) % 10u));
}

void gsm_mm_scts_encode(uint8_t out[GSM_MM_SCTS_BYTES],
                        const GsmMmNetworkTime *t, uint8_t tz) {
    GsmMmNetworkTime zero = { 0, 0, 0, 0, 0, 0 };
    if (!out)
        return;
    if (!t)
        t = &zero;
    out[0] = gsm_mm_nitz_bcd(t->year2);
    out[1] = gsm_mm_nitz_bcd(t->month);
    out[2] = gsm_mm_nitz_bcd(t->day);
    out[3] = gsm_mm_nitz_bcd(t->hour);
    out[4] = gsm_mm_nitz_bcd(t->min);
    out[5] = gsm_mm_nitz_bcd(t->sec);
    out[6] = tz;
}

void gsm_mm_build_information(uint8_t out[GSM_MM_INFORMATION_BYTES],
                              const GsmMmNetworkTime *t) {
    if (!out)
        return;
    out[0] = 0x05u;
    out[1] = 0x32u;
    out[2] = 0x47u;
    gsm_mm_scts_encode(out + 3, t, 0x00u);
}
