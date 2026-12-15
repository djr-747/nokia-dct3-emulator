#ifndef GSM_MO_CALL_SETUP_H
#define GSM_MO_CALL_SETUP_H

#include <stdint.h>

/* Package-private codecs; they do not read or advance call state. */
int gsm_mo_call_decode_emergency_setup(const uint8_t *info, unsigned length,
                                       uint8_t *mobile_ti_pd);
int gsm_mo_call_decode_setup(const uint8_t *info, unsigned length, char out[21],
                              uint8_t *out_len, uint8_t *mobile_ti_pd,
                         const char *expected, uint8_t *csd_bearer);

#endif /* GSM_MO_CALL_SETUP_H */
