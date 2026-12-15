/* Shared protocol packing, private to the GSM SMS codecs. */
#ifndef GSM_SMS_INTERNAL_H
#define GSM_SMS_INTERNAL_H
#include "gsm/l3/gsm_sms.h"
int gsm_sms_i_dcs_supported(uint8_t dcs);
int gsm_sms_i_ud_wire_size(uint8_t dcs, size_t wire_udl, size_t *field_len);
int gsm_sms_i_ud_encode(uint8_t dcs, const uint8_t *udh, size_t udh_len,
    const uint8_t *ud, size_t ud_len, uint8_t *field, size_t field_cap,
    size_t *field_len, size_t *wire_udl);
int gsm_sms_i_ud_decode(uint8_t dcs, int udhi, const uint8_t *field,
    size_t field_len, size_t wire_udl, uint8_t *udh, size_t udh_cap,
    size_t *udh_len, uint8_t *ud, size_t ud_cap, size_t *ud_len);
#endif
