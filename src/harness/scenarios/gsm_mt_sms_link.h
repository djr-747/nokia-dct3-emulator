#ifndef GSM_MT_SMS_LINK_H
#define GSM_MT_SMS_LINK_H

#include "harness/scenarios/gsm_mt_sms_adapter.h"
#include "gsm/l2/gsm_ua.h"

int gsm_mt_sms_link_fill_tail(const uint8_t *l2, unsigned start);
int gsm_mt_sms_link_paging_response_valid(const uint8_t *l2);
int gsm_mt_sms_link_cipher_complete_valid(const uint8_t *l2);
int gsm_mt_sms_link_sapi3_ua_valid(const uint8_t *l2);
int gsm_mt_sms_link_release_ack_valid(const GsmMtSmsAdapter *, const uint8_t *l2);
void gsm_mt_sms_link_note_sapi0_uplink(GsmMtSmsAdapter *a,
                                       const CobbaRfP1Event *e);
void gsm_mt_sms_link_build_release(const GsmMtSmsAdapter *a,
                                    uint8_t l2[GSM_UA_L2_BYTES]);

#endif /* GSM_MT_SMS_LINK_H */
