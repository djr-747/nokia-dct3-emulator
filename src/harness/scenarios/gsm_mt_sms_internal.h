/* Component-private physical/lifecycle seams; no native observation gates. */
#ifndef GSM_MT_SMS_INTERNAL_H
#define GSM_MT_SMS_INTERNAL_H
#include "harness/scenarios/gsm_mt_sms_adapter.h"
int gsm_mt_sms_i_queue_l2(GsmMtSmsAdapter *, const uint8_t *, uint32_t, int, uint8_t, uint8_t);
int gsm_mt_sms_i_rearm_page(GsmMtSmsAdapter *);
void gsm_mt_sms_i_page_admitted(GsmMtSmsAdapter *);
void gsm_mt_sms_i_expiry_check(GsmMtSmsAdapter *);
int gsm_mt_sms_i_payload_permitted(GsmMtSmsAdapter *);
int gsm_mt_sms_i_abort_poll(GsmMtSmsAdapter *);
int gsm_mt_sms_i_abort_delivered(GsmMtSmsAdapter *);
/* Called only after the physical adapter validates the UL assignment/tuple. */
int gsm_mt_sms_i_cancel_ul(GsmMtSmsAdapter *, const CobbaRfP1Event *);
uint32_t gsm_mt_sms_i_live_anchor(const GsmMtSmsAdapter *);
void gsm_mt_sms_i_physical_complete(GsmMtSmsAdapter *);
#endif
