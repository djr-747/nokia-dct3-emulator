#ifndef GSM_MO_SMS_NATIVE_H
#define GSM_MO_SMS_NATIVE_H
#include "harness/scenarios/gsm_mo_sms_adapter.h"
/* Component-private optional receipt join; never a protocol gate. */
int gsm_mo_sms_native_ua_join(GsmMoSmsAdapter *adapter);
#endif
