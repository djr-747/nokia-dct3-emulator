#ifndef GSM_LINK_SMS_CLIENT_INTERNAL_H
#define GSM_LINK_SMS_CLIENT_INTERNAL_H
#include "net/gsm_link_sms_client.h"
#include "net/gsm_link_agent.h"
enum {
    SMS_JOB_NONE, SMS_JOB_MO_PREPARE, SMS_JOB_MO_RESULT, SMS_JOB_MO_COMPLETE,
    SMS_JOB_MO_CLOSE, SMS_JOB_MO_SCAN, SMS_JOB_MT_PREPARE, SMS_JOB_MT_AIR,
    SMS_JOB_MT_RESULT, SMS_JOB_MT_CONFIRM, SMS_JOB_MT_SCAN
};
int gsm_link_sms_client_field(const char *, const char *, char *, unsigned, unsigned);
int gsm_link_sms_client_number(const char *, const char *, uint64_t *);
int gsm_link_sms_client_id(const char *, const char *, char [33]);
GsmLinkWireSmsOutcome gsm_link_sms_client_outcome(const char *);
const char *gsm_link_sms_client_outcome_name(GsmLinkWireSmsOutcome);
void gsm_link_sms_client_base(GsmLinkSmsClient *, const GsmLinkAgent *, GsmLinkWireMsg *, GsmLinkWireType, const char *);
int gsm_link_sms_client_job(GsmLinkSmsClient *, unsigned, const char *, const char *);
int gsm_link_sms_client_mo_reply(GsmLinkSmsClient *, unsigned, const char *);
int gsm_link_sms_client_mt_reply(GsmLinkSmsClient *, unsigned, const char *);
int gsm_link_sms_client_mo_wire(GsmLinkSmsClient *, const GsmLinkWireMsg *);
int gsm_link_sms_client_mt_wire(GsmLinkSmsClient *, const GsmLinkWireMsg *);
int gsm_link_sms_client_mo_event(GsmLinkSmsClient *, const GsmLinkSmsRecord *);
int gsm_link_sms_client_mt_event(GsmLinkSmsClient *, const GsmLinkSmsRecord *);
void gsm_link_sms_client_mo_pump(GsmLinkSmsClient *, GsmLinkAgent *, GsmLinkSmsPort *);
void gsm_link_sms_client_mt_pump(GsmLinkSmsClient *, GsmLinkAgent *, GsmLinkSmsPort *);
#endif
