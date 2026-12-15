/* Independent SMS-STATUS-REPORT vectors and malformed-input boundaries. */
#include "gsm/l3/gsm_sms.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static const uint8_t basic[]={
    0x06,0x5a,0x05,0x81,0x21,0x43,0xf5,
    0x62,0x11,0x52,0x32,0x95,0x10,0x00,
    0x62,0x11,0x62,0x00,0x00,0x00,0x00,0x00
};

static GsmSmsStatusReport report(void)
{
    GsmSmsStatusReport s={0};
    s.first_octet=6u; s.message_ref=0x5au; s.ra_digits=5u; s.ra_toa=0x81u; s.ra_len=3u;
    memcpy(s.ra,basic+4u,3u); memcpy(s.scts,basic+7u,7u); memcpy(s.discharge,basic+14u,7u);
    return s;
}

static void vectors(void)
{
    GsmSmsStatusReport s=report(),decoded; uint8_t wire[176]; size_t n=0;
    assert(gsm_sms_status_report_encode(&s,wire,sizeof wire,&n)==GSM_SMS_OK);
    assert(n==sizeof basic && !memcmp(wire,basic,n));
    assert(gsm_sms_status_report_decode(basic,sizeof basic,&decoded)==GSM_SMS_OK);
    assert(!memcmp(&s,&decoded,sizeof s) && gsm_sms_mt_tpdu_validate(basic,sizeof basic)==GSM_SMS_OK);
    for (unsigned mr=0u;mr<256u;++mr) {
        s.message_ref=(uint8_t)mr;
        assert(gsm_sms_status_report_encode(&s,wire,sizeof wire,&n)==GSM_SMS_OK);
        assert(gsm_sms_status_report_decode(wire,n,&decoded)==GSM_SMS_OK && decoded.message_ref==mr);
    }
    for (unsigned status=0u;status<256u;++status) {
        memcpy(wire,basic,sizeof basic); wire[sizeof basic-1u]=(uint8_t)status;
        assert(gsm_sms_status_report_decode(wire,sizeof basic,&decoded)==GSM_SMS_OK && decoded.status==status);
    }
    /* Empty TP-PI is distinct from absence, and remains a valid report. */
    s=report(); s.pi_present=1u;
    assert(gsm_sms_status_report_encode(&s,wire,sizeof wire,&n)==GSM_SMS_OK && n==sizeof basic+1u);
    assert(wire[n-1u]==0u && gsm_sms_status_report_decode(wire,n,&decoded)==GSM_SMS_OK);
    assert(decoded.pi_present && !decoded.has_pid && !decoded.has_dcs && !decoded.has_ud);
    puts("status report: independent mandatory fields, every MR, reserved status preservation, empty PI");
}

static void optional_data(void)
{
    GsmSmsStatusReport s=report(),decoded; uint8_t wire[176],expected[176]; size_t n;
    s.pi_present=s.has_pid=s.has_dcs=s.has_ud=1u; s.pid=0x7fu; s.dcs=8u;
    s.ud_len=4u; memcpy(s.ud,(uint8_t[]){3,0xa9,0x4e,0x2d},4u);
    memcpy(expected,basic,sizeof basic);
    const uint8_t optional[]={7,0x7f,8,4,3,0xa9,0x4e,0x2d};
    memcpy(expected+sizeof basic,optional,sizeof optional);
    assert(gsm_sms_status_report_encode(&s,wire,sizeof wire,&n)==GSM_SMS_OK);
    assert(n==sizeof basic+sizeof optional && !memcmp(wire,expected,n));
    assert(gsm_sms_status_report_decode(wire,n,&decoded)==GSM_SMS_OK && !memcmp(&s,&decoded,sizeof s));
    s=report(); s.first_octet=0x46u; s.pi_present=s.has_ud=1u;
    s.udh_len=6u; memcpy(s.udh,(uint8_t[]){5,0,3,0x7a,2,1},6u); s.ud_len=1u; s.ud[0]='A';
    memcpy(expected,basic,sizeof basic); expected[0]=0x46u;
    const uint8_t septets[]={4,8,5,0,3,0x7a,2,1,0x82}; /* Seven header septets + A, one fill bit. */
    memcpy(expected+sizeof basic,septets,sizeof septets);
    assert(gsm_sms_status_report_encode(&s,wire,sizeof wire,&n)==GSM_SMS_OK);
    assert(n==sizeof basic+sizeof septets && !memcmp(wire,expected,n));
    assert(gsm_sms_status_report_decode(wire,n,&decoded)==GSM_SMS_OK && !memcmp(&s,&decoded,sizeof s));
    /* DCS omitted with UD present means the default GSM7 alphabet. */
    assert(!decoded.has_dcs && decoded.dcs==0u && decoded.ud[0]=='A');
    s=report(); s.pi_present=s.has_pid=s.has_dcs=s.has_ud=1u;
    s.ra_digits=20u; s.ra_len=10u; memset(s.ra,0x21,10u);
    s.ud_len=160u; memset(s.ud,'A',160u);
    assert(gsm_sms_status_report_encode(&s,wire,sizeof wire,&n)==GSM_SMS_OK && n==173u);
    assert(gsm_sms_status_report_decode(wire,n,&decoded)==GSM_SMS_OK && !memcmp(&s,&decoded,sizeof s));
    puts("status report: optional UCS2, numeric RA, opaque UDH, default-DCS GSM7 fill, maximum payload");
}

static void malformed(void)
{
    GsmSmsStatusReport s=report(),before,out; uint8_t bytes[177],canary[177]; size_t length;
    memset(&out,0xa5,sizeof out); before=out;
    for (size_t n=0;n<sizeof basic;++n) {
        assert(gsm_sms_status_report_decode(basic,n,&out)!=GSM_SMS_OK);
        assert(!memcmp(&out,&before,sizeof out));
    }
    for (unsigned i=0;i<sizeof basic;++i) {
        memcpy(bytes,basic,sizeof basic);
        if (i==0u) bytes[i]=1u;
        else if (i==2u) bytes[i]=21u;
        else if (i==3u) bytes[i]=1u;
        else if (i>=4u && i<=6u) bytes[i]=0xeeu;
        else if (i>=7u && i<=20u) bytes[i]=0xffu;
        else continue;
        assert(gsm_sms_status_report_decode(bytes,sizeof basic,&out)!=GSM_SMS_OK);
        assert(!memcmp(&out,&before,sizeof out));
    }
    memcpy(bytes,basic,sizeof basic); bytes[0]=0x96u; /* Spare bits ignored on receipt. */
    assert(gsm_sms_status_report_decode(bytes,sizeof basic,&out)==GSM_SMS_OK && out.first_octet==0x96u);
    memcpy(bytes,basic,sizeof basic); bytes[sizeof basic]=0x08u; bytes[sizeof basic+1u]=0xfeu;
    assert(gsm_sms_status_report_decode(bytes,sizeof basic+2u,&out)==GSM_SMS_OK); /* Future PI information ignored. */
    bytes[sizeof basic]=0u;
    assert(gsm_sms_status_report_decode(bytes,sizeof basic+2u,&out)==GSM_SMS_INVALID);
    bytes[sizeof basic]=0x80u;
    assert(gsm_sms_status_report_decode(bytes,sizeof basic+1u,&out)==GSM_SMS_UNSUPPORTED);
    bytes[sizeof basic]=7u;
    assert(gsm_sms_status_report_decode(bytes,sizeof basic+1u,&out)==GSM_SMS_TRUNCATED);
    s=report(); s.ra_toa=0xd0u;
    assert(gsm_sms_status_report_encode(&s,bytes,sizeof bytes,&length)==GSM_SMS_UNSUPPORTED);
    s=report(); s.scts[1]=0x20u; s.scts[2]=0x03u; /* February30. */
    assert(gsm_sms_status_report_encode(&s,bytes,sizeof bytes,&length)==GSM_SMS_INVALID);
    s=report(); s.has_ud=1u;
    assert(gsm_sms_status_report_encode(&s,bytes,sizeof bytes,&length)==GSM_SMS_INVALID);
    s=report(); s.pi_present=s.has_dcs=s.has_ud=1u; s.dcs=0xf8u; /* Reserved padding bit in the class group. */
    assert(gsm_sms_status_report_encode(&s,bytes,sizeof bytes,&length)==GSM_SMS_UNSUPPORTED);
    s=report(); s.first_octet|=0x40u;
    assert(gsm_sms_status_report_encode(&s,bytes,sizeof bytes,&length)==GSM_SMS_INVALID);
    s=report(); s.status=0x80u; /* Sender clears this spare bit; receiver preserves unknown status bytes. */
    assert(gsm_sms_status_report_encode(&s,bytes,sizeof bytes,&length)==GSM_SMS_INVALID);
    s=report(); memset(bytes,0xa5,sizeof bytes); memcpy(canary,bytes,sizeof bytes); length=999u;
    assert(gsm_sms_status_report_encode(&s,bytes,sizeof basic-1u,&length)==GSM_SMS_TOO_LARGE);
    assert(length==999u && !memcmp(bytes,canary,sizeof bytes));
    assert(gsm_sms_status_report_decode(bytes,sizeof bytes,&out)==GSM_SMS_TOO_LARGE);
    assert(gsm_sms_status_report_decode(NULL,0,&out)==GSM_SMS_BAD_ARGUMENT);
    assert(gsm_sms_status_report_encode(NULL,bytes,sizeof bytes,&length)==GSM_SMS_BAD_ARGUMENT);
    puts("status report: atomic failure, malformed lengths/address/time/PI/UDHI/DCS, explicit unsupported forms");
}

int main(void) { vectors(); optional_data(); malformed(); return 0; }
