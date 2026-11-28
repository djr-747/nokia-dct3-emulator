/* SMS-STATUS-REPORT (TS23.040 9.2.2.3). No routing or handset state. */
#include "gsm/l3/gsm_sms_internal.h"
#include <string.h>

static int address_valid(const GsmSmsStatusReport *s)
{
    if (!s->ra_digits || s->ra_digits>20u || !(s->ra_toa & 0x80u) ||
        s->ra_len!=(s->ra_digits+1u)/2u) return GSM_SMS_INVALID;
    if ((s->ra_toa & 0x70u)==0x50u) return GSM_SMS_UNSUPPORTED;
    for (unsigned i=0;i<s->ra_digits;++i)
        if (((s->ra[i/2u]>>((i & 1u)*4u)) & 15u)>9u) return GSM_SMS_INVALID;
    if ((s->ra_digits & 1u) && (s->ra[s->ra_len-1u]>>4)!=15u) return GSM_SMS_INVALID;
    return GSM_SMS_OK;
}

static int timestamp_valid(const uint8_t *t)
{
    unsigned v[6];
    for (unsigned i=0;i<6u;++i) {
        if ((t[i] & 15u)>9u || (t[i]>>4)>9u) return 0;
        v[i]=(t[i] & 15u)*10u+(t[i]>>4);
    }
    if (!v[1] || v[1]>12u || !v[2] || v[3]>23u || v[4]>59u || v[5]>59u) return 0;
    static const unsigned days[]={31,28,31,30,31,30,31,31,30,31,30,31};
    unsigned last=days[v[1]-1u]+(v[1]==2u && v[0]%4u==0u);
    /* Timezone's low-nibble bit3 is its sign; the other bits are decimal. */
    return v[2]<=last && (t[6]>>4)<=9u;
}

int gsm_sms_status_report_encode(const GsmSmsStatusReport *s,uint8_t *out,
                                 size_t capacity,size_t *length)
{
    uint8_t bytes[GSM_SMS_MAX_TPDU_BYTES],field[GSM_SMS_MAX_TPDU_BYTES];
    size_t n=0u,field_len=0u,udl=0u; int rc;
    if (!s || !out || !length) return GSM_SMS_BAD_ARGUMENT;
    if ((s->first_octet & 0x93u)!=2u || (s->status & 0x80u) || s->pi_present>1u ||
        s->has_pid>1u || s->has_dcs>1u || s->has_ud>1u ||
        (!s->pi_present && (s->has_pid || s->has_dcs || s->has_ud)) ||
        (!s->has_pid && s->pid) || (!s->has_dcs && s->dcs) ||
        (!s->has_ud && (s->ud_len || s->udh_len)) ||
        !!(s->first_octet & 0x40u)!=!!s->udh_len ||
        !timestamp_valid(s->scts) || !timestamp_valid(s->discharge)) return GSM_SMS_INVALID;
    rc=address_valid(s); if (rc!=GSM_SMS_OK) return rc;
    if (s->has_ud) {
        rc=gsm_sms_i_ud_encode(s->dcs,s->udh,s->udh_len,s->ud,s->ud_len,
            field,sizeof field,&field_len,&udl);
        if (rc!=GSM_SMS_OK) return rc;
    } else if (s->has_dcs && s->dcs!=0u && s->dcs!=4u && s->dcs!=8u) return GSM_SMS_UNSUPPORTED;
    size_t need=19u+s->ra_len+s->pi_present+s->has_pid+s->has_dcs+s->has_ud+field_len;
    if (need>sizeof bytes || need>capacity) return GSM_SMS_TOO_LARGE;
    bytes[n++]=s->first_octet; bytes[n++]=s->message_ref;
    bytes[n++]=s->ra_digits; bytes[n++]=s->ra_toa;
    memcpy(bytes+n,s->ra,s->ra_len); n+=s->ra_len;
    memcpy(bytes+n,s->scts,7u); n+=7u;
    memcpy(bytes+n,s->discharge,7u); n+=7u; bytes[n++]=s->status;
    if (s->pi_present) bytes[n++]=(uint8_t)(s->has_pid | (s->has_dcs<<1) | (s->has_ud<<2));
    if (s->has_pid) bytes[n++]=s->pid;
    if (s->has_dcs) bytes[n++]=s->dcs;
    if (s->has_ud) { bytes[n++]=(uint8_t)udl; memcpy(bytes+n,field,field_len); n+=field_len; }
    memcpy(out,bytes,n); *length=n; return GSM_SMS_OK;
}

int gsm_sms_status_report_decode(const uint8_t *in,size_t length,GsmSmsStatusReport *out)
{
    GsmSmsStatusReport s={0}; size_t n=0u; int rc;
    if (!in || !out) return GSM_SMS_BAD_ARGUMENT;
    if (length<19u) return GSM_SMS_TRUNCATED;
    if (length>GSM_SMS_MAX_TPDU_BYTES) return GSM_SMS_TOO_LARGE;
    if ((in[0] & 3u)!=2u) return GSM_SMS_INVALID;
    s.first_octet=in[n++]; s.message_ref=in[n++];
    s.ra_digits=in[n++]; s.ra_toa=in[n++];
    if (!s.ra_digits || s.ra_digits>20u) return GSM_SMS_INVALID;
    s.ra_len=(uint8_t)((s.ra_digits+1u)/2u);
    if (length<19u+s.ra_len) return GSM_SMS_TRUNCATED;
    memcpy(s.ra,in+n,s.ra_len); n+=s.ra_len;
    rc=address_valid(&s); if (rc!=GSM_SMS_OK) return rc;
    memcpy(s.scts,in+n,7u); n+=7u;
    memcpy(s.discharge,in+n,7u); n+=7u; s.status=in[n++];
    if (!timestamp_valid(s.scts) || !timestamp_valid(s.discharge)) return GSM_SMS_INVALID;
    if (n<length) {
        uint8_t pi=in[n++]; s.pi_present=1u;
        if (pi & 0x80u) return GSM_SMS_UNSUPPORTED; /* Future PI extension octets. */
        s.has_pid=pi & 1u; s.has_dcs=(pi>>1) & 1u; s.has_ud=(pi>>2) & 1u;
        if (n+s.has_pid+s.has_dcs+s.has_ud>length) return GSM_SMS_TRUNCATED;
        if (s.has_pid) s.pid=in[n++];
        if (s.has_dcs) s.dcs=in[n++];
        if (s.has_ud) {
            size_t udl=in[n++],field_len,udh_len=0u,ud_len=0u;
            if (s.dcs!=0u && s.dcs!=4u && s.dcs!=8u) return GSM_SMS_UNSUPPORTED;
            field_len=s.dcs ? udl : (udl*7u+7u)/8u;
            if (field_len>length-n) return GSM_SMS_TRUNCATED;
            rc=gsm_sms_i_ud_decode(s.dcs,!!(s.first_octet & 0x40u),in+n,field_len,udl,
                s.udh,sizeof s.udh,&udh_len,s.ud,sizeof s.ud,&ud_len);
            if (rc!=GSM_SMS_OK) return rc;
            s.udh_len=(uint8_t)udh_len; s.ud_len=(uint8_t)ud_len; n+=field_len;
        } else if (s.has_dcs && s.dcs!=0u && s.dcs!=4u && s.dcs!=8u) return GSM_SMS_UNSUPPORTED;
        /* Reserved PI bits announce trailing future information: ignore it
         * as specified, while validating all known mandatory/optional fields. */
        if (!(pi & 0x78u) && n!=length) return GSM_SMS_INVALID;
    }
    if (!!(s.first_octet & 0x40u)!=!!s.udh_len) return GSM_SMS_INVALID;
    *out=s; return GSM_SMS_OK;
}

int gsm_sms_mt_tpdu_validate(const uint8_t *bytes,size_t length)
{
    if (!bytes || !length) return GSM_SMS_BAD_ARGUMENT;
    if ((bytes[0] & 3u)==2u) {
        GsmSmsStatusReport report; return gsm_sms_status_report_decode(bytes,length,&report);
    }
    GsmSmsDeliver deliver; return gsm_sms_deliver_decode(bytes,length,&deliver);
}
