/* MT-SMS LAPDm validation, sequence tracking and release framing. */
#include "harness/scenarios/gsm_mt_sms_link.h"
#include <string.h>

int gsm_mt_sms_link_fill_tail(const uint8_t *l2, unsigned start)
{
    if (!l2 || start > GSM_UA_L2_BYTES)
        return 0;
    for (unsigned i = start; i < GSM_UA_L2_BYTES; ++i)
        if (l2[i] != 0x2Bu)
            return 0;
    return 1;
}

/* A Paging Response is an SAPI-0 SABM carrying a 16-octet RR L3 field.
 * Keep identity bytes opaque (they are firmware/SIM dependent), but require
 * the complete fixed transport and message discriminator. */
int gsm_mt_sms_link_paging_response_valid(const uint8_t *l2)
{
    return l2 && l2[0] == 0x01u && l2[1] == 0x3Fu && l2[2] == 0x41u &&
           l2[3] == 0x06u && l2[4] == 0x27u && gsm_mt_sms_link_fill_tail(l2, 19u);
}

int gsm_mt_sms_link_cipher_complete_valid(const uint8_t *l2)
{
    return l2 && l2[0] == 0x01u && (l2[1] & 0xEFu) == 0x20u && l2[2] == 0x09u &&
           l2[3] == 0x06u && l2[4] == 0x32u && gsm_mt_sms_link_fill_tail(l2, 5u);
}

int gsm_mt_sms_link_sapi3_ua_valid(const uint8_t *l2)
{
    return l2 && l2[0] == 0x0Fu && l2[1] == 0x73u && l2[2] == 0x01u &&
           gsm_mt_sms_link_fill_tail(l2, 3u);
}

int gsm_mt_sms_link_release_ack_valid(const GsmMtSmsAdapter *a, const uint8_t *l2)
{
    if (!a || !l2) return 0;
    uint8_t want = (uint8_t)((((a->release_l2[1] >> 1) & 7u)+1u) & 7u);
    return l2[0] == 3u && (l2[1] & 0x1Fu) == 1u &&
        (l2[1] >> 5) == want && l2[2] == 1u &&
        gsm_mt_sms_link_fill_tail(l2,3u);
}

void gsm_mt_sms_link_note_sapi0_uplink(GsmMtSmsAdapter *a, const CobbaRfP1Event *e)
{
    uint8_t control;
    uint8_t ns;
    uint8_t nr;

    if (!a || !e || e->type != COBBA_RF_P1_UL_BLOCK ||
        e->ul.lapdm.sapi != 0u)
        return;
    control = e->ul.l2[1];
    if (e->ul.lapdm.kind == GSM_UL_LAPDM_I) {
        ns = (uint8_t)((control >> 1) & 7u);
        nr = (uint8_t)((control >> 5) & 7u);
        /* The next BTS I-frame acknowledges the handset N(S), while its
         * own N(S) follows the handset's N(R) acknowledgement. */
        a->sapi0_rx_nr = (uint8_t)((ns + 1u) & 7u);
        a->sapi0_tx_ns = nr;
    } else if (e->ul.lapdm.kind == GSM_UL_LAPDM_RR) {
        a->sapi0_tx_ns = (uint8_t)((control >> 5) & 7u);
    }
}

void gsm_mt_sms_link_build_release(const GsmMtSmsAdapter *a,
                          uint8_t l2[GSM_UA_L2_BYTES])
{
    memset(l2, 0x2Bu, GSM_UA_L2_BYTES);
    l2[0] = 0x03u;
    /* I-format control: retain the current SAPI-0 N(S)/N(R) tuple.  The
     * native 5110 path therefore emits 03 22 0D 06 0D 00 for its ordinary
     * one-frame release (N(S)=1, N(R)=1), while retries preserve the same
     * immutable bytes. */
    l2[1] = (uint8_t)(((a ? a->sapi0_tx_ns : 1u) & 7u) << 1 |
                      (((a ? a->sapi0_rx_nr : 1u) & 7u) << 5));
    l2[2] = 0x0Du;
    l2[3] = 0x06u;
    l2[4] = 0x0Du;
    l2[5] = 0x00u;
}
