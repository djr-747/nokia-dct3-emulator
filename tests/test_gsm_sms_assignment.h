#ifndef TEST_GSM_SMS_ASSIGNMENT_H
#define TEST_GSM_SMS_ASSIGNMENT_H

#include "gsm/l2/gsm_ua.h"

/* Change one item of evidence at a time. Tests use the normal service
 * entry points with distinct MO and MT channel and subscriber data. */
static int vary_sms_assignment(CobbaRfP1Event *e, unsigned test)
{
    switch (test) {
    case 0: ++e->assignment_generation; break;
    case 1: ++e->config_epoch; break;
    case 2: ++e->arfcn; break;
    case 3: ++e->bsic; break;
    case 4: ++e->channel_type; break;
    case 5: ++e->tn; break;
    case 6: ++e->subslot; break;
    case 7: ++e->tsc; break;
    case 8: e->assignment_valid = 0; break;
    case 9: e->config_valid = 0; break;
    case 10: e->arfcn_valid = 0; break;
    case 11: e->bsic_valid = 0; break;
    case 12: e->channel_type_valid = 0; break;
    case 13: e->tn_valid = 0; break;
    case 14: e->subslot_valid = 0; break;
    case 15: e->tsc_valid = 0; break;
    default: return 0;
    }
    return 1;
}

static int vary_sms_uplink(CobbaRfP1Event *e, unsigned test)
{
    GsmUlBlockMeta *m = &e->ul.meta;
    switch (test) {
    case 0: e->ul.decode_result = GSM_UL_DECODE_BAD_FIRE; break;
    case 1: m->source_seq = 0; break;
    case 2: m->cfg_epoch = e->config_epoch; break; // must use assignment generation
    case 3: e->block_fn = m->block_fn = GSM_UA_FN_MODULUS; break;
    case 4: ++m->arfcn; break;
    case 5: ++m->bsic; break;
    case 6: ++m->tn; break;
    case 7: ++m->subslot; break;
    case 8: ++m->tsc; break;
    case 9: e->block_fn = 0; break; // a missing label is not an SMS wildcard
    case 10: e->type = COBBA_RF_P1_UA; break;
    default: return 0;
    }
    return 1;
}

#endif
