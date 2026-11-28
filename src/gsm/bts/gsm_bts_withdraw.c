/* Network owner cancellation of exact, future transmissions. */
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/radio/radio_owner.h"
#include <string.h>

static int air_now(const CobbaRfOwner *o, uint64_t *now)
{
    if (!o || !o->bts || !o->radio || !o->bts_phase_qs ||
        o->bts->clock.qs > UINT64_MAX-*o->bts_phase_qs) return 0;
    *now = o->bts->clock.qs+*o->bts_phase_qs;
    return 1;
}

int cobba_rf_bts_withdraw_page(CobbaRfOwner *o, uint64_t seq, uint32_t epoch)
{
    uint64_t now;
    GsmBtsPage *p;
    if (!seq || !epoch || !air_now(o,&now)) return 0;
    p = &o->bts->page;
    if (o->bts->epoch != epoch || p->cfg_epoch != epoch || p->seq != seq ||
        !p->pending || p->air_pending || !o->radio->page_wave_valid ||
        now >= p->block_start_qs) return 0;
    p->pending = 0u;
    o->radio->page_wave_valid = 0u;
    return 1;
}

int cobba_rf_bts_withdraw_sdcch_dl(CobbaRfOwner *o, const GsmBtsSdcchDl *e)
{
    uint64_t now;
    GsmBtsSdcchDlState *s;
    const GsmBtsSdcchDl *p;
    if (!e || !e->source_seq || !e->source || !e->provenance ||
        !e->cfg_epoch || !e->assignment_generation || !air_now(o,&now)) return 0;
    s = &o->bts->sdcch_dl; p = &s->pub;
    if (!s->valid || s->air || !p->pending || p->air_pending ||
        now >= s->start_qs || o->bts->epoch != e->cfg_epoch ||
        o->bts->assignment_generation != e->assignment_generation ||
        p->source_seq != e->source_seq || p->source != e->source ||
        p->provenance != e->provenance || p->block_fn != e->block_fn ||
        p->cfg_epoch != e->cfg_epoch || p->assignment_generation != e->assignment_generation ||
        p->native_config_epoch != e->native_config_epoch ||
        p->arfcn != e->arfcn || p->bsic != e->bsic || p->tn != e->tn ||
        p->subslot != e->subslot || p->tsc != e->tsc ||
        memcmp(p->l2,e->l2,sizeof p->l2)) return 0;
    s->valid = 0u; s->air = 0u;
    s->pub.pending = 0u; s->pub.air_pending = 0u;
    ++s->pub.invalidated;
    return 1;
}
