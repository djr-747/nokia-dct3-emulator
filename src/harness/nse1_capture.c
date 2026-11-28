#include "harness/nse1_capture.h"
#include <string.h>

static int tuple_ok(const Nse1Tuple *t) { return t && t->assignment_generation && t->config_epoch && t->native_config_epoch &&
    t->arfcn <= 1023u && t->bsic < 64u && t->channel_type >= 4u && t->channel_type <= 15u &&
    t->tn < 8u && t->subslot < 8u && t->tsc < 8u; }
static int tuple_eq(const Nse1Tuple *a, const Nse1Tuple *b) { return a->assignment_generation==b->assignment_generation && a->config_epoch==b->config_epoch && a->native_config_epoch==b->native_config_epoch && a->arfcn==b->arfcn && a->bsic==b->bsic && a->channel_type==b->channel_type && a->tn==b->tn && a->subslot==b->subslot && a->tsc==b->tsc; }
static int window_ok(const Nse1Window *w) {
    unsigned i, j; uint32_t fn;
    /* GSM frame numbers wrap at the 26-bit hyperframe boundary.  The four
     * bursts are one contiguous observation, not four unrelated records. */
    if (!w || !w->block_fn) return 0;
    for (i=0;i<NSE1_BURSTS;i++) {
        int nonzero = 0;
        fn = (w->block_fn + i) % 2715648u;
        if (!w->burst[i].fn || w->burst[i].fn % 2715648u != fn ||
            !w->burst[i].hash_len || w->burst[i].hash_len>NSE1_HASH_MAX ||
            !w->burst[i].hash_alg || (i && w->burst[i].air_qs != (uint8_t)(w->burst[0].air_qs + i))) return 0;
        for (j=0;j<w->burst[i].hash_len;j++) if (w->burst[i].hash[j]) nonzero = 1;
        if (!nonzero) return 0;
    }
    if (!w->burst[0].air_qs) return 0;
    return 1;
}
static int d2m_equal(const Nse1D2mSnapshot *s, const NativeD2mReport *r) {
    return s->native_sequence == r->sequence && s->producer_start == r->producer_start &&
        s->producer_end == r->producer_end && s->head_before == r->head_before &&
        s->op == r->op && s->len == r->len && s->tuple.assignment_generation == r->assignment_generation &&
        s->tuple.config_epoch == r->config_epoch && s->tuple.native_config_epoch == r->native_config_epoch &&
        s->tuple.arfcn == r->arfcn && s->tuple.bsic == r->bsic && s->tuple.channel_type == r->channel_type &&
        s->tuple.tn == r->tn && s->tuple.subslot == r->subslot && s->tuple.tsc == r->tsc && s->fn == r->fn &&
        !memcmp(s->body, r->body, r->len);
}
static void reject(Nse1CaptureLedger *l) { l->snap.state=NSE1_INVALID; l->snap.rejected++; }
void nse1_capture_reset(Nse1CaptureLedger *l) { if (l) memset(l,0,sizeof *l); if (l) l->snap.state=NSE1_EMPTY; }
Nse1CaptureStatus nse1_capture_status(const Nse1CaptureLedger *l) { Nse1CaptureStatus s={NSE1_INVALID,0}; if(l){s.state=l->snap.state;s.rejected=l->snap.rejected;} return s; }

int nse1_capture_ingress(Nse1CaptureLedger *l, const Nse1Ingress *in) {
    unsigned i; if (!l || !in || l->snap.state != NSE1_EMPTY || !in->source.source_seq || !in->source.source_id || !in->source.provenance ||
        !tuple_ok(&in->tuple) || !window_ok(&in->window)) { if(l) reject(l); return 0; }
    for(i=0;i<NSE1_L2_LEN;i++) (void)in->l2[i]; /* raw bytes are intentionally opaque */
    l->snap.ingress=*in; l->snap.state=NSE1_INGRESS_CAPTURED; l->seen_source=1; return 1;
}

int nse1_capture_observe_d2m(Nse1CaptureLedger *l, const NativeD2mReport *r) {
    Nse1Tuple t;
    memset(&t, 0, sizeof t);
    if (!l || !r || (l->snap.state!=NSE1_INGRESS_CAPTURED && l->snap.state!=NSE1_D2M_SNAPSHOT) || !r->sequence || r->len>NATIVE_D2M_MAX_BODY || r->head_advanced > 1 ||
        !r->assignment_valid || !r->config_valid || !r->native_config_valid || !r->arfcn_valid || !r->bsic_valid || !r->channel_type_valid ||
        !r->tn_valid || !r->subslot_valid || !r->tsc_valid || !r->fn_valid) { if(l) reject(l); return 0; }
    t.assignment_generation=r->assignment_generation; t.config_epoch=r->config_epoch; t.native_config_epoch=r->native_config_epoch;
    t.arfcn=r->arfcn;t.bsic=r->bsic;t.channel_type=r->channel_type;t.tn=r->tn;t.subslot=r->subslot;t.tsc=r->tsc;
    if (!tuple_eq(&t,&l->snap.ingress.tuple) || r->fn != l->snap.ingress.window.block_fn) { reject(l); return 0; }
    if (l->snap.state == NSE1_D2M_SNAPSHOT) {
        /* Keep the first report immutable.  A later packet may only prove the
         * real consumer-head transition for that exact report. */
        if (!r->head_advanced || l->snap.d2m.head_after != l->snap.d2m.head_before ||
            r->head_before != l->snap.d2m.head_before || r->head_after == r->head_before ||
            !d2m_equal(&l->snap.d2m, r)) { reject(l); return 0; }
        l->snap.d2m.head_after = r->head_after;
        l->snap.state = NSE1_D2M_DRAINED;
        return 1;
    }
    /* The first observation is the immutable pre-drain snapshot.  A report
     * which already claims the consumer head advanced would lose the
     * before/after evidence, so it is never accepted as the first packet. */
    if (r->head_advanced || r->head_after != r->head_before) { reject(l); return 0; }
    l->snap.d2m.native_sequence=r->sequence; l->snap.d2m.producer_start=r->producer_start; l->snap.d2m.producer_end=r->producer_end;
    l->snap.d2m.head_before=r->head_before; l->snap.d2m.head_after=r->head_after; l->snap.d2m.op=r->op; l->snap.d2m.len=r->len;
    memcpy(l->snap.d2m.body,r->body,r->len); l->snap.d2m.tuple=t; l->snap.d2m.fn=r->fn;
    l->snap.state = NSE1_D2M_SNAPSHOT; return 1;
}
int nse1_capture_ack(Nse1CaptureLedger *l, const Nse1Ack *a) {
    if(!l||!a||l->snap.state!=NSE1_D2M_DRAINED||!a->native_sequence||a->native_sequence!=l->snap.d2m.native_sequence||
       !a->source_id||!a->provenance||a->source_id!=l->snap.ingress.source.source_id||a->provenance!=l->snap.ingress.source.provenance||
       a->config_epoch!=l->snap.ingress.tuple.config_epoch||a->native_config_epoch!=l->snap.ingress.tuple.native_config_epoch||
       !a->len||a->len>NSE1_ACK_MAX||!tuple_eq(&a->tuple,&l->snap.ingress.tuple)){if(l)reject(l);return 0;}
    l->snap.ack=*a;l->snap.state=NSE1_COMPLETE;return 1;
}
int nse1_capture_snapshot(const Nse1CaptureLedger *l,Nse1CaptureSnapshot *out){if(!l||!out)return 0;*out=l->snap;return 1;}
