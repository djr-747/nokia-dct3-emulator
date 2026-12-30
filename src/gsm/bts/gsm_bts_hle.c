#include "gsm/bts/gsm_bts_hle.h"

#include <string.h>

#include "gsm/bts/gsm_bts_si.h"

void dsp_radio_event_init(DspRadioEvent *ev, DspRadioEventKind kind,
                          GsmAirChannel channel, uint32_t fn, uint8_t tn,
                          uint32_t epoch) {
    if (!ev)
        return;
    ev->kind = kind;
    ev->channel = channel;
    ev->fn = fn;
    ev->tn = tn;
    ev->epoch = epoch;
}

int dsp_radio_event_current(const GsmBtsState *st, const DspRadioEvent *ev) {
    if (!st || !ev)
        return 0;
    return gsm_bts_event_current(st, ev->epoch);
}

int gsm_bts_hle_si(const GsmBtsState *st, unsigned tc, uint8_t out[23]) {
    unsigned si;
    if (!st || !out || !st->frozen)
        return 0;
    si = gsm_bts_si_bcch_tc(tc);
    if (si == 0u)
        gsm_bts_si1_l2(&st->cfg, out);
    else if (si == 1u)
        gsm_bts_si2_l2(&st->cfg, out);
    else if (si == 2u)
        gsm_bts_si3_l2(&st->cfg, out);
    else
        gsm_bts_si4_l2(&st->cfg, out);
    return 1;
}

void dsp_uplink_intent_init(DspUplinkIntent *in, DspUplinkKind kind,
                            GsmAirChannel channel, uint32_t fn, uint8_t tn,
                            uint32_t epoch, const uint8_t *data,
                            unsigned len) {
    if (!in)
        return;
    in->kind = kind;
    in->channel = channel;
    in->fn = fn;
    in->tn = tn;
    in->epoch = epoch;
    /* One record carries one L2 block: anything longer is not valid
     * single-block intent, so clamp rather than overflow. */
    if (len > DSP_UPLINK_MAX_BYTES)
        len = DSP_UPLINK_MAX_BYTES;
    if (len > 0u && data) {
        memcpy(in->data, data, len);
        in->len = (uint8_t)len;
    } else {
        in->len = 0u;
        memset(in->data, 0, sizeof in->data);
    }
}

int dsp_uplink_intent_current(const GsmBtsState *st,
                              const DspUplinkIntent *in) {
    if (!st || !in)
        return 0;
    return gsm_bts_event_current(st, in->epoch);
}
