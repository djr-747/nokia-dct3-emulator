#include "gsm/bts/gsm_bts.h"
#include "gsm/radio/clocks.h"

#include <string.h>

void gsm_bts_init(GsmBtsState *st) {
    if (!st)
        return;
    memset(st, 0, sizeof *st);
}

int gsm_bts_cipher_arm(GsmBtsState *st, uint32_t generation,
                       uint64_t first_uplink_frame, const uint8_t kc[8])
{
    if (!kc || !st->frozen || !generation ||
        generation != st->assignment_generation ||
        first_uplink_frame == UINT64_MAX)
        return 0;

    st->cipher = (GsmBtsCipher){
        .epoch = st->epoch,
        .generation = generation,
        .uplink_frame = first_uplink_frame,
        .downlink_frame = UINT64_MAX,
    };
    memcpy(st->cipher.kc, kc, sizeof st->cipher.kc);
    return 1;
}

int gsm_bts_cipher_enable_downlink(GsmBtsState *st, uint32_t generation,
                                   uint64_t first_downlink_frame)
{
    if (generation != st->assignment_generation ||
        !gsm_bts_cipher_key(st, generation, first_downlink_frame, 1) ||
        first_downlink_frame == UINT64_MAX ||
        st->cipher.downlink_frame != UINT64_MAX)
        return 0;

    st->cipher.downlink_frame = first_downlink_frame;
    return 1;
}

void gsm_bts_cipher_rebind(GsmBtsState *st, uint32_t serving_generation,
                            uint32_t traffic_generation)
{
    if (serving_generation && st->cipher.generation == serving_generation &&
        traffic_generation && st->assignment_generation == traffic_generation &&
        st->cipher.epoch == st->epoch)
        st->cipher.generation = traffic_generation;
}

const uint8_t *gsm_bts_cipher_key(const GsmBtsState *st, uint32_t generation,
                                  uint64_t frame, int uplink)
{
    const GsmBtsCipher *cipher = &st->cipher;
    uint64_t start = uplink ? cipher->uplink_frame : cipher->downlink_frame;
    if (!generation || !cipher->generation ||
        cipher->generation != st->assignment_generation ||
        cipher->epoch != st->epoch ||
        start == UINT64_MAX || frame < start)
        return NULL;
    if (generation != cipher->generation) {
        const GsmBtsTrafficAssignmentState *traffic = &st->traffic_assignment;
        /* Some handsets establish LAPDm on a provisional target before the
         * BTS promotes it. Only an air-delivered assignment can extend the
         * serving cipher to that specific target transaction. */
        if (!traffic->pub.pending || !traffic->pub.physically_delivered ||
            traffic->pub.cfg_epoch != st->epoch || !traffic->target.valid ||
            traffic->pub.serving_assignment_generation != cipher->generation ||
            traffic->target_generation != generation || !traffic->pub.block_end_qs ||
            frame <= (traffic->pub.block_end_qs - 1u) / GSM_QS_PER_FRAME)
            return NULL;
    }
    return cipher->kc;
}

int gsm_bts_install(GsmBtsState *st, const GsmBtsConfig *cfg) {
    if (!st || !cfg)
        return -1;
    if (st->frozen && memcmp(&st->cfg, cfg, sizeof *cfg) != 0)
        return -1;
    if (st->frozen)
        return 0;
    memcpy(&st->cfg, cfg, sizeof *cfg);
    if (st->epoch < UINT32_MAX)
        st->epoch++;
    st->frozen = 1;
    return 0;
}

uint32_t gsm_bts_epoch(const GsmBtsState *st) {
    return st ? st->epoch : 0u;
}

int gsm_bts_reconfigure(GsmBtsState *st, const GsmBtsConfig *cfg) {
    if (!st || !cfg)
        return -1;
    memcpy(&st->cfg, cfg, sizeof *cfg);
    if (st->epoch < UINT32_MAX)
        st->epoch++;
    /* Authentication transactions belong to the old assignment. Keep the
     * provisioned triplet so the new cell can challenge the next request. */
    st->registration_auth.phase = GSM_BTS_AUTH_IDLE;
    st->registration_auth.generation = 0u;
    memset(st->registration_auth.location_request, 0,
           sizeof st->registration_auth.location_request);
    st->cipher = (GsmBtsCipher){0};
    st->frozen = 1;
    return 0;
}

int gsm_bts_frozen(const GsmBtsState *st) {
    return st ? st->frozen != 0 : 0;
}

int gsm_bts_event_current(const GsmBtsState *st, uint32_t event_epoch) {
    if (!st || !st->frozen || event_epoch == 0u)
        return 0;
    return event_epoch == st->epoch;
}

void gsm_bts_lab_cell_defaults(GsmBtsConfig *cfg) {
    if (!cfg)
        return;
    memset(cfg, 0, sizeof *cfg);
    cfg->lac = 0x0001u;
    cfg->cid = 0x0001u;
    cfg->arfcn = 1u;
    cfg->bsic = 5u;
    cfg->ccch_conf = 0u;
    cfg->bs_ag_blks_res = 1u;
    cfg->bs_pa_mfrms = 2u;
    cfg->t3212 = 0u;
    cfg->att = 1u;
    cfg->rach[0] = 0x00u;
    cfg->rach[1] = 0x00u;
    cfg->rach[2] = 0x00u;
}
