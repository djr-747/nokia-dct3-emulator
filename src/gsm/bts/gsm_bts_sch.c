/* SCH provenance (refactor Phase 9.11r).
 * Multiframe decode, provenance record, and correlate. Cross-file helpers
 * use local transitional declarations plus gsm/radio/radio_ports.h and
 * harness/rf_trace.h for diagnostics. */

#include <stdint.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_ports.h"
#include "harness/rf_trace.h"

/* Narrowed lazy port rides via gsm/radio/radio_ports.h. */
int rf_sch_provenance_decode_fn(const uint8_t uncoded[35],
                                       uint32_t *fn_out)
{
    uint8_t packed[4] = { 0, 0, 0, 0 };
    uint32_t t1, t2, t3p, t3;

    if (!uncoded || !fn_out)
        return 0;
    for (unsigned i = 0; i < 25u; ++i)
        packed[i >> 3] |= (uint8_t)((uncoded[i] & 1u) << (i & 7u));
    t1 = (((uint32_t)packed[0] & 0x03u) << 9) |
         ((uint32_t)packed[1] << 1) |
         ((uint32_t)packed[2] >> 7);
    t2 = ((uint32_t)packed[2] >> 2) & 0x1fu;
    t3p = (((uint32_t)packed[2] & 0x03u) << 1) |
          ((uint32_t)packed[3] & 0x01u);
    if (t3p > 4u)
        return 0;
    /* SCH is transmitted only at T3={1,11,21,31,41}; T3' carries the
     * multiframe index with the implicit +1 restored here. */
    t3 = t3p * 10u + 1u;
    for (uint32_t k = 0; k < 1326u; ++k) {
        if (k % 26u == t2 && k % 51u == t3) {
            *fn_out = t1 * 1326u + k;
            return 1;
        }
    }
    return 0;
}

static long long rf_sch_provenance_delta_u64(uint64_t a, uint64_t b)
{
    return a >= b ? (long long)(a - b) : -(long long)(b - a);
}

void rf_sch_provenance_record(GsmBtsState *bts, CobbaRadio *radio, CobbaObserverState *obs, int bts_locked, uint32_t bts_phase_qs, uint32_t bts_lock_fn, uint64_t bts_lock_read, int ctsi_sync_pending, uint64_t air_qs, uint32_t encoded_fn,
                                     uint32_t pos)
{
    uint8_t uncoded[35];
    uint32_t decoded_fn = 0xffffffffu;
    int decoded_ok;
    uint64_t master_plus_phase;

    if (!obs->schprov_on)
        return;
    gsm_sch_uncoded(encoded_fn, bts->cfg.bsic, uncoded);
    decoded_ok = rf_sch_provenance_decode_fn(uncoded, &decoded_fn);
    master_plus_phase = bts->clock.qs + (uint64_t)bts_phase_qs;
    obs->schprov_last_valid = decoded_ok;
    obs->schprov_last_encoded_fn = encoded_fn;
    obs->schprov_last_decoded_fn = decoded_fn;
    obs->schprov_last_air_qs = air_qs;
    obs->schprov_last_master_qs = bts->clock.qs;
    obs->schprov_last_lock_fn = bts_lock_fn;
    obs->schprov_last_lock_read = bts_lock_read;
    if (obs->schprov_n >= obs->schprov_max)
        return;
    ++obs->schprov_n;
    rf_trace_schprov_record(obs->schprov_n, encoded_fn, decoded_fn,
                            decoded_ok ? 1u : 0u,
                            (unsigned long long)air_qs,
                            (unsigned long long)bts->clock.qs,
                            (unsigned long long)master_plus_phase,
                            bts_phase_qs, pos,
                            bts_locked ? 1u : 0u, bts_lock_fn,
                            (unsigned long long)bts_lock_read,
                            (unsigned long long)bts->clock.qs,
                            (unsigned long long)radio->acquisition.detector_air_qs,
                            (unsigned long long)radio->acquisition.detector_local_qs,
                            ctsi_sync_pending ? 1u : 0u,
                            rf_sch_provenance_delta_u64(air_qs, master_plus_phase));
}

void rf_sch_provenance_correlate(GsmBtsState *bts, CobbaObserverState *obs, int bts_locked, uint32_t bts_phase_qs,
                                        uint32_t bts_lock_fn, uint64_t bts_lock_read, const char *event, uint32_t event_fn,
                                        uint32_t event_pos, uint64_t event_qs,
                                        uint32_t block_fn)
{
    uint64_t master_plus_phase;
    long long event_delta_qs;
    long long event_delta_fn;

    if (!obs->schprov_on || obs->schprov_corr_n >= obs->schprov_max ||
        !obs->schprov_last_valid)
        return;
    master_plus_phase = bts->clock.qs + (uint64_t)bts_phase_qs;
    event_delta_qs = rf_sch_provenance_delta_u64(event_qs,
                                                  obs->schprov_last_air_qs);
    event_delta_fn = (long long)event_fn -
                     (long long)obs->schprov_last_decoded_fn;
    ++obs->schprov_corr_n;
    rf_trace_schprov_corr(obs->schprov_corr_n, event, event_fn, event_pos,
                          (unsigned long long)event_qs, block_fn,
                          (unsigned long long)bts->clock.qs,
                          (unsigned long long)master_plus_phase,
                          bts_phase_qs,
                          bts_locked ? 1u : 0u, bts_lock_fn,
                          (unsigned long long)bts_lock_read,
                          obs->schprov_last_encoded_fn,
                          obs->schprov_last_decoded_fn,
                          (unsigned long long)obs->schprov_last_air_qs,
                          (unsigned long long)obs->schprov_last_master_qs,
                          event_delta_fn, event_delta_qs);
}
