/* TCH filler (refactor Phase 9.11p).
 * TCH fill enable/disable/codec-frame/sample. Cross-file helpers use local
 * transitional declarations plus gsm/radio/radio_ports.h. */

#include <stdint.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/gsm_radio_tch_audio.h"
#include "host/tchfill_playlist.h"
#include "harness/rf_trace.h"

/* Diagnostic speech playlist (TCHFILL_FR): env/file/stdio AND the cached
 * frames live at the host edge (src/host/tchfill_playlist.c) — gsm-radio is
 * libc- and file-scope-state-prohibited, so this file holds no mutable
 * state; the advance just asks the adapter for a count and copies the
 * selected frame.  The playlist index stays derived from the immutable FN
 * after reserved-frame removal, so replays, snapshots, and re-arms remain
 * deterministic.  A live-peer binding selects the built-in fish fixture by
 * default and can select decoded GSM-FR echo; an unbound radio preserves the
 * exact legacy silence-repeat behavior, including the hot path. */
/* Drop the cached playlist so the next advance re-reads TCHFILL_FR.  The
 * live scheduler never needs this (env is fixed before the run); it exists
 * so tests can stage a fixture file after earlier master-cycle calls have
 * already cached the unset default. */
void cobba_rf_tchfill_playlist_reset(void)
{
    tchfill_playlist_drop();
}

/* Narrowed/modulator ports ride via radio_ports.h / radio_api.h. */
int cobba_rf_tchfill_set_codec_frame(CobbaRfOwner *o, const uint8_t codec[GSM_TCH_FS_CODEC_BYTES], unsigned tsc);
void cobba_rf_tchfill_enable(CobbaRfOwner *o, unsigned tsc)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    radio->tchfill.explicit_disable = 0u;
    radio->tchfill.previous_valid = 0u;
    CobbaRfOwner cobba_owner = *o;
    cobba_owner.bts = bts;
    cobba_owner.radio = radio;
    cobba_owner.handset = handset;
    cobba_owner.observer = obs;
    cobba_owner.bts_on = bts_on;
    cobba_owner.bts_phase_qs = bts_phase_qs;
    cobba_owner.ctsi_oracle = ctsi_oracle;
    cobba_owner.ctsi_bcch_sch = ctsi_bcch_sch;
    cobba_owner.log_on = log_on;
    cobba_owner.lcg = lcg;
    (void)cobba_rf_tchfill_set_codec_frame(&cobba_owner, gsm_tch_fs_silence_frame, tsc);
}

static int tchfill_synth(GsmBtsState *bts, CobbaRadio *radio, CobbaHandset *handset, CobbaObserverState *obs, int *bts_on, uint32_t *bts_phase_qs, int *ctsi_oracle, int *ctsi_bcch_sch, int *log_on, uint32_t *lcg,
    const uint8_t codec[GSM_TCH_FS_CODEC_BYTES], unsigned tsc)
{
    uint8_t previous_codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t previous_coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[GSM_TCH_FS_BURST_BITS];
    uint8_t bits[148];

    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    tsc &= 7u;
    radio->tchfill.on = 0u;
    radio->tchfill.wave_ready = 0u;
    if (!gsm_tch_fs_encode(codec, coded))
        return 0;
    if (radio->tchfill.previous_valid)
        memcpy(previous_codec, radio->tchfill.previous_codec,
               sizeof previous_codec);
    else
        memcpy(previous_codec, gsm_tch_fs_silence_frame,
               sizeof previous_codec);
    if (!gsm_tch_fs_encode(previous_codec, previous_coded))
        return 0;

    /* A full-rate speech block starts every four traffic bursts and spans
     * eight.  Each physical burst therefore combines one sparse row from the
     * new block with the complementary row from its predecessor.  The silence
     * fixture repeats, so four immutable phase waveforms cover the continuous
     * stream without inventing a startup frame or decoded-PCM shortcut. */
    for (unsigned phase = 0; phase < 4u; ++phase) {
        for (unsigned j = 0; j < GSM_TCH_FS_BURST_BITS; ++j)
            physical[j] = (uint8_t)(previous_coded[phase + 4u][j] |
                                    coded[phase][j]);
        gsm_normal_burst_steal(physical, tsc, 0u, 0u, bits);
        /* The TCH stream is continuous (no per-block start): every TN1 slot
         * starts at an odd air QS (fn*5000+625), so one odd-lattice build
         * serves every burst. The compat even build silently shifts odd
         * slots by half a pair for HAGAR; PLUSSA keeps it. */
        if (radio->legacy_rf_rx_window) {
            rf_gmsk_laurent_2sps(radio, handset, bits,
                                 radio->tchfill.wave[phase]);
        } else {
            rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, 1u,
                                       radio->tchfill.wave[phase]);
        }
    }
    radio->tchfill.tsc = tsc;
    radio->tchfill.wave_ready = 1u;
    radio->tchfill.on = 1u;
    memcpy(radio->tchfill.previous_codec, codec,
           sizeof radio->tchfill.previous_codec);
    radio->tchfill.previous_valid = 1u;
    return 1;
}

int cobba_rf_tchfill_set_codec_frame(CobbaRfOwner *o, const uint8_t codec[GSM_TCH_FS_CODEC_BYTES], unsigned tsc)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    radio->tchfill.explicit_disable = 0u;
    int rc = tchfill_synth(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, codec, tsc);
    radio->tchfill.fr_group = UINT32_MAX;
    return rc;
}

void cobba_rf_tchfill_disable(CobbaRadio *radio)
{
    radio->tchfill.on = 0u;
    radio->tchfill.explicit_disable = 1u;
    radio->tchfill.previous_valid = 0u;
    radio->tchfill.fr_group = UINT32_MAX;
}

/* Cycle the diagnostic playlist: at most one re-synthesis per four-traffic-
 * burst speech group, selecting the corresponding absolute group modulo the
 * playlist length.  Returns 1 when the waves were
 * replaced, 0 when the source is absent/inactive, the group is SACCH/idle, or
 * the waves already encode this group.  The env file is read once per
 * process; an unbound radio retains bit-identical legacy behavior. */
int cobba_rf_tchfill_advance(CobbaRfOwner *o, uint32_t fn)
{
    GsmBtsState *bts = o->bts;
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *bts_on = o->bts_on;
    uint32_t *bts_phase_qs = o->bts_phase_qs;
    int *ctsi_oracle = o->ctsi_oracle;
    int *ctsi_bcch_sch = o->ctsi_bcch_sch;
    int *log_on = o->log_on;
    uint32_t *lcg = o->lcg;
    uint32_t group;
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    int bound = gsm_radio_tch_audio_bound(radio);

    if (!radio->tchfill.on || !radio->tchfill.wave_ready ||
        (bound && !gsm_radio_tch_audio_active(radio)))
        return 0;
    if (fn % 26u == 12u || fn % 26u == 25u)
        return 0;
    /* Four-burst speech groups count only traffic frames.  FN12 and FN25
     * are SACCH and therefore do not advance the diagonal interleave; using
     * raw ``fn >> 2`` would split the group spanning FN13..16. */
    {
        uint32_t mf = fn / 26u;
        uint32_t mod = fn % 26u;
        uint32_t traffic_index = mf * 24u +
            (mod < 12u ? mod : mod - 1u);
        group = traffic_index / 4u;
    }
    if (group == radio->tchfill.fr_group)
        return 0;
    if (bound) {
        if (gsm_radio_tch_audio_mode(radio) == GSM_RADIO_TCH_AUDIO_NET) {
            /* Explicit network source mode: the queued network frame is
             * the only speech source here. Underrun and non-speech kinds
             * render the reviewed GSM 06.11 silence frame; packet
             * loss never falls through to fixture audio or local echo.
             * Wire SID records carry no codec/CNG parameters, so they must
             * not be submitted as empty GSM-FR speech to the encoder.
             * The caller passes the live bearer tokens inward, so the
             * endpoint never reads radio state itself. */
            const GsmBtsRxAssignment *link_assignment =
                &radio->rx_assignment;
            uint8_t link_kind = GSM_LINK_FRAME_NO_DATA;
            int have = bts->link_port && link_assignment->valid &&
                       link_assignment->locked &&
                       link_assignment->config_frozen &&
                       gsm_link_dl_consume(bts->link_port, group,
                                           link_assignment->config_epoch,
                                           link_assignment->generation,
                                           codec, &link_kind);
            if (!have || link_kind != GSM_LINK_FRAME_SPEECH) {
                memcpy(codec, gsm_tch_fs_silence_frame,
                       GSM_TCH_FS_CODEC_BYTES);
            }
        } else if (gsm_radio_tch_audio_mode(radio) ==
                   GSM_RADIO_TCH_AUDIO_ECHO) {
            if (!gsm_radio_tch_audio_echo_frame(bts, radio, codec))
                return 0;
        } else if (!gsm_radio_tch_audio_fish_frame(radio, group, codec)) {
            return 0;
        }
    } else {
        unsigned count = tchfill_playlist_count();
        if (!count || !tchfill_playlist_frame(group % count, codec))
            return 0;
    }
    if (!tchfill_synth(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg, codec, radio->tchfill.tsc))
        return 0;
    radio->tchfill.fr_group = group;
    if (bound)
        gsm_radio_tch_audio_mark_group(radio, group);
    return 1;
}

int rf_bts_tchfill_sample(GsmBtsState *bts, CobbaRadio *radio, int bts_on, int timing_map_valid, uint64_t air_qs, uint32_t fn,
                                 uint32_t pos, uint16_t arfcn,
                                 int16_t *direct_sample)
{
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    unsigned mod26, traffic_ordinal, phase, slot_pos, origin;
    uint32_t group;
    (void)air_qs;

    if (gsm_radio_tch_audio_bound(radio)) {
        if (!gsm_radio_tch_audio_active(radio))
            return 0;
        if (fn % 26u == 12u || fn % 26u == 25u)
            return 0;
        {
            uint32_t mf = fn / 26u;
            uint32_t mod = fn % 26u;
            uint32_t traffic_index = mf * 24u +
                (mod < 12u ? mod : mod - 1u);
            group = traffic_index / 4u;
        }
        if (!gsm_radio_tch_audio_group_ready(radio, group))
            return 0;
    }

    if (!radio->tchfill.on || !radio->tchfill.wave_ready || !direct_sample ||
        !bts_on || !timing_map_valid || !bts->frozen ||
        !a->valid || !a->locked || !a->config_frozen ||
        a->channel_type != 1u || a->subslot != 0u ||
        a->arfcn != arfcn || a->tsc != radio->tchfill.tsc) {
        return 0;
    }
    mod26 = fn % 26u;
    if (mod26 == 12u || mod26 == 25u)
        return 0;
    traffic_ordinal = mod26 < 12u ? mod26 : mod26 - 1u;
    phase = traffic_ordinal & 3u;
    if (pos < (unsigned)a->tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)a->tn * RF_SLOT_QS;
    if (slot_pos >= RF_NORMAL_BURST_END_QS)
        return 0;
    /* Topology-dependent serve (SDCCH/UA/FACCH parity): PLUSSA/ROM4 keeps
     * the historical direct pair packing with the 56-QS guard its DSP
     * training sync needs; HAGAR/ROM6 is air-anchored serial from slot
     * start + origin, which the coherent ROM6 loop rides. */
    origin = radio->legacy_rf_rx_window ? 56u : 0u;
    if (slot_pos >= origin + RF_GMSK_WAVE_QS)
        return 0;
    if (slot_pos < origin)
        *direct_sample = 0;
    else if (radio->legacy_rf_rx_window) {
        unsigned wave_pos = slot_pos - origin;
        if (wave_pos >> 1 >= 336u)
            return 0;
        *direct_sample =
            radio->tchfill.wave[phase][wave_pos >> 1][wave_pos & 1u];
    } else {
        uint64_t sb_start = air_qs - (uint64_t)slot_pos + (uint64_t)origin;
        if (gsm_gmsk_serial_sample_at_qs(radio->tchfill.wave[phase], 336u,
                                         sb_start, air_qs,
                                         direct_sample) != 1)
            return 0;
    }
    return 1;
}
