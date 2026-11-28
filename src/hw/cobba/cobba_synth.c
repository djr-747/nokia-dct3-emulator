/* COBBA synth programming (refactor Phase 9.8x).
 * Builder begin/path, queue invalidate/write/path, and synth commit —
 * extracted verbatim from cobba.c. Port narrowing is a later slice
 * with its own tests. */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "mad2/cobba.h"
#include "gsm/radio/radio_ports.h"

void cobba_rf_receiver_gain_set(CobbaRfOwner *o, uint32_t gain_q15)
{
    if (!o || !o->handset)
        return;
    o->handset->rx_gain_q15 = gain_q15;
    o->handset->rx_gain_valid = 1u;
}

uint32_t cobba_rf_receiver_gain_q15(const CobbaHandset *handset)
{
    return handset && handset->rx_gain_valid ? handset->rx_gain_q15 : 32768u;
}

int16_t cobba_rf_adc_scale(const CobbaHandset *handset, int32_t sample)
{
    uint32_t gain_q15 = cobba_rf_receiver_gain_q15(handset);
    int64_t scaled = sample;
    /* One ADC amplitude seam for every physical waveform/noise producer.
     * Unity avoids rounding changes in unprogrammed/legacy receivers. */
    if (gain_q15 != 32768u)
        scaled = (scaled * (int64_t)gain_q15) / 32768;
    if (scaled > 32767)
        return 32767;
    if (scaled < -32768)
        return -32768;
    return (int16_t)scaled;
}

void cobba_rf_receiver_untune(CobbaHandset *handset)
{
    if (handset)
        handset->synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
}

int cobba_rf_receiver_incoherent(const CobbaHandset *handset,
                                 const GsmBtsState *bts)
{
    /* A known unmatched selection suppresses every scheduled coherent
     * waveform even when the legacy discriminator opt-in is disabled. */
    if (handset && handset->synth_arfcn == COBBA_RF_ARFCN_NO_MATCH)
        return 1;
    return handset && bts &&
           (handset->synth_arfcn == COBBA_RF_ARFCN_UNTUNED ||
            (handset->synth_discriminator && bts->frozen &&
             handset->synth_arfcn != bts->cfg.arfcn));
}

void cobba_rf_synth_builder_begin(CobbaRfSynthProvenance *prov, enum CobbaRfSynthPath path)
{
    if (path != COBBA_RF_SYNTH_PATH_RX &&
        path != COBBA_RF_SYNTH_PATH_TX)
        path = COBBA_RF_SYNTH_PATH_UNKNOWN;
    prov->builder_path = (uint8_t)path;
    prov->pending_path = COBBA_RF_SYNTH_PATH_UNKNOWN;
    prov->pending_addr = 0u;
}

enum CobbaRfSynthPath cobba_rf_synth_builder_path(const CobbaRfSynthProvenance *prov)
{
    unsigned path = prov->builder_path;
    return path == COBBA_RF_SYNTH_PATH_RX ||
           path == COBBA_RF_SYNTH_PATH_TX
         ? (enum CobbaRfSynthPath)path
         : COBBA_RF_SYNTH_PATH_UNKNOWN;
}

void cobba_rf_synth_queue_invalidate(CobbaRfSynthProvenance *prov, uint16_t addr)
{
    unsigned i;

    for (i = 0u; i < RF_SYNTH_QUEUE_TAGS; ++i) {
        CobbaRfSynthQueueTag *tag = &prov->tag[i];
        if (tag->valid &&
            (addr == tag->pair_addr ||
             addr == (uint16_t)(tag->pair_addr + 1u)))
            memset(tag, 0, sizeof *tag);
    }
    if (prov->pending_path !=
            COBBA_RF_SYNTH_PATH_UNKNOWN &&
        (addr == prov->pending_addr ||
         addr == (uint16_t)(prov->pending_addr + 1u))) {
        prov->pending_path =
            COBBA_RF_SYNTH_PATH_UNKNOWN;
        prov->pending_addr = 0u;
    }
}

void cobba_rf_synth_queue_write(CobbaRfSynthProvenance *prov, uint16_t addr, int high_word)
{
    enum CobbaRfSynthPath path = cobba_rf_synth_builder_path(prov);
    CobbaRfSynthQueueTag *tag = NULL;
    unsigned i;

    if (!high_word) {
        cobba_rf_synth_queue_invalidate(prov, addr);
        if (path == COBBA_RF_SYNTH_PATH_UNKNOWN)
            return;
        prov->pending_addr = addr;
        prov->pending_path = (uint8_t)path;
        return;
    }
    if (prov->pending_path ==
            COBBA_RF_SYNTH_PATH_UNKNOWN ||
        addr != (uint16_t)(prov->pending_addr + 1u)) {
        cobba_rf_synth_queue_invalidate(prov, addr);
        return;
    }
    for (i = 0u; i < RF_SYNTH_QUEUE_TAGS; ++i) {
        if (prov->tag[i].valid &&
            prov->tag[i].pair_addr ==
                prov->pending_addr) {
            tag = &prov->tag[i];
            break;
        }
    }
    if (!tag) {
        unsigned slot = prov->next_tag %
                        RF_SYNTH_QUEUE_TAGS;
        tag = &prov->tag[slot];
        prov->next_tag =
            (uint8_t)((slot + 1u) % RF_SYNTH_QUEUE_TAGS);
    }
    tag->pair_addr = prov->pending_addr;
    tag->path = prov->pending_path;
    tag->valid = 1u;
    prov->pending_path = COBBA_RF_SYNTH_PATH_UNKNOWN;
    prov->pending_addr = 0u;
}

enum CobbaRfSynthPath cobba_rf_synth_queue_path(const CobbaRfSynthProvenance *prov, uint16_t pair_addr)
{
    unsigned i;

    for (i = 0u; i < RF_SYNTH_QUEUE_TAGS; ++i) {
        const CobbaRfSynthQueueTag *tag =
            &prov->tag[i];
        if (tag->valid && tag->pair_addr == pair_addr &&
            (tag->path == COBBA_RF_SYNTH_PATH_RX ||
             tag->path == COBBA_RF_SYNTH_PATH_TX))
            return (enum CobbaRfSynthPath)tag->path;
    }
    return COBBA_RF_SYNTH_PATH_UNKNOWN;
}

void cobba_rf_synth(CobbaRfOwner *o, uint16_t lo, uint16_t hi, uint16_t cfg, uint16_t off, enum CobbaRfSynthPath path) {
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
    int *bts_locked = o->bts_locked;
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    int *ctsi_sync_pending = o->ctsi_sync_pending;
    int *ctsi_release_resync = o->ctsi_release_resync;
    int *master_dirty = o->rf_master_service_dirty;
    uint64_t *master_qs = o->rf_master_service_qs;
    int *master_valid = o->rf_master_service_valid;
    rf_lazy(bts, radio, handset, obs, bts_on, bts_phase_qs, ctsi_oracle, ctsi_bcch_sch, log_on, lcg);
    if (!radio->on) return;
    long n = -1;
    if (cfg & 4u) {                          // dual-modulus packing (0x402E)
        if ((hi & 0x0030u) != 0x0030u) return;   // not an N-divider word on this bus
        uint32_t w = ((uint32_t)(hi & 0x000Fu) << 16) | lo;
        n = (long)(((w >> 7) << 6) | (w & 0x3Fu));
    } else if (cfg & 2u) {                   // split-field packing (0x4049)
        if (hi != 0u || (lo & 3u) != 3u) return;
        n = (long)((((long)(lo & 0xFE00u) >> 9) << 6) | ((lo & 0xFCu) >> 2));
    } else return;                           // no packing armed -> not a tune
    long arfcn = n - (long)off;
    handset->nsynth++;
    if (arfcn < 0 || arfcn > 1023) {
        // Outside the ARFCN space: a TX-band programming or a non-synth word on the same
        // serial bus. The downlink we model does not move — hold the current tuning, which
        // is what a receiver does when only the transmit side is reprogrammed.
        if (*log_on && handset->nsynthlog < 64) { handset->nsynthlog++;
            fprintf(stderr, "[rf] synth %04X:%04X N=%ld -> arfcn %ld (ignored)\n", hi, lo, n, arfcn); }
        return;
    }
    if (*log_on && handset->nsynthlog < 64) { handset->nsynthlog++;
        fprintf(stderr,
                "[rf] synth %s %04X:%04X N=%ld off=%u -> ARFCN %ld\n",
                path == COBBA_RF_SYNTH_PATH_RX ? "RX" :
                path == COBBA_RF_SYNTH_PATH_TX ? "TX" : "unknown",
                hi, lo, n, off, arfcn); }
    if (path == COBBA_RF_SYNTH_PATH_TX) {
        obs->synth_provenance.tx_arfcn = (uint16_t)arfcn;
        obs->synth_provenance.tx_valid = 1u;
        return;
    }
    if (path != COBBA_RF_SYNTH_PATH_RX)
        return;
    /* Forward the live flags like the DSP production path: a late unassigned
     * on-cell return through this tap must re-arm TS0 exactly as the direct
     * receiver_tune call does.  A by-value snapshot would discard the
     * release_resync half of the arm. */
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
    cobba_owner.bts_locked = bts_locked;
    cobba_owner.bts_emit_qs = &(bts_emit_qs);
    cobba_owner.ctsi_sync_pending = ctsi_sync_pending;
    cobba_owner.ctsi_release_resync = ctsi_release_resync;
    cobba_owner.rf_master_service_dirty = master_dirty;
    cobba_owner.rf_master_service_qs = master_qs;
    cobba_owner.rf_master_service_valid = master_valid;
    cobba_rf_receiver_tune(&cobba_owner, (uint16_t)arfcn);
}
