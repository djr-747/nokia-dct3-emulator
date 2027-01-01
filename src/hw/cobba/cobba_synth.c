/* COBBA synthesizer programming, receiver gain and ADC conversion. */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "mad2/cobba.h"
#include "cobba_capture_internal.h"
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

static int16_t adc_clip(int64_t scaled)
{
    if (scaled > INT16_MAX)
        return INT16_MAX;
    if (scaled < INT16_MIN)
        return INT16_MIN;
    return (int16_t)scaled;
}

/* Six dB halves amplitude. Store the remaining dB as Q15. */
static const uint16_t attenuation_q15[6] = {32767, 29204, 26028, 23197, 20675, 18426};

uint16_t rf_amp_for_dbm(const CobbaObserverState *obs, int dbm)
{
    int64_t att = (int64_t)obs->fs_dbm - dbm;
    if (att <= 0) return 32767;
    if (att >= 90) return 0;
    return attenuation_q15[att % 6] >> (att / 6);
}

/* An empty channel has no carrier. Feed the full fractional noise
 * amplitude through the programmed analogue gain, then round once
 * at the ADC. Rounding earlier biases small negative samples and
 * makes equivalent full-scale and gain settings disagree. */
int16_t rf_noise_adc_sample(const CobbaHandset *handset, const CobbaObserverState *obs,
                            int16_t word)
{
    int64_t att = (int64_t)obs->fs_dbm - obs->noise_dbm;
    if (att < 0) att = 0;
    /* |word| * Q15 amplitude * uint32 gain is below 2^62. Even
     * maximum gain rounds to zero for shifts of 63 or more. */
    if (att >= 198) return 0;
    const unsigned shift = 30u + (unsigned)att / 6u;
    const int64_t value = (int64_t)word * attenuation_q15[att % 6] *
                          cobba_rf_receiver_gain_q15(handset);
    const int64_t magnitude = value < 0 ? -value : value;
    const int64_t rounded = (magnitude + (INT64_C(1) << (shift - 1))) >> shift;
    return adc_clip(value < 0 ? -rounded : rounded);
}

static int16_t adc_scale(uint32_t gain_q15, int32_t sample, bool dedicated)
{
    int64_t scaled = sample;
    /* The multiplier acts after signed division truncates toward zero. */
    if (gain_q15 != 32768u)
        scaled = (scaled * (int64_t)gain_q15) / 32768;
    if (dedicated)
        scaled *= 16;
    return adc_clip(scaled);
}

int16_t cobba_rf_adc_scale(const CobbaHandset *handset, int32_t sample)
{
    return adc_scale(cobba_rf_receiver_gain_q15(handset), sample, false);
}

/* The diagnostic offset can span the entire signed input range. Limit
 * the sum to the multiplier input width. Any larger magnitude clips at
 * the ADC for every nonzero Q15 gain, and zero gain still gives zero. */
static int32_t add_dc_offset(int32_t sample, int offset)
{
    int64_t adjusted = (int64_t)sample + offset;
    if (adjusted > INT32_MAX) return INT32_MAX;
    if (adjusted < INT32_MIN) return INT32_MIN;
    return (int32_t)adjusted;
}

int16_t rf_burst_adc_sample(const CobbaRadio *radio, const CobbaHandset *handset,
                            const CobbaObserverState *obs, int16_t word, uint16_t amplitude)
{
    /* UNFAITHFULL legacy gain for receivers without a programmed gain.
     * Carrying FCCH hunt level into the resident STH ...,2 overdrives
     * SCH/xCCH by four. BURSTAMP overrides this post-acquisition level.
     * The silicon gain control for these receivers remains unresolved. */
    if (radio->acquisition.agc_settled && !handset->rx_gain_valid)
        amplitude = obs->burst_amp >= 0 ? (uint16_t)obs->burst_amp : amplitude / 4u;
    int32_t sample = ((int32_t)word * amplitude) >> 15;

    /* Optional post-sync ADC offsets precede the resident mode-2 FIR.
     * These are applied by physical port parity, before digital gain. */
    if (radio->last_burst == 'S' && radio->acquisition.sch_capture_armed) {
        if (radio->last_sched_pos & 1u) {
            if (handset->schdc_q_set)
                sample = add_dc_offset(sample, handset->schdc_q);
        } else if (handset->schdc_i_set) {
            sample = add_dc_offset(sample, handset->schdc_i);
        }
    }
    /* ROM6 dedicated gain ends at the handset's BCCH/CCCH change even
     * if the BTS retains the assignment until its release timer expires. */
    bool dedicated = handset->rx_gain_valid && radio->rx_assignment.valid &&
                     radio->rx_assignment.locked && !rf_native_channel_idle_configured(radio);
    return adc_scale(cobba_rf_receiver_gain_q15(handset), sample, dedicated);
}

void cobba_rf_receiver_untune(CobbaHandset *handset)
{
    if (handset)
        handset->synth_arfcn = COBBA_RF_ARFCN_UNTUNED;
}

/* A scan-time transmit pair can outlive the last SCH mapping. Once
 * assigned, or after the first RACH, there may be no new SCH handoff.
 * Keep that lock, and never retune RX on a transmit command. */
void cobba_rf_expire_scan_lock(CobbaRfOwner *o)
{
    if (!o || !o->radio || !*o->bts_locked ||
        o->radio->rx_assignment.valid || o->bts->rach.request_count)
        return;
    uint32_t now = o->radio->fn, lock = *o->bts_lock_fn;
    if (now > lock && now - lock > 51u)
        *o->bts_locked = 0;
}

/* A timed neighbour measurement and its return change the physical
 * synthesizer. Only a current, locked clock can span the interval.
 * Normal tuning owns the fallback on an interrupted or mismatched pair. */
static bool receiver_measurement(CobbaRfOwner *o, DspRadioRxEffect effect)
{
    CobbaRadio *radio = o->radio;
    GsmBtsState *bts = o->bts;
    uint16_t from = o->handset->synth_arfcn;
    if (!radio->on || effect.channel > 1023u || radio->rx_assignment.valid ||
        !*o->bts_locked || !cobba_rf_timing_map_current(bts, radio, *o->bts_on, *o->bts_phase_qs))
        return false;

    CobbaRfRetuneAnchor *a = &radio->retune_anchor;
    if (effect.kind == DSP_RADIO_RX_MEASURE) {
        if (from == bts->cfg.arfcn || (bts->scan_cell.arfcn && from == bts->scan_cell.arfcn))
            cobba_rf_retune_begin(radio, from, true);
        else if (cobba_rf_retune_matches(bts, radio, *o->bts_on, *o->bts_phase_qs, a->arfcn))
            a->measuring = 1u;
        else
            return false;
    } else {
        if (!cobba_rf_retune_matches(bts, radio, *o->bts_on, *o->bts_phase_qs, effect.channel))
            return false;
        /* Keep the anchor through the first sample on the return carrier. */
        a->measuring = 1u;
    }
    o->handset->synth_arfcn = effect.channel;
    return true;
}

CobbaRfTune cobba_rf_receiver_apply(CobbaRfOwner *o, DspRadioRxEffect effect)
{
    CobbaRfTune result = {0};
    if (!o || !o->handset)
        return result;
    switch (effect.kind) {
    case DSP_RADIO_RX_GAIN:
        cobba_rf_receiver_gain_set(o, effect.gain_q15);
        break;
    case DSP_RADIO_RX_UNTUNE:
        cobba_rf_receiver_untune(o->handset);
        break;
    case DSP_RADIO_RX_MEASURE:
    case DSP_RADIO_RX_RETURN:
    case DSP_RADIO_RX_TUNE_STROBE:
    case DSP_RADIO_RX_TUNE:
    case DSP_RADIO_RX_NO_CARRIER: {
        uint16_t channel = effect.kind == DSP_RADIO_RX_NO_CARRIER
            ? COBBA_RF_ARFCN_NO_MATCH : effect.channel;
        uint16_t before = o->handset->synth_arfcn;
        if (before == channel && effect.kind != DSP_RADIO_RX_TUNE_STROBE)
            break;
        bool assigned = o->radio->rx_assignment.valid;
        if ((effect.kind != DSP_RADIO_RX_MEASURE && effect.kind != DSP_RADIO_RX_RETURN) ||
            !receiver_measurement(o, effect))
            cobba_rf_receiver_tune(o, channel);
        result.delivered = true;
        result.channel = channel;
        result.changed_unassigned = !assigned && o->radio->on &&
                                    before != o->handset->synth_arfcn;
        result.mapped = *o->bts_lock_fn || *o->bts_lock_read;
        result.locked = *o->bts_locked != 0;
        break;
    }
    case DSP_RADIO_RX_NONE:
        break;
    }
    return result;
}

int cobba_rf_receiver_incoherent(const CobbaHandset *handset,
                                 const GsmBtsState *bts)
{
    /* A known unmatched selection suppresses every scheduled coherent
     * waveform even when the discriminator is disabled. */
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
    CobbaRadio *radio = o->radio;
    CobbaHandset *handset = o->handset;
    CobbaObserverState *obs = o->observer;
    int *log_on = o->log_on;
    uint64_t bts_emit_qs = *o->bts_emit_qs;
    rf_lazy(o);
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
    cobba_owner.bts_emit_qs = &(bts_emit_qs);
    cobba_rf_receiver_tune(&cobba_owner, (uint16_t)arfcn);
}
