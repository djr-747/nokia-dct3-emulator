#include <stdio.h>

#include "host/audio.h"
#include "machine/machine.h"
#include "gsm_live_peer_pcm.h"

int gsm_live_peer_pcm_bts_tch_ready(Mad2 *machine)
{
    const Dct3Machine *owner;
    const GsmBtsState *bts;
    const CobbaRadio *radio;
    const GsmBtsRxAssignment *assignment;

    if (!machine)
        return 0;
    owner = machine_from_mad2(machine);
    bts = &owner->cobba_rf.bts;
    radio = &owner->cobba_rf.radio;
    assignment = &radio->rx_assignment;
    /* LB4: this audit runs once per DSP tick on the binding path.
     * Every field the verdict reads is part of the cache key, so the
     * cached verdict is exact by construction: any field change
     * (including valid/locked, which production code mutates in
     * place) re-runs the full audit below. The 64-bit source and
     * transaction sequences are keyed at full width: a truncated key
     * could alias a live sequence onto a cleared one and resurrect a
     * revoked verdict. This function is the one readiness definition;
     * callers key on the same fields at the same widths. */
    {
        static const Mad2 *key_machine;
        static uint32_t key_generation, key_config_epoch;
        static uint32_t key_bts_generation, key_bts_epoch;
        static uint64_t key_source_seq, key_transaction_seq;
        static uint16_t key_arfcn;
        static uint8_t key_asn_valid, key_locked, key_config_frozen;
        static uint8_t key_channel_type, key_tn, key_subslot, key_tsc;
        static uint8_t key_bsic, key_on, key_bts_locked, key_frozen;
        static int key_ready, key_valid;
        if (key_valid && key_machine == machine &&
            key_generation == assignment->generation &&
            key_config_epoch == assignment->config_epoch &&
            key_bts_generation == bts->assignment_generation &&
            key_bts_epoch == bts->epoch &&
            key_source_seq == assignment->source_seq &&
            key_transaction_seq == assignment->transaction_seq &&
            key_arfcn == assignment->arfcn &&
            key_asn_valid == (assignment->valid != 0) &&
            key_locked == (assignment->locked != 0) &&
            key_config_frozen == (assignment->config_frozen != 0) &&
            key_channel_type == assignment->channel_type &&
            key_tn == assignment->tn && key_subslot == assignment->subslot &&
            key_tsc == assignment->tsc && key_bsic == assignment->bsic &&
            key_on == (owner->cobba_rf.bts_on != 0) &&
            key_bts_locked == (owner->cobba_rf.bts_locked != 0) &&
            key_frozen == (bts->frozen != 0))
            return key_ready;
        if (!owner->cobba_rf.bts_on || !owner->cobba_rf.bts_locked ||
            !bts->frozen) {
            key_ready = 0;
        } else {
            key_ready = assignment->valid && assignment->locked &&
                   assignment->config_frozen && assignment->channel_type == 1u &&
                   assignment->config_epoch == bts->epoch &&
                   assignment->generation != 0u &&
                   assignment->generation == bts->assignment_generation &&
                   assignment->config_epoch != 0u && assignment->source_seq &&
                   assignment->transaction_seq && assignment->tn < 8u &&
                   assignment->subslot == 0u && assignment->tsc < 8u &&
                   assignment->arfcn != 0u && assignment->arfcn <= 1023u &&
                   assignment->bsic < 64u;
        }
        key_machine = machine;
        key_generation = assignment->generation;
        key_config_epoch = assignment->config_epoch;
        key_bts_generation = bts->assignment_generation;
        key_bts_epoch = bts->epoch;
        key_source_seq = assignment->source_seq;
        key_transaction_seq = assignment->transaction_seq;
        key_arfcn = assignment->arfcn;
        key_asn_valid = assignment->valid != 0;
        key_locked = assignment->locked != 0;
        key_config_frozen = assignment->config_frozen != 0;
        key_channel_type = assignment->channel_type;
        key_tn = assignment->tn;
        key_subslot = assignment->subslot;
        key_tsc = assignment->tsc;
        key_bsic = assignment->bsic;
        key_on = owner->cobba_rf.bts_on != 0;
        key_bts_locked = owner->cobba_rf.bts_locked != 0;
        key_frozen = bts->frozen != 0;
        key_valid = 1;
        return key_ready;
    }
}

static void gsm_live_peer_pcm_unbind(Mad2 *machine, int *bound,
                                     GsmLivePeerPcmSourceFn source)
{
    if (!bound || !*bound)
        return;
    if (machine && machine->pcm_source == source)
        emu_set_pcm_source(machine, NULL);
    *bound = 0;
}

void gsm_live_peer_pcm_sync_named_at(Mad2 *machine, int enabled, int *bound,
                                     GsmLivePeerPcmInitFn init,
                                     GsmLivePeerPcmSourceFn source,
                                     const char *label, uint64_t rtc_mono)
{
    int ready;

    if (!bound)
        return;
    if (!enabled) {
        gsm_live_peer_pcm_unbind(machine, bound, source);
        return;
    }
    if (!machine || !init || !source) {
        gsm_live_peer_pcm_unbind(machine, bound, source);
        return;
    }
    if (*bound && machine->pcm_source != source)
        *bound = 0;
    ready = gsm_live_peer_pcm_bts_tch_ready(machine);
    if (ready && !*bound) {
        if (!init())
            return;
        emu_set_pcm_source(machine, source);
        *bound = 1;
        printf("[%s] bound trigger=BTS-TCH-F "
               "cycle=%llu\n", label && *label ? label : "pcmin",
               (unsigned long long)rtc_mono);
    } else if (!ready)
        gsm_live_peer_pcm_unbind(machine, bound, source);
}

void gsm_live_peer_pcm_sync_named(Mad2 *machine, int enabled, int *bound,
                                  GsmLivePeerPcmInitFn init,
                                  GsmLivePeerPcmSourceFn source,
                                  const char *label)
{
    gsm_live_peer_pcm_sync_named_at(machine, enabled, bound, init, source,
                                    label, machine ? machine->rtc_mono : 0u);
}

void gsm_live_peer_pcm_sync(Mad2 *machine, int enabled, int *bound,
                            GsmLivePeerPcmInitFn init,
                            GsmLivePeerPcmSourceFn source)
{
    gsm_live_peer_pcm_sync_named(machine, enabled, bound, init, source,
                                 "pcmin-fixture");
}
