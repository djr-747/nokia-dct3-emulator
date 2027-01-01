/* Coordinate native calls, messages, peer input and circuit-switched
 * data on their execution owner. The main loop parks the DSP worker
 * before accessing any legacy, main-thread radio consumers. */
#include "boot_trace_scenarios.h"
#include "boot_trace_calls.h"
#include "boot_trace_link.h"
#include "boot_trace_pcm.h"
#include "boot_trace_sms.h"
#include "cosim_console.h"
#include "gsm/radio/radio_api.h"
#include "harness/p1_stream.h"
#include "harness/provenance/registration_bts_observer.h"
#include "harness/scenarios/gsm_live_peer_link.h"
#include "harness/scenarios/gsm_live_peer_machine.h"
#include "machine/dsp_domain.h"
#ifdef DCT3_NME3
#include "host/tch_audio_fixture.h"
#include "lib/gsm_sim/gsm_sim.h"
#endif

#include <stdio.h>
#include <string.h>
#include <time.h>

static void boot_trace_live_peer_action(GsmLivePeer *peer,
                                         const GuiCosimAction *action)
{
    int accepted;

    if (!peer || !action)
        return;
    accepted = gsm_live_peer_apply_gui_action(peer, action);
    if (accepted)
        return;
    if (action->code == GUI_COSIM_ACTION_MT_CALL_CLEAR) {
        /* The handset's physical DISCONNECT is the clear primitive owned by
         * the call adapter.  Consume the GUI edge and leave that protocol
         * state untouched until a real handset clear is observed. */
        provenance_err("[gsm-live-peer] MT call clear awaits handset DISCONNECT\n");
    } else {
        provenance_err("[gsm-live-peer] GUI action rejected: %s\n",
                gsm_live_peer_reason_name(peer->reason));
    }
}

static inline bool script_due(const GsmLivePeerScript *script, uint64_t through)
{
    return script->next < script->count && script->actions[script->next].cycle <= through;
}

void boot_trace_peer_commands(BootTraceRun *run, CosimConsole *console)
{
    GuiCosimAction action;
    if (console->protocol_action_count && cosim_console_take_protocol_action(console, &action)) {
        if (run->gsm_live_peer_domain_owned) {
            /* The domain applies this request at its next tick boundary. */
            dsp_domain_materialize(&run->h.mach);
            if (!gsm_live_peer_gui_queue_push(&run->lp_gui_queue, &action,
                                              run->h.mach.mad2.rtc_mono))
                provenance_err("[gsm-live-peer] GUI action queue full; request dropped\n");
        } else {
            boot_trace_live_peer_action(&run->gsm_live_peer, &action);
        }
    }
    if (run->gsm_live_peer_domain_owned)
        return;
    const uint64_t rtc = run->h.mach.mad2.rtc_mono;
    GsmLivePeerScript *script = &run->gsm_live_peer_script;
    if (script_due(script, rtc))
        gsm_live_peer_script_service(script, &run->gsm_live_peer, rtc);
#ifndef DCT3_RELEASE
    if (run->link_worker_up) boot_trace_link_drain(run);
#endif
}

/* Transparent data passes characters to PPP. A Group 3 fax uses the
 * same rate adaptation with a synchronous bit stream instead. */
static void boot_trace_v110_transfer(BootTraceRun *run, CobbaRadio *radio,
                                      uint32_t generation, int log)
{
    V110Peer *peer = &run->csd_v110;
    V110Async *line = &run->csd_async;
    PppPeer *ppp = &run->csd_ppp;
    uint8_t user[V110_USER_BITS], bytes[V110_MAX_BYTES];
    _Static_assert(V110_AIR_BITS == GSM_TCH_F96_INFO_BITS, "TCH/F9.6 size");

    if (radio->tch_f96_generation == generation && radio->tch_f96_frame_end &&
        radio->tch_f96_frame_end != run->csd_last_uplink) {
        run->csd_last_uplink = radio->tch_f96_frame_end;
        if (v110_receive(peer, radio->tch_f96_frame, user)) {
            if (run->csd_fax) {
                fax_peer_receive(run->csd_fax, user);
            } else {
                unsigned n = v110_async_read(line, user, bytes);
                if (n)
                    ppp_rx_bytes(ppp, bytes, n, log);
            }
        }
    }
    if (radio->tchfill.data_idle_generation != generation || radio->tchfill.data_queued)
        return;

    uint8_t bits[V110_AIR_BITS];
    const bool send = v110_ready(peer) && !peer->paused;
    if (send && run->csd_fax) {
        fax_peer_send(run->csd_fax, user);
    } else if (send) {
        wap_host_pump(&ppp->wap);
        unsigned n = ppp_tx_take(ppp, bytes, v110_async_capacity(line));
        v110_async_write(line, bytes, n, user);
    }
    v110_send(peer, send ? user : NULL, bits);
    cobba_rf_tch_f96_queue(radio, generation, bits);
}

static void boot_trace_csd_transfer(BootTraceRun *run, CobbaRadio *radio, uint32_t generation)
{
    const int log = observation_wants(&run->obs_req, OBS_FEATURE_MDI_TRACE);
    const uint8_t *bearer = run->gsm_live_peer.mo_call.call.csd_bearer;
    const bool fax = bearer[0] == 0xa3u;
    if (run->csd_generation != generation) {
        fax_peer_close(&run->csd_fax);
        rlp_peer_reset(&run->csd_rlp);
        run->csd_v110 = (V110Peer){0};
        run->csd_async = (V110Async){0};
        ppp_reset(&run->csd_ppp);
        if (fax)
            run->csd_fax = fax_peer_create(run->gsm_fax_out, log);
        else
            wap_host_configure(&run->csd_ppp.wap);
        run->csd_generation = generation;
        run->csd_last_uplink = 0u;
    }

    RlpPeer *rlp = &run->csd_rlp;
    PppPeer *ppp = &run->csd_ppp;
    if (fax && !run->csd_fax)
        return;
    if (bearer[0] && !(bearer[6] & 0x20u)) {
        boot_trace_v110_transfer(run, radio, generation, log);
        return;
    }
    uint8_t bytes[128];
    unsigned length;
    if (radio->tch_f96_generation == generation && radio->tch_f96_frame_end &&
        radio->tch_f96_frame_end != run->csd_last_uplink) {
        run->csd_last_uplink = radio->tch_f96_frame_end;
        if (rlp_peer_on_air_uplink(rlp, radio->tch_f96_frame)) {
            uint16_t header = 0u;
            for (unsigned bit = 0; bit < 16u; ++bit)
                header |= (uint16_t)radio->tch_f96_frame[bit] << bit;
            if (log && header != 0x3df8u)
                fprintf(stderr, "[csd] uplink fn=%llu RLP=%04x\n",
                    (unsigned long long)run->csd_last_uplink, header);
            while ((length = rlp_peer_take_rx(rlp, bytes, sizeof bytes)) != 0u)
                ppp_rx_bytes(ppp, bytes, length, log);
        }
    }
    if (!rlp->uaPending && !rlp->xidPending && !rlp->testPending && !rlp->established)
        return;
    if (radio->tchfill.data_idle_generation != generation || radio->tchfill.data_queued)
        return;

    wap_host_pump(&ppp->wap);
    /* Keep queued PPP bytes until the RLP relay has room for them. */
    unsigned space = (unsigned)(sizeof rlp->txq - rlp->txqLen);
    while (space && (length = ppp_tx_take(ppp, bytes,
                                   space < sizeof bytes ? space : sizeof bytes)) != 0u) {
        rlp_peer_queue_tx(rlp, bytes, length);
        space -= length;
    }
    uint8_t bits[GSM_TCH_F96_INFO_BITS];
    uint16_t header = rlp_peer_next_air_downlink(rlp, bits);
    if (cobba_rf_tch_f96_queue(radio, generation, bits) && log &&
        rlp_hdr_ns(header) != 62u)
        fprintf(stderr, "[csd] queued downlink RLP=%04x\n", header);
}

#ifdef DCT3_NME3
/* A change to the handset reader can register a different SIM without a
 * reset. Run on the radio owner. The UA echoes the mobile identity LV in
 * the location update request. Join it to the delivered accept before a
 * new page, leaving an outstanding transaction and its retries alone. */
static void follow_registered_subscriber(GsmLivePeer *peer, const GsmBtsState *bts)
{
    const GsmBtsLuAccept *lu = &bts->lu_accept;
    const GsmBtsUa *ua = &bts->ua;
    if (peer->state != GSM_LIVE_PEER_READY ||
        !gsm_bts_lu_accept_current(lu, bts->epoch) ||
        ua->cfg_epoch != lu->cfg_epoch || ua->source_seq != lu->source_seq ||
        ua->assignment_generation != lu->assignment_generation ||
        ua->l2[2] != 0x49u || ua->l2[3] != 0x05u || ua->l2[4] != 0x08u ||
        ua->l2[12] != 8u)
        return;
    char imsi[16];
    if (sim_decode_imsi(ua->l2 + 12, 9u, imsi))
        (void)tch_audio_fixture_live_peer_imsi(imsi, peer->imsi, sizeof peer->imsi);
}
#endif

/* The event and C54x owners consume the same publication stream. The
 * readiness test includes overflow and target admission. The peer still
 * observes every admitted tick, even with an empty event queue. */
static inline void boot_trace_poll_radio(BootTraceRun *run, CobbaRfState *rf, bool p1_ready)
{
    if (p1_ready) {
#ifdef DCT3_NME3
        if (run->h.mach.mad2.model && run->h.mach.mad2.model->sim_reader_order)
            follow_registered_subscriber(&run->gsm_live_peer, &rf->bts);
#endif
        CobbaRfOwner owner = cobba_rf_owner_from_state(rf);
        CobbaRfP1Event event;
        unsigned budget = 16u;
        while (budget-- && cobba_rf_p1_stream_pop(&owner, &event) > 0)
            (void)gsm_live_peer_service_p1(&run->gsm_live_peer, &event);
    }
    (void)gsm_live_peer_poll(&run->gsm_live_peer, 1u);
    const uint32_t generation = rf->radio.rx_assignment.generation;
    if (rf->radio.rx_assignment.valid &&
        gsm_bts_traffic_is_csd(&rf->bts.traffic_assignment.pub, generation))
        boot_trace_csd_transfer(run, &rf->radio, generation);
    else if (run->csd_generation) {
        fax_peer_close(&run->csd_fax);
        run->csd_generation = 0u;
    }
}

static inline bool boot_trace_sms_active(const GsmLivePeer *peer)
{
    return peer->state == GSM_LIVE_PEER_MT_SMS || peer->state == GSM_LIVE_PEER_MO_SMS ||
           peer->state == GSM_LIVE_PEER_MO_SMS_LOOPBACK;
}

static inline bool boot_trace_peer_call_quiet(const BootTraceRun *run,
                                              const CobbaRfState *rf,
                                              int p1_ready, uint64_t through)
{
    const GsmBtsSacchDl *sacch = &rf->bts.sacch_dl.pub;
    return through < run->call_quiet_until && rf->bts.clock.cycle < run->call_quiet_until &&
           !p1_ready && !rf->bts.tch_fs_ul.count &&
           (sacch->pending || sacch->air_pending ||
            (run->gsm_live_peer.state == GSM_LIVE_PEER_MT_CALL &&
             !run->gsm_live_peer.mt_call.sacch_stream_on)) &&
           (!rf->radio.rx_assignment.valid || !gsm_bts_traffic_is_csd(
               &rf->bts.traffic_assignment.pub, rf->radio.rx_assignment.generation));
}

/* Only connected voice can admit an empty network interval. The
 * consumer samples the same publication cursor as the link drain.
 * Retained responses, loss of service and a queued remote control
 * all require the ordinary service before the next native tick. */
static bool boot_trace_peer_inputs_quiet(void *opaque, uint64_t through)
{
    const BootTraceRun *run = opaque;
    if (gsm_live_peer_gui_queue_due(&run->lp_gui_queue, through))
        return false;
#ifndef DCT3_RELEASE
    if (run->link_worker_up) {
        const GsmLivePeer *peer = &run->gsm_live_peer;
        const GsmBtsState *bts = &run->h.mach.cobba_rf.bts;
        return peer->audio_connected && through < run->call_quiet_until &&
               gsm_bts_lu_accept_current(&bts->lu_accept, bts->epoch) == run->link_reg_state &&
               !gsm_live_peer_link_drain_pending(peer);
    }
#endif
    return true;
}

/* The service owner has already drained eligible inputs and settled
 * audio and link state. An assignment can still need work before the
 * next P1 record. Only the established wait for SABM is quiescent. */
static inline bool boot_trace_ready_radio_quiet(const GsmLivePeer *peer,
                                                 const CobbaRfState *rf)
{
    return peer->state == GSM_LIVE_PEER_READY &&
           (!rf->radio.rx_assignment.valid || gsm_live_peer_waiting_for_sabm(peer));
}

static bool boot_trace_peer_quiet_through(void *opaque, uint64_t through)
{
    const BootTraceRun *run = opaque;
    if (!run->quiet_peer || !run->gsm_live_peer_enabled ||
        !run->gsm_live_peer_initialized || run->mixed_mo_sms_domain_owned ||
        run->mt_sms_domain_owned || run->h.mach.native_d2m.poll_enabled ||
        !boot_trace_peer_inputs_quiet(opaque, through))
        return false;
    const GsmLivePeerScript *script = &run->gsm_live_peer_script;
    if (script_due(script, through))
        return false;
    const CobbaRfState *rf = &run->h.mach.cobba_rf;
    const int p1 = cobba_rf_p1_has_work(&rf->bts, &rf->radio);
    if (boot_trace_peer_call_quiet(run, rf, p1, through))
        return true;
#ifndef DCT3_RELEASE
    if (run->link_worker_up)
        return false;
#endif
    const GsmLivePeer *lp = &run->gsm_live_peer;
    if (run->gsm_mixed_chain_enabled || run->csd_generation || p1 || rf->bts.tch_fs_ul.count)
        return false;
    if (lp->state == GSM_LIVE_PEER_MO_CALL)
        return gsm_live_peer_mo_poll_quiet(lp, through);
    if (boot_trace_sms_active(lp))
        return gsm_live_peer_sms_poll_quiet(lp, through);
    return boot_trace_ready_radio_quiet(lp, rf);
}

static void boot_trace_domain_service(void *opaque, Dct3Machine *mach,
                                      uint64_t rtc, uint64_t steps)
{
    BootTraceRun *run = opaque;
    if (!run)
        return;
    if (run->mixed_mo_sms_domain_owned) {
        const GsmMixedLeg leg = gsm_mixed_chain_leg(&run->gsm_mixed_chain);
        QueuedNativeReport queued;
        while (native_report_queue_take(&run->mixed_native_reports, rtc, &queued)) {
            if (queued.leg != (unsigned)leg ||
                !gsm_mixed_chain_route_native(&run->gsm_mixed_chain, &queued.report))
                continue;
            if (gsm_mixed_leg_is_mo_sms(leg) &&
                run->mo_sms.armed && !run->mo_sms.retired)
                boot_trace_mo_sms_native(run, &queued.report);
            else if (gsm_mixed_leg_is_mt_call(leg) && run->mt_call.provisioned)
                boot_trace_p1_native(run, &queued.report);
            else if (gsm_mixed_leg_is_mo_call(leg) && run->mo_call.armed)
                boot_trace_mo_native(run, &queued.report);
            else if (gsm_mixed_leg_is_mt_sms(leg) && run->mt_sms.armed)
                boot_trace_mt_sms_native(run, &queued.report);
        }
        if (gsm_mixed_leg_is_mo_sms(leg)) {
            if (run->mixed_mo_sms_arm.pending && run->mixed_mo_sms_arm.cycle <= rtc) {
                boot_trace_mo_sms_arm(run, leg, &run->mixed_mo_sms_arm);
                run->mixed_mo_sms_arm.pending = 0u;
            }
            if (run->mo_sms.armed && !run->mo_sms.retired)
                boot_trace_mo_sms_events(run);
            if (run->mo_sms.armed && !run->mo_sms.retired &&
                (gsm_mo_sms_adapter_physical_complete(&run->gsm_mo_sms) ||
                 (run->gsm_mo_sms.state == GSM_MO_SMS_ADAPTER_COMPLETE &&
                  run->gsm_mo_sms.protocol_complete)))
                run->mixed_mo_sms_complete = 1;
        }
        if (run->mixed_mt_sms_domain_owned && gsm_mixed_leg_is_mt_sms(leg)) {
            if (run->gsm_mt_sms_enabled && !run->mt_sms.armed) {
                if (run->mixed_mt_sms_arm.pending && run->mixed_mt_sms_arm.cycle <= rtc) {
                    boot_trace_mt_sms_arm(run, &run->mixed_mt_sms_arm);
                    run->mixed_mt_sms_arm.pending = 0u;
                }
            } else if (run->mt_sms.armed) {
                boot_trace_mt_sms_events(run);
            }
            if (run->mt_sms.armed &&
                (gsm_mt_sms_adapter_complete(&run->gsm_mt_sms) ||
                 (run->gsm_mt_sms.state == GSM_MT_SMS_ADAPTER_SMS_COMPLETE &&
                  run->gsm_mt_sms.transaction_complete)))
                run->mixed_mt_sms_complete = 1;
        }
        if (run->mixed_mo_domain_owned && gsm_mixed_leg_is_mo_call(leg)) {
            if (run->gsm_mo_enabled && !run->mo_call.armed) {
                if (run->mixed_mo_arm.pending && run->mixed_mo_arm.cycle <= rtc) {
                    boot_trace_mo_arm(run, &run->mixed_mo_arm);
                    run->mixed_mo_arm.pending = 0u;
                }
            } else if (run->mo_call.armed) {
                boot_trace_mo_events(run);
            }
            if (run->mo_call.armed &&
                run->gsm_mo.call.state == GSM_MO_CALL_RELEASED &&
                run->mo_call.cycle_pass)
                run->mixed_mo_complete = 1;
        }
        if (run->mixed_p1_domain_owned && gsm_mixed_leg_is_mt_call(leg)) {
            if (run->gsm_p1_enabled && !run->mt_call.provisioned) {
                if (run->mixed_p1_arm.pending && run->mixed_p1_arm.cycle <= rtc) {
                    boot_trace_p1_provision(run, &run->mixed_p1_arm);
                    run->mixed_p1_arm.pending = 0u;
                }
            } else if (run->mt_call.provisioned) {
                boot_trace_p1_events(run);
            }
            if (run->mt_call.provisioned &&
                run->gsm_p1.call.stage == GSM_CALL_IDLE &&
                run->gsm_p1.mt_call.state == GSM_MT_CALL_RELEASED &&
                run->gsm_p1.call.reason == GSM_CALL_REASON_NONE &&
                (gsm_mixed_leg_is_negative(leg) || run->mt_call.audio_seen))
                run->mixed_p1_complete = 1;
            /* Terminal paths must still reach main promptly: a worker-side
             * failure or DONE with no fresh completion would otherwise read
             * stale on main until the step budget ends. */
            if (gsm_mixed_chain_failed(&run->gsm_mixed_chain) ||
                gsm_mixed_chain_done(&run->gsm_mixed_chain)) {
                run->mixed_mo_sms_complete = 1;
                run->mixed_p1_complete = 1;
                run->mixed_mo_complete = 1;
                run->mixed_mt_sms_complete = 1;
            }
        }
    }
    if (run->mt_sms_domain_owned)
        boot_trace_mt_sms_service(run, steps);
    if (!run->gsm_live_peer_enabled || !run->gsm_live_peer_initialized) {
        if (boot_trace_scenario_owns_tch(run)) boot_trace_drain_tch(mach);
        return;
    }
    /* Requests carry main's guest submission time. A lagging worker must
     * retain a future head instead of applying it in its captured past. */
    GuiCosimAction action;
    while (gsm_live_peer_gui_queue_take_due(&run->lp_gui_queue, rtc, &action)) {
        run->quiet_peer = false;
        run->call_quiet_until = 0;
        boot_trace_live_peer_action(&run->gsm_live_peer, &action);
    }
    GsmLivePeerScript *script = &run->gsm_live_peer_script;
    if (script_due(script, rtc)) {
        run->quiet_peer = false;
        run->call_quiet_until = 0;
        gsm_live_peer_script_service(script, &run->gsm_live_peer, rtc);
    }
    bool link_polled = false;
#ifndef DCT3_RELEASE
    /* Internet handset-link intake on the peer's execution owner: the
     * domain service is the F4b control boundary (the main loop skips
     * its drain while domain_owned). */
    link_polled = run->link_worker_up;
    if (link_polled) boot_trace_link_drain(run);
#endif
    CobbaRfState *rf = &run->h.mach.cobba_rf;
    const int p1_ready = cobba_rf_p1_has_work(&rf->bts, &rf->radio);
    /* A settled local peer needs service again at the original callback
     * stamp when an action, P1 publication or media transition is due. */
    const GsmLivePeer *lp = &run->gsm_live_peer;
    if (boot_trace_peer_call_quiet(run, rf, p1_ready, rtc) ||
        (run->quiet_peer && !p1_ready && !rf->bts.tch_fs_ul.count &&
         ((!link_polled && boot_trace_ready_radio_quiet(lp, rf)) ||
          (boot_trace_sms_active(lp) && gsm_live_peer_sms_poll_quiet(lp, rtc))))) {
        return;
    }
    boot_trace_poll_radio(run, rf, p1_ready);
    if (script->count)
        gsm_live_peer_script_report(script, &run->gsm_live_peer, rtc);
    boot_trace_drain_tch(mach);
    /* No peer mutation is possible between these polls without a GUI,
     * script, link or P1 event. Recheck the live radio on every grant.
     * Keep T301, CC retries and radio release deadlines exclusive. */
    bool local_wait = false;
    run->call_quiet_until = 0;
    if (!run->mixed_mo_sms_domain_owned && !run->mt_sms_domain_owned &&
        !observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN) && !run->csd_generation) {
        if (lp->audio_connected && gsm_live_peer_voice_poll_stable(lp, link_polled))
            run->call_quiet_until = UINT64_MAX;
        else if (!link_polled && lp->state == GSM_LIVE_PEER_MT_CALL)
            run->call_quiet_until = gsm_live_peer_mt_wait_until(lp, rtc);
        else if (!link_polled && !run->gsm_mixed_chain_enabled && !mach->native_d2m.poll_enabled)
            local_wait = boot_trace_sms_active(lp) || gsm_live_peer_ready_poll_quiet(lp);
    }
    /* Ringing, pending local FACCH delivery and connected speech all
     * preserve exclusive timer edges. The offer rechecks pending input,
     * RF work and the proposed end before every group. SMS rechecks
     * the current block and deadlines even on ungrouped grants. */
    run->quiet_peer = link_polled
        ? lp->audio_connected && run->call_quiet_until
        : run->call_quiet_until || local_wait ||
          (lp->state == GSM_LIVE_PEER_MO_CALL && !lp->audio_connected);
}

void boot_trace_live_peer_bind_owner(BootTraceRun *run, bool restored)
{
    dsp_domain_materialize(&run->h.mach);
    run->quiet_peer = false;
    run->call_quiet_until = 0;
    if (!restored)
        gsm_live_peer_gui_queue_reset(&run->lp_gui_queue);
    /* C54x runs the service on its tick owner. Event DSP RF commits
     * return to the MCU owner, which services the peer after the step. */
    run->gsm_live_peer_domain_owned =
        run->h.mach.dsp_composition == DSP_COMPOSITION_C54X;
    if (run->gsm_live_peer_domain_owned) {
        dsp_domain_set_service(&run->h.mach, boot_trace_domain_service, run);
        if (!boot_trace_config_tick_diagnostics_requested())
            dsp_domain_set_quiet_service(&run->h.mach, boot_trace_domain_service,
                                         &run->quiet_peer,
                                         boot_trace_peer_quiet_through,
                                         boot_trace_peer_inputs_quiet);
    }
}

/* F4 step 3: does any functional GSM consumer still run on the main
 * thread this run? The F4a frontier sync is required only while one
 * does; with the peer/media domain-owned and no legacy scenario or
 * host PCM source active, main exchanges only requests/status and
 * the parallel window stays open between bus funnels. */
DspSyncReason boot_trace_main_gsm_sync_reason(const BootTraceRun *run)
{
    if (!run) return DSP_SYNC_LEGACY_SERVICE;
    /* A legacy adapter forces the barrier only while it is NOT domain
     * owned. In the mixed chain the standalone enables stay on (the legs
     * run), so each enable is paired with its mixed ownership flag. */
    {
        const int mixed = run->gsm_mixed_chain_enabled;
        const int p1_owned = mixed && run->mixed_p1_domain_owned;
        const int mo_owned = mixed && run->mixed_mo_domain_owned;
        const int mo_sms_owned = mixed && run->mixed_mo_sms_domain_owned;
        const int mt_sms_owned = mixed && run->mixed_mt_sms_domain_owned;
        if ((run->gsm_p1_enabled && !p1_owned) ||
            (run->gsm_mo_enabled && !mo_owned) ||
            (run->gsm_mo_sms_enabled && !mo_sms_owned) ||
            (run->gsm_mt_sms_enabled && !run->mt_sms_domain_owned && !mt_sms_owned) ||
            (mixed && !(p1_owned && mo_owned && mo_sms_owned && mt_sms_owned)))
            return DSP_SYNC_LEGACY_SERVICE;
    }
    if (!run->gsm_live_peer_domain_owned &&
        run->gsm_live_peer_enabled && run->gsm_live_peer_initialized)
        return DSP_SYNC_LEGACY_SERVICE;
    if (run->pcm_input_active && !run->pcm_input_domain_owned)
        return DSP_SYNC_PCM_INPUT;
    return DSP_SYNC_UNCLASSIFIED;
}

/* LA1: bind MT SMS domain ownership for the only-legacy MT
 * configuration.
 * Called after GUI/snapshot/reset setup, before issuing any new ticks. */
int boot_trace_mt_sms_bind_domain(BootTraceRun *run)
{
    /* The domain owns all four mixed legs' admission and stream
     * consumption. Main's release observations run behind per-leg
     * completion mirrors plus a one-shot snapshot sync, and the chain
     * handoff runs gated the same way; the legacy per-step barrier is
     * retired for this configuration (standalone legacy legs keep it). */
    if (run->gsm_mixed_chain_enabled && run->h.mach.dsp_composition == DSP_COMPOSITION_C54X) {
        if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0)
            return 0;
        dsp_domain_set_service(&run->h.mach, boot_trace_domain_service, run);
        run->mixed_mo_sms_domain_owned = 1;
        run->mixed_mo_sms_arm.pending = 0;
        run->mixed_p1_domain_owned = 1;
        run->mixed_p1_arm.pending = 0;
        run->mixed_mo_domain_owned = 1;
        run->mixed_mo_arm.pending = 0;
        run->mixed_mt_sms_domain_owned = 1;
        run->mixed_mt_sms_arm.pending = 0;
        run->mixed_mo_sms_complete = 0;
        run->mixed_p1_complete = 0;
        run->mixed_mo_complete = 0;
        run->mixed_mt_sms_complete = 0;
        run->mixed_native_reports.head = run->mixed_native_reports.tail = 0;
        return 1;
    }
    if (!run->gsm_mt_sms_enabled || run->gsm_mo_sms_enabled ||
        run->gsm_p1_enabled || run->gsm_mo_enabled ||
        run->gsm_mixed_chain_enabled || run->gsm_sms_loopback_enabled ||
        run->gsm_live_peer_enabled)
        return 1;
    if (run->h.mach.dsp_composition != DSP_COMPOSITION_C54X)
        return 1;
    if (dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SERVICE_CONFIGURATION) != 0) return 0;
    dsp_domain_set_service(&run->h.mach, boot_trace_domain_service, run);
    run->mt_sms_domain_owned = 1;
    return 1;
}

/* Native D2M reports describe MCU consumption. Drain them before polling
 * the BTS ledger, even if the current observer has no join subscription. */
static bool boot_trace_route_native_reports(BootTraceRun *run, GsmMixedLeg leg)
{
    NativeD2mReport native_report;
    unsigned native_budget = 16u;
    const int native_joined =
        observation_wants(&run->obs_req, OBS_FEATURE_NATIVE_JOIN);
    while (native_budget-- &&
           native_d2m_observer_pop(&run->h.mach, &native_report) > 0) {
        if (!native_joined)
            continue;
        if (run->mixed_mo_sms_domain_owned &&
            (gsm_mixed_leg_is_mo_sms(leg) ||
             gsm_mixed_leg_is_mt_call(leg) ||
             gsm_mixed_leg_is_mo_call(leg) ||
             gsm_mixed_leg_is_mt_sms(leg))) {
            if (!native_report_queue_push(&run->mixed_native_reports, &native_report,
                                          run->h.mach.mad2.rtc_mono, leg)) {
                provenance_err("[gsm-mo-sms] native report queue overflow\n");
                return false;
            }
            continue;
        }
        if (run->gsm_live_peer_enabled && run->gsm_live_peer_initialized) {
            (void)gsm_live_peer_service_native(&run->gsm_live_peer,
                                               &native_report);
        } else if (run->gsm_mixed_chain_enabled &&
            !gsm_mixed_chain_route_native(&run->gsm_mixed_chain,
                                          &native_report))
            continue;
        if (run->gsm_mo_sms_enabled && run->mo_sms.armed &&
            (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mo_sms(leg)) &&
            !run->mo_sms.retired) {
            boot_trace_mo_sms_native(run, &native_report);
        } else if (run->mt_sms_domain_owned) {
            /* LA1: queue the report for the worker service;
             * it drops or accepts exactly as the armed gate
             * did here. Overflow is loud, never silent. */
            if (run->mt_sms_native_head - run->mt_sms_native_tail < 64u) {
                run->mt_sms_native_q[run->mt_sms_native_head++ % 64u] =
                    native_report;
            } else if (!run->mt_sms_native_overflow) {
                run->mt_sms_native_overflow = 1;
                provenance_err("[gsm-sms] native queue overflow; report dropped\n");
            }
        } else if (run->gsm_mt_sms_enabled && run->mt_sms.armed &&
                   (!run->gsm_mixed_chain_enabled || gsm_mixed_leg_is_mt_sms(leg))) {
            boot_trace_mt_sms_native(run, &native_report);
        } else if (run->gsm_p1_enabled && run->mt_call.provisioned &&
                   (!run->gsm_mixed_chain_enabled ||
                    gsm_mixed_leg_is_mt_call(leg))) {
            boot_trace_p1_native(run, &native_report);
        } else if (run->gsm_mo_enabled && run->mo_call.armed &&
                   (!run->gsm_mixed_chain_enabled ||
                    gsm_mixed_leg_is_mo_call(leg))) {
            boot_trace_mo_native(run, &native_report);
        }
    }
    return true;
}

static void boot_trace_poll_live_peer(BootTraceRun *run)
{
    if (!run->gsm_live_peer_enabled || !run->gsm_live_peer_initialized ||
        run->gsm_live_peer_domain_owned)
        return;
    CobbaRfState *rf = &run->h.mach.cobba_rf;
    boot_trace_poll_radio(run, rf, cobba_rf_p1_has_work(&rf->bts, &rf->radio));
#ifndef DCT3_RELEASE
    if (run->link_worker_up) boot_trace_link_drain(run);
#endif
    if (run->gsm_live_peer_script.count)
        gsm_live_peer_script_report(&run->gsm_live_peer_script, &run->gsm_live_peer,
                                    run->h.mach.mad2.rtc_mono);
}

/* Bind the run's own pointers once on entry to the interpreter. Only
 * the step count and serving value need refreshing during execution. */
void boot_trace_mixed_bind(BootTraceRun *run)
{
    run->mixed_ctx = (GsmMixedRunnerCtx){
        .chain_enabled = run->gsm_mixed_chain_enabled,
        .gsm_mixed_chain = &run->gsm_mixed_chain,
        .gsm_p1 = &run->gsm_p1,
        .gsm_mo = &run->gsm_mo,
        .gsm_mt_sms = &run->gsm_mt_sms,
        .gsm_mt_sms_cfg = &run->gsm_mt_sms_cfg,
        .gsm_mo_sms = &run->gsm_mo_sms,
        .gsm_mo_sms_cfg = &run->gsm_mo_sms_cfg,
        .mach = &run->h.mach,
        .core = run->c,
        .serving_read = boot_registration_serving,
        .pcm_activity = gui_pcm_activity,
        .gsm_mixed_mo2_c_exit_count = &run->mixed.mo2_c_exit_count,
        .gsm_mixed_mo2_home_seen = &run->mixed.mo2_home_seen,
        .gsm_mixed_mo_editor_seen = &run->mixed.mo_editor_seen,
        .gsm_mixed_mo_ef_smss_seen = &run->mixed.mo_ef_smss_seen,
        .gsm_mixed_mo_sms_c_exit_count = &run->mixed.mo_sms_c_exit_count,
        .gsm_mixed_mo_sms_home_origin_seen = &run->mixed.mo_sms_home_origin_seen,
        .gsm_mixed_mo_sms_clean_start = &run->mixed.mo_sms_clean_start,
        .gsm_mixed_mo_ui_result_seen = &run->mixed.mo_ui_result_seen,
        .gsm_mixed_mt_ef_sms_payload = &run->mixed.mt_ef_sms_payload,
        .gsm_mixed_mt_ef_sms_seen = &run->mixed.mt_ef_sms_seen,
        .gsm_mixed_mt_ef_sms_unread = &run->mixed.mt_ef_sms_unread,
        .gsm_mixed_mt_ui_envelope_seen = &run->mixed.mt_ui_envelope_seen,
        .gsm_mixed_update_floor = &run->mixed.update_floor,
        .gsm_mo_armed = &run->mo_call.armed,
        .gsm_mo_cycle_pass = &run->mo_call.cycle_pass,
        .gsm_mo_enabled = &run->gsm_mo_enabled,
        .gsm_mo_last_state = &run->mo_call.last_state,
        .gsm_mo_last_wait_mask = &run->mo_call.last_wait_mask,
        .gsm_mo_network_clear_requested = &run->mo_call.network_clear_requested,
        .gsm_mo_rearm_due_step = &run->mo_call.rearm_due_step,
        .gsm_mo_rearm_dwell_pending = &run->mo_call.rearm_dwell_pending,
        .gsm_mo_release_seen = &run->mo_call.release_seen,
        .gsm_mo_ring_started = &run->mo_call.ring_started,
        .gsm_mo_ring_stopped = &run->mo_call.ring_stopped,
        .gsm_mo_sms_arm_failed = &run->mo_sms.arm_failed,
        .gsm_mo_sms_armed = &run->mo_sms.armed,
        .gsm_mo_sms_last_wait_mask = &run->mo_sms.last_wait_mask,
        .gsm_mo_sms_link_reported = &run->mo_sms.link_reported,
        .gsm_mo_sms_payload_checked = &run->mo_sms.payload_checked,
        .gsm_mo_sms_payload_ok = &run->mo_sms.payload_ok,
        .gsm_mo_sms_release_reported = &run->mo_sms.release_reported,
        .gsm_mo_sms_release_wait_mask = &run->mo_sms.release_wait_mask,
        .gsm_mo_sms_retired = &run->mo_sms.retired,
        .gsm_mo_sms_verdict_done = &run->mo_sms.verdict_done,
        .gsm_mo_sms_verdict_pass = &run->mo_sms.verdict_pass,
        .gsm_mo_verdict_done = &run->mo_call.verdict_done,
        .gsm_mt_sms_arm_failed = &run->mt_sms.arm_failed,
        .gsm_mt_sms_armed = &run->mt_sms.armed,
        .gsm_mt_sms_last_wait_mask = &run->mt_sms.last_wait_mask,
        .gsm_mt_sms_link_reported = &run->mt_sms.link_reported,
        .gsm_mt_sms_release_reported = &run->mt_sms.release_reported,
        .gsm_mt_sms_release_wait_mask = &run->mt_sms.release_wait_mask,
        .gsm_mt_sms_verdict_done = &run->mt_sms.verdict_done,
        .gsm_mt_sms_verdict_pass = &run->mt_sms.verdict_pass,
        .gsm_p1_audio_seen = &run->mt_call.audio_seen,
        .gsm_p1_enabled = &run->gsm_p1_enabled,
        .gsm_p1_last_reason = &run->mt_call.last_reason,
        .gsm_p1_last_serving = &run->mt_call.last_serving,
        .gsm_p1_last_stage = &run->mt_call.last_stage,
        .gsm_p1_last_wait_mask = &run->mt_call.last_wait_mask,
        .gsm_p1_provisioned = &run->mt_call.provisioned,
        .gsm_p1_rearm_due_step = &run->mt_call.rearm_due_step,
        .gsm_p1_rearm_dwell_pending = &run->mt_call.rearm_dwell_pending,
        .gsm_p1_release_seen = &run->mt_call.release_seen,
        .gsm_p1_service_unavailable = &run->mt_call.service_unavailable,
        .gsm_p1_verdict_done = &run->mt_call.verdict_done,
    };
}

static void boot_trace_mixed_step(BootTraceRun *run)
{
    GsmMixedRunnerCtx *ctx = &run->mixed_ctx;
    ctx->steps = run->steps;
    ctx->serving_value = boot_registration_expected();
    gsm_mixed_runner_sim_observe(ctx);
    gsm_mixed_runner_ui_observe(ctx);
    if (!provenance_timeline_leg_drained(&run->replay_tl,
                                        gsm_mixed_chain_leg(&run->gsm_mixed_chain)))
        return;
    if (run->mixed_mo_sms_domain_owned && run->mixed_p1_domain_owned &&
        run->mixed_mo_domain_owned && run->mixed_mt_sms_domain_owned) {
        if (!run->mixed_mo_sms_complete && !run->mixed_p1_complete &&
            !run->mixed_mo_complete && !run->mixed_mt_sms_complete &&
            !gsm_mixed_chain_failed(&run->gsm_mixed_chain) &&
            !gsm_mixed_chain_done(&run->gsm_mixed_chain))
            return;
        (void)dsp_domain_sync_reason(&run->h.mach, DSP_SYNC_SNAPSHOT);
    }
    gsm_mixed_runner_handoff(ctx);
}

static void boot_trace_scenarios_step(BootTraceRun *run, GsmMixedLeg leg)
{
    boot_trace_mo_sms_step(run, leg);
    boot_trace_sms_loopback_step(run);
    boot_trace_mt_sms_step(run, leg);
    boot_trace_mo_call_step(run, leg);
    boot_trace_p1_call_step(run, leg);
    if (run->gsm_mixed_chain_enabled)
        boot_trace_mixed_step(run);
}

bool boot_trace_service_scenarios(BootTraceRun *run, GsmMixedLeg leg, bool legacy)
{
    if (native_d2m_observer_pending(&run->h.mach) && !boot_trace_route_native_reports(run, leg))
        return false;
    boot_trace_poll_live_peer(run);
    if (legacy)
        boot_trace_scenarios_step(run, leg);
    return true;
}

/* Periodic stderr record for locating stalls during long mixed replays. */
void boot_trace_scenario_heartbeat(BootTraceRun *run, GsmMixedLeg leg)
{
    const struct ARMCore *cpu = &run->c->cpu;
    CobbaRfContractState hb_cs;
    GsmBtsFacchDl hb_facch;
    GsmBtsPage hb_page;
    struct timespec hb_now;
    uint64_t hb_ms;
    memset(&hb_cs, 0, sizeof hb_cs);
    memset(&hb_facch, 0, sizeof hb_facch);
    memset(&hb_page, 0, sizeof hb_page);
    cobba_rf_contract_peek_state(&run->registration.radio, &hb_cs);
    cobba_rf_facch_dl_ledger(&run->registration.radio, &hb_facch);
    cobba_rf_page_ledger(&run->registration.radio, &hb_page);
    clock_gettime(CLOCK_MONOTONIC, &hb_now);
    hb_ms = (uint64_t)hb_now.tv_sec * 1000u +
        (uint64_t)(hb_now.tv_nsec / 1000000);
    provenance_err("[heartbeat] step=%llu wall_ms=%llu leg=%s cycle=%u prov=%d "
            "stage=%s(%d) reason=%s mt=%d t301_deadline=%llu repage_deadline=%llu "
            "sacch=%u/%llu asg=%u setup=%u ch=%u/%u fn=%u "
            "qs=%llu facch=%u/%u page=%u/%u serving=%02X p1=%llu "
            "native=%llu tx=%llu ul=%llu/%llu tuple=%u/%u/%u "
            "pc=%06X\n",
            (unsigned long long)(run->steps + 1),
            (unsigned long long)hb_ms,
            run->gsm_mixed_chain_enabled
                ? gsm_mixed_chain_leg_name(leg)
                : "-",
            run->mt_call.cycle, run->mt_call.provisioned,
            gsm_call_stage_name(run->gsm_p1.call.stage),
            (int)run->gsm_p1.call.stage,
            gsm_call_reason_name(run->gsm_p1.call.reason),
            (int)run->gsm_p1.mt_call.state,
            (unsigned long long)run->gsm_p1.t301_deadline_cycle,
            (unsigned long long)run->gsm_p1.repage_deadline_cycle,
            run->gsm_p1.sacch_anchor_block_fn,
            (unsigned long long)run->gsm_p1.sacch_anchor_source_seq,
            run->gsm_p1.assigned, run->gsm_p1.setup_queued,
            run->gsm_p1.channel_type, run->gsm_p1.subslot,
            hb_cs.frame, (unsigned long long)hb_cs.master_qs,
            hb_facch.pending, hb_facch.air_pending,
            hb_page.pending, hb_page.air_pending,
            boot_registration_serving(run->c),
            (unsigned long long)run->gsm_p1.last_sequence,
            (unsigned long long)run->gsm_p1.native_last_sequence,
            (unsigned long long)run->gsm_p1.next_tx_source_sequence,
            (unsigned long long)run->gsm_p1.ul_evidence_total,
            (unsigned long long)run->gsm_p1.ul_evidence_accepted,
            run->gsm_p1.assignment_generation, run->gsm_p1.config_epoch,
            run->gsm_p1.native_config_epoch,
            ((uint32_t)cpu->gprs[15] -
             (cpu->cpsr.t ? 4u : 8u)) & 0xFFFFFFu);
}
